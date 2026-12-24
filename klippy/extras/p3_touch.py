# 4-wire resistive touch panel of the P3 screen (MCU side: src/p3board/p3_touch.c)
#
# The MCU reports raw 16-bit plate readings (a, b) and the pressure z while the
# panel may be touched, and one report after release. This module applies the
# default thresholds and scaling (a -> x over `width`, b -> y over
# `height`, pressed when z < max_pressure), turns presses into tap / long press
# events and publishes them in its status (for a screen program polling
# Moonraker) and as an event for other host modules.
#
# touch_min_a, touch_min_b: raw readings below them are no touch (checked in the MCU). Separate from the
# calibration (min_a ... max_b, scaling only): an untouched panel reads a ~4500-5250, b ~5450-6300 (measured
# 2026-12-20), a calibration may well end below that.
# TOUCH_RESTART: re-sends resistive_touch_start; the MCU then also resets its ADC and sets the four pins up again
# (touch dead while the MCU runs on, 2026-12-24 twice: the sampling timer was not it).
# idle_report (s, 0 = off): the MCU reports its last raw values, sample count, ADC and pin registers this often even
# when nobody touches (resistive_touch_idle, firmware from 2026-12-24 on): status 'idle', logged every 5 min and on
# anything odd. No such report for 3 periods: the sampling is restarted by itself (at most every 30 s).
# ignore_zones: rectangles x0, y0, x1, y1 in pixels, one per line: a position inside counts as not touched.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

REPORT_TIMEOUT = 0.2      # no report for this long while pressed = released

class P3Touch:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        ppins = self.printer.lookup_object('pins')
        pins = [ppins.lookup_pin(config.get(n)) for n in
                ('a1_pin', 'a2_pin', 'b1_pin', 'b2_pin')]
        if any(p['chip'] is not pins[0]['chip'] for p in pins):
            raise config.error("p3_touch: all pins must be on one MCU")
        self.mcu = pins[0]['chip']
        self.pins = [p['pin'] for p in pins]
        self.rate = config.getfloat('rate', 50., above=1., maxval=200.)
        # default calibration
        self.min_a = config.getint('min_a', 3750, minval=0, maxval=65535)
        self.max_a = config.getint('max_a', 61750, minval=0, maxval=65535)
        self.min_b = config.getint('min_b', 7000, minval=0, maxval=65535)
        self.max_b = config.getint('max_b', 58000, minval=0, maxval=65535)
        self.touch_min_a = config.getint('touch_min_a', 3750, minval=0, maxval=65535)
        self.touch_min_b = config.getint('touch_min_b', 7000, minval=0, maxval=65535)
        self.width = config.getint('width', 800, minval=2)
        self.height = config.getint('height', 480, minval=2)
        self.max_pressure = config.getint('max_pressure', 800, minval=1)
        self.invert_x = config.getboolean('invert_x', False)
        self.invert_y = config.getboolean('invert_y', False)
        # swap_xy: raw a gives y and raw b gives x (panel turned against the screen)
        self.swap_xy = config.getboolean('swap_xy', False)
        self.ignore_zones = config.getlists('ignore_zones', (), seps=(',', '\n'), count=4, parser=int)
        for x0, y0, x1, y1 in self.ignore_zones:
            if x0 > x1 or y0 > y1:
                raise config.error("p3_touch: ignore_zones: %d, %d, %d, %d is not x0, y0, x1, y1"
                                   % (x0, y0, x1, y1))
        self.long_press = config.getfloat('long_press_time', 0.8, above=0.1)
        self.max_events = config.getint('history', 16, minval=1)
        self.idle_report = config.getfloat('idle_report', 2., minval=0.)
        self.idle = None                  # last resistive_touch_idle (dict, + 'time')
        self.idle_logged = 0.
        self.idle_log_next = 0            # heartbeats still to log (after a restart)
        self.auto_restart = 0.
        self.restarts = 0
        self.new_fw = False
        self.oid = None
        self.pressed = False
        self.x = self.y = 0
        self.raw = (0, 0, 0)
        self.down_time = self.last_report = 0.
        self.down_xy = (0, 0)
        self.raw_sum = [0, 0, 0]          # a, b, count while pressed (raw values in the events)
        self.long_sent = False
        self.seq = 0
        self.events = []
        self.debug = False
        self.mcu.register_config_callback(self._build_config)
        self.timer = self.reactor.register_timer(self._check_timer)
        self.printer.register_event_handler("klippy:ready", self._ready)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('TOUCH_STATUS', self.cmd_TOUCH_STATUS,
                               desc=self.cmd_TOUCH_STATUS_help)
        gcode.register_command('TOUCH_DEBUG', self.cmd_TOUCH_DEBUG,
                               desc=self.cmd_TOUCH_DEBUG_help)
        gcode.register_command('TOUCH_RESTART', self.cmd_TOUCH_RESTART,
                               desc=self.cmd_TOUCH_RESTART_help)
        self.start_cmd = None
    def _build_config(self):
        self.oid = self.mcu.create_oid()
        self.mcu.add_config_cmd(
            "config_resistive_touch oid=%d a1_pin=%s a2_pin=%s b1_pin=%s"
            " b2_pin=%s min_a=%d min_b=%d" % (
                self.oid, self.pins[0], self.pins[1], self.pins[2],
                self.pins[3], self.touch_min_a, self.touch_min_b))
        clock = self.mcu.get_query_slot(self.oid)
        rest_ticks = self.mcu.seconds_to_clock(1. / self.rate)
        # (firmware before 2026-12-24: no idle report, no ADC reset)
        self.new_fw = self.mcu.try_lookup_command(
            "resistive_touch_start oid=%c clock=%u rest_ticks=%u idle_every=%hu") is not None
        if self.new_fw:
            self.mcu.add_config_cmd(
                "resistive_touch_start oid=%d clock=%d rest_ticks=%d idle_every=%d" % (
                    self.oid, clock, rest_ticks, self._idle_every()), is_init=True)
            self.start_cmd = self.mcu.lookup_command(
                "resistive_touch_start oid=%c clock=%u rest_ticks=%u idle_every=%hu")
            self.mcu.register_serial_response(
                self._handle_idle,
                "resistive_touch_idle oid=%c a=%hu b=%hu z=%hu n=%u sr=%u cr2=%u moder=%u pupdr=%u err=%u",
                self.oid)
        else:
            logging.info("p3_touch: MCU firmware without the idle report (flash it: p3-klipper-fw flash)")
            self.mcu.add_config_cmd(
                "resistive_touch_start oid=%d clock=%d rest_ticks=%d" % (
                    self.oid, clock, rest_ticks), is_init=True)
            self.start_cmd = self.mcu.lookup_command(
                "resistive_touch_start oid=%c clock=%u rest_ticks=%u")
        self.mcu.register_serial_response(
            self._handle_state,
            "resistive_touch_state oid=%c a=%hu b=%hu z=%hu", self.oid)
    def _idle_every(self):
        return min(65535, int(round(self.idle_report * self.rate))) if self.idle_report > 0. else 0
    def _ready(self):
        self.reactor.update_timer(self.timer, self.reactor.NOW)
    # Raw -> screen coordinates
    def _scale(self, a, b):
        ra = (min(max(a, self.min_a), self.max_a) - self.min_a) / float(
            max(1, self.max_a - self.min_a))
        rb = (min(max(b, self.min_b), self.max_b) - self.min_b) / float(
            max(1, self.max_b - self.min_b))
        fx, fy = (rb, ra) if self.swap_xy else (ra, rb)
        x = int(round(fx * (self.width - 1)))
        y = int(round(fy * (self.height - 1)))
        if self.invert_x:
            x = self.width - 1 - x
        if self.invert_y:
            y = self.height - 1 - y
        return x, y
    def _ignored(self, x, y):
        return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in self.ignore_zones)
    def _handle_state(self, params):
        a, b, z = params['a'], params['b'], params['z']
        t = params['#receive_time']
        self.reactor.register_async_callback(
            (lambda e, s=self, a=a, b=b, z=z, t=t: s._process(a, b, z, t)))
    def _handle_idle(self, params):
        d = dict((k, params[k]) for k in ('a', 'b', 'z', 'n', 'sr', 'cr2', 'moder', 'pupdr', 'err'))
        t = params['#receive_time']
        self.reactor.register_async_callback((lambda e, s=self, d=d, t=t: s._process_idle(d, t)))
    def _process_idle(self, d, eventtime):
        prev, self.idle = self.idle, dict(d, time=round(eventtime, 3))
        odd = []
        if prev is not None and d['err'] != prev['err']:
            odd.append('ADC waits timed out: %d' % (d['err'] - prev['err'],))
        if d['sr'] & 0x20:
            odd.append('ADC overrun')
        if not d['cr2'] & 1:
            odd.append('ADC off')
        if prev is not None and d['n'] == prev['n']:
            odd.append('no samples')
        if odd or self.idle_log_next > 0 or eventtime - self.idle_logged >= 300.:
            self.idle_log_next = max(0, self.idle_log_next - 1)
            self.idle_logged = eventtime
            logging.info("p3_touch: idle report a=%d b=%d z=%d samples=%d adc sr=%#x cr2=%#x pins moder=%#04x"
                         " pupdr=%#04x adc timeouts=%d%s", d['a'], d['b'], d['z'], d['n'], d['sr'], d['cr2'],
                         d['moder'], d['pupdr'], d['err'], (': ' + ', '.join(odd)) if odd else '')
        if odd and eventtime - self.auto_restart >= 30.:
            self._restart('ADC: ' + ', '.join(odd))
    def _restart(self, why):
        # the MCU restarts the sampling, resets its ADC and sets the pins up again
        now = self.reactor.monotonic()
        self.auto_restart = now
        self.restarts += 1
        self.idle_log_next = 3
        pt = self.mcu.estimated_print_time(now) + 0.1
        clock = self.mcu.print_time_to_clock(pt)
        rest_ticks = self.mcu.seconds_to_clock(1. / self.rate)
        args = [self.oid, clock, rest_ticks] + ([self._idle_every()] if self.new_fw else [])
        self.start_cmd.send(args)
        logging.info("p3_touch: sampling restarted (%s; last touch report %.1f s ago, raw %s, %d events,"
                     " last idle report %s)", why, now - self.last_report, self.raw, self.seq, self.idle)
    def _event(self, kind, x, y, eventtime):
        self.seq += 1
        n = max(1, self.raw_sum[2])
        ev = {'seq': self.seq, 'type': kind, 'x': x, 'y': y,
              'a': int(round(self.raw_sum[0] / float(n))),
              'b': int(round(self.raw_sum[1] / float(n))),
              'time': round(eventtime, 3)}
        self.events.append(ev)
        if kind in ('press', 'long'):
            logging.info("p3_touch: %s at %d,%d (raw a=%d b=%d)", kind, x, y, ev['a'], ev['b'])
        del self.events[:-self.max_events]
        if self.debug:
            self.printer.lookup_object('gcode').respond_info(
                "touch: %s at %d,%d" % (kind, x, y))
        self.printer.send_event("p3_touch:event", ev)
    def _process(self, a, b, z, eventtime):
        self.raw = (a, b, z)
        self.last_report = eventtime
        down = z < self.max_pressure
        if down:
            x, y = self._scale(a, b)
            down = not self._ignored(x, y)
        if down:
            self.x, self.y = x, y
            if not self.pressed:
                self.raw_sum = [0, 0, 0]
            self.raw_sum[0] += a
            self.raw_sum[1] += b
            self.raw_sum[2] += 1
            if not self.pressed:
                self.pressed = True
                self.down_time = eventtime
                self.down_xy = (self.x, self.y)
                self.long_sent = False
                self._event('press', self.x, self.y, eventtime)
        elif self.pressed:
            self._release(eventtime)
    def _release(self, eventtime):
        self.pressed = False
        x, y = self.down_xy
        if not self.long_sent:
            self._event('tap', x, y, eventtime)
        self._event('release', self.x, self.y, eventtime)
    def _check_timer(self, eventtime):
        if self.pressed:
            if (not self.long_sent
                    and eventtime - self.down_time >= self.long_press):
                self.long_sent = True
                x, y = self.down_xy
                self._event('long', x, y, eventtime)
            if eventtime - self.last_report > REPORT_TIMEOUT:
                self._release(eventtime)
        if (self.new_fw and self.idle_report > 0. and self.idle is not None
                and eventtime - self.idle['time'] > 3. * self.idle_report + 1.
                and eventtime - self.auto_restart >= 30. and not self.printer.is_shutdown()):
            self._restart('no idle report for %.0f s' % (eventtime - self.idle['time'],))
        return eventtime + 0.05
    def get_status(self, eventtime):
        return {'pressed': self.pressed, 'x': self.x, 'y': self.y,
                'touch_min': [self.touch_min_a, self.touch_min_b], 'raw': list(self.raw), 'seq': self.seq,
                'events': list(self.events), 'idle': self.idle, 'restarts': self.restarts}
    cmd_TOUCH_STATUS_help = "Report the touch panel state and raw values"
    def cmd_TOUCH_STATUS(self, gcmd):
        gcmd.respond_info("touch: %s x=%d y=%d raw a=%d b=%d z=%d, %d events, %d restarts; idle report %s"
                          % ("pressed" if self.pressed else "released",
                             self.x, self.y, self.raw[0], self.raw[1],
                             self.raw[2], self.seq, self.restarts, self.idle or 'none (old firmware?)'))
    cmd_TOUCH_DEBUG_help = "Echo touch events to the console: TOUCH_DEBUG" \
                           " ENABLE=1|0"
    def cmd_TOUCH_DEBUG(self, gcmd):
        self.debug = bool(gcmd.get_int('ENABLE', 1, minval=0, maxval=1))

    cmd_TOUCH_RESTART_help = "Restart the MCU's touch sampling (timer, state, ADC, pins) without an MCU reset"
    def cmd_TOUCH_RESTART(self, gcmd):
        # touch dead but the MCU fine: the sampling, and with the firmware from 2026-12-24 on the ADC and the pins,
        # start again (older firmware: only the timer and state)
        if self.start_cmd is None:
            raise gcmd.error("p3_touch: not configured")
        self._restart('TOUCH_RESTART')
        gcmd.respond_info("touch sampling restarted%s (last report %.0f s ago)"
                          % ('' if self.new_fw else ' (old firmware: ADC not reset)',
                             self.reactor.monotonic() - self.last_report))

def load_config(config):
    return P3Touch(config)
