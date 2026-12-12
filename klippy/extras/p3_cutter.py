# Cutter of the P3 filament splicer: DC motor on a half bridge (enable PB2,
# inputs PE9 = forward / PE13 = back) and a home switch (active-low PE11).
#
# The blade turns forward through the filament channel; the home switch is
# pressed over a window of 90 deg that starts right after the home position,
# and the cut happens within it (measured on the unit 2026-12-07 with
# CUTTER_MEASURE: one turn 3.9 s at 60 %, 2.3 s at 100 %, window 90 deg).
#
# The motor runs continuously: the PWM pins are switched directly in MCU time
# (schedule_lead ahead, about 0.12 s) while the switch is watched every 5 ms,
# so there is no stop-and-go:
#  - CUTTER_HOME: forward until the window, back until it releases (home range)
#  - CUTTER_CUT: forward through the window (the cut) until it releases at its far
#    end, reversed there without a stop, straight back through the window until
#    it releases on the home side (home range, no edge search)
#  - CUTTER_PULSE: one short pulse (for tests)
#  - CUTTER_MEASURE: one continuous turn from home, times of the window edges
#
# [p3_cutter]
# enable_pin_name: cutter_enable   ([output_pin])
# forward_pin_name: cutter_a       ([pwm_tool], PE9)
# back_pin_name: cutter_b          ([pwm_tool], PE13)
# home_button: cutter_home         ([gcode_button], pressed = in the window)
# path_buttons: home_1, home_2     ([gcode_button]s that see filament at the blade)
# power: 0.6                       motor power for homing and cutting
#
# The blade is homed right after every CAM_HOME (p3_cam calls home()). Homing
# moves the blade through the filament channel, so it is refused while one of
# the path buttons sees filament: the user has to retract it by hand first.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

MAX_PULSE_MS = 300.     # longest single pulse
MAX_MOVE_MS = 5000.     # longest continuous run of one motion (one turn takes ~4.2 s at 60 %)

class P3Cutter:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.enable_name = config.get('enable_pin_name', 'cutter_enable')
        self.fwd_name = config.get('forward_pin_name', 'cutter_a')
        self.back_name = config.get('back_pin_name', 'cutter_b')
        self.home_name = config.get('home_button', 'cutter_home')
        self.path_names = config.getlist('path_buttons', ('home_1', 'home_2'))
        self.path_btns = []
        self.power = config.getfloat('power', 0.6, above=0., maxval=1.)
        self.settle_ms = config.getfloat('settle_ms', 60., minval=20.)
        self.lead = config.getfloat('schedule_lead', 0.12, minval=0.1, maxval=0.5)
        self.homed = False
        self.last = ''
        self.btn = self.mcu = None
        self.pins = {}
        self.printer.register_event_handler('klippy:connect', self._connect)
        gcode = self.printer.lookup_object('gcode')
        for cmd in ('CUTTER_STATUS', 'CUTTER_PULSE', 'CUTTER_HOME', 'CUTTER_CUT', 'CUTTER_MEASURE'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd),
                                   desc=getattr(self, 'cmd_%s_help' % cmd))
    def _connect(self):
        self.btn = self.printer.lookup_object('gcode_button ' + self.home_name)
        self.path_btns = [(n, self.printer.lookup_object('gcode_button ' + n))
                          for n in self.path_names]
        self.pins = {1: self.printer.lookup_object('pwm_tool ' + self.fwd_name),
                     -1: self.printer.lookup_object('pwm_tool ' + self.back_name)}
        self.mcu = self.printer.lookup_object('mcu')
    # low level
    def _in_window(self):
        return self.btn.get_status()['state'] == 'PRESSED'
    def _gc(self, script):
        self.printer.lookup_object('gcode').run_script_from_command(script)
    def _est(self):
        return self.mcu.estimated_print_time(self.reactor.monotonic())
    def _wait_until(self, pt):
        while self._est() < pt:
            self.reactor.pause(self.reactor.monotonic() + 0.005)
    def _set(self, direction, pt, value):
        # straight to the MCU queue at print time pt (no G-code queue, the motor keeps running meanwhile)
        self.pins[direction]._set_pin(pt, value)
    def _enable(self, on):
        self._gc("SET_PIN PIN=%s VALUE=%d" % (self.enable_name, 1 if on else 0))
        self.printer.lookup_object('toolhead').wait_moves()
    def _all_off(self):
        pt = self._est() + self.lead
        for d in (1, -1):
            self._set(d, pt, 0.)
        self._wait_until(pt + 0.01)
        self._enable(False)
    def _run(self, direction, power, until, max_ms, what, t_on=None, then=None, after=0.):
        # motor on continuously in `direction` (from t_on if the caller already scheduled it) until
        # until() is true (checked every 5 ms) or max_ms. Then off one schedule lead later, or, with
        # then=<direction>, reversed at that moment without a stop: returns (ms, start time of the next
        # run). Without `then` returns the time in ms from motor on to the condition. `after`: keep
        # running that long (s) past the condition (at least one schedule lead).
        if t_on is None:
            t_on = self._est() + self.lead
            self._set(direction, t_on, power)
        self._wait_until(t_on)
        while True:
            now = self._est()
            done = until()
            if done or now - t_on > max_ms / 1000.:
                t_off = now + max(self.lead, after if done else 0.)
                self._set(direction, t_off, 0.)
                if done and then is not None:
                    self._set(then, t_off, power)
                    return (now - t_on) * 1000., t_off
                self._wait_until(t_off + self.settle_ms / 1000.)
                if not done:
                    self.homed = False
                    raise self.printer.command_error("%s: cutter_home did not change within %.0f ms"
                                                     % (what, max_ms))
                return (now - t_on) * 1000.
            self.reactor.pause(self.reactor.monotonic() + 0.005)
    def _run_for(self, direction, power, ms, then=None):
        # on for exactly ms; with then=<direction> reversed at the end without a stop (returns the
        # start time of the reverse run), else off
        t_on = self._est() + self.lead
        t_end = t_on + ms / 1000.
        self._set(direction, t_on, power)
        self._set(direction, t_end, 0.)
        if then is not None:
            self._set(then, t_end, power)
            return t_end
        self._wait_until(t_end + self.settle_ms / 1000.)
        return None
    def _back_home(self, power, what, t_on=None):
        # back until the window is left on the home side (if outside it when the back run starts:
        # through it first); t_on: the back run is already scheduled to start then
        seen = [None]
        def until():
            s = self._in_window()
            if seen[0] is None or s:
                seen[0] = bool(seen[0]) or s
                return False
            return seen[0]
        return self._run(-1, power, until, MAX_MOVE_MS, what + ' back', t_on=t_on)
    def _state(self):
        return 'PRESSED (in the home window)' if self._in_window() else 'RELEASED'
    def _job_check(self, what):
        # a print job (p3_job) holds the path: the test commands are refused meanwhile
        inp = self.printer.lookup_object('p3_inputs', None)
        if inp is not None and inp.lock:
            raise self.printer.command_error("%s: %s" % (what, inp.lock))
    def check_path(self, what):
        # refuse anything that would move the blade through filament
        full = [n for n, b in self.path_btns if b.get_status()['state'] == 'PRESSED']
        if full:
            msg = ("%s: filament at %s. Retract the filament manually until %s"
                   " free, then try again" % (
                       what, ' and '.join(full), 'both are' if len(full) > 1 else 'it is'))
            self.last = msg
            raise self.printer.command_error(msg)
    def _motion(self, func, *args):
        try:
            self._enable(True)
            return func(*args)
        except self.printer.command_error as e:
            self.last = str(e)
            raise
        finally:
            self._all_off()
    def home(self, power=None, what='CUTTER_HOME', force=False):
        # forward until the window, back until it releases (continuous); returns (fwd, back) ms. force: with
        # filament in the path (it is cut right after anyway)
        if not force:
            self.check_path(what)
        power = self.power if power is None else power
        self.homed = False
        self.last = 'homing ...'
        def go():
            if self._in_window():
                return 0., self._back_home(power, what)
            # forward into the window and straight back out of it on the home side
            fwd, t_back = self._run(1, power, self._in_window, MAX_MOVE_MS, what + ' forward', then=-1)
            return fwd, self._back_home(power, what, t_on=t_back)
        fwd, back = self._motion(go)
        self.homed = True
        self.last = 'home: %.0f ms forward, %.0f ms back' % (fwd, back)
        return fwd, back
    def cut(self, power=None, what='CUTTER_CUT'):
        # forward through the 90 deg window (the cut) until it releases at its far end, reversed there
        # without a stop, back through the window into the home range
        if not self.homed:
            raise self.printer.command_error("%s: home the cutter first (CUTTER_HOME)" % (what,))
        power = self.power if power is None else power
        self.homed = False
        self.last = 'cutting ...'
        def go():
            seen = [False]
            def through():
                s = self._in_window()
                seen[0] = seen[0] or s
                return seen[0] and not s
            fwd, t_back = self._run(1, power, through, MAX_MOVE_MS, what + ' forward', then=-1)
            return fwd, self._back_home(power, what, t_on=t_back)
        fwd, back = self._motion(go)
        self.homed = True
        self.last = 'cut: %.0f ms forward through the window, %.0f ms back, at home' % (fwd, back)
        return fwd, back
    # commands
    cmd_CUTTER_STATUS_help = "Report the cutter home switch"
    def cmd_CUTTER_STATUS(self, gcmd):
        gcmd.respond_info("cutter_home: %s; %s; power %.2f" % (
            self._state(), 'homed' if self.homed else 'not homed', self.power))
    cmd_CUTTER_PULSE_help = "One short cutter motor pulse: CUTTER_PULSE DIR=FWD|BACK" \
                            " [POWER=0.5] [TIME=80] (ms, max 300)"
    def cmd_CUTTER_PULSE(self, gcmd):
        self._job_check('CUTTER_PULSE')
        d = gcmd.get('DIR').upper()
        if d not in ('FWD', 'BACK'):
            raise gcmd.error("DIR must be FWD or BACK")
        power = gcmd.get_float('POWER', 0.5, above=0., maxval=1.)
        ms = gcmd.get_float('TIME', 80., above=0., maxval=MAX_PULSE_MS)
        before = self._state()
        self.homed = False
        self._motion(self._run_for, 1 if d == 'FWD' else -1, power, ms)
        self.last = "pulse %s %.0f ms at %.2f: home %s -> %s" % (
            d, ms, power, before.split(' ')[0], self._state().split(' ')[0])
        gcmd.respond_info("CUTTER_PULSE %s %.0f ms at %.2f: cutter_home %s -> %s"
                          % (d, ms, power, before, self._state()))
    cmd_CUTTER_HOME_help = "Home the cutter (continuous): forward until cutter_home triggers, back until" \
                           " it releases; refused with filament at home_1/home_2 [POWER=0.6]"
    def cmd_CUTTER_HOME(self, gcmd):
        self._job_check('CUTTER_HOME')
        power = gcmd.get_float('POWER', self.power, above=0., maxval=1.)
        fwd, back = self.home(power)
        gcmd.respond_info("CUTTER_HOME: window reached after %.0f ms forward, left after %.0f ms back;"
                          " homed" % (fwd, back))
    cmd_CUTTER_CUT_help = "One cut (needs CUTTER_HOME): forward through the home window (the cut), reversed" \
                          " at its end without a stop, back into the home range [POWER=0.6]"
    def cmd_CUTTER_CUT(self, gcmd):
        self._job_check('CUTTER_CUT')
        if not self.homed:
            raise gcmd.error("CUTTER_CUT: home the cutter first (CUTTER_HOME)")
        power = gcmd.get_float('POWER', self.power, above=0., maxval=1.)
        self.cut(power)
        gcmd.respond_info("CUTTER_CUT: " + self.last)
    cmd_CUTTER_MEASURE_help = "One continuous turn from home (no filament at the blade): times of the" \
                              " window edges [POWER=0.6]"
    def cmd_CUTTER_MEASURE(self, gcmd):
        self._job_check('CUTTER_MEASURE')
        self.check_path('CUTTER_MEASURE')
        power = gcmd.get_float('POWER', self.power, above=0., maxval=1.)
        if not self.homed:
            self.home(power)
        self.homed = False
        ev = []
        def go():
            prev = [self._in_window()]
            t0 = self._est() + self.lead
            def until():
                s = self._in_window()
                if s != prev[0]:
                    ev.append(round((self._est() - t0) * 1000.))
                    prev[0] = s
                return len(ev) >= 3
            self._run(1, power, until, MAX_MOVE_MS * 3, 'CUTTER_MEASURE')
            return self._back_home(power, 'CUTTER_MEASURE')
        back = self._motion(go)
        self.homed = True
        rev = ev[2] - ev[0]
        self.last = ('measure at %.2f: window %d..%d ms, again at %d ms: one turn %d ms, window %.0f deg'
                     % (power, ev[0], ev[1], ev[2], rev, 360. * (ev[1] - ev[0]) / rev))
        gcmd.respond_info("CUTTER_MEASURE: %s (from motor on, incl. spin-up); back %.0f ms"
                          % (self.last, back))
    def get_status(self, eventtime):
        return {'homed': self.homed, 'last': self.last,
                'home': self.btn.get_status()['state'] if self.btn else None}

def load_config(config):
    return P3Cutter(config)
