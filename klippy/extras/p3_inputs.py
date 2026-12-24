# Filament inputs of the P3 splicer: presence, homing (loading to the park
# position) and unloading
#
# Each input n has a presence switch (rod_n, high = filament in). The shared
# ingoing drive (a [manual_stepper]) moves the input that the selector cam
# (p3_cam) has selected. Homing ("loading a drive"):
# feed until the home switch after the cutter (home_1) triggers, back off,
# approach again slowly, then retract to the park position. Unloading drives
# the filament back until its presence switch releases, plus a margin.
# The switches are used as homing endstops of the ingoing stepper, so the
# drive stops at the switch edge.
#
# Only one input can run a procedure at a time. A running procedure is stopped
# by a press on that input's button of the P3 screen (event "p3_touch:event",
# handled here directly, not as G-code, so it works while the procedure runs):
# all moves are done in pieces of at most `chunk` mm and the stop request is
# checked between them.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math, time, uuid

STATES = ('empty', 'detected', 'homed', 'error', 'busy')

class _Stopped(Exception):
    pass

class P3Inputs:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name()
        self.stepper_name = config.get('stepper')
        ppins = self.printer.lookup_object('pins')
        self.home_pin = config.get('home_pin')
        self.home_endstop = ppins.setup_pin('endstop', self.home_pin)
        self.home_button = config.get('home_button')
        rod_pins = config.getlist('rod_pins')
        self.rod_buttons = config.getlist('rod_buttons')
        if len(rod_pins) != len(self.rod_buttons):
            raise config.error("%s: rod_pins and rod_buttons differ in length"
                               % (self.name,))
        self.count = len(rod_pins)
        # inputs in use: all configured ones, or fewer when the machine reports a 4-input model
        # (p3_usage reads the machine type from the EEPROM and calls set_active_count)
        self.active = self.count
        self.rod_endstops = [ppins.setup_pin('endstop', p) for p in rod_pins]
        self.feed_speed = config.getfloat('feed_speed', 20., above=0.)
        self.approach_speed = config.getfloat('approach_speed', 5., above=0.)
        self.unload_speed = config.getfloat('unload_speed', 30., above=0.)
        self.accel = config.getfloat('accel', 500., minval=0.)
        self.max_feed = config.getfloat('max_feed', 600., above=0.)
        self.back_off = config.getfloat('back_off', 3.0, above=0.)
        self.park_retract = config.getfloat('park_retract', 165.25, above=0.)
        self.max_unload = config.getfloat('max_unload', 800., above=0.)
        self.unload_extra = config.getfloat('unload_extra', 20., minval=0.)
        self.chunk = config.getfloat('chunk', 15., above=1.)
        # the search to home_1 (position unknown) runs as homing moves of this length: the MCU stops the drive at
        # the trigger. Default 0 = one move over max_feed (smooth; a stop request is seen at its end); shorter
        # moves see a stop sooner but the drive stops and starts again between them
        self.search_chunk = config.getfloat('search_chunk', 0., minval=0.)
        # continuous moves: cruise queued flow_lead s ahead in pieces of flow_piece s (a stop takes
        # effect after what is queued, then the drive decelerates)
        self.flow_lead = config.getfloat('flow_lead', 0.8, minval=0.75, maxval=3.)
        self.flow_piece = config.getfloat('flow_piece', 0.25, above=0.05, maxval=1.)
        # park position per input: length from it to home_1 (mm, measured with INPUT_MEASURE and kept by
        # SAVE_CONFIG; 0 = not measured: park_retract is used). Parking retracts by this length, and a
        # homed (parked) input is homed again fast to home_1 - fast_margin.
        self.park_length = list(config.getfloatlist('park_length', [0.] * self.count,
                                                    count=self.count))
        # first homing (position unknown: feed until home_1 triggers; runs on ~0.8 s x speed past it)
        self.search_speed = config.getfloat('search_speed', 30., above=0.)
        self.fast_speed = config.getfloat('fast_speed', 40., above=0.)
        self.fast_margin = config.getfloat('fast_margin', 5., above=0.)
        self.measure_factor = config.getfloat('measure_factor', 3., above=0.)
        self.measured = [None] * self.count
        # path calibration (PATH_CALIBRATE): outgoing drive, filament encoder and buffer switch
        self.out_name = config.get('outgoing_stepper', None)
        self.encoder_name = config.get('encoder', None)
        self.buffer_max_button = config.get('buffer_max_button', None)
        self.buffer_min_button = config.get('buffer_min_button', None)
        self.home2_button = config.get('home_2_button', None)
        self.geometry_macro = config.get('geometry_macro', None)
        self.cal_buffer_max = config.getfloat('cal_buffer_max', 250., above=0.)
        self.cal_return_speed = config.getfloat('cal_return_speed', 30., above=0.)
        self.cal_feed_speed = config.getfloat('cal_feed_speed', 30., above=0.)
        self.cal_speed = config.getfloat('cal_speed', 3., above=0.)
        # tip to the encoder (the measured positions depend on it: the loop takes part of the run-on)
        self.cal_encoder_speed = config.getfloat('cal_encoder_speed', 10., above=0.)
        self.cal_length = config.getfloat('cal_length', 50., above=5.)
        # measuring: after the buffer is full, push cal_push mm more (the tip well up the outlet tube, the
        # loop settled), then runs of cal_length until cal_runs in a row agree within cal_spread mm (max-min),
        # at most cal_max_runs (first run on 2026-12-07 without this read +1.6 %: the full loop still gave
        # filament back)
        self.cal_runs = config.getint('cal_runs', 3, minval=2)
        self.cal_max_runs = config.getint('cal_max_runs', 6, minval=2)
        self.cal_spread = config.getfloat('cal_spread', 0.6, above=0.)
        self.cal_push = config.getfloat('cal_push', 150., minval=0.)
        self.cal_min_margin = config.getfloat('cal_min_margin', 20., minval=0.)
        self.cal_fix_push = config.getfloat('cal_fix_push', 100., minval=0.)
        self.cal_chunk = config.getfloat('cal_chunk', 10., above=1.)
        self.cal_max_to_encoder = config.getfloat('cal_max_to_encoder', 1400., above=0.)
        self.cal_max_fill = config.getfloat('cal_max_fill', 1200., above=0.)
        self.cal_tolerance = config.getfloat('cal_tolerance', 0.10, above=0., maxval=0.5)
        # FEED_TEST: settle feed after filling (slow), highest speed allowed
        self.ft_settle = config.getfloat('feed_test_settle', 20., minval=0.)
        self.ft_max_speed = config.getfloat('feed_test_max_speed', 100., above=0.)
        self.path_cal = {}
        # id of the last complete PATH_CALIBRATE that was applied ('': none). The printer link stores it with its own
        # calibration: another id = the lengths there were measured with an older path calibration
        self.path_cal_id = config.get('path_cal_id', '')
        self.feed_test = {}
        self.out_stepper = self.encoder = self.btn_buffer_max = None
        self.btn_buffer_min = self.btn_home2 = None
        self.prompt = ''
        # P3 screen input bar (stop by touching the running input's button)
        self.bar_top = config.getint('touch_bar_top', 384)
        self.bar_width = config.getint('touch_bar_width', 800, minval=1)
        self.stop_request = False
        self.flow_pos = None            # during a flow move: its position now (mm from its start, signed)
        self.lock = ''                  # set by p3_splice while a splice tuning waits
        # a running print takes the input bar presses (filament exchange, p3_job): job_touch(i) returns True when it
        # used the press, then it does not stop anything
        self.job_touch = None
        self.usage = None               # p3_usage (EEPROM counters), optional
        self.inputs = [{'homed': False, 'error': '', 'busy': False}
                       for i in range(self.count)]
        self.busy = 0
        self.mstepper = None
        self.printer.register_event_handler('klippy:mcu_identify',
                                            self._handle_mcu_identify)
        self.printer.register_event_handler('klippy:connect',
                                            self._handle_connect)
        self.printer.register_event_handler('klippy:ready', self._ready)
        self.printer.register_event_handler('p3_touch:event', self._touch)
        self.timer = self.reactor.register_timer(self._watch)
        gcode = self.printer.lookup_object('gcode')
        for cmd, desc in (('INPUT_HOME', self.cmd_INPUT_HOME_help),
                          ('INPUT_UNLOAD', self.cmd_INPUT_UNLOAD_help),
                          ('INPUT_MEASURE', self.cmd_INPUT_MEASURE_help),
                          ('INPUT_CLEAR', self.cmd_INPUT_CLEAR_help),
                          ('INPUT_STATUS', self.cmd_INPUT_STATUS_help),
                          ('PATH_CALIBRATE', self.cmd_PATH_CALIBRATE_help),
                          ('PATH_CALIBRATE_APPLY', self.cmd_PATH_CALIBRATE_APPLY_help),
                          ('PATH_CALIBRATE_CONTINUE', self.cmd_PATH_CALIBRATE_CONTINUE_help),
                          ('PATH_CALIBRATE_ABORT', self.cmd_PATH_CALIBRATE_ABORT_help),
                          ('FEED_TEST', self.cmd_FEED_TEST_help)):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd), desc=desc)
    def _handle_mcu_identify(self):
        ms = self.printer.lookup_object('manual_stepper ' + self.stepper_name)
        for s in ms.get_steppers():
            self.home_endstop.add_stepper(s)
            for e in self.rod_endstops:
                e.add_stepper(s)
    def _handle_connect(self):
        self.mstepper = self.printer.lookup_object(
            'manual_stepper ' + self.stepper_name)
        self.btn_home = self.printer.lookup_object(
            'gcode_button ' + self.home_button)
        self.btn_rods = [self.printer.lookup_object('gcode_button ' + b)
                         for b in self.rod_buttons]
        if self.out_name:
            self.out_stepper = self.printer.lookup_object('manual_stepper ' + self.out_name)
        if self.encoder_name:
            self.encoder = self.printer.lookup_object('filament_encoder ' + self.encoder_name)
        if self.buffer_max_button:
            self.btn_buffer_max = self.printer.lookup_object(
                'gcode_button ' + self.buffer_max_button)
        if self.buffer_min_button:
            self.btn_buffer_min = self.printer.lookup_object(
                'gcode_button ' + self.buffer_min_button)
        if self.home2_button:
            self.btn_home2 = self.printer.lookup_object('gcode_button ' + self.home2_button)
        self.usage = self.printer.lookup_object('p3_usage', None)
    def _ready(self):
        self.reactor.update_timer(self.timer, self.reactor.NOW)
    # State
    def _detected(self, i):
        return self.btn_rods[i].get_status()['state'] == 'PRESSED'
    def _home_triggered(self):
        return self.btn_home.get_status()['state'] == 'PRESSED'
    def _state(self, i):
        inp = self.inputs[i]
        if inp['busy']:
            return 'busy'
        if inp['error']:
            return 'error'
        if not self._detected(i):
            return 'empty'
        return 'homed' if inp['homed'] else 'detected'
    def _watch(self, eventtime):
        # filament taken out: forget homed / error
        for i, inp in enumerate(self.inputs):
            if not inp['busy'] and not self._detected(i):
                inp['homed'] = False
                inp['error'] = ''
        return eventtime + 0.2
    # Stop request from the screen
    def _touch(self, ev):
        if ev.get('type') != 'press' or ev['y'] < self.bar_top:
            return
        i = min(self.active - 1, int(ev['x'] * self.active // self.bar_width))
        if self.job_touch is not None and self.job_touch(i):
            return
        if self.busy and i == self.busy - 1:
            self.stop_request = True
    def _check_stop(self, i):
        if self.stop_request:
            raise _Stopped("INPUT %d: stopped" % (i + 1,))
    # Motion helpers (in pieces, so a stop request takes effect quickly)
    def _edge_once(self, endstop, name, dist, speed, triggered):
        ms = self.mstepper
        ms.homing_accel = self.accel
        phoming = self.printer.lookup_object('homing')
        target = ms.commanded_pos + dist
        trig = phoming.manual_home(ms, [(endstop, name)], [target, 0., 0., 0.],
                                   speed, True, triggered, True)
        ms.sync_print_time()
        return trig[0]
    def _edge(self, i, endstop, name, dist, speed, triggered, chunk=None):
        sign = 1. if dist > 0 else -1.
        remaining = abs(dist)
        while remaining > 1e-6:
            self._check_stop(i)
            d = min(chunk or self.chunk, remaining)
            try:
                return self._edge_once(endstop, name, sign * d, speed, triggered)
            except self.printer.command_error as e:
                if 'No trigger' not in str(e):
                    raise
            remaining -= d
        raise self.printer.command_error(
            "No trigger on %s after full movement" % (name,))
    def _flow(self, i, axes, dist, speed, cond=None):
        # One continuous move of `dist` mm on the first axis (the others move factor x as much), without
        # stopping in between: accelerate once, cruise in pieces of `flow_piece` s queued `flow_lead` s
        # ahead (Klipper generates steps ~0.7 s ahead), decelerate once. A stop request or cond() becoming
        # true ends the cruise (decelerating after what is queued). Returns (moved, at): mm moved and the
        # position (mm from the start, signed) when cond() was seen true, None if it was not.
        # axes: [(manual_stepper, factor)]
        if abs(dist) < 1e-6:
            return 0., None
        self._check_stop(i)
        if cond is not None and cond():
            return 0., 0.
        mcu = self.printer.lookup_object('mcu')
        a = self.accel if self.accel > 0. else 500.
        sign = 1. if dist > 0. else -1.
        total = abs(dist)
        for ms, f in axes:
            ms.sync_print_time()
        st = {'t': max(ms.next_cmd_time for ms, f in axes), 'done': 0.}
        segs = []
        def seg(at, ct, dt, v0, vc):
            d = (v0 + vc) * .5 * at + vc * ct + vc * .5 * dt
            t0 = st['t']
            end = t0 + at + ct + dt
            for ms, f in axes:
                ms.trapq_append(ms.trapq, t0, at, ct, dt, ms.commanded_pos, 0., 0., sign, 0., 0.,
                                v0 * f, vc * f, a * f)
                ms.commanded_pos += sign * f * d
                ms.next_cmd_time = end
                ms.motion_queuing.note_mcu_movequeue_activity(end)
            segs.append((t0, at, ct, dt, v0, vc, a, st['done']))
            st['t'] = end
            st['done'] += d
        def pos_at(pt):
            for t0, at, ct, dt, v0, vc, acc, d0 in segs:
                if pt > t0 + at + ct + dt:
                    continue
                x = max(0., pt - t0)
                if x <= at:
                    return d0 + v0 * x + .5 * acc * x * x
                d0 += (v0 + vc) * .5 * at
                x -= at
                if x <= ct:
                    return d0 + vc * x
                d0 += vc * ct
                x = min(dt, x - ct)
                return d0 + vc * x - .5 * acc * x * x
            return st['done']
        at_seen = None
        self.flow_pos = lambda: sign * pos_at(mcu.estimated_print_time(self.reactor.monotonic()))
        v = speed
        if total <= v * v / a:
            v = min(v, math.sqrt(total * a))
            seg(v / a, max(0., (total - v * v / a) / v), v / a, 0., v)
        else:
            seg(v / a, 0., 0., 0., v)
            cruise = total - v * v / a
            while cruise > 1e-6:
                now = self.reactor.monotonic()
                est = mcu.estimated_print_time(now)
                if self.stop_request:
                    break
                if cond is not None and cond():
                    at_seen = sign * pos_at(est)
                    break
                if st['t'] - est > self.flow_lead:
                    self.reactor.pause(now + 0.02)
                    continue
                p = min(v * self.flow_piece, cruise)
                seg(0., p / v, 0., v, v)
                cruise -= p
            seg(0., 0., v / a, v, v)
        self._wait_axes(axes)
        self.flow_pos = None
        if self.usage is not None:
            # usage counters: filament moved by the outgoing drive (net)
            for ms, f in axes:
                if ms is self.out_stepper:
                    self.usage.add_length(sign * st['done'] * f)
        self._check_stop(i)
        if at_seen is None and cond is not None and cond():
            at_seen = sign * st['done']
        return sign * st['done'], at_seen
    def _parallel(self, i, moves):
        # independent moves started together, one per stepper: [(manual_stepper, dist, speed)], each one
        # trapezoid (no condition, no stop in between: keep them short); returns when all are done
        self._check_stop(i)
        a = self.accel if self.accel > 0. else 500.
        steppers = [m[0] for m in moves]
        for ms in steppers:
            ms.sync_print_time()
        t0 = max(ms.next_cmd_time for ms in steppers)
        for ms, dist, speed in moves:
            if abs(dist) < 1e-6:
                continue
            sign = 1. if dist > 0. else -1.
            d = abs(dist)
            v = min(speed, math.sqrt(d * a))
            at = v / a
            ct = max(0., (d - v * v / a) / v)
            ms.trapq_append(ms.trapq, t0, at, ct, at, ms.commanded_pos, 0., 0., sign, 0., 0., 0., v, a)
            ms.commanded_pos += sign * d
            ms.next_cmd_time = t0 + 2. * at + ct
            ms.motion_queuing.note_mcu_movequeue_activity(ms.next_cmd_time)
            if self.usage is not None and ms is self.out_stepper:
                self.usage.add_length(sign * d)
        self._wait_axes([(ms, 1.) for ms in steppers])
        self._check_stop(i)
    def _wait_axes(self, axes):
        for ms, f in axes:
            ms.sync_print_time()
        self.printer.lookup_object('toolhead').wait_moves()
    def _move(self, i, dist, speed):
        self._flow(i, [(self.mstepper, 1.)], dist, speed)
    def _wait(self):
        self.mstepper.sync_print_time()
        self.printer.lookup_object('toolhead').wait_moves()
    def _settle(self):
        toolhead = self.printer.lookup_object('toolhead')
        self.mstepper.sync_print_time()
        toolhead.wait_moves()
        self.reactor.pause(self.reactor.monotonic() + 0.15)  # button reports
    def _select(self, i):
        gcode = self.printer.lookup_object('gcode')
        cam = self.printer.lookup_object('p3_cam')
        if not cam.get_status(0)['homed']:
            gcode.run_script_from_command("CAM_HOME")
        gcode.run_script_from_command("CAM_SELECT DRIVE=%d" % (i + 1,))
    def _run(self, i, func):
        if self.lock:
            raise self.printer.command_error("%s: %s" % (self.name, self.lock))
        if self.busy:
            raise self.printer.command_error(
                "%s: input %d is busy" % (self.name, self.busy))
        inp = self.inputs[i]
        inp['busy'] = True
        self.busy = i + 1
        self.prompt = ''
        self.stop_request = False
        ms = self.mstepper
        try:
            self._select(i)
            self._check_stop(i)
            ms.do_enable(True)
            ms.do_set_position(0.)
            return func(i)
        except _Stopped as e:
            inp['homed'] = False
            inp['error'] = ''
            raise self.printer.command_error(str(e))
        finally:
            self.stop_request = False
            self.prompt = ''
            try:
                self._settle()
                ms.do_enable(False)
            finally:
                inp['busy'] = False
                self.busy = 0
                if self.usage is not None:
                    self.usage.end_of_procedure()
    def _fail(self, i, msg):
        self.inputs[i]['homed'] = False
        self.inputs[i]['error'] = msg
        raise self.printer.command_error("INPUT %d: %s" % (i + 1, msg))
    # Procedures
    def _park_len(self, i):
        return self.park_length[i] if self.park_length[i] > 0. else self.park_retract
    def _home_edge_and_park(self, i, speed=None):
        # at or a little past home_1: back off, approach slowly, park park_len before the edge;
        # returns the trigger position
        self._move(i, -self.back_off, self.approach_speed)
        try:
            trig = self._edge(i, self.home_endstop, 'home_1', 3. * self.back_off,
                              self.approach_speed, True)
        except _Stopped:
            raise
        except self.printer.command_error as e:
            self._fail(i, "home_1 not reached again after the back-off")
        self._move(i, trig - self._park_len(i) - self.mstepper.commanded_pos,
                   speed or self.feed_speed)
        self._settle()
        if self._home_triggered():
            self._fail(i, "home_1 still triggered after parking")
        if not self._detected(i):
            self._fail(i, "filament lost while loading")
        self.inputs[i]['homed'] = True
        self.inputs[i]['error'] = ''
        return trig
    def _check_start(self, i):
        if not self._detected(i):
            self._fail(i, "no filament detected")
        if self._home_triggered():
            self._fail(i, "home_1 already triggered (filament in the path)")
    def _feed_to_home(self, i, speed):
        # feed until home_1 triggers, as homing moves: the MCU stops the drive right at the trigger (a continuous
        # feed stopped on the host ran on flow_lead x speed, ~25 mm at 30 mm/s, past home_1 into the splice core),
        # then back onto the trigger point; the exact edge follows (back-off + slow approach)
        if self._home_triggered():
            self._fail(i, "home_1 is already triggered (filament in the path)")
        try:
            trig = self._edge(i, self.home_endstop, 'home_1', self.max_feed, speed, True,
                              chunk=self.search_chunk or self.max_feed)
        except _Stopped:
            raise
        except self.printer.command_error as e:
            if 'No trigger' not in str(e):
                raise
            self._fail(i, "home_1 not reached within %.0f mm" % (self.max_feed,))
        if not self._detected(i):
            # (a homing move cannot stop on the presence switch: an end that passed it is reported here)
            self._fail(i, "presence switch free on the way to home_1 (ran out)")
        over = self.mstepper.commanded_pos - trig
        if over > 0.5:
            logging.info("p3_inputs: input %d: home_1 search stopped %.2f mm past the trigger", i + 1, over)
        self._move(i, trig - self.mstepper.commanded_pos, self.approach_speed)
    def _do_measure(self, i):
        # the filament was put to its park position by hand: that is the origin. Feed at
        # measure_factor x search_speed to home_1, home (back off, approach slowly), retract to the origin;
        # the trigger position is this input's park_length.
        self._check_start(i)
        speed = self.measure_factor * self.search_speed
        self.prompt = 'input %d: measuring the park length' % (i + 1,)
        self._feed_to_home(i, speed)
        self.park_length[i] = 0.
        self.measured[i] = None
        self._move(i, -self.back_off, self.approach_speed)
        try:
            trig = self._edge(i, self.home_endstop, 'home_1', 3. * self.back_off,
                              self.approach_speed, True)
        except _Stopped:
            raise
        except self.printer.command_error:
            self._fail(i, "home_1 not reached again after the back-off")
        self._move(i, -self.mstepper.commanded_pos, speed)          # back to the origin
        self._settle()
        if self._home_triggered():
            self._fail(i, "home_1 still triggered at the park position")
        self.measured[i] = self.park_length[i] = round(trig, 2)
        self.inputs[i]['homed'] = True
        self.inputs[i]['error'] = ''
        configfile = self.printer.lookup_object('configfile')
        configfile.set(self.name, 'park_length',
                       ", ".join("%.2f" % v for v in self.park_length))
        return trig
    def _do_home(self, i):
        self._check_start(i)
        if self.inputs[i]['homed'] and self.park_length[i] > 0.:
            # parked: position known, fast to home_1 - fast_margin, then slowly
            self._move(i, self.park_length[i] - self.fast_margin, self.fast_speed)
            if self._home_triggered():
                self._fail(i, "home_1 triggered before the expected point (park_length %.1f)"
                           % (self.park_length[i],))
            try:
                self._edge(i, self.home_endstop, 'home_1', 3. * self.fast_margin,
                           self.approach_speed, True)
            except _Stopped:
                raise
            except self.printer.command_error:
                self._fail(i, "home_1 not reached within %.0f mm of the park length %.1f mm"
                           % (3. * self.fast_margin, self.park_length[i]))
            self._home_edge_and_park(i, self.fast_speed)
            return
        # position unknown: feed to home_1, home, park
        self._feed_to_home(i, self.search_speed)
        self._home_edge_and_park(i)
    def _do_unload(self, i):
        inp = self.inputs[i]
        if self._detected(i):
            # continuous until the rod sensor is free (it runs on for what was queued: fine, it is out)
            moved, at = self._flow(i, [(self.mstepper, 1.)], -self.max_unload, self.unload_speed,
                                   cond=lambda: not self._detected(i))
            if self._detected(i):
                inp['homed'] = False
                self._fail(i, "filament still detected after %.0f mm back"
                           % (self.max_unload,))
            # unload_extra past the point where the sensor released (the run-on may already cover it)
            extra = (at if at is not None else moved) - self.unload_extra - moved
            if extra < -0.5:
                self._move(i, extra, self.unload_speed)
        inp['homed'] = False
        inp['error'] = ''
    # Path calibration: home on home_1, feed through the encoder, fill the buffer, then calibrate the
    # encoder against the drive steps (both drives move together; feeding past a full buffer pushes the
    # filament out past the encoder 1:1, measured 2026-12-07)
    def run_on(self, speed):
        # how far a move that stops on a condition goes on past it: what is queued plus the deceleration
        a = self.accel if self.accel > 0. else 500.
        return self.flow_lead * speed + speed * speed / (2. * a)
    def _move2(self, i, dist, speed, cond=None):
        # both drives together, continuous
        return self._flow(i, [(self.mstepper, 1.), (self.out_stepper, 1.)], dist, speed, cond)
    def _enc(self):
        # encoder position after the last move (MCU reports every sample_time)
        self._wait()
        self.reactor.pause(self.reactor.monotonic() + 0.35)
        return self.encoder.get_position()
    def _buffer_full(self):
        return self.btn_buffer_max.get_status()['state'] == 'PRESSED'
    def _home1_edge(self, i, on_hit=None, search_speed=None):
        # exact home_1 edge (fast from the park position if parked), returns the trigger position; on_hit() is
        # called when home_1 is first seen (before the back-off and the slow approach). search_speed: for an input
        # that is not parked (position unknown), the search runs on past home_1
        if self.inputs[i]['homed'] and self.park_length[i] > 0.:
            # one homing move on the input's presence switch releasing: the MCU stops the drive right there if
            # its spool ends on the way (fed on, the tail went past the ingoing gear and could not be driven back
            # any more, P3 2026-12-24; a host-side stop ran on flow_lead x fast_speed, ~60 mm)
            if not self._detected(i):
                self._fail(i, "no filament at its presence switch")
            try:
                self._edge_once(self.rod_endstops[i], self.rod_buttons[i], self.park_length[i] - self.fast_margin,
                                self.fast_speed, False)
            except self.printer.command_error as e:
                if 'No trigger' not in str(e):
                    raise
                released = False
            else:
                released = True
            if released or not self._detected(i):
                self._settle()
                self._fail(i, "presence switch free on the way to home_1 (ran out)")
            if self._home_triggered():
                self._fail(i, "home_1 triggered before the expected point")
            self._edge(i, self.home_endstop, 'home_1', 3. * self.fast_margin,
                       self.approach_speed, True)
        else:
            self._feed_to_home(i, search_speed or self.search_speed)
        if on_hit is not None:
            on_hit()
        self._move(i, -self.back_off, self.approach_speed)
        return self._edge(i, self.home_endstop, 'home_1', 3. * self.back_off,
                          self.approach_speed, True)
    def _set_zero(self, at):
        # both drives: position `at` (now) becomes 0
        ms, mo = self.mstepper, self.out_stepper
        here = ms.commanded_pos - at
        ms.do_set_position(here)
        mo.do_enable(True)
        mo.do_set_position(here)
    def _feed_to_encoder(self, i, limit):
        # both drives forward until the encoder turns; returns the position where the tip reached it
        ms = self.mstepper
        self.encoder.offset_steps = self.encoder.steps
        self._move2(i, max(0., limit - ms.commanded_pos), self.cal_encoder_speed,
                    cond=lambda: self.encoder.get_position() >= 0.5)
        e = self._enc()
        if e < 0.5:
            self._fail(i, "encoder did not turn within %.0f mm" % (limit,))
        return ms.commanded_pos - e
    def _fill_buffer(self, i):
        self._move2(i, self.cal_max_fill, self.cal_feed_speed, cond=self._buffer_full)
        self._settle()
        if not self._buffer_full():
            self._fail(i, "buffer_max not reached within %.0f mm" % (self.cal_max_fill,))
    def _back_to_home1(self, i, speed):
        # retract (both drives) until home_1 releases, then approach it forward; returns the trigger position
        limit = self.cal_max_to_encoder + 2. * self.cal_buffer_max + 2000.
        self._move2(i, -limit, speed, cond=lambda: not self._home_triggered())
        self._settle()
        if self._home_triggered():
            self._fail(i, "home_1 did not release on the way back")
        self._move(i, -self.back_off, self.approach_speed)
        # the retract runs on for what was queued (flow_lead x speed): home_1 can be that far + back_off behind
        try:
            return self._edge(i, self.home_endstop, 'home_1', self.run_on(speed) + self.chunk + self.back_off + 5.,
                              self.approach_speed, True)
        except _Stopped:
            raise
        except self.printer.command_error:
            self._fail(i, "home_1 not found again on the way back")
    def _park(self, i, trig, check=True):
        # check=False: home_1 is still covered by something else (a cut piece in front of it): the position
        # comes from the cut alone
        self._move(i, trig - self._park_len(i) - self.mstepper.commanded_pos, self.feed_speed)
        self._settle()
        if check and self._home_triggered():
            self._fail(i, "home_1 still triggered after parking")
        self.inputs[i]['homed'] = True
        self.inputs[i]['error'] = ''
    def _do_path_cal(self, i):
        ms = self.mstepper
        res = self.path_cal = {'input': i + 1, 'state': 'running', 'length': self.cal_length,
                               'speed': self.cal_speed}
        self._check_start(i)
        # 1. home_1 = 0
        self.prompt = 'input %d: homing on home_1' % (i + 1,)
        self._set_zero(self._home1_edge(i))
        self.inputs[i]['homed'] = False
        # 2. to the encoder, fill the buffer, push out enough filament for the encoder runs
        self.prompt = 'input %d: feeding to the encoder' % (i + 1,)
        res['encoder'] = round(self._feed_to_encoder(i, self.cal_max_to_encoder), 1)
        res['buffer_full_first'] = self._buffer_full()     # loop filled before the tip reached the encoder
        self.prompt = 'input %d: filling the buffer' % (i + 1,)
        self._fill_buffer(i)
        self.prompt = 'input %d: pushing out' % (i + 1,)
        # (+ what the retract to buffer_min runs on past it)
        need = self.cal_min_margin + self.cal_max_runs * self.cal_length + 30. + self.run_on(self.cal_return_speed)
        self._move2(i, max(self.cal_push, need), self.cal_feed_speed)
        # 3. encoder runs while retracting with the buffer empty (loop at its stop: every mm the drives
        # pull back passes the scroll wheel; measured 2026-12-07: +0.07 %, feeding with a full buffer
        # read +0.9..1.6 % because the loop gave filament back)
        self.prompt = 'input %d: encoder runs' % (i + 1,)
        self._move2(i, -(self.cal_buffer_max + 100.), self.cal_return_speed,
                    cond=lambda: self._pressed(self.btn_buffer_min))
        self._settle()
        if not self._pressed(self.btn_buffer_min):
            self._fail(i, "buffer_min not reached when retracting")
        self._move2(i, -self.cal_min_margin, self.cal_speed)
        runs = []
        used = None
        res['runs'] = runs
        while len(runs) < self.cal_max_runs:
            e0 = self._enc()
            if e0 < self.cal_length + 15.:
                self._fail(i, "not enough filament past the encoder for the encoder runs (%.0f mm)" % (e0,))
            self._move2(i, -self.cal_length, self.cal_speed)
            runs.append(round(e0 - self._enc(), 3))
            if not self._pressed(self.btn_buffer_min):
                self._fail(i, "buffer_min released during the encoder runs")
            last = runs[-self.cal_runs:]
            if len(last) == self.cal_runs and max(last) - min(last) <= self.cal_spread:
                used = last
                break
        res['used'] = self.cal_runs if used else 0
        if used is None:
            self._fail(i, "encoder not stable: no %d runs in a row within %.1f mm (%s)" % (
                self.cal_runs, self.cal_spread, " / ".join("%.2f" % r for r in runs)))
        ratio = sum(used) / len(used) / self.cal_length
        res.update({'ratio': round(ratio, 5), 'pulses_per_mm_old': self.encoder.pulses_per_mm,
                    'pulses_per_mm': round(self.encoder.pulses_per_mm * ratio, 3)})
        if abs(ratio - 1.) > self.cal_tolerance:
            self._fail(i, "encoder reads %.1f %% of the drive steps: implausible, not applied"
                       % (100. * ratio,))
        res['encoder_ok'] = True
        # 4. back to the park position (home_1 approached from behind: drift over the encoder trip)
        self.prompt = 'input %d: returning to park' % (i + 1,)
        trig = self._back_to_home1(i, self.cal_return_speed)
        res['drift_1'] = round(trig, 2)
        self._park(i, trig)
        # 5. from the park position: home_1, then home_2 = the internal reference from here on
        self.prompt = 'input %d: measuring home_2' % (i + 1,)
        trig = self._home1_edge(i)
        self._set_zero(trig)
        self.inputs[i]['homed'] = False
        h2 = self._seek(i, lambda: self._pressed(self.btn_home2), 1., 150., 'home_2', coarse=2., fine=0.25)
        res['home_2'] = round(h2, 2)
        self._set_zero(h2)
        # 6. from home_2 into the buffer, push out for the fixation
        self.prompt = 'input %d: feeding into the buffer' % (i + 1,)
        res['encoder_h2'] = round(self._feed_to_encoder(i, self.cal_max_to_encoder), 1)
        self._fill_buffer(i)
        self._move2(i, self.cal_fix_push, self.cal_feed_speed)
        self._pc_pause(res, 'fix')
        return res
    def _pc_pause(self, res, stage):
        # wait for the user (PATH_CALIBRATE_CONTINUE), or done without the buffer / return part
        res['pos'] = self.mstepper.commanded_pos
        res['state'], res['stage'] = 'wait', stage
    def _run_path_cal(self, i, func=None):
        try:
            return (func or self._do_path_cal)(i)
        finally:
            if self.path_cal.get('state') == 'running':
                self.path_cal['state'] = 'failed'
            self._settle()
            self.out_stepper.do_enable(False)
    def _pc_resume(self, i):
        # continue in the coordinates of the previous stage (0 = home_1 trigger)
        res = self.path_cal
        res['state'] = 'running'
        self.mstepper.do_set_position(res['pos'])
        self.out_stepper.do_enable(True)
        self.out_stepper.do_set_position(res['pos'])
        return res
    def _pressed(self, btn):
        return btn.get_status()['state'] == 'PRESSED'
    def _seek(self, i, cond, direction, limit, what, coarse=2., fine=0.25):
        # move both drives in `direction` until cond() holds: coarse steps, then back and fine steps;
        # returns the position of the fine edge
        ms = self.mstepper
        start = ms.commanded_pos
        while not cond():
            if abs(ms.commanded_pos - start) > limit:
                self._fail(i, "%s not found within %.0f mm" % (what, limit))
            self._move2(i, direction * coarse, self.cal_speed)
            self._settle()
        self._move2(i, -direction * (coarse + 1.), self.cal_speed)
        self._settle()
        n = 0
        while not cond():
            if n * fine > coarse + 6.:
                self._fail(i, "%s edge not found again" % (what,))
            self._move2(i, direction * fine, self.cal_speed)
            self._settle()
            n += 1
        return ms.commanded_pos
    def _do_buffer_cal(self, i):
        # filament end fixed at the outlet: empty the buffer and fill it again, edges of both switches
        res = self._pc_resume(i)
        self.prompt = 'input %d: buffer min / max' % (i + 1,)
        full = lambda: self._pressed(self.btn_buffer_max)
        e0 = self._enc()
        if not full():
            self._seek(i, full, 1., 40., 'buffer_max')
        max_off = self._seek(i, lambda: not full(), -1., self.cal_buffer_max, 'buffer_max release')
        min_on = self._seek(i, lambda: self._pressed(self.btn_buffer_min), -1., self.cal_buffer_max,
                            'buffer_min')
        min_off = self._seek(i, lambda: not self._pressed(self.btn_buffer_min), 1.,
                             self.cal_buffer_max, 'buffer_min release')
        max_on = self._seek(i, full, 1., self.cal_buffer_max, 'buffer_max')
        moved = self._enc() - e0
        if abs(moved) > 3.:
            self._fail(i, "encoder moved %.1f mm: the filament end was not fixed" % (moved,))
        res['buffer'] = {'max_on': round(max_on - min_off, 2), 'max_off': round(max_off - min_off, 2),
                         'min_on': round(min_on - min_off, 2), 'min_off': 0.,
                         'encoder_moved': round(moved, 2)}
        self._pc_pause(res, 'release')
        return res
    def _do_return(self, i):
        # end free again: back to the park position (home_1 only as the park reference; home_1 and home_2
        # were already measured after the encoder runs)
        res = self._pc_resume(i)
        self.prompt = 'input %d: parking' % (i + 1,)
        self._park(i, self._back_to_home1(i, self.cal_return_speed))
        res['state'], res['stage'] = 'done', 'done'
        return res
    # Feed speed test: drive steps against the encoder at rising speeds, both drives together. Feeding is
    # measured with the buffer full (the loop is at its stop: every mm fed comes out past the encoder),
    # retracting with the buffer empty (every mm pulled back passes the encoder). Per speed: fill, settle,
    # REPEAT runs forward, empty, REPEAT runs back, so the free end stays near the encoder. A direction stops
    # at the first speed whose runs read more than MAX_SLIP % below the reference runs (slow, cal_speed).
    def _do_feed_test(self, i):
        res = self.feed_test
        self._check_start(i)
        self.prompt = 'input %d: homing on home_1' % (i + 1,)
        self._set_zero(self._home1_edge(i))
        self.inputs[i]['homed'] = False
        self.prompt = 'input %d: feeding to the encoder' % (i + 1,)
        res['encoder'] = round(self._feed_to_encoder(i, self.cal_max_to_encoder), 1)
        L, n = res['length'], res['repeat']
        speeds = [self.cal_speed] + res['speeds']
        stopped = {'feed': False, 'retract': False}
        mm_min = self.btn_buffer_min
        def runs(direction, v):
            out = []
            for k in range(n):
                e0 = self._enc()
                self._move2(i, direction * L, v)
                out.append(round(direction * (self._enc() - e0), 3))
            return out
        def entry(direction, v, r):
            name = 'feed' if direction > 0 else 'retract'
            ref = res[name][0]['mean'] if res[name] else None
            mean = sum(r) / len(r)
            e = {'speed': v, 'runs': r, 'mean': round(mean, 3),
                 'slip': round(100. * (1. - mean / ref), 2) if ref else 0.}
            res[name].append(e)
            if ref and e['slip'] > res['max_slip']:
                stopped[name] = True
            return e
        for v in speeds:
            if stopped['feed'] and stopped['retract']:
                break
            res['speed_now'] = v
            if not stopped['feed']:
                self.prompt = 'input %d: filling the buffer' % (i + 1,)
                self._fill_buffer(i)
                self._move2(i, self.ft_settle, self.cal_speed)    # the pressed loop gives filament back first
                self.prompt = 'input %d: feeding at %.0f mm/s' % (i + 1, v)
                r = runs(1., v)
                self._settle()
                if not self._buffer_full():
                    self._fail(i, "buffer_max released while feeding: the free end was held?")
                entry(1., v, r)
            if not stopped['retract']:
                self.prompt = 'input %d: emptying the buffer' % (i + 1,)
                self._move2(i, -(self.cal_buffer_max + 100.), self.cal_return_speed,
                            cond=lambda: self._pressed(mm_min))
                self._settle()
                if not self._pressed(mm_min):
                    self._fail(i, "buffer_min not reached when retracting")
                self._move2(i, -self.cal_min_margin, self.cal_speed)
                if self._enc() < n * L + 15.:
                    # not enough string past the encoder (first round): push some out at the slow speed
                    self._fill_buffer(i)
                    self._move2(i, n * L + 30. - self._enc(), self.cal_feed_speed)
                    self._move2(i, -(self.cal_buffer_max + 100.), self.cal_return_speed,
                                cond=lambda: self._pressed(mm_min))
                    self._settle()
                    self._move2(i, -self.cal_min_margin, self.cal_speed)
                self.prompt = 'input %d: retracting at %.0f mm/s' % (i + 1, v)
                r = runs(-1., v)
                self._settle()
                if not self._pressed(mm_min):
                    self._fail(i, "buffer_min released while retracting")
                entry(-1., v, r)
        res['speed_now'] = None
        self.prompt = 'input %d: returning to park' % (i + 1,)
        self._park(i, self._back_to_home1(i, self.cal_return_speed))
        res['state'] = 'done'
        return res
    def _run_feed_test(self, i):
        try:
            return self._do_feed_test(i)
        finally:
            if self.feed_test.get('state') == 'running':
                self.feed_test['state'] = 'failed'
            self._settle()
            self.out_stepper.do_enable(False)
    cmd_FEED_TEST_help = "Feed speed test against the encoder (filament end free at the outlet, path" \
        " empty): FEED_TEST [INPUT=1] [SPEEDS=5,10,15,20,25,30,40] [LENGTH=50] [REPEAT=2] [MAX_SLIP=3]"
    def cmd_FEED_TEST(self, gcmd):
        if None in (self.out_stepper, self.encoder, self.btn_buffer_max, self.btn_buffer_min):
            raise gcmd.error("FEED_TEST needs outgoing_stepper, encoder, buffer_max_button and"
                             " buffer_min_button in [%s]" % (self.name,))
        i = gcmd.get_int('INPUT', 1, minval=1, maxval=self.active) - 1
        try:
            speeds = [float(v) for v in gcmd.get('SPEEDS', '5,10,15,20,25,30,40').split(',') if v.strip()]
        except ValueError:
            raise gcmd.error("FEED_TEST: SPEEDS is a list of mm/s, e.g. 5,10,20")
        if not speeds or min(speeds) <= 0. or max(speeds) > self.ft_max_speed:
            raise gcmd.error("FEED_TEST: speeds must be within 0..%.0f mm/s" % (self.ft_max_speed,))
        if self.busy:
            raise gcmd.error("%s: input %d is busy" % (self.name, self.busy))
        if self.path_cal.get('state') == 'wait':
            raise gcmd.error("PATH_CALIBRATE is waiting (PATH_CALIBRATE_ABORT first)")
        self.feed_test = {'input': i + 1, 'state': 'running', 'speeds': sorted(speeds),
                          'length': gcmd.get_float('LENGTH', 50., minval=10., maxval=150.),
                          'repeat': gcmd.get_int('REPEAT', 2, minval=1, maxval=5),
                          'max_slip': gcmd.get_float('MAX_SLIP', 3., above=0.),
                          'reference': self.cal_speed, 'feed': [], 'retract': [], 'speed_now': None}
        gcmd.respond_info("FEED_TEST: homing the cam")
        self.printer.lookup_object('gcode').run_script_from_command("CAM_HOME")
        res = self._run(i, self._run_feed_test)
        gcmd.respond_info("FEED_TEST input %d: %d x %.0f mm per speed, encoder mm per run, slip vs %.0f mm/s"
                          % (i + 1, res['repeat'], res['length'], res['reference']))
        for name in ('feed', 'retract'):
            for e in res[name]:
                gcmd.respond_info("  %-7s %5.1f mm/s: %s -> %.2f mm, slip %+.2f %%" % (
                    name, e['speed'], " / ".join("%.2f" % r for r in e['runs']), e['mean'], e['slip']))
            ok = [e['speed'] for e in res[name] if e['slip'] <= res['max_slip']]
            res['max_ok_' + name] = max(ok) if ok else None
        gcmd.respond_info("FEED_TEST: fastest within %.1f %% slip: feed %s, retract %s mm/s" % (
            res['max_slip'], res['max_ok_feed'], res['max_ok_retract']))
    # Commands
    def _input(self, gcmd):
        return gcmd.get_int('INPUT', minval=1, maxval=self.active) - 1
    cmd_INPUT_HOME_help = "Load an input to its park position:" \
                          " INPUT_HOME INPUT=<n>"
    def cmd_INPUT_HOME(self, gcmd):
        i = self._input(gcmd)
        self._run(i, self._do_home)
        gcmd.respond_info("INPUT %d: homed (parked %.1f mm before home_1)"
                          % (i + 1, self._park_len(i)))
    cmd_INPUT_MEASURE_help = "Measure an input's park length: filament put to its park position by" \
                             " hand, fast to home_1 and back: INPUT_MEASURE INPUT=<n>"
    def cmd_INPUT_MEASURE(self, gcmd):
        i = self._input(gcmd)
        self._run(i, self._do_measure)
        gcmd.respond_info("INPUT %d: park position -> home_1 = %.2f mm (back at the park position);"
                          " park_length now %s (SAVE_CONFIG to keep)" % (
                              i + 1, self.measured[i],
                              ", ".join("%.2f" % v for v in self.park_length)))
    cmd_INPUT_UNLOAD_help = "Drive an input's filament out: INPUT_UNLOAD" \
                            " INPUT=<n>"
    def cmd_INPUT_UNLOAD(self, gcmd):
        i = self._input(gcmd)
        self._run(i, self._do_unload)
        gcmd.respond_info("INPUT %d: unloaded" % (i + 1,))
    cmd_INPUT_CLEAR_help = "Clear an input's loading error: INPUT_CLEAR" \
                           " INPUT=<n>"
    def cmd_INPUT_CLEAR(self, gcmd):
        i = self._input(gcmd)
        self.inputs[i]['error'] = ''
    cmd_INPUT_STATUS_help = "Report the state of all filament inputs"
    def cmd_INPUT_STATUS(self, gcmd):
        gcmd.respond_info(", ".join(
            "%d: %s%s" % (i + 1, self._state(i),
                          (" (" + inp['error'] + ")") if inp['error'] else "")
            for i, inp in enumerate(self.inputs[:self.active])))
    cmd_PATH_CALIBRATE_help = "Home the cam, home an input on home_1, feed through the encoder, fill" \
        " the buffer and calibrate the encoder against the drive steps:" \
        " PATH_CALIBRATE [INPUT=1] [RUNS=3] [MAX_RUNS=10] [LENGTH=50] [SPEED=3] [APPLY=0|1]"
    def cmd_PATH_CALIBRATE(self, gcmd):
        if None in (self.out_stepper, self.encoder, self.btn_buffer_max, self.btn_buffer_min,
                    self.btn_home2):
            raise gcmd.error("PATH_CALIBRATE needs outgoing_stepper, encoder, buffer_max_button,"
                             " buffer_min_button and home_2_button in [%s]" % (self.name,))
        i = gcmd.get_int('INPUT', 1, minval=1, maxval=self.active) - 1
        self.cal_runs = gcmd.get_int('RUNS', self.cal_runs, minval=2)
        self.cal_max_runs = gcmd.get_int('MAX_RUNS', self.cal_max_runs, minval=self.cal_runs)
        self.cal_length = gcmd.get_float('LENGTH', self.cal_length, above=5.)
        self.cal_speed = gcmd.get_float('SPEED', self.cal_speed, above=0.)
        apply = gcmd.get_int('APPLY', 0, minval=0, maxval=1)
        if self.busy:
            raise gcmd.error("%s: input %d is busy" % (self.name, self.busy))
        if self.path_cal.get('state') == 'wait':
            raise gcmd.error("PATH_CALIBRATE is waiting for PATH_CALIBRATE_CONTINUE"
                             " (or PATH_CALIBRATE_ABORT)")
        gcmd.respond_info("PATH_CALIBRATE: homing the cam")
        self.printer.lookup_object('gcode').run_script_from_command("CAM_HOME")
        res = self._run(i, self._run_path_cal)
        gcmd.respond_info(
            "PATH_CALIBRATE input %d: encoder reached %.1f mm past home_1%s" % (
                i + 1, res['encoder'],
                " (buffer already full before)" if res['buffer_full_first'] else ""))
        gcmd.respond_info(
            "PATH_CALIBRATE: %d x %.0f mm retracting at %.1f mm/s, buffer empty -> encoder %s mm"
            " (last %d used), ratio %.4f; pulses_per_mm %.3f -> %.3f" % (
                len(res['runs']), res['length'], res['speed'],
                " / ".join("%.2f" % r for r in res['runs']), res['used'], res['ratio'],
                res['pulses_per_mm_old'], res['pulses_per_mm']))
        gcmd.respond_info(
            "PATH_CALIBRATE: home_1 found at %+.2f mm after the encoder trip; home_2 %.2f mm past"
            " home_1 (now the reference); encoder %.1f mm past home_2" % (
                res['drift_1'], res['home_2'], res['encoder_h2']))
        if res.get('state') == 'wait':
            gcmd.respond_info("PATH_CALIBRATE: fix the filament end at the outlet, then"
                              " PATH_CALIBRATE_CONTINUE")
        if apply:
            self._apply_path_cal(gcmd)
    cmd_PATH_CALIBRATE_CONTINUE_help = "Continue PATH_CALIBRATE after the user step (filament end fixed" \
        " / fixation removed)"
    def cmd_PATH_CALIBRATE_CONTINUE(self, gcmd):
        res = self.path_cal
        if res.get('state') != 'wait':
            raise gcmd.error("PATH_CALIBRATE_CONTINUE: no calibration waiting")
        i = res['input'] - 1
        if res['stage'] == 'fix':
            self._run(i, lambda i: self._run_path_cal(i, self._do_buffer_cal))
            b = res['buffer']
            gcmd.respond_info(
                "PATH_CALIBRATE: buffer (mm from the buffer_min release, filling): max on %.2f;"
                " emptying: max off %.2f, min on %.2f; encoder moved %.2f mm. Remove the fixation,"
                " then PATH_CALIBRATE_CONTINUE" % (b['max_on'], b['max_off'], b['min_on'],
                                                   b['encoder_moved']))
        elif res['stage'] == 'release':
            self._run(i, lambda i: self._run_path_cal(i, self._do_return))
            gcmd.respond_info("PATH_CALIBRATE: input %d parked. PATH_CALIBRATE_APPLY to keep the results"
                              % (i + 1,))
    cmd_PATH_CALIBRATE_ABORT_help = "Abandon a PATH_CALIBRATE that waits for the user (nothing moves)"
    def cmd_PATH_CALIBRATE_ABORT(self, gcmd):
        if self.path_cal.get('state') == 'wait':
            self.path_cal['state'] = 'aborted'
        gcmd.respond_info("PATH_CALIBRATE: aborted")
    def _apply_path_cal(self, gcmd):
        res = self.path_cal
        if not res.get('encoder_ok') or res.get('state') not in ('done', 'wait', 'aborted'):
            raise gcmd.error("PATH_CALIBRATE_APPLY: no successful PATH_CALIBRATE result")
        self.encoder.pulses_per_mm = res['pulses_per_mm']
        configfile = self.printer.lookup_object('configfile')
        configfile.set('filament_encoder ' + self.encoder_name, 'pulses_per_mm',
                       "%.3f" % (res['pulses_per_mm'],))
        msg = ["pulses_per_mm %.3f" % (res['pulses_per_mm'],)]
        if self.geometry_macro:
            vals = {'encoder': res.get('encoder'), 'home_2': res.get('home_2'),
                    'encoder_from_home_2': res.get('encoder_h2')}
            b = res.get('buffer') or {}
            vals.update({'buffer_max_on': b.get('max_on'), 'buffer_max_off': b.get('max_off'),
                         'buffer_min_on': b.get('min_on')})
            gcode = self.printer.lookup_object('gcode')
            for k, v in sorted(vals.items()):
                if v is None:
                    continue
                configfile.set('gcode_macro ' + self.geometry_macro, 'variable_' + k, "%.2f" % (v,))
                gcode.run_script_from_command("SET_GCODE_VARIABLE MACRO=%s VARIABLE=%s VALUE=%.2f"
                                              % (self.geometry_macro, k, v))
                msg.append("%s %.2f" % (k, v))
        # only a calibration that ran to its end counts; a part of one changed the values too: none is valid then
        if res['state'] == 'done':
            if not res.get('id'):
                res['id'] = '%s-%s' % (time.strftime('%Y%m%d-%H%M%S'), uuid.uuid4().hex[:6])
            self.path_cal_id = res['id']
        else:
            self.path_cal_id = ''
            msg.append('NOT complete (no print until PATH_CALIBRATE ran to its end)')
        configfile.set(self.name, 'path_cal_id', self.path_cal_id)
        res['applied'] = True
        gcmd.respond_info("PATH_CALIBRATE: applied %s (SAVE_CONFIG to keep)" % (", ".join(msg),))
    cmd_PATH_CALIBRATE_APPLY_help = "Apply the encoder pulses_per_mm of the last successful" \
        " PATH_CALIBRATE (SAVE_CONFIG to keep)"
    def cmd_PATH_CALIBRATE_APPLY(self, gcmd):
        self._apply_path_cal(gcmd)
    def set_active_count(self, n):
        # only the first n inputs are offered (commands, screen bar, status)
        self.active = max(1, min(self.count, int(n)))
    def get_status(self, eventtime):
        if self.mstepper is None:
            return {'inputs': [], 'busy': 0, 'count': self.active}
        return {'busy': self.busy, 'count': self.active, 'park_length': list(self.park_length),
                'prompt': self.prompt,
                'measured': list(self.measured), 'path_cal': dict(self.path_cal),
                'feed_test': dict(self.feed_test),
                'inputs': [{'state': self._state(i),
                            'detected': self._detected(i),
                            'homed': inp['homed'], 'error': inp['error']}
                           for i, inp in enumerate(self.inputs[:self.active])]}

def load_config(config):
    return P3Inputs(config)
