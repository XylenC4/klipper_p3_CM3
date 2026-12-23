# Splice tuning for the P3 filament splicer, as a wizard: splices between two
# inputs with the default recipe plus algorithm offsets (heat / compression /
# cooling); after each
# splice the joint waits `inspect` mm past the outgoing gear (visible in the
# buffer tube) and the user decides: try again with new values, or push out.
#
# SPLICE_TUNE A=<input> B=<input> [HEAT=0] [COMPRESSION=0] [COOLING=0] [LENGTH=200]
#   CAM_HOME (homes the blade too; needs an empty path), INPUT_HOME A and B,
#   A to the home_1 edge, both drives feed A LENGTH mm past the blade, then a
#   round: stretch, cut, the outgoing drive moves the piece's tail into the
#   splice core (splice_at), park, B to home_1, heat, delay, B into the core
#   against the piece, compress, three moves, cool (default recipe:
#   heat 5.5 s at 0.70, 2 s, compress 2.0 mm, moves
#   5 mm/s x 5 mm at 0.97x, 5 x 10 mm, 2.5 x 16 mm, cool 4 s; the algorithm
#   offsets add 0.5 s / 0.5 mm / 0.5 s per unit), joint to gear + inspect,
#   wait (input procedures are locked meanwhile)
# SPLICE_TUNE_AGAIN [HEAT] [COMPRESSION] [COOLING]
#   the next round the other way round (B is cut, A spliced on), wait
# SPLICE_TUNE_FINISH [OUT=150]
#   both drives feed until the buffer is full and the filament end is OUT mm
#   past the encoder (out at the outlet to grab it), then wait
# SPLICE_TUNE_FEED [LENGTH=50]
#   feed the string further out (repeatable), wait again
# SPLICE_TUNE_CUT
#   the length is reached: cut, the outgoing drive pushes the rest up to its
#   gear, park: the path is clear, the string is pulled out at the outlet
# SPLICE_TUNE_ABORT
#   give up a waiting splice tuning (nothing moves; clear the path by hand)
#
# STOP: a press on the screen's STOP box (touch_stop_box) or anywhere in the
# input bar stops a running stage: the heater and fans go off at once (0.1 s),
# the drives decelerate after the motion already queued (~0.8 s); the session
# ends and the path is cleared by hand.
#
# Positions are mm past the home_1 trigger (forward approach), as in
# _SPLICE_GEOMETRY (cutter_blade is read from there).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import p3_inputs

STEPS = ['home', 'feed', 'cut', 'align', 'park', 'load', 'heat', 'delay', 'compress', 'moves', 'cool',
         'inspect', 'wait', 'out', 'grab', 'feed_out', 'push', 'done']

class P3Splice:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.geometry_macro = config.get('geometry_macro', '_SPLICE_GEOMETRY')
        self.heat_macro = config.get('heat_macro', 'SPLICE_HEAT')
        self.heater_pin = config.get('heater_pin_name', '_splice_heater')
        self.fan_pins = config.getlist('fan_pin_names', ('splice_fan_1', 'splice_fan_2'))
        self.kerf = config.getfloat('kerf', 1.9, minval=0.)
        self.splice_at = config.getfloat('splice_at', 24.8)
        self.outgoing_gear = config.getfloat('outgoing_gear', 102.5)
        self.grip = config.getfloat('grip', 20., minval=5.)
        self.stretch = config.getfloat('stretch', 2.0, minval=0., maxval=5.)
        self.feed_speed = config.getfloat('feed_speed', 15., above=0.)
        self.out_speed = config.getfloat('out_speed', 15., above=0.)
        self.align_speed = config.getfloat('align_speed', 10., above=0.)
        # right after a cut, together: the outgoing drive pulls the piece's tail into the core, the input goes
        # back to its park position
        self.cut_out_speed = config.getfloat('cut_out_speed', 30., above=0.)
        self.cut_park_speed = config.getfloat('cut_park_speed', 60., above=0.)
        self.advance_speed = config.getfloat('advance_speed', 40., above=0.)
        self.compress_speed = config.getfloat('compress_speed', 5., above=0.)
        self.heat_power = config.getfloat('heat_power', 0.70, above=0., maxval=0.75)
        self.heat_base = config.getfloat('heat_base', 5.5, above=0.)
        self.comp_base = config.getfloat('compression_base', 2.0, minval=0.)
        self.cool_base = config.getfloat('cool_base', 4.0, minval=0.)
        self.step = config.getfloat('algorithm_step', 0.5, above=0.)
        self.delay = config.getfloat('delay', 2.0, minval=0.)
        self.moves = [(5., 5., 0.97), (5., 10., 1.0), (2.5, 16., 1.0)]
        self.max_out = config.getfloat('max_out', 3000., above=0.)
        self.max_heat_wait = config.getfloat('max_heat_wait', 150., above=0.)
        box = config.getintlist('touch_stop_box', (570, 292, 776, 370), count=4)
        self.stop_box = tuple(box)
        self.bar_top = config.getint('touch_bar_top', 384)
        self.inspect = config.getfloat('inspect', 100., minval=0.)
        # default algorithm offsets (0.5 s / 0.5 mm / 0.5 s per unit) when SPLICE_TUNE gets none; the screen starts with them
        self.defaults = {'heat': config.getfloat('default_heat', 0., minval=-10., maxval=10.),
                         'compression': config.getfloat('default_compression', 0., minval=-10., maxval=10.),
                         'cooling': config.getfloat('default_cooling', 0., minval=-10., maxval=10.)}
        self.inp = self.cutter = self.usage = None
        self.cur = 0
        self.head = 0.
        self.joints = []
        self.session = None
        self.running = False
        self.status = {'state': 'idle', 'step': '', 'message': '', 'round': 0, 'history': [], 'error': ''}
        self.printer.register_event_handler('klippy:connect', self._connect)
        self.printer.register_event_handler('p3_touch:event', self._touch)
        gcode = self.printer.lookup_object('gcode')
        for cmd in ('SPLICE_TUNE', 'SPLICE_TUNE_AGAIN', 'SPLICE_TUNE_FINISH', 'SPLICE_TUNE_FEED',
                    'SPLICE_TUNE_CUT', 'SPLICE_TUNE_ABORT'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd), desc=getattr(self, 'cmd_%s_help' % cmd))
    def _connect(self):
        self.inp = self.printer.lookup_object('p3_inputs')
        self.cutter = self.printer.lookup_object('p3_cutter')
        self.usage = self.printer.lookup_object('p3_usage', None)
    # stop request from the screen (handled in the reactor, the G-code queue is busy with SPLICE_TUNE)
    def _touch(self, ev):
        if not self.running or ev.get('type') != 'press':
            return
        x, y = ev['x'], ev['y']
        b = self.stop_box
        if (b[0] <= x <= b[2] and b[1] <= y <= b[3]) or y >= self.bar_top:
            self.inp.stop_request = True
    def _check_stop(self):
        if self.inp.stop_request:
            raise p3_inputs._Stopped("SPLICE_TUNE: stopped")
    # helpers
    def _gc(self, script):
        self.printer.lookup_object('gcode').run_script_from_command(script)
    def _set(self, step, msg=''):
        self.status['step'] = step
        self.status['message'] = msg
        self.inp.prompt = 'splice tuning: ' + (msg or step)
        logging.info("p3_splice: %s %s", step, msg)
    def _now(self):
        return self.printer.lookup_object('toolhead').get_status(
            self.reactor.monotonic())['estimated_print_time']
    def _sleep(self, t):
        end = self.reactor.monotonic() + t
        while True:
            self._check_stop()
            now = self.reactor.monotonic()
            if now >= end:
                return
            self.reactor.pause(min(end, now + 0.1))
    def _fans(self, on):
        for f in self.fan_pins:
            self._gc("SET_PIN PIN=%s VALUE=%d" % (f, 1 if on else 0))
    def _heater_off(self):
        self._gc("SET_PIN PIN=%s VALUE=0" % (self.heater_pin,))
    def _geometry(self, name, default):
        mac = self.printer.lookup_object('gcode_macro ' + self.geometry_macro, None)
        if mac is None:
            return default
        return float(mac.variables.get(name, default))
    # The string (material past the blade gripped by the outgoing drive) moves with the outgoing drive:
    # head and joints are tracked in mm past the home_1 trigger.
    def _track(self, d):
        self.head += d
        self.joints = [j + d for j in self.joints]
    def _out(self, dist, speed):
        # outgoing drive only, one continuous move
        moved, at = self.inp._flow(self.cur, [(self.inp.out_stepper, 1.)], dist, speed)
        self._track(moved)
    def _both(self, dist_in, speed, factor=1.0):
        # both drives in one continuous move; the outgoing drive moves factor x the distance
        inp = self.inp
        moved, at = inp._flow(self.cur, [(inp.mstepper, 1.), (inp.out_stepper, factor)], dist_in, speed)
        self._track(moved * factor)
    def _sync(self, dist, speed, cond=None):
        moved, at = self.inp._move2(self.cur, dist, speed, cond)
        self._track(moved)
        return moved, at
    def _pressed(self, name):
        btn = self.printer.lookup_object('gcode_button ' + name)
        return btn.get_status()['state'] == 'PRESSED'
    def _fail(self, msg):
        raise self.printer.command_error("SPLICE_TUNE: " + msg)
    # heating within the SPLICE_HEAT soft limits (shared bookkeeping with the macro)
    def _heat(self, t):
        self._heat_end(t, self._heat_on(t))
    def _heat_on(self, t):
        # heater on for t s within the SPLICE_HEAT soft limits (waits for them); returns (start, hist)
        mac = self.printer.lookup_object('gcode_macro ' + self.heat_macro)
        v = mac.variables
        max_power, max_time = float(v['max_power']), float(v['max_time'])
        if self.heat_power > max_power or t > max_time or t <= 0.:
            self._fail("heat %.1f s at %.2f outside the limits (%.1f s, %.2f)"
                       % (t, self.heat_power, max_time, max_power))
        waited = 0.
        while True:
            now = self._now()
            hist = [h for h in v.get('hist', []) if h[0] > now - float(v['window'])]
            used = sum(h[1] for h in hist)
            wait = max(float(v['min_off']) - (now - float(v['last_off'])),
                       (min(h[0] for h in hist) + float(v['window']) - now)
                       if hist and used + t > float(v['budget']) else 0.)
            if wait <= 0.:
                break
            if waited > self.max_heat_wait:
                self._fail("heater limits do not allow %.1f s of heat" % (t,))
            self._set('heat', 'waiting %.0f s for the heater limits' % (wait,))
            self._sleep(min(wait, 1.0))
            waited += min(wait, 1.0)
        self._set('heat', 'heating %.1f s at %.0f %%' % (t, 100. * self.heat_power))
        self._fans(False)
        start = self._now()
        try:
            self._gc("SET_PIN PIN=%s VALUE=%.3f" % (self.heater_pin, self.heat_power))
        except Exception:
            self._heat_off(t, (start, hist))
            raise
        return start, hist
    def _heat_end(self, t, on):
        # the rest of the t s since the heater went on, then off
        try:
            self._sleep(max(0., t - (self._now() - on[0])))
        finally:
            self._heat_off(t, on)
    def _heat_off(self, t, on):
        start, hist = on
        v = self.printer.lookup_object('gcode_macro ' + self.heat_macro).variables
        self._heater_off()
        off = self._now()
        on_time = max(0., min(t, off - start))
        v['last_off'] = off
        v['hist'] = hist + [[off, round(on_time, 2)]]
    # one splice: the piece's tail sits at splice_at, input b is parked
    def _splice(self, b, heat, comp, cool):
        inp = self.inp
        self._set('load', 'input %d to home_1' % (b + 1,))
        inp._select(b)
        inp.busy = b + 1
        self.cur = b
        ms = inp.mstepper
        ms.do_enable(True)
        ms.do_set_position(0.)
        # preheat: the heater goes on as soon as B's tip first reaches home_1, while its edge is found
        on = []
        try:
            # (b not parked, e.g. new filament after an exchange while printing: its search runs on past home_1,
            # the piece's tail waits at splice_at)
            trig = inp._home1_edge(b, on_hit=lambda: on.append(self._heat_on(heat)),
                                   search_speed=inp.search_speed_within(self.splice_at - 8.))
        except BaseException:
            if on:
                self._heat_off(heat, on[0])
            raise
        ms.do_set_position(ms.commanded_pos - trig)          # 0 = B's tip at the home_1 trigger
        if on:
            self._heat_end(heat, on[0])
        else:
            self._heat(heat)
        self._set('delay', '%.1f s' % (self.delay,))
        self._sleep(self.delay)
        self._fans(True)
        self._set('compress', 'input %d into the core, compress %.1f mm' % (b + 1, comp))
        inp._move(b, self.splice_at, self.advance_speed)
        self.joints.append(self.splice_at)                  # the piece's tail is the joint now
        if comp > 0.:
            inp._move(b, comp, self.compress_speed)
        self._set('moves', '3 moves')
        for speed, dist, factor in self.moves:
            self._both(dist, speed, factor)
        self._set('cool', '%.1f s' % (cool,))
        self._sleep(cool)
        self._fans(False)
    def _cut(self, i):
        # tip of input i past the blade: stretch, cut; returns (tail of the cut piece, home_1 trigger
        # position of input i's new tip in its drive frame, for parking it)
        inp, ms = self.inp, self.inp.mstepper
        blade = self._geometry('cutter_blade', -20.6)
        self._set('cut', 'input %d' % (i + 1,))
        if self.stretch > 0.:
            inp._move(i, -self.stretch, inp.approach_speed)
        self.cutter.cut()
        # the input's new tip is at blade - kerf/2: its home_1 trigger is that far ahead in its frame
        trig = ms.commanded_pos - (blade - self.kerf / 2.)
        return blade + self.kerf / 2., trig
    def _park_input(self, i, trig, check=True):
        # (the cut piece has left home_1 by now, so home_1 is a check for the input's own tip; check=False: the
        # piece still covers home_1, the input goes back by the cut position alone)
        self._set('park', 'input %d' % (i + 1,))
        self.inp._park(i, trig, check)
    def _align(self, tail):
        # outgoing only: the cut piece's tail into the splice core; the input's tip stays behind
        # home_1 (blade - kerf/2), so home_1 must be free afterwards
        self._set('align', 'piece tail %.1f -> %.1f mm' % (tail, self.splice_at))
        self._out(self.splice_at - tail, self.align_speed)
        self.inp._settle()
        if self._pressed('home_1'):
            self._fail("home_1 still sees filament after aligning the cut piece (not cut through?)")
    def _align_and_park(self, i, tail, trig):
        # after a cut, both at once: the piece's tail into the splice core (outgoing) and input i back to its park
        # position (ingoing); they move apart. home_1 must be free afterwards (cut through, input parked)
        inp = self.inp
        self._set('align', 'piece tail %.1f -> %.1f mm, input %d to park' % (tail, self.splice_at, i + 1))
        out = self.splice_at - tail
        back = trig - inp._park_len(i) - inp.mstepper.commanded_pos
        inp._parallel(i, [(inp.out_stepper, out, self.cut_out_speed),
                          (inp.mstepper, back, self.cut_park_speed)])
        self._track(out)
        inp._settle()
        if self._pressed('home_1'):
            self._fail("home_1 still sees filament after the cut (not cut through?)")
        inp.inputs[i]['homed'] = True
        inp.inputs[i]['error'] = ''
    def _params(self, gcmd, old=None):
        old = old or self.defaults
        p = {'heat': gcmd.get_float('HEAT', old['heat'], minval=-10., maxval=10.),
             'compression': gcmd.get_float('COMPRESSION', old['compression'], minval=-10., maxval=10.),
             'cooling': gcmd.get_float('COOLING', old['cooling'], minval=-10., maxval=10.)}
        heat = self.heat_base + p['heat'] * self.step
        v = self.printer.lookup_object('gcode_macro ' + self.heat_macro).variables
        if heat <= 0. or heat > float(v['max_time']):
            raise gcmd.error("SPLICE_TUNE: HEAT=%+.1f gives %.1f s of heat, the limit is 0 ... %.1f s"
                             % (p['heat'], heat, float(v['max_time'])))
        p['heat_s'] = round(heat, 2)
        p['compression_mm'] = round(max(0., self.comp_base + p['compression'] * self.step), 2)
        p['cool_s'] = round(max(0., self.cool_base + p['cooling'] * self.step), 2)
        return p
    # wizard stages
    def _round(self, p):
        # the current input's filament runs past the blade: cut it, park it, splice the other input on,
        # then move the joint `inspect` mm past the outgoing gear and wait for the user
        ses = self.session
        cur, nxt = ses['cur'], ses['next']
        inp = self.inp
        inp._select(cur)                                    # (the cam is still on it after a wait)
        inp.busy = cur + 1
        self.cur = cur
        inp.mstepper.do_enable(True)                        # the drives were off while waiting
        inp.out_stepper.do_enable(True)
        ses['round'] += 1
        self.status['round'] = ses['round']
        self.status['from'], self.status['to'] = cur + 1, nxt + 1
        tail, trig = self._cut(cur)
        self._align_and_park(cur, tail, trig)
        self._splice(nxt, p['heat_s'], p['compression_mm'], p['cool_s'])
        if self.usage is not None:
            self.usage.add_splice()
        self._set('inspect', 'joint %.0f mm past the outgoing gear' % (self.inspect,))
        self._sync(self.outgoing_gear + self.inspect - self.joints[-1], self.feed_speed)
        ses['history'].append(dict(p, round=ses['round'], frm=cur + 1, to=nxt + 1))
        ses['cur'], ses['next'] = nxt, cur
        self.status['history'] = list(ses['history'])
        self.status['next_from'], self.status['next_to'] = nxt + 1, cur + 1
        self._set('wait', 'splice %d (input %d -> %d) done: check it, then try again or push out'
                  % (ses['round'], cur + 1, nxt + 1))
        return 'wait'
    def _start(self, a, b, p, length):
        inp = self.inp
        blade = self._geometry('cutter_blade', -20.6)
        self._set('home', 'cam, blade, inputs %d and %d' % (a + 1, b + 1))
        if self._pressed('home_1') or self._pressed('home_2'):
            self._fail("filament in the path (home_1/home_2). Retract it manually first")
        self._gc("CAM_HOME")
        self._gc("INPUT_HOME INPUT=%d" % (a + 1,))
        self._gc("INPUT_HOME INPUT=%d" % (b + 1,))
        self._check_stop()
        self._set('feed', 'input %d: %.0f mm past the blade' % (a + 1, length))
        inp._select(a)
        inp.busy = a + 1
        self.cur = a
        ms = inp.mstepper
        ms.do_enable(True)
        ms.do_set_position(0.)
        trig = inp._home1_edge(a)
        inp._set_zero(trig)                                 # both drives: 0 = A's tip at home_1
        inp.encoder.offset_steps = inp.encoder.steps        # encoder: material past the wheel from now
        self.head, self.joints = 0., []
        self._sync(blade + length, self.feed_speed)
        inp._settle()
        if not self._pressed('home_2'):
            self._fail("home_2 does not see input %d after feeding %.0f mm" % (a + 1, blade + length))
        return self._round(p)
    def _resume(self):
        # continue after a wait: the input in the path, its cam position, drives on
        inp, cur = self.inp, self.session['cur']
        self.cur = cur
        inp._select(cur)
        inp.busy = cur + 1
        inp.mstepper.do_enable(True)
        inp.out_stepper.do_enable(True)
        return cur
    def _out_status(self):
        # mm of filament past the encoder (= since the start: nothing was retracted through it) and where
        # the last splice is relative to the encoder (negative: still before it)
        e = self.inp._enc()
        last = self.joints[-1] if self.joints else self.head
        self.status['out_mm'] = round(e, 1)
        self.status['last_splice_mm'] = round(e - (self.head - last), 1)
        return e
    def _finish(self, out):
        # both drives feed until the buffer is full and the filament end is OUT mm past the encoder (out
        # at the outlet to grab it), then wait: feed more (SPLICE_TUNE_FEED) or cut (SPLICE_TUNE_CUT)
        inp, ses = self.inp, self.session
        self._resume()
        self._set('out', 'buffer full, filament end %.0f mm past the encoder' % (out,))
        def out_done():
            return inp.encoder.get_position() >= out and self._pressed('buffer_max')
        fed, at = self._sync(self.max_out + out, self.out_speed, cond=out_done)
        if at is None:
            self._fail("filament end not out after %.0f mm (encoder %.0f mm, buffer %s)"
                       % (fed, inp.encoder.get_position(), 'full' if self._pressed('buffer_max') else 'not full'))
        self._out_status()
        return self._grab_wait()
    def _grab_wait(self):
        st = self.status
        self._set('grab', 'grab the filament end at the outlet; last splice %+.0f mm from the encoder:'
                  ' feed more, or cut when the length is reached' % (st.get('last_splice_mm', 0.),))
        return 'grab'
    def _feed(self, length):
        self._resume()
        self._set('feed_out', 'feeding %.0f mm' % (length,))
        self._sync(length, self.out_speed)
        self._out_status()
        return self._grab_wait()
    def _cutoff(self):
        # cut, the outgoing drive pushes the rest up to its gear, park the input: the path is clear
        inp, ses = self.inp, self.session
        cur = self._resume()
        tail, trig = self._cut(cur)
        self._set('push', 'rest to the outgoing gear')
        self._out(self.outgoing_gear + self.grip - tail, self.out_speed)
        if self.usage is not None:
            self.usage.add_length(-self.grip)   # the gear pushes the tail only up to its nip
        inp._settle()
        if self._pressed('home_2'):
            self._fail("home_2 still sees filament after pushing the rest out")
        self._park_input(cur, trig)
        self._set('done', '%d splice%s done: pull the string out at the outlet'
                  % (ses['round'], '' if ses['round'] == 1 else 's'))
        return 'done'
    def _exec(self, gcmd, func, *args):
        inp = self.inp
        if inp.busy or self.running:
            raise gcmd.error("SPLICE_TUNE: busy")
        self.running = True
        inp.stop_request = False
        inp.lock = ''
        self.status['state'] = 'running'
        self.status['error'] = ''
        try:
            state = func(*args)
            self.status['state'] = state
        except p3_inputs._Stopped:
            self.status['state'] = 'stopped'
            self.status['error'] = 'stopped at %s: clear the path by hand' % (self.status['step'],)
            self.session = None
            raise gcmd.error("SPLICE_TUNE: stopped at %s" % (self.status['step'],))
        except self.printer.command_error as e:
            self.status['state'] = 'stopped' if 'stopped' in str(e) else 'failed'
            self.status['error'] = str(e)
            self.session = None
            raise
        finally:
            try:
                self._heater_off()
                self._fans(False)
            finally:
                self.running = False
                inp.stop_request = False
                inp.busy = 0
                inp.prompt = ''
                if self.status['state'] in ('wait', 'grab'):
                    # the string runs through the path: input procedures stay locked until the end
                    inp.lock = "splice tuning waits: finish it first (Menu -> Splice tuning)"
                    if self.usage is not None:
                        self.usage.end_of_procedure()       # journal (the job goes on)
                else:
                    self.session = None
                    if self.usage is not None:
                        self.usage.session_end()            # job over: into the totals
                try:
                    inp._settle()
                    inp.mstepper.do_enable(False)
                    inp.out_stepper.do_enable(False)
                except Exception:
                    logging.exception("p3_splice: motors off")
    cmd_SPLICE_TUNE_help = "Splice tuning, first splice: SPLICE_TUNE A=<input> B=<input> [HEAT=0]" \
                           " [COMPRESSION=0] [COOLING=0] [LENGTH=200] (algorithm offsets); then" \
                           " SPLICE_TUNE_AGAIN or SPLICE_TUNE_FINISH"
    def cmd_SPLICE_TUNE(self, gcmd):
        inp = self.inp
        n = inp.active
        a = gcmd.get_int('A', minval=1, maxval=n) - 1
        b = gcmd.get_int('B', minval=1, maxval=n) - 1
        if a == b:
            raise gcmd.error("SPLICE_TUNE: A and B must be different inputs")
        if self.session is not None:
            raise gcmd.error("SPLICE_TUNE: a splice tuning waits: SPLICE_TUNE_AGAIN, _FINISH or _ABORT")
        if inp.lock:
            raise gcmd.error("SPLICE_TUNE: " + inp.lock)
        p = self._params(gcmd)
        blade = self._geometry('cutter_blade', -20.6)
        min_len = self.outgoing_gear + self.grip - blade
        length = gcmd.get_float('LENGTH', 200., minval=min_len, maxval=1000.)
        if inp.busy or self.running:
            raise gcmd.error("SPLICE_TUNE: busy")
        for i in (a, b):
            if not inp._detected(i):
                raise gcmd.error("SPLICE_TUNE: input %d has no filament" % (i + 1,))
        self.session = {'a': a, 'b': b, 'cur': a, 'next': b, 'round': 0, 'history': [], 'params': p}
        if self.usage is not None:
            self.usage.session_begin()
        self.status = {'state': 'running', 'step': '', 'message': '', 'round': 0, 'a': a + 1, 'b': b + 1,
                       'error': '', 'history': []}
        self._exec(gcmd, self._start, a, b, p, length)
        gcmd.respond_info("SPLICE_TUNE: " + self.status['message'])
    cmd_SPLICE_TUNE_AGAIN_help = "Splice tuning, next splice (the other way round) with new values:" \
                                 " SPLICE_TUNE_AGAIN [HEAT] [COMPRESSION] [COOLING]"
    def cmd_SPLICE_TUNE_AGAIN(self, gcmd):
        ses = self.session
        if ses is None or self.status.get('state') != 'wait':
            raise gcmd.error("SPLICE_TUNE_AGAIN: no splice tuning waiting")
        p = self._params(gcmd, ses['params'])
        ses['params'] = p
        self._exec(gcmd, self._round, p)
        gcmd.respond_info("SPLICE_TUNE: " + self.status['message'])
    cmd_SPLICE_TUNE_FINISH_help = "Splice tuning, end: feed until the buffer is full and the filament end is" \
                                  " OUT mm past the encoder (to grab it at the outlet), then wait for" \
                                  " SPLICE_TUNE_FEED / SPLICE_TUNE_CUT [OUT=150]"
    def cmd_SPLICE_TUNE_FINISH(self, gcmd):
        if self.session is None or self.status.get('state') != 'wait':
            raise gcmd.error("SPLICE_TUNE_FINISH: no splice tuning waiting")
        out = gcmd.get_float('OUT', 150., minval=0., maxval=2000.)
        self._exec(gcmd, self._finish, out)
        gcmd.respond_info("SPLICE_TUNE: " + self.status['message'])
    cmd_SPLICE_TUNE_FEED_help = "Splice tuning, end: feed the string further out [LENGTH=50]"
    def cmd_SPLICE_TUNE_FEED(self, gcmd):
        if self.session is None or self.status.get('state') != 'grab':
            raise gcmd.error("SPLICE_TUNE_FEED: the splice tuning is not at its end (SPLICE_TUNE_FINISH first)")
        length = gcmd.get_float('LENGTH', 50., above=0., maxval=500.)
        self._exec(gcmd, self._feed, length)
        gcmd.respond_info("SPLICE_TUNE: " + self.status['message'])
    cmd_SPLICE_TUNE_CUT_help = "Splice tuning, end: the length is reached: cut, push the rest to the outgoing" \
                               " gear, park the input (path clear)"
    def cmd_SPLICE_TUNE_CUT(self, gcmd):
        if self.session is None or self.status.get('state') != 'grab':
            raise gcmd.error("SPLICE_TUNE_CUT: the splice tuning is not at its end (SPLICE_TUNE_FINISH first)")
        self._exec(gcmd, self._cutoff)
        gcmd.respond_info("SPLICE_TUNE: " + self.status['message'])
    cmd_SPLICE_TUNE_ABORT_help = "Splice tuning: give up a waiting splice tuning (nothing moves; clear the" \
                                 " path by hand)"
    def cmd_SPLICE_TUNE_ABORT(self, gcmd):
        if self.running:
            raise gcmd.error("SPLICE_TUNE_ABORT: running (use STOP on the screen)")
        if self.session is None:
            raise gcmd.error("SPLICE_TUNE_ABORT: no splice tuning waiting")
        self.session = None
        self.inp.lock = ''
        if self.usage is not None:
            self.usage.session_end()
        self.status['state'] = 'aborted'
        self.status['message'] = 'aborted: clear the filament path by hand'
        gcmd.respond_info("SPLICE_TUNE: aborted, the string is still in the path: clear it by hand")
    def get_status(self, eventtime):
        return dict(self.status, running=self.running, defaults=dict(self.defaults))

def load_config(config):
    return P3Splice(config)
