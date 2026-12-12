# Selector cam of the P3 filament splicer: homing on the index stripe and
# shortest-way drive selection
#
# The cam is a [manual_stepper] whose endstop_pin is the IR stripe sensor
# (triggered = white stripe). One unit of the stepper = one drive position.
# The disc has a black gap halfway between neighbouring positions, except
# between drive 1 and drive 2: that long white stripe is the index.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, math

class P3Cam:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.stepper_name = config.get('stepper')
        self.positions = config.getint('positions', 10, minval=2)
        self.drives = config.getint('drives', 8, minval=1,
                                    maxval=self.positions)
        # disc model in drive coordinates (drive 1 = 0), forward readings:
        # gap k (between drive k and drive k+1, k = 1..positions-1) starts
        # at k + gap_start and ends at k + gap_start + gap_width
        self.gap_start = config.getfloat('gap_start', 0.46)
        self.gap_width = config.getfloat('gap_width', 0.26, above=0.)
        self.width_tolerance = config.getfloat('width_tolerance', 0.08,
                                               above=0.)
        self.max_residual = config.getfloat('max_residual', 0.05, above=0.)
        # complete gaps to measure before homing is accepted (default: all of
        # them, i.e. one full turn)
        self.min_gaps = config.getint('min_gaps', self.positions - 1,
                                      minval=1, maxval=self.positions - 1)
        self.speed = config.getfloat('speed', None, above=0.)
        self.accel = config.getfloat('accel', None, minval=0.)
        self.mstepper = None
        self.homed = False
        self.position = 0.
        self.drive = 0
        self.last_home = {}
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("stepper_enable:motor_off",
                                            self._handle_motor_off)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('CAM_HOME', self.cmd_CAM_HOME,
                               desc=self.cmd_CAM_HOME_help)
        gcode.register_command('CAM_SELECT', self.cmd_CAM_SELECT,
                               desc=self.cmd_CAM_SELECT_help)
        gcode.register_command('CAM_OFF', self.cmd_CAM_OFF,
                               desc=self.cmd_CAM_OFF_help)
    def _handle_connect(self):
        self.mstepper = self.printer.lookup_object(
            'manual_stepper ' + self.stepper_name)
        if not self.mstepper.can_home:
            raise self.printer.config_error(
                "[%s]: manual_stepper %s needs an endstop_pin"
                % (self.name, self.stepper_name))
        if self.speed is None:
            self.speed = self.mstepper.velocity
        if self.accel is None:
            self.accel = self.mstepper.accel
    def _handle_motor_off(self, print_time=None):
        self._unhome()
    def _unhome(self):
        self.homed = False
        self.drive = 0
    # Low level helpers
    def _motor_enabled(self):
        se = self.printer.lookup_object('stepper_enable')
        return all(se.lookup_enable(s.get_name()).is_motor_enabled()
                   for s in self.mstepper.steppers)
    def _sensor(self):
        ms = self.mstepper
        ms.sync_print_time()
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.wait_moves()
        mcu_endstop = ms.rail.get_endstops()[0][0]
        return bool(mcu_endstop.query_endstop(toolhead.get_last_move_time()))
    def _edge(self, dist, white):
        # move forward until the sensor reads `white`; return the exact
        # trigger position (the stepper stops right after it)
        ms = self.mstepper
        ms.homing_accel = self.accel
        endstops = ms.rail.get_endstops()
        phoming = self.printer.lookup_object('homing')
        target = ms.commanded_pos + dist
        trig = phoming.manual_home(ms, endstops, [target, 0., 0., 0.],
                                   self.speed, True, white, True)
        ms.sync_print_time()
        return trig[0]
    def _move(self, pos):
        self.mstepper.do_move(pos, self.speed, self.accel)
    def _fail(self, msg):
        self._unhome()
        self.mstepper.do_enable(False)
        raise self.printer.command_error("CAM_HOME: " + msg)
    # Homing
    def _scan(self):
        # forward scan at the normal cam speed; edges as (trigger position,
        # white after the edge). Every complete stripe and gap is checked.
        gw, tol = self.gap_width, self.width_tolerance
        stripe = 1. - gw
        index = 2. - gw
        max_dist = 2. * self.positions + 2.
        start = self.mstepper.commanded_pos
        edges = []
        white = self._sensor()
        gaps = 0
        index_at = None
        while 1:
            if self.mstepper.commanded_pos - start > max_dist:
                self._fail("index stripe not found within two turns")
            try:
                pos = self._edge(index * 1.1 if white else gw * 3., not white)
            except self.printer.command_error as e:
                self._fail("no %s edge found (%s)"
                           % ("stripe->gap" if white else "gap->stripe", e))
            white = not white
            edges.append((pos, white))
            if len(edges) < 2:
                continue
            width = edges[-1][0] - edges[-2][0]
            if not white:
                # a stripe ended
                if abs(width - index) <= tol + 0.1:
                    if index_at is not None:
                        self._fail("second index stripe (%.3f positions)"
                                   % (width,))
                    index_at = len(edges) - 1
                elif abs(width - stripe) > tol:
                    self._fail("stripe of %.3f positions (expected %.2f, or"
                               " %.2f for the index)" % (width, stripe, index))
            else:
                # a gap ended
                if abs(width - gw) > tol:
                    self._fail("gap of %.3f positions (expected %.2f)"
                               % (width, gw))
                gaps += 1
            if index_at is not None and gaps >= self.min_gaps and white:
                return edges, index_at
    def _fit(self, edges, index_at):
        # Match every edge to the disc model. The index end edge starts gap 1
        # (model 1 + gap_start). Model edges: gap k starts at k + gap_start
        # and ends at k + gap_start + gap_width, there is no gap 0 (mod n).
        # Returns offset (measured - model, mean over all edges), largest
        # deviation from that offset, error text.
        n, gs, gw = self.positions, self.gap_start, self.gap_width
        ref = edges[index_at][0]
        offs = []
        for pos, white in edges:
            rel = pos - ref + 1.
            k = int(round(rel - (gw if white else 0.)))
            if k % n == 0:
                return None, None, ("edge at %.3f falls on the index stripe"
                                    % (pos,))
            model = k + gs + (gw if white else 0.)
            offs.append(pos - model)
        offset = sum(offs) / len(offs)
        resid = max(abs(o - offset) for o in offs)
        return offset, resid, None
    cmd_CAM_HOME_help = "Home the selector cam on its index stripe and go to"\
                        " drive 1"
    def _job_check(self, what):
        # a print job (p3_job) holds the path: only its own calls (inputs busy) may move the cam
        inp = self.printer.lookup_object('p3_inputs', None)
        if inp is not None and inp.lock and not inp.busy:
            raise self.printer.command_error("%s: %s" % (what, inp.lock))
    def cmd_CAM_HOME(self, gcmd):
        self._job_check('CAM_HOME')
        # the blade is homed right after the cam; both only with an empty path. CUTTER=0: the cam alone (it moves
        # no filament), the cutter stays as it is (clearing a full path: the blade must not move through it here)
        cutter = self.printer.lookup_object('p3_cutter', None)
        if not gcmd.get_int('CUTTER', 1, minval=0, maxval=1):
            cutter = None
        if cutter is not None:
            cutter.check_path('CAM_HOME')
        ms = self.mstepper
        self._unhome()
        ms.do_enable(True)
        ms.do_set_position(0.)
        edges, index_at = self._scan()
        offset, resid, err = self._fit(edges, index_at)
        if err is not None:
            self._fail(err)
        if resid > self.max_residual:
            self._fail("edges do not fit the disc (largest deviation %.3f"
                       " positions, limit %.3f)" % (resid, self.max_residual))
        # current position in drive coordinates, kept within one turn
        cur = ms.commanded_pos - offset
        n = self.positions
        wrapped = cur - n * math.floor(cur / n)
        ms.do_set_position(wrapped)
        self.position = wrapped
        self.homed = True
        self._select(1)
        widths = [edges[i + 1][0] - edges[i][0] for i in range(len(edges) - 1)]
        self.last_home = {'edges': len(edges), 'max_residual': resid,
                          'scan': edges[-1][0] - edges[0][0]}
        gcmd.respond_info(
            "CAM_HOME: homed at drive 1 (%d edges over %.2f positions, edge"
            " fit within %.3f positions)" % (len(edges), edges[-1][0]
                                             - edges[0][0], resid))
        logging.info("p3_cam: home edges %s widths %s offset %.4f resid %.4f",
                     ["%.3f/%d" % e for e in edges],
                     ["%.3f" % w for w in widths], offset, resid)
        if cutter is not None:
            fwd, back = cutter.home(what='CAM_HOME cutter')
            gcmd.respond_info("CAM_HOME: cutter homed (%.0f ms forward, %.0f ms back)"
                              % (fwd, back))
    # Drive selection
    def _select(self, drive):
        n = self.positions
        cur = self.mstepper.commanded_pos
        target = drive - 1
        # shortest way round: delta in [-n/2, n/2)
        delta = (target - cur + n / 2.) % n - n / 2.
        if abs(delta) > 1e-9:
            self._move(cur + delta)
        # keep the coordinate within one turn
        pos = cur + delta
        wrapped = pos - n * math.floor(pos / n + 1e-9)
        if abs(wrapped - pos) > 1e-9:
            self.mstepper.do_set_position(wrapped)
        self.position = wrapped
        self.drive = drive
        if not self._sensor():
            self._unhome()
            raise self.printer.command_error(
                "CAM_SELECT: sensor not on white at drive %d: cam position"
                " lost, run CAM_HOME" % (drive,))
        return delta
    cmd_CAM_SELECT_help = "Turn the cam the shortest way to a drive:"\
                          " CAM_SELECT DRIVE=<n>"
    def cmd_CAM_SELECT(self, gcmd):
        drive = gcmd.get_int('DRIVE', minval=1, maxval=self.drives)
        self._job_check('CAM_SELECT')
        if not self.homed or not self._motor_enabled():
            self._unhome()
            raise gcmd.error("CAM_SELECT: cam not homed, run CAM_HOME")
        delta = self._select(drive)
        gcmd.respond_info("CAM_SELECT: drive %d (%+.0f positions)"
                          % (drive, delta))
    cmd_CAM_OFF_help = "Switch the cam motor off (needs CAM_HOME afterwards)"
    def cmd_CAM_OFF(self, gcmd):
        self._job_check('CAM_OFF')
        self.mstepper.do_enable(False)
        self._unhome()
    def get_status(self, eventtime):
        return {'homed': self.homed, 'drive': self.drive,
                'position': self.position, 'last_home': self.last_home}

def load_config(config):
    return P3Cam(config)
