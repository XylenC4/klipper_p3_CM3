# Print jobs for the P3 filament splicer, driven by the printer (klipper_p3_host)
#
# The printer sends a splice plan (segments: input, length in printer filament mm) and its consumed
# filament length; the P3 produces the spliced string ahead of the printer and keeps its buffer full.
# The job runs in the background (reactor callback), so JOB_SYNC and the other commands are answered
# while a splice or a feed runs.
#
# Coordinates: along the string, mm from its tip (c), counted by the outgoing drive (p3_splice tracking:
# head = tip position past the home_1 trigger, joints move with it). The material at the blade has
# c = head - blade - kerf/2 (where a cut puts the joint). The nozzle sees c = n0 + a * E: E = printer
# plan position (filament consumed since the start of the print), a = string mm per printer mm (scale),
# n0 = string at the nozzle when the print starts (lead, e.g. purged while loading). Joint k (between
# segment k and k+1, cumulative plan length J_k) is cut at c = n0 + a * J_k.
#
# Buffer: never filled up while printing. Refilled up to buffer_max - full_margin whenever its level estimate
# (last buffer reference + drive mm - encoder mm) is refill_margin below that. Before a cut the level is kept
# splice_push below it: cut, align and the post-splice moves push the cut piece that far into the buffer
# (the printer may stand still meanwhile). The print's end: a last cut end_out mm past the plan (the part that
# sticks out after the print), the cut piece pushed out of the P3 only as far as the buffer has room.
# Calibration (calibration_sensor):
#   min (default): every calibration_interval mm of E the P3 stops feeding and lets the printer drain the
#     buffer down to buffer_min; the moment it presses is a reference point (printer E, head), taken with
#     the drives standing still (retractions only move the loop, they do not shift a drive-counted edge).
#     Only when no splice comes soon: the string up to the next cut must cover a full refill at the
#     printer's current rate plus calibration_clearance, so the buffer is full again before the cut (an
#     empty buffer at a splice stalls the print). Checked again while draining; otherwise skipped.
#   max: every rising buffer_max edge during a refill is a reference point.
#   Forced (calibration_force_interval): at the latest every 3000 mm of E a buffer_min reference also when the
#     segments are too short for the normal one: the refill before the next cut only goes up to
#     calibration_force_level, the printer slowed to calibration_force_rate meanwhile; the splice then runs on
#     the low buffer with the printer slowed or paused as after any splice.
# The scale (the slope) comes from a straight-line fit over the reference points (with the encoder track: those
# of the last fit_ref_span mm of E). The joints follow that line, not n0 + a * J from the start: the scale drifts
# along a spool (0.911 -> 0.918 over 22 m on the real machine).
# Encoder track (encoder_track): the outlet encoder counts the string the printer takes, in its own mm. Every
# buffer_min reference measures the drive mm per encoder mm (encoder_scale) against an earlier one: the buffer
# level is the same at both, so what the drive fed went out through the encoder. That scale corrects the buffer
# level estimate (a drifting encoder does not drain or overfill the buffer between references), and turns the
# encoder into a point for the fit every encoder_ref_interval mm of E. The track only gives the line's offset
# (where the string is now, the drift since the last reference), never its slope: an encoder that slips more
# or less than when its scale was measured (retractions) costs its error times the distance to the next
# reference, not a tilted line metres ahead.
#
# Commands (all answer at once, the work runs in the background):
#   JOB_ADD_SEGMENTS SEGMENTS=<in>:<len>[,<in>:<len>...] [LAST=0|1]   (before or during the job)
#   JOB_SPLICE_OFFSET [ADD=<mm>] [SET=<mm>] [DEFAULT=1]: the splice offset for the NEXT print (screen: Menu > Splice
#     offset), kept in p3_splice_offset.json next to printer.cfg (no restart); the printer host plans the next print
#     with it (DEFAULT=1: its own splice_offset from moonraker.conf again). The running print keeps its plan.
#   JOB_START [MATERIALS=<in>:<name>,...] [LEAD=0] [SCALE=<a>] [LOAD_OUT=<mm>] [END_OUT=<mm>] [NAME=<id>]
#   JOB_LOADED [NOZZLE=<c>] | [PATH=<encoder to nozzle mm>]   tip loaded, the print starts at E=0
#   JOB_SYNC E=<consumed mm>                                  printer plan position (also the heartbeat)
#   JOB_FEED LENGTH=<mm>                                      while loading: push the tip further out
#   JOB_SHIFT E=<mm>                                          the printer extruded this much outside the plan
#                                                             (macros): joints not cut yet move by it
#   JOB_PAUSE / JOB_RESUME                                    hold / allow feeding and splicing
#   JOB_END                                                   print over: stop producing
#   JOB_UNLOAD [FORCE=0]                                      retract the string, park the input
#   JOB_ABORT                                                 stop now (heater off), string stays
#   JOB_RESET                                                 path cleared by hand: unlock
#   JOB_SPLICE_SETTINGS FROM=<material> TO=<material> [HEAT] [COMPRESSION] [COOLING]
#   JOB_STATUS
#   JOB_SWAP INPUT=<n> [ACTION=start|eject|skip|load|use]            filament exchange while printing (below)
#   JOB_PREP PERCENT=<0..100> [FILE=<name>]                         the host's file pre-processing (screen)
#
# Filament exchange while printing (status swap; the printer host pauses the print while it runs):
#   runout: the presence switch (rod_n) of the input that feeds goes free for runout_delay s; manual: a press on an
#   input's button in the screen's input bar (or JOB_SWAP INPUT=n); missing: the next splice needs an input without
#   filament. The input that feeds is cut where its string is (the buffer first makes room for the splice's push,
#   the printer keeps printing meanwhile; never closer than min_segment to the last joint) and parked; feeding stops
#   at once. runout: waits for the user (the input's button or JOB_SWAP ACTION=eject), then the rest is driven back
#   out of the input (until its presence switch has seen it and is free again; failed: press again to retry, or
#   ACTION=skip when it was taken out by hand); manual: ejected at once. Then the new filament: inserted, the
#   input's button (ACTION=load) loads it (homing), it is spliced onto the string (same material) and the print
#   goes on. An input that does not feed is only ejected (no cut); its new filament is homed at its next splice
#   (the path is in use). STOP stops the job as before; during a print the input buttons do not stop it.
#   Another filament instead: while the exchange waits (eject / load), another input's button (or JOB_SWAP
#   INPUT=<other> ACTION=use) gives that input every piece of the exchanged one from now on (subst, also in
#   JOB_ADD_SEGMENTS sent later); after a cut it is homed and spliced on, else nothing moves. Neighbouring pieces of
#   the same input merge. The rest of the old filament stays in its input.
#   Inputs the plan still needs that do not feed (parked) are watched too: switch free for runout_delay s, or free at
#   any moment of a splice (the cut input's park pulls a rest that ended at the switch-over back over its switch) =
#   runout, exchanged (no cut) right after the splice.
#   In the preparation (before the printer has loaded; it waits in SPLICER_PRINT_START) the spools are watched too:
#   the same exchange without a printer to pause. The tip is free there: the cut piece's push moves it on, so close
#   to the load position the string goes back first (as far as the last joint allows), then the buffer is filled
#   again. Once the tip waits at the load position (the printer may be taking it in) it never goes back: the
#   exchange waits until the extruder holds the filament and makes room through the loading moves.
#   Ran out right at the start (on the way to home_1, or the string not yet in the outgoing drive): no cut, the
#   whole string goes back out of the input, the new filament (or another input chosen) is loaded to home_1 and
#   the preparation starts over. A feed of the preparation stopped by a runout is no encoder / buffer failure.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, random, math, re, os, json
from . import p3_inputs

ACTIVE = ('preparing', 'loading', 'running', 'paused', 'ending')
LOCKED = ACTIVE + ('ended', 'aborted', 'error', 'unloading')

OFFSET_MAX = 50.                # mm: largest splice offset JOB_SPLICE_OFFSET takes

# exchange stages that wait for the user: another input's button chooses it in place of the exchanged one
SWAP_CHOOSE = ('eject_wait', 'eject_failed', 'load_wait')

class P3Job:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.name = config.get_name()
        self.scale_default = config.getfloat('scale', 1.0, minval=0.7, maxval=1.3)
        self.max_scale_dev = config.getfloat('max_scale_deviation', 0.2, above=0., maxval=0.3)
        # how sure the start scale is (a fitted one from an earlier job: ~0.002) and how exact one buffer
        # reference is (mm): the fit pulls towards the start scale until the references span enough E
        self.scale_sigma_default = config.getfloat('scale_sigma', 0.02, above=0.)
        self.ref_sigma = config.getfloat('reference_sigma', 0.5, above=0.)
        # encoder track: between the buffer_min references the outlet encoder follows the string (a point every
        # encoder_ref_interval mm of E: the joints' line offset, see _fit). It counts in its own mm: every
        # buffer_min reference measures the drive mm per encoder mm (encoder_scale) against the one before (same
        # buffer level at both: what the drive fed went out through the encoder); the buffer level estimate uses
        # it too, so a drifting encoder does not drain or overfill the buffer between references
        self.track_on = config.getboolean('encoder_track', True)
        self.enc_ref_interval = config.getfloat('encoder_ref_interval', 100., above=10.)
        self.enc_k_default = config.getfloat('encoder_scale', 1.0, minval=0.8, maxval=1.2)
        self.enc_k_span = config.getfloat('encoder_scale_span', 500., above=0.)
        self.enc_k_dev = config.getfloat('encoder_scale_deviation', 0.05, above=0., maxval=0.2)
        # forced buffer_min reference: at the latest calibration_force_interval mm of E after the last one (0: off),
        # also when the segments are too short for the normal one; the printer may then take only
        # calibration_force_rate string mm/s while the buffer refills (at least a quarter of its recent peak: the host
        # slows it to min_factor at most), so the buffer is full again before the next cut
        self.cal_force_interval = config.getfloat('calibration_force_interval', 3000., minval=0.)
        self.cal_force_rate = config.getfloat('calibration_force_rate', 1., above=0.)
        self.cal_force_clearance = config.getfloat('calibration_force_clearance', 15., minval=0.)
        self.cal_force_level = config.getfloat('calibration_force_level', 50., above=0.)
        # speeds: FEED_TEST on the unit 2026-12-17 found no slip from 3 to 60 mm/s both ways (both drives)
        self.feed_speed = config.getfloat('feed_speed', 30., above=0.)
        self.refill_speed = config.getfloat('refill_speed', 80., above=0.)
        self.unload_speed = config.getfloat('unload_speed', 30., above=0., maxval=60.)
        # tip to the encoder: stops on the encoder and runs on past it; what the loop takes meanwhile does not
        # reach the wheel, so the measured tip_at_encoder depends on this speed (kept at 15: splice_offset was
        # calibrated with it)
        self.encoder_speed = config.getfloat('encoder_speed', 15., above=0.)
        # loading wizard 'tip back': stops on the encoder, runs on ~0.8 s x speed past it
        self.tip_back_speed = config.getfloat('tip_back_speed', 15., above=0.)
        # pushing the tip to the extruder: the last load_check_length mm before the stop slowly (load_check_speed),
        # the encoder has to count what the drives push out within load_hysteresis mm; if not, old filament blocks
        # the path: the P3 waits until the user unloaded it and plugged the tube back in (JOB_LOAD_CONTINUE)
        self.load_check_length = config.getfloat('load_check_length', 150., minval=0.)
        self.load_check_speed = config.getfloat('load_check_speed', 10., above=0.)
        self.load_hysteresis = config.getfloat('load_hysteresis', 5., above=0.)
        self.refill_margin = config.getfloat('refill_margin', 20., above=2.)
        # cut-off without room: how long the P3 waits for JOB_PUSH_OUT (tube unclamped), the extra push past the gear
        self.unclamp_timeout = config.getfloat('unclamp_timeout', 1800., above=0.)
        self.push_out_extra = config.getfloat('push_out_extra', 10., minval=0.)
        # JOB_CLEAR_PATH CUT=0: the most the input's filament is pulled back until home_1 is free
        self.clear_max = config.getfloat('clear_max', 1500., above=0.)
        self.max_to_encoder = config.getfloat('max_to_encoder', 1400., above=0.)
        self.max_fill = config.getfloat('max_fill', 400., above=0.)
        self.buffer_capacity = config.getfloat('buffer_capacity', 250., above=0.)
        # plan end (complete plan, no joint left): the buffer holds only what the rest of the print needs plus
        # this (less left over when the P3 cuts off)
        self.end_reserve = config.getfloat('end_reserve', 40., minval=0.)
        # while loading (gripped) the buffer is kept load_reserve below buffer_max, both ways (the P3 takes
        # back what the extruder's back buttons push into it)
        self.load_reserve = config.getfloat('load_reserve', 30., minval=0.)
        # printing: refill target full_margin below buffer_max (the max sensor only as a stop; calibration_sensor
        # max needs its edges and refills up to it); the string past the plan end that the last cut leaves
        self.full_margin = config.getfloat('full_margin', 10., minval=0.)
        self.end_out = config.getfloat('end_out', 100., minval=0.)
        # the last approach mm of a refill fill the buffer at approach_speed (feed = that + the printer's rate):
        # the drive queues ~0.7 s ahead, so the buffer fills on past the buffer_max sensor by fill speed x 0.7 s
        # (15 mm/s: ~12 mm, 80 mm/s: ~70 mm, beyond full): approach scaled with refill_speed
        self.approach = config.getfloat('approach', 90., minval=0.)
        self.approach_speed = config.getfloat('approach_speed', 4., above=0.)
        self.load_out = config.getfloat('load_out', 100., minval=0.)
        # loading: a splice that would push the free tip past the extruder gears (its push + hold_margin, for the
        # compression) waits until the extruder holds the tip; then the string goes back to the cut position, the
        # buffer not below back_min; the encoder may move back_slip with it (more: the extruder does not hold)
        self.hold_margin = config.getfloat('hold_margin', 5., minval=0.)
        self.back_min = config.getfloat('back_min', 5., minval=0.)
        self.back_slip = config.getfloat('back_slip', 5., above=0.)
        # colour piece after the first one: while the next joint is spliced (stopped), the one before sits at
        # splice_at + piece and must already be past the outgoing gear, never stopped in its nip. min_segment below
        # outgoing_gear - splice_at + gear_clearance is raised to that (status capabilities: min_segment_raised)
        self.min_segment = self.min_segment_cfg = config.getfloat('min_segment', 80., above=0.)
        self.gear_clearance = config.getfloat('gear_clearance', 2.3, minval=0.)
        # feed check: over feed_check_window mm of printer E the filament at the encoder must move at least
        # feed_check_ratio of what the printer took (an extruder slipping on a bad splice, a jam), else status
        # feed_stall (the printer host pauses the print). Only while string passes the encoder: loaded, and after
        # the last cut until the tail is expected at the encoder (plan E of the tail - the printer's PATH encoder ->
        # nozzle, less feed_check_window; without PATH: until the last cut). 0: off
        self.feed_window = config.getfloat('feed_check_window', 50., minval=0.)
        self.feed_ratio = config.getfloat('feed_check_ratio', 0.5, minval=0., maxval=1.)
        self.lookahead_warn = config.getfloat('lookahead_warning', 300., minval=0.)
        self.splice_time_default = config.getfloat('splice_time', 40., above=0.)
        self.sync_timeout = config.getfloat('sync_timeout', 10., above=0.)
        self.fit_min_events = config.getint('fit_min_events', 3, minval=2)
        self.fit_window = config.getint('fit_window', 20, minval=3)
        # with the encoder track: the slope from the buffer references of the last fit_ref_span mm of E, the offset
        # from the last encoder_offset_points track points
        self.fit_ref_span = config.getfloat('fit_ref_span', 6000., above=100.)
        self.track_offset_n = config.getint('encoder_offset_points', 5, minval=1)
        self.fit_min_span = config.getfloat('fit_min_span', 150., above=0.)
        # two references already give the scale when they are this far apart (+-0.5 mm each over 500 mm:
        # +-0.15 %); with short segments a third one can take half the print (calibrations wait for a gap)
        self.fit_two_span = config.getfloat('fit_two_span', 500., above=0.)
        self.outlier = config.getfloat('outlier', 5., above=0.)
        # speed of the printer (status rate_limit, string mm/s; the host sets the speed factor): while the P3 splices the
        # buffer may go down to buffer_min + buffer_threshold, not further; nothing is slowed down before the cut until
        # slow_lead s ahead (the printer reacts late: moves already planned). Buffer calibration: calibration_rate from
        # shortly before buffer_min on, full speed until then
        self.buffer_threshold = config.getfloat('buffer_threshold', 5., minval=0.)
        self.slow_lead = config.getfloat('slow_lead', 4., minval=0.)
        self.cal_rate = config.getfloat('calibration_rate', 1.5, above=0.)
        self.cal_sensor = config.getchoice('calibration_sensor', {'min': 'min', 'max': 'max'}, 'min')
        self.cal_interval = config.getfloat('calibration_interval', 300., above=0.)
        self.cal_clearance = config.getfloat('calibration_clearance', 100., minval=0.)
        self.cal_rate_limit = config.getfloat('calibration_rate_limit', 0.6, above=0., below=1.)
        self.cal_timeout = config.getfloat('calibration_timeout', 300., above=0.)
        self.cal_rate_window = config.getfloat('calibration_rate_window', 60., above=0.)
        self.unload_extra = config.getfloat('unload_extra', 300., minval=0.)
        # filament exchange while printing: the feeding input's presence switch free this long = runout (swap_on_runout
        # False: no automatic exchange); ejecting the rest drives back at most swap_eject_max mm
        self.runout_on = config.getboolean('swap_on_runout', True)
        self.runout_delay = config.getfloat('runout_delay', 1., minval=0.)
        self.switch_free_at = None              # (input, time) of the feeding input's last free switch reading
        self.swap_eject_max = config.getfloat('swap_eject_max', 800., above=0.)
        self.swap_eject_clear = config.getfloat('swap_eject_clear', 10., minval=0.)
        # while printing (the printer prints on slowly meanwhile): the rest is driven out right after the cut, the new
        # filament loads once its switch has seen it swap_auto_delay s (a press does it at once); 0: presses only
        self.swap_auto = config.getboolean('swap_auto', True)
        self.swap_auto_delay = config.getfloat('swap_auto_delay', 2., minval=0.)
        self.swap_clearance = config.getfloat('swap_clearance', 8., minval=0.)
        box = config.getintlist('touch_stop_box', (570, 308, 776, 376), count=4)
        self.stop_box = tuple(box)
        self.bar_top = config.getint('touch_bar_top', 384)
        # splice settings per material pair (algorithm offsets heat / compression / cooling)
        self.pairs = {}
        for opt in config.get_prefix_options('pair_'):
            vals = config.getfloatlist(opt, count=3)
            self.pairs[opt[len('pair_'):]] = tuple(vals)
        self.inp = self.sp = self.cutter = self.usage = None
        # screen wizard -> printer host: [id, action, {param: value}], answered with JOB_REQUEST_DONE; the
        # session token changes with every start of this side (the host keeps the ids it handled per session)
        self.requests = []
        self.req_seq = 0
        self.req_msg = ''
        self.req_session = '%08x' % (random.getrandbits(32),)
        self.host_info = {}             # the printer host's nozzle data (JOB_HOST), for the screen
        self.host_seen = None
        self.prep_info = None           # the printer host's pre-processing of a print file (JOB_PREP), for the screen
        self.match_ask = None           # the printer host asks: automatic exchange with these inputs (JOB_MATCH_ASK)
        self.spares = []                # inputs (0-based) loaded as stand-ins for an automatic exchange (JOB_START)
        # splice offset for the next print (None: the printer host's own from moonraker.conf), and the running job's
        try:
            cfg_file = self.printer.get_start_args()['config_file']
        except (AttributeError, KeyError):
            cfg_file = None                 # (simulation: kept in memory only)
        self.offset_file = (None if cfg_file is None else
                            os.path.join(os.path.dirname(os.path.abspath(cfg_file)), 'p3_splice_offset.json'))
        self.offset_next = self._offset_load()
        self.job_offset = None
        self.segments = []              # [[input (0-based), length E]]
        self.plan_complete = False
        self.scale_review = None        # scale fitted by the last job, not saved yet: the screen asks to save / discard
        self._reset_job()
        self.printer.register_event_handler('klippy:connect', self._connect)
        self.printer.register_event_handler('klippy:ready', self._ready)
        self.printer.register_event_handler('p3_touch:event', self._touch)
        self.timer = self.reactor.register_timer(self._monitor)
        gcode = self.printer.lookup_object('gcode')
        for cmd in ('JOB_ADD_SEGMENTS', 'JOB_START', 'JOB_LOADED', 'JOB_SYNC', 'JOB_REF', 'JOB_FEED', 'JOB_REQUEST',
                    'JOB_REQUEST_DONE', 'JOB_HOST', 'JOB_CAL', 'JOB_CUTOFF', 'JOB_SHIFT', 'JOB_PAUSE', 'JOB_RESUME',
                    'JOB_END', 'JOB_UNLOAD', 'JOB_ABORT', 'JOB_RESET', 'JOB_SPLICE_SETTINGS', 'JOB_STATUS',
                    'JOB_PUSH_OUT', 'JOB_CLEAR_PATH', 'JOB_SCALE_SAVE', 'JOB_SCALE_DISCARD', 'JOB_LOAD_CONTINUE',
                    'JOB_SPLICE_OFFSET', 'JOB_SWAP', 'JOB_PREP', 'JOB_MATCH_ASK'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd), desc=getattr(self, 'cmd_%s_help' % cmd))
    def _offset_load(self):
        if self.offset_file is None:
            return None
        try:
            with open(self.offset_file) as f:
                v = json.load(f).get('splice_offset')
            return None if v is None else round(float(v), 1)
        except (OSError, ValueError, TypeError, AttributeError):
            return None
    def _offset_save(self):
        if self.offset_file is None:
            return
        tmp = self.offset_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump({'splice_offset': self.offset_next}, f)
        os.replace(tmp, self.offset_file)
    cmd_JOB_SPLICE_OFFSET_help = ("Splice offset for the next print (the running one keeps its plan): JOB_SPLICE_OFFSET"
                                  " [ADD=<mm>] [SET=<mm>] [DEFAULT=1]")
    def cmd_JOB_SPLICE_OFFSET(self, gcmd):
        host = self.host_info.get('offset')
        if gcmd.get_int('DEFAULT', 0):
            v = None
        else:
            v = gcmd.get_float('SET', None)
            if v is None:
                base = self.offset_next if self.offset_next is not None else (host or 0.)
                v = base + gcmd.get_float('ADD', 0.)
            if abs(v) > OFFSET_MAX + 1e-9:
                raise gcmd.error("JOB_SPLICE_OFFSET: %.1f mm, at most +-%.0f" % (v, OFFSET_MAX))
            v = round(v, 1) + 0.               # (no -0.0)
        old = self.offset_next
        self.offset_next = v
        try:
            self._offset_save()
        except OSError as e:
            self.offset_next = old
            raise gcmd.error("JOB_SPLICE_OFFSET: cannot save %s: %s" % (self.offset_file, e))
        gcmd.respond_info("JOB: splice offset for the next print %s" % (
            '%+.1f mm' % v if v is not None else "the printer's own (%s)"
            % ('%+.1f mm' % host if host is not None else 'moonraker.conf'),))
    def _connect(self):
        self.inp = self.printer.lookup_object('p3_inputs')
        self.sp = self.printer.lookup_object('p3_splice')
        self.cutter = self.printer.lookup_object('p3_cutter')
        self.usage = self.printer.lookup_object('p3_usage', None)
        self.inp.job_touch = self._job_touch
        gear_min = self.sp.outgoing_gear - self.sp.splice_at + self.gear_clearance
        self.min_segment = max(self.min_segment_cfg, gear_min)
        if self.min_segment > self.min_segment_cfg:
            logging.warning("p3_job: min_segment %.1f raised to %.1f: the joint before would stop in the outgoing gear"
                            " (splice_at %.1f, outgoing_gear %.1f, gear_clearance %.1f)", self.min_segment_cfg,
                            self.min_segment, self.sp.splice_at, self.sp.outgoing_gear, self.gear_clearance)
    def _ready(self):
        self.reactor.update_timer(self.timer, self.reactor.NOW)
    def _reset_job(self):
        self.state = 'idle'
        self.step = ''
        self.message = ''
        self.error = ''
        self.warnings = {}
        self.job_name = ''
        self.materials = {}
        self.lead = 0.
        self.scale = self.scale_default
        self.scale0 = self.scale_default
        self.scale_sigma = self.scale_sigma_default
        self.n0 = 0.
        self.loaded = False
        self.joints_made = 0            # joints cut and spliced
        self.joint_c = []               # actual string coordinate of every joint made
        self.cur = None                 # input running through the blade
        self.paused = False
        self.end_request = False
        self.splice_head0 = None        # drive head when the current splice started (its push progress)
        self.end_cut = None             # None | 'push' (last cut made, piece leaving the P3) | 'done'
        self.feed_samples = []          # feed check: [(E, encoder raw mm)] over the last feed_check_window of E
        self.feed_stall = None          # the last one: {'n', 'e', 'printer', 'moved', 'ratio'}
        self.feed_stall_n = 0
        self.last_cut_c = None          # string coordinate of the tail the last cut made
        self.push_ok = False            # JOB_PUSH_OUT: the tube is unclamped, push the cut piece out completely
        self.end_left = 0.              # mm the cut piece still has to move to leave the outgoing gear
        self.end_trig = None            # the input's home_1 trigger after the last cut (parked once clear)
        self.task_running = False
        self.ref = None                 # buffer level reference {'level', 'head', 'enc'}
        self.events = []                # buffer references [{'id', 't', 'e', 'f', 'used', 'kind', 'exact'}]
        self.ref_seq = 0                # reference ids (JOB_REF)
        self.calibrating = False        # a buffer_min calibration runs (drain, then refill to buffer_max)
        self.cal_last_e = None          # E of the last buffer_min reference
        self.cal_retry_e = None         # after a cancelled one: not before this E
        self.cal_skipped = ''           # why the due calibration waits
        self.cal_count = 0
        self.min_since = None           # buffer_min pressed since (monitor)
        self.fit = None
        # string between the nozzle and the drive head at a buffer reference (fit line b - n0, taken at the first
        # fit): the joint targets follow the fitted line itself, so a scale that drifts along the print (filament
        # diameter, gear bite) is followed where the print is, not applied to the whole plan from the start
        self.fit_d = None
        self.fit_d_id = None            # the buffer reference it was taken from (again when its exact E comes)
        self.fit_line = None            # (a, b) of the last accepted fit
        self.enc_k = self.enc_k_default # drive mm per encoder mm (encoder track, buffer level)
        self.enc_k_n = 0                # buffer_min reference pairs it was measured from
        self.track_e = None             # E of the last encoder track point
        self.cal_forced = False         # the running buffer_min calibration is a forced one
        self.force_refill = False       # after a forced reference: the printer slow until the buffer is refilled
        self.cal_force_count = 0
        self.syncs = []                 # [(monotonic, E)]
        self.last_e = None
        self.enc_track = []             # [[E, encoder]] (every >= 10 mm of E)
        self.enc_samples = []           # [(monotonic, encoder)] for the drain rate
        self.rate = 0.
        self.starved = False
        self.splice_times = []
        self.splice_started = None
        self.splice_marks = []          # last splices: s from the start to (piece cut, post-splice moves, end)
        self.feed_run = None            # (start, mm, mm/s) of the feed that runs now
        self.splice_cut_at = None       # this splice: the piece is cut, its push runs
        self.slow_for = None            # latch: slowed down for the cut of this joint
        self.cal_draining = self.cal_slow = False
        self.splices = 0
        self.tip_at_encoder = None
        self.enc_zeroed = False         # the encoder is zeroed once, before the tip reaches it
        self.fill_start = None
        self.push_speed = None          # loading: speed of that push (None: feed_speed)
        self.push_extra = 0.            # loading: mm still to push (> 0) or to retract (< 0)
        self.cut_hold = False           # loading: the next cut waits until the extruder holds the tip (_must_hold)
        self.cut_gate = False           # back at the cut position: splice once the buffer has room for its push
        self.gripped = False            # loading: the printer's extruder holds the tip (refill from now on)
        self.load_out_job = self.load_out
        self.end_out_job = self.end_out
        self.unclamped = False          # the user confirmed the tube as unclamped (JOB_PUSH_OUT)
        self.stored_cal = None
        self.ext_cal = None             # extruder calibration measured by the printer host (JOB_CAL)
        self.load_blocked = None        # the tip push did not come out of the P3: message, waiting for the user
        self.cal_expect = None          # calibration: where the colour change is expected (JOB_CAL EXPECT=)
        self.cal_run = None             # calibration: what the scale step needs, the lengths saved (JOB_CAL SCALE_MAX=)
        self.cal_hotend = None          # calibration: suggested length extruder -> nozzle
        self.shift = 0.
        self.swap = None                # filament exchange running: {'n', 'input', 'reason', 'cut', 'stage', ...}
        self.swap_n = 0                 # exchanges requested in this job
        self.swap_done = 0              # n of the last one finished
        self.swap_c = []                # string coordinate of the joints the exchanges made
        self.swap_feeding = False       # the exchange's own feed (not stopped by it)
        self.runout_since = None        # the feeding input's presence switch free since
        self.runout_idle = {}           # inputs needed later in the plan (not feeding): switch free since
        self.seen_detected = set()      # inputs whose presence switch saw filament during this job
        self.runout_latched = set()     # inputs whose switch went free during a splice (the park covers it again)
        self.subst = {}                 # input -> the input that takes its pieces from now on (exchange: "use")
    # stop request from the screen while the job moves something; during a print the input bar exchanges filament
    def _touch(self, ev):
        if self.state not in ACTIVE + ('unloading',) or ev.get('type') != 'press':
            return
        x, y = ev['x'], ev['y']
        b = self.stop_box
        if b[0] <= x <= b[2] and b[1] <= y <= b[3]:
            self.inp.stop_request = True
        elif y >= self.bar_top and not self._swap_touchable() and not (self.swap is not None and self._prep_watch()):
            self.inp.stop_request = True
    def _swap_touchable(self):
        return (self.state in ('running', 'paused') and self.loaded and self.end_cut is None and not self.end_request
                and self.task_running)
    def _prep_watch(self):
        # the preparation (before the printer has loaded): spools are watched too, an exchange runs without a
        # printer to pause (it waits in SPLICER_PRINT_START / loads)
        return (self.state in ('preparing', 'loading') and not self.loaded and self.cur is not None
                and self.end_cut is None and not self.end_request and self.task_running)
    def _runout_watch(self):
        return self._swap_touchable() or self._prep_watch()
    def _job_touch(self, i):
        # (p3_inputs: a press on input i's button) True: the job used it. In the preparation only for an exchange
        # that runs (none is started by a press there)
        if not self._swap_touchable() and not (self.swap is not None and self._prep_watch()):
            return False
        if self.swap is None:
            self._swap_request(i, 'manual')
        elif self.swap['input'] == i:
            self.swap['action'] = 'press'
        elif self.swap['stage'] in SWAP_CHOOSE:
            # another input while the exchange waits: its filament takes the exchanged input's pieces from now on
            self.swap['use'] = i
            self.swap['action'] = 'use'
        return True
    # geometry
    def _geo(self, name, default):
        return self.sp._geometry(name, default)
    def _blade_c(self):
        sp = self.sp
        return sp.head - self._geo('cutter_blade', -20.6) - sp.kerf / 2.
    def _fill_target(self):
        # printing: the level the refill aims at (never the full buffer)
        if self.cal_sensor == 'max':
            return self._buf_max()
        return self._buf_max() - self.full_margin
    def _splice_limit(self, level, t, pushed, reserve=None):
        # string mm/s the printer may take so that the buffer stays above buffer_min + buffer_threshold through a
        # splice: t s after its start, pushed mm of it in the buffer. The buffer is lowest just before each push (the
        # cut piece, the post-splice moves) and at the end, until the refill runs
        sp = self.sp
        if self.splice_marks:
            cut, moves, end = (max(m[k] for m in self.splice_marks) for k in range(3))
        else:
            end = self.splice_time_default; cut, moves = 10., end - 14.
        floor = self._buf_min() + (self.buffer_threshold if reserve is None else reserve)
        piece = max(0., sp.splice_at - self._geo('cutter_blade', -20.6) - sp.kerf / 2.)
        step = sp.status.get('step', '') if self.splice_started is not None else ''
        points = [(end + 1.5, self._splice_push())]
        if step not in ('moves', 'cool'):
            points.append((moves, piece))
            if self.splice_started is None or self.splice_cut_at is None:
                points.append((cut, 0.))
        return max(0., min((level + max(0., push - pushed) - floor) / max(2., at - t) for at, push in points))
    def _rate_pause(self, now):
        # the buffer is about to run empty in a splice: the printer has to wait
        return (self.loaded and self.state == 'running' and self.ref is not None and self.splice_started is not None
                and self._splice_limit(self._level(), now - self.splice_started, self.sp.head - self.splice_head0,
                                       0.3 * self.buffer_threshold) < 0.3)
    def _rate_limit(self, now):
        # None: no limit (a value above what the printer takes: none either)
        if not self.loaded or self.state != 'running' or self.ref is None:
            return None
        level = self._level()
        if self.splice_started is not None:
            self.force_refill = False
            return self._splice_limit(level, now - self.splice_started, self.sp.head - self.splice_head0)
        if self.force_refill:
            # after a forced buffer_min reference: slow until the buffer is back at its fill level before the cut
            if level >= self._fill_target() - self._splice_push() - self.refill_margin:
                self.force_refill = False
            else:
                return self._force_rate()
        lead = self.slow_lead * max(self._cal_rate(), 1.)      # (its recent peak: after a slow splice the rate rises)
        if self.cal_draining:
            if level <= self._buf_min() + self.buffer_threshold + lead:
                self.cal_slow = True
            return self.cal_rate if self.cal_slow else None
        if self.feed_run is not None:
            # refill: not faster than it fills while the buffer is low (the drive counts a move only once it is done)
            t0, dist, v = self.feed_run
            level += min(dist, v * max(0., now - t0 - 0.7))
            lim = 0.9 * v + (level - self._buf_min() - self.buffer_threshold) / 10.
            nj = self._next_joint()
            if nj is not None:
                # this feed ends at the next cut: the level the splice starts with has to be there then
                rest = max(0., dist - v * max(0., now - t0 - 0.7))
                R = nj[0] - self._blade_c()
                if R - dist < self.refill_margin:
                    at_cut = self._fill_target() - self._splice_push()
                    lim = min(lim, (level + rest + max(0., R - dist) - at_cut) / max(1., rest / v))
            return max(0.5, lim)
        nj = self._next_joint()
        if nj is None or self.end_cut is not None:
            return None
        # waiting for room before the cut: the printer empties the buffer at full speed, slower only just before it
        at_cut = self._fill_target() - self._splice_push()
        R = max(0., nj[0] - self._blade_c())
        if R > self._fill_target() - level + 0.5:
            return None                                 # refills first
        if level + R - at_cut <= lead:
            self.slow_for = self.joints_made
        if self.slow_for == self.joints_made:
            return self._splice_limit(at_cut, 0., 0.)
        # (small refills meanwhile: the buffer may be low already)
        return max(0.5, (level - self._buf_min() - self.buffer_threshold) / 1.5)
    def _splice_push(self):
        # how far a splice pushes the cut piece into the buffer: align (tail -> splice_at) + the post-splice moves
        sp = self.sp
        tail = self._geo('cutter_blade', -20.6) + sp.kerf / 2.
        return max(0., sp.splice_at - tail) + sum(d * f for _, d, f in sp.moves)
    def _cut_reserve(self, last=False):
        # room the cut needs: a splice pushes splice_push; the last cut only home_1 clear (the input parks), the
        # rest of its piece goes out as the printer makes room
        if not last:
            return self._splice_push()
        return max(0., -(self._geo('cutter_blade', -20.6) + self.sp.kerf / 2.)) + 5.
    def _end_cut_c(self):
        # string coordinate of the last cut: end_out past the plan end (None: plan open, joints left, done)
        if (not self.plan_complete or self.end_cut is not None or self.end_out_job <= 0.
                or self.joints_made < len(self._joint_targets())):
            return None
        return self._target_c(self._plan_total()) + self.end_out_job
    def _buf_max(self):
        return self._geo('buffer_max_on', 114.)
    def _buf_min(self):
        return self._geo('buffer_min_on', 0.)
    # plan
    def _joint_targets(self):
        # [(J_k, input after the joint)] for every joint the known plan has
        out, J = [], 0.
        for k in range(len(self.segments) - 1):
            J += self.segments[k][1]
            out.append((J, self.segments[k + 1][0]))
        return out
    def _plan_total(self):
        return sum(s[1] for s in self.segments)
    def _target_c(self, J):
        if self.fit_line is not None and self.fit_d is not None:
            a, b = self.fit_line
            return a * J + b - self.fit_d
        return self.n0 + self.scale * J
    def _next_joint(self):
        # target from the absolute plan position: a scale change moves it by the whole error so far (no material
        # added, the not yet cut segment gets longer/shorter). Never closer than min_segment to the last joint (a
        # big drop could put the target behind the blade): that joint comes late, the next ones take the rest
        # (each again at least min_segment) until the joints are back on their targets
        t = self._joint_targets()
        if self.joints_made < len(t):
            J, nxt = t[self.joints_made]
            c = self._target_c(J)
            if self.joint_c:
                c = max(c, self.joint_c[-1] + self.min_segment)
            return c, nxt, J
    def _parse_segments(self, text, n_inputs):
        segs = []
        for part in text.split(','):
            part = part.strip()
            if not part:
                continue
            m = re.match(r'^(\d+):([0-9.]+)$', part)
            if not m:
                raise self.printer.command_error("JOB_ADD_SEGMENTS: bad segment '%s' (input:length)" % (part,))
            i, length = int(m.group(1)), float(m.group(2))
            if not 1 <= i <= n_inputs:
                raise self.printer.command_error("JOB_ADD_SEGMENTS: input %d not available (1..%d)"
                                                 % (i, n_inputs))
            if length <= 0.:
                raise self.printer.command_error("JOB_ADD_SEGMENTS: length must be > 0")
            segs.append([i - 1, length])
        return segs
    def _check_plan(self, first=True):
        # first joint: the first segment's material from the tip must reach past the outgoing gear when it is
        # cut (the gear holds the piece); later segments: min_segment between joints
        t = self._joint_targets()
        first_min = self._first_min()
        prev = None
        for k, (J, nxt) in enumerate(t):
            c = self._target_c(J)
            if prev is None:
                if first and c < first_min:
                    return ("first segment too short: %.0f mm of string, at least %.0f (add LEAD or purge)"
                            % (c, first_min))
            elif c - prev < self.min_segment:
                return ("segment %d too short: %.0f mm, at least %.0f" % (k + 1, c - prev, self.min_segment))
            prev = c
        return None
    # material pairs
    @staticmethod
    def _mat_key(name):
        return re.sub(r'[^a-z0-9]', '', (name or 'any').lower()) or 'any'
    def _pair(self, a, b):
        ka, kb = self._mat_key(self.materials.get(a)), self._mat_key(self.materials.get(b))
        for key in ('%s_%s' % (ka, kb), '%s_any' % (ka,), 'any_%s' % (kb,), 'any_any'):
            if key in self.pairs:
                return self.pairs[key], key
        d = self.sp.defaults
        return (d['heat'], d['compression'], d['cooling']), 'default'
    def _splice_values(self, a, b):
        (h, c, k), key = self._pair(a, b)
        sp = self.sp
        heat = sp.heat_base + h * sp.step
        v = self.printer.lookup_object('gcode_macro ' + sp.heat_macro).variables
        if heat <= 0. or heat > float(v['max_time']):
            raise self.printer.command_error("splice settings %s: %.1f s of heat outside 0 ... %.1f s"
                                             % (key, heat, float(v['max_time'])))
        return (round(heat, 2), round(max(0., sp.comp_base + c * sp.step), 2),
                round(max(0., sp.cool_base + k * sp.step), 2), key)
    # printer position
    def _e_at(self, t):
        s = self.syncs
        if not s:
            return None
        if t >= s[-1][0]:
            if t - s[-1][0] > 2.:
                return None
            return s[-1][1] + self.rate_e() * (t - s[-1][0])
        for (t0, e0), (t1, e1) in zip(s[:-1], s[1:]):
            if t0 <= t <= t1:
                return e0 + (e1 - e0) * (t - t0) / max(1e-6, t1 - t0)
        return None
    def rate_e(self):
        s = [x for x in self.syncs if x[0] >= self.syncs[-1][0] - 5.] if self.syncs else []
        if len(s) < 2 or s[-1][0] - s[0][0] < 0.5:
            return 0.
        return (s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0])
    # buffer
    def _enc(self):
        return self.inp.encoder.get_position()
    def _enc_raw(self):
        # encoder mm without the offset (zeroed while loading): one continuous track over the whole job
        enc = self.inp.encoder
        return enc.steps * getattr(enc, 'sign', 1.) / enc.pulses_per_mm
    def _pressed(self, btn):
        return btn is not None and btn.get_status()['state'] == 'PRESSED'
    def _level(self):
        r = self.ref
        if r is None:
            return None
        lv = r['level'] + (self.sp.head - r['head']) - self.enc_k * (self._enc() - r['enc'])
        # never against the sensors: buffer_max pressed = at least its level, buffer_min pressed = at most its
        # level (the estimate drifts with encoder slips or a free tip that did not move as fed): re-anchored
        # (printing only, buffer_max mode also while loading: in buffer_min mode the first start calibration
        # measures the path while loading, a re-anchored level there moves the drain and spoils it)
        if self.state != 'running' and not (self.state == 'loading' and self.cal_sensor == 'max'):
            return lv
        try:
            if lv < self._buf_max() - 2. and self._pressed(self.inp.btn_buffer_max):
                lv = self._buf_max()
            elif lv > self._buf_min() + 2. and self._pressed(self.inp.btn_buffer_min):
                lv = self._buf_min()
            else:
                return lv
        except Exception:
            return lv
        self.ref = {'level': lv, 'head': self.sp.head, 'enc': self._enc()}
        return lv
    def _max_cond(self):
        # rising buffer_max edge during a feed: remember where (head counted by the move itself, see _feed)
        btn = self.inp.btn_buffer_max
        seen = {'rising': not self._pressed(btn)}    # only a real rising edge is a reference
        def cond():
            if self._pressed(btn):
                seen.setdefault('t', self.reactor.monotonic())
                seen.setdefault('enc', self._enc())
                return True
            return False
        return cond, seen
    def _drain(self, excess):
        # loading: the extruder pushed filament back into the buffer: the drive takes it back (the tip is held
        # by the printer: the loop shortens)
        self._set('drain', 'extruder went back: the P3 takes %.0f mm back' % (excess,))
        self._check_stop()
        self.inp.busy = self.cur + 1
        self.sp._sync(-excess, self._refill_v())
        self.inp._settle()
    def _refill_v(self):
        # calibration_sensor max refills up to the buffer_max edge every time: at 30 mm/s the simulation saw a
        # cut on an empty buffer (2026-12-17), so that mode keeps the earlier 15 mm/s
        return min(self.refill_speed, 15.) if self.cal_sensor == 'max' else self.refill_speed
    def _feed(self, dist, speed, cond=None):
        # both drives (the input at the blade and the string), tracked; returns (moved, at)
        self._check_stop()
        if dist <= 1e-3:
            return 0., None
        self.inp.busy = self.cur + 1
        self.feed_run = (self.reactor.monotonic(), dist, speed)
        hit = []
        def stop():
            # an exchange that cuts this input stops feeding at once (a running out spool: its tail must not reach
            # the blade); (moved, None) then, not a sensor edge
            if cond is not None and cond():
                return True
            if self.swap_feeding:
                return False
            # (an exchange waiting for the printer's grip: the tip still goes into the gears, a few mm of the rest)
            if (self.swap is not None and self.swap['cut'] and not self.swap.get('wait_grip')) or self._runout_pending():
                hit.append(1)
                return True
            return False
        try:
            moved, at = self.sp._sync(dist, speed, stop)
            return moved, (None if hit else at)
        finally:
            self.feed_run = None
    def _feed_stopped(self):
        # a feed of the preparation ended early because the spool ran out (switch free) or an exchange began
        return (self.swap is not None and not self.swap.get('wait_grip')) or self._runout_pending()
    def _push_checked(self, dist, speed):
        # the tip towards the extruder: the encoder at the P3's outlet has to count what the drives push. If the
        # path is blocked (old filament in the tube or the extruder), the string piles up in the buffer instead:
        # take that back, wait for the user (JOB_LOAD_CONTINUE). Returns the mm the tip moved.
        enc, inp = self.inp.encoder, self.inp
        e0 = self._enc()
        lag = self.load_hysteresis + 0.3 * speed        # (the encoder reports a little late: more at speed)
        cond = lambda: inp.flow_pos is not None and inp.flow_pos() - (enc.get_position() - e0) > lag
        moved, at = self._feed(dist, speed, cond)
        out = self._enc() - e0
        if moved - out <= self.load_hysteresis:
            return out
        excess = moved - out
        logging.info("p3_job: tip push blocked: drives %.1f mm, encoder %.1f mm", moved, out)
        self.inp.busy = self.cur + 1
        self.sp._sync(-excess, self.tip_back_speed)
        inp._settle()
        self.inp.busy = 0
        self.load_blocked = ("filament path blocked %.0f mm past the P3 (old filament?): unload it at the printer,"
                             " plug the tube back in, then Continue" % (self._enc(),))
        self._set('blocked', self.load_blocked)
        while self.load_blocked is not None:
            self._check_stop()
            self._sleep(0.2)
        self._set('push', 'tip %.0f mm past the encoder' % (self.load_out_job,))
        return out
    cmd_JOB_LOAD_CONTINUE_help = "The blocked filament path is clear again: go on pushing the tip"
    def cmd_JOB_LOAD_CONTINUE(self, gcmd):
        if self.load_blocked is None:
            raise gcmd.error("JOB_LOAD_CONTINUE: nothing waits")
        self.load_blocked = None
    def _max_event(self, head0, at, seen, moved=None):
        # buffer_max rose at head0 + at: new level reference, and a calibration point if the print runs.
        # Seen only after the move ended (at == moved): the edge was somewhere in the deceleration, not
        # exact enough: keep the running estimate.
        if moved is not None and abs(moved) > 1e-6 and at >= moved - 1e-6:
            return
        f = head0 + at
        t = seen.get('t', self.reactor.monotonic())
        enc = seen.get('enc', self._enc())
        self.ref = {'level': self._buf_max(), 'head': f, 'enc': enc}
        self.calibrating = False
        if not seen.get('rising') or self.cal_sensor != 'max':
            # still pressed (above its release point): full, but no exact edge; min mode: level only
            return
        self._reference(t, f, 'max')
    def _reference(self, t, f, kind, enc=None):
        # E at t estimated from the syncs; the printer host answers with its exact E at t (JOB_REF)
        e = self._e_at(t) if self.loaded else None
        self.ref_seq += 1
        ev = {'id': self.ref_seq, 't': t, 'e': None if e is None else round(e, 2), 'f': round(f, 2), 'used': False,
              'kind': kind, 'exact': False, 'enc': enc}
        if kind == 'min' and enc is not None and self.loaded:
            self._min_anchor(ev)
        if e is not None:
            self._add_event(ev)
        else:
            self.events.append(ev)
        logging.info("p3_job: buffer_%s reference at head %.2f E %s encoder %s (scale %.5f)", kind, f, ev['e'],
                     None if enc is None else round(enc, 2), self.enc_k)
    # encoder track
    def _anchors(self):
        return [x for x in self.events if x['kind'] == 'min' and x.get('enc') is not None and not x.get('outlier')]
    def _min_anchor(self, ev):
        # a new buffer_min reference: the encoder scale against an earlier one (same level), the track points
        # since the last one are placed between both now (they are judged again)
        an = self._anchors()
        k = None
        for p in reversed(an):
            if ev['enc'] - p['enc'] >= self.enc_k_span:
                k = (ev['f'] - p['f']) / (ev['enc'] - p['enc'])
                break
        if k is not None:
            if abs(k - self.enc_k_default) > self.enc_k_dev:
                self.warnings['encoder'] = "encoder scale %.4f off %.4f by more than %.2f: not used" % (
                    k, self.enc_k_default, self.enc_k_dev)
            else:
                self.warnings.pop('encoder', None)
                self.enc_k = k
                self.enc_k_n += 1
        last = an[-1]['enc'] if an else None
        for x in self.events:
            if x['kind'] == 'enc' and (last is None or x['enc'] >= last):
                x.pop('outlier', None)
                x['used'] = x['e'] is not None
    def _track_f(self, ev):
        # drive coordinate (head at buffer_min) a track point stands for: between the buffer_min references around
        # it in proportion, after the last one with the encoder scale; None before the first one
        prev = nxt = None
        for p in self._anchors():
            if p['enc'] <= ev['enc']:
                prev = p
            elif nxt is None:
                nxt = p
        if prev is None:
            return None
        if nxt is not None and nxt['enc'] - prev['enc'] > 1.:
            return prev['f'] + (ev['enc'] - prev['enc']) * (nxt['f'] - prev['f']) / (nxt['enc'] - prev['enc'])
        if not self.enc_k_n:
            # past the last reference only with an encoder scale this job measured: an encoder 0.3 % off (another
            # spool, slips) tilts the fit, and the joints are cut metres ahead (10 mm and more); the next buffer_min
            # reference places these points
            return None
        return prev['f'] + self.enc_k * (ev['enc'] - prev['enc'])
    def _ev_f(self, ev):
        return self._track_f(ev) if ev['kind'] == 'enc' else ev['f']
    def _track_point(self, eventtime):
        # every encoder_ref_interval mm of E while printing: a point for the scale fit (exact E from the host
        # like a buffer reference)
        if (not self.track_on or not self.loaded or self.state != 'running' or self.last_e is None
                or not self._anchors()):
            return
        if self.track_e is not None and self.last_e - self.track_e < self.enc_ref_interval:
            return
        e = self._e_at(eventtime)
        if e is None:
            return
        self.track_e = self.last_e
        self.ref_seq += 1
        ev = {'id': self.ref_seq, 't': eventtime, 'e': round(e, 2), 'f': None, 'used': False, 'kind': 'enc',
              'exact': False, 'enc': self._enc_raw()}
        self._add_event(ev)
    def _feed_check(self, eventtime):
        s = self.feed_samples
        if self.feed_window <= 0. or not self.loaded or self.state != 'running' or self.inp.encoder is None:
            del s[:]                        # (paused, loading: a new window afterwards)
            return
        e = self._e_at(eventtime)
        if e is None:
            return
        if self.end_cut is not None:
            stop = self._tail_at_encoder_e()
            if stop is None or e > stop - self.feed_window:
                del s[:]                    # the tail passes the encoder: the rest in the tube feeds the printer
                return
        enc = self._enc_raw()
        if s and e < s[-1][0] - 5.:
            del s[:]                        # E went far back (a new sync base): start over
        if not s or e - s[-1][0] >= 2.:
            s.append((e, enc))
        k = None
        for i in range(len(s) - 1, -1, -1):
            if e - s[i][0] >= self.feed_window:
                k = i
                break
        if k is None:
            return
        del s[:k]
        de = e - s[0][0]
        want = de * self.scale                       # string the printer took
        got = (enc - s[0][1]) * (self.enc_k or 1.)   # string that passed the encoder
        ratio = got / want if want > 0. else 1.
        if ratio >= self.feed_ratio:
            return
        self.feed_stall_n += 1
        self.feed_stall = {'n': self.feed_stall_n, 'e': round(e, 1), 'printer': round(want, 1),
                           'moved': round(got, 1), 'ratio': round(ratio, 2)}
        self.warnings['feed'] = ("filament not feeding at E %.0f: the printer took %.0f mm, the filament at the P3"
                                 " moved %.0f mm (extruder slipping on a splice? a jam?)" % (e, want, got))
        logging.warning("p3_job: feed check: %s", self.warnings['feed'])
        del s[:]                            # one alarm per stall: a new full window first
    def _tail_at_encoder_e(self):
        # printer E at which the last cut's tail passes the encoder (None: not known)
        path = (self.stored_cal or {}).get('path')
        if self.last_cut_c is None or not path:
            return None
        P = self._plan_total()
        a = self._target_c(P + 1.) - self._target_c(P)
        if a <= 0.:
            return None
        return P + (self.last_cut_c - self._target_c(P)) / a - path / self.scale
    # buffer_min calibration
    def _cal_rate(self):
        # string mm/s the printer may take: its peak over the last calibration_rate_window s (a purge tower
        # after slow perimeters must not outrun the refill), at least the current encoder drain
        return max(self.rate, self._peak_rate() * self.scale, 0.)
    def _peak_rate(self):
        s = self.syncs
        if len(s) < 2:
            return 0.
        now = s[-1][0]
        peak, j = 0., 0
        for i in range(len(s)):
            if s[i][0] < now - self.cal_rate_window:
                continue
            while j < i and s[i][0] - s[j][0] > 2.:
                j += 1
            k = max(0, j - 1) if s[i][0] - s[j][0] < 1. else j
            dt = s[i][0] - s[k][0]
            if dt >= 1.:
                peak = max(peak, (s[i][1] - s[k][1]) / dt)
        return max(peak, self.rate_e())
    def _cal_room(self):
        # string before the next cut (to the end of the known plan if it has no joint yet)
        nj = self._next_joint()
        if nj is not None:
            return nj[0] - self._blade_c()
        if self.plan_complete:
            return float('inf')
        return self._target_c(self._plan_total()) - self._blade_c()
    def _force_rate(self):
        # string mm/s the printer may take while a forced calibration refills (the host goes down to min_factor)
        return max(self.cal_force_rate, 0.25 * self._cal_rate())
    def _cal_force_due(self):
        if self.cal_force_interval <= 0. or self.cal_sensor != 'min' or self.last_e is None:
            return False
        last = self.cal_last_e if self.cal_last_e is not None else 0.
        return self.last_e - last >= self.cal_force_interval
    def _cal_blocked(self, running=False, forced=False):
        # None if a buffer_min calibration may start now (running: may go on), else the reason. A running one
        # keeps half the clearance as hysteresis (rate jitter, retractions). Forced: the printer is slowed to
        # _force_rate while the buffer refills, so only that rate counts for the refill
        r = self._cal_rate()
        v = self._refill_v()
        clear = self.cal_clearance
        fill = self._buf_max() - self._buf_min()
        if forced:
            # only up to calibration_force_level before the next cut: the splice then runs on a low buffer with the
            # printer slowed or paused (rate_limit / rate_pause), as after any splice
            r = min(r, self._force_rate())
            clear = self.cal_force_clearance
            fill = min(fill, self.cal_force_level)
        if r > self.cal_rate_limit * v:
            return "printer too fast (%.1f mm/s)" % (r,)
        # refill from min to max while the printer goes on: the drive moves full * v / (v - r)
        need = fill * v / (v - r) + clear * (0.5 if running else 1.)
        room = self._cal_room()
        if room < need:
            return "splice in %.0f mm (needs %.0f)" % (room, need)
        return None
    def _cal_refill_ok(self, level):
        # the running calibration can still refill to buffer_max before the next cut
        r = self._cal_rate()
        v = self._refill_v()
        if r >= v:
            return False
        return self._cal_room() >= (self._buf_max() - level) * v / (v - r)
    def _cal_due(self):
        if (self.cal_sensor != 'min' or not self.loaded or self.state != 'running' or self.paused
                or self.end_request or self.last_e is None):
            return False
        if self.cal_retry_e is not None and self.last_e < self.cal_retry_e:
            return False
        return self.cal_last_e is None or self.last_e - self.cal_last_e >= self._cal_step()
    def _cal_step(self):
        # until the fit has its references: shorter steps
        n = len([x for x in self.events if x['used']])
        return self.cal_interval if n >= self.fit_min_events else self.cal_interval / 3.
    def _calibrate_min(self, forced=False):
        self.cal_forced = forced
        if forced:
            logging.info("p3_job: forced buffer calibration (%.0f mm of E since the last one)",
                         self.last_e - (self.cal_last_e or 0.))
        try:
            self._drain_to_min()
        finally:
            self.cal_draining = False
            self.cal_forced = False
    def _drain_to_min(self):
        inp, sp = self.inp, self.sp
        btn = inp.btn_buffer_min
        self.cal_skipped = ''
        self.cal_retry_e = None
        self.calibrating = True
        inp.busy = 0
        self._set('calibrate', 'buffer calibration: the printer empties the buffer')
        self.cal_slow = False
        t0 = self.reactor.monotonic()
        if self._pressed(btn):
            # already empty (no edge): level reference only
            self.ref = {'level': self._buf_min(), 'head': sp.head, 'enc': self._enc()}
            self.cal_retry_e = (self.last_e or 0.) + 50.
            return
        self.cal_draining = True
        while True:
            self._check_stop()
            now = self.reactor.monotonic()
            if self._pressed(btn):
                f, enc, raw = sp.head, self._enc(), self._enc_raw()
                self.ref = {'level': self._buf_min(), 'head': f, 'enc': enc}
                self.cal_count += 1
                self.cal_last_e = self.last_e
                if self.cal_forced:
                    self.cal_force_count += 1
                    self.force_refill = True        # the printer slow until the buffer is full again
                self._reference(now, f, 'min', enc=raw)
                return
            why = None
            if self.end_request or self.paused or self.state != 'running' or self.swap is not None:
                why = 'job %s' % ('ending' if self.end_request else 'exchanging filament' if self.swap is not None
                                  else self.state,)
            elif now - t0 > self.cal_timeout:
                why = 'buffer_min not reached within %.0f s' % (self.cal_timeout,)
            else:
                why = self._cal_blocked(running=True, forced=self.cal_forced)
            if why is not None:
                # refill now (the loop does it), try again after the next interval
                self.calibrating = False
                self.cal_retry_e = (self.last_e or 0.) + 50.
                self.cal_skipped = 'cancelled: ' + why
                logging.info("p3_job: calibration cancelled: %s", why)
                return
            self.reactor.pause(now + 0.02)
    def _add_event(self, ev):
        self.events.append(ev)
        self._judge_event(ev)
    def _judge_event(self, ev):
        # use a reference unless it is off the fit (slip, bad E); 3 in a row off the fit that agree with each
        # other mean the relation itself changed (scale drift, a slip that stays): the fit restarts on them,
        # otherwise every later reference would be rejected too and the joints drift with the frozen fit
        # Encoder track points are only used or not (an encoder slip must not restart the fit: the next buffer_min
        # reference places them again)
        fit = self.fit
        f = self._ev_f(ev)
        if f is None:
            return
        if ev['kind'] == 'enc':
            ev['f'] = round(f, 2)
            ev['used'] = fit is None or abs(f - (fit['a'] * ev['e'] + fit['b'])) <= self.outlier
            if ev['used']:
                ev.pop('outlier', None)
                self._fit()
            else:
                ev['outlier'] = True
            return
        if fit is None or abs(f - (fit['a'] * ev['e'] + fit.get('b_ref', fit['b']))) <= self.outlier:
            ev['used'] = True
            ev.pop('outlier', None)
            self.warnings.pop('outlier', None)
            self._anchor_d(ev)
            self._fit()
            return
        ev['outlier'] = True
        self.warnings['outlier'] = "buffer reference %.1f mm off the fit" % (f - (fit['a'] * ev['e'] + fit.get('b_ref', fit['b'])),)
        tail = []
        for x in reversed(self.events):
            if x['e'] is None or x['kind'] == 'enc':
                continue
            if not x.get('outlier'):
                break
            tail.insert(0, x)
        if len(tail) < 3:
            return
        pts = [(x['e'], x['f']) for x in tail]
        n = len(pts)
        me = sum(p[0] for p in pts) / n
        mf = sum(p[1] for p in pts) / n
        see = sum((p[0] - me) ** 2 for p in pts)
        if see <= 0.:
            return
        k = (self.ref_sigma / self.scale_sigma) ** 2
        a = (sum((p[0] - me) * (p[1] - mf) for p in pts) + k * fit['a']) / (see + k)
        b = mf - a * me
        if max(abs(p[1] - (a * p[0] + b)) for p in pts) > self.outlier / 2.:
            self.warnings['outlier'] = "%d buffer references in a row off the fit and scattered: slip?" % (n,)
            return
        logging.info("p3_job: %d buffer references in a row %.1f mm off the fit: the fit restarts on them",
                     n, ev['f'] - (fit['a'] * ev['e'] + fit.get('b_ref', fit['b'])))
        for x in self.events:
            if x['used'] and x not in tail:
                x['used'] = False
                x['superseded'] = True
        for x in tail:
            x['used'] = True
            x.pop('outlier', None)
        self.warnings['outlier'] = "the fit restarted on the last %d buffer references (scale drift or slip)" % (n,)
        self._fit()
    def _correct_event(self, ev, e):
        # the printer's E at the reference time replaces the estimate in place (the fit window order stays):
        # refit without the point, check it against that fit, then add it
        ev['e'] = round(e, 2)
        ev['exact'] = True
        ev['used'] = False
        ev.pop('outlier', None)
        self._fit()
        self._judge_event(ev)
    def _fit(self):
        # slope from the buffer references only (exact, drive-counted): the last fit_window, with the encoder
        # track those of the last fit_ref_span mm of E (at least two), so a drifting scale is followed. The encoder
        # track only says where the string is now: the offset from its last points past the last reference (the
        # drift since then). An encoder that slips more or less than when its scale was measured (retractions) so
        # costs its error times the distance to the next buffer reference, not a tilted line metres ahead
        pts = [(x['e'], x['f']) for x in self.events if x['used'] and x['kind'] != 'enc' and x['e'] is not None]
        if self.track_on and pts:
            near = [p for p in pts if p[0] >= pts[-1][0] - self.fit_ref_span]
            pts = near if len(near) >= 2 else pts[-2:]
        else:
            pts = pts[-self.fit_window:]
        if len(pts) < 2 or pts[-1][0] - pts[0][0] < self.fit_min_span:
            return
        if len(pts) < self.fit_min_events and pts[-1][0] - pts[0][0] < self.fit_two_span:
            return
        n = len(pts)
        me = sum(p[0] for p in pts) / n
        mf = sum(p[1] for p in pts) / n
        see = sum((p[0] - me) ** 2 for p in pts)
        if see <= 0.:
            return
        # least squares with a prior on the slope (start scale, scale_sigma)
        k = (self.ref_sigma / self.scale_sigma) ** 2
        a = (sum((p[0] - me) * (p[1] - mf) for p in pts) + k * self.scale0) / (see + k)
        b_ref = b = mf - a * me
        res = max(abs(p[1] - (a * p[0] + b)) for p in pts)
        track = []
        if self.track_on:
            for x in self.events:
                if x['kind'] == 'enc' and x['used'] and x['e'] is not None and x['e'] > pts[-1][0]:
                    f = self._ev_f(x)
                    if f is not None:
                        track.append((x['e'], f))
            track = track[-self.track_offset_n:]
            if track:
                b = sum(f - a * e for e, f in track) / len(track)
        self.fit = {'a': round(a, 5), 'b': round(b, 2), 'b_ref': round(b_ref, 2), 'n': n, 'residual': round(res, 2),
                    'track': len(track)}
        if abs(a - 1.) > self.max_scale_dev:
            self.warnings['scale'] = "fitted scale %.4f outside 1 +- %.2f: not used" % (a, self.max_scale_dev)
            return
        self.warnings.pop('scale', None)
        self.scale = a
        if self.loaded:
            self.fit_line = (a, b)
    def _ref_scale(self):
        # the scale over the job's last fit_window buffer references (the start value of the next job: a long
        # span; the encoder track's window is local and only follows the drift where the print is)
        pts = [(x['e'], x['f']) for x in self.events if x['used'] and x['kind'] != 'enc' and x['e'] is not None]
        pts = pts[-self.fit_window:]
        if len(pts) < 2 or pts[-1][0] - pts[0][0] < self.fit_two_span:
            return None
        n = len(pts)
        me = sum(p[0] for p in pts) / n
        mf = sum(p[1] for p in pts) / n
        see = sum((p[0] - me) ** 2 for p in pts)
        k = (self.ref_sigma / self.scale_sigma) ** 2
        a = (sum((p[0] - me) * (p[1] - mf) for p in pts) + k * self.scale0) / (see + k)
        return a if abs(a - 1.) <= self.max_scale_dev else None
    def _anchor_d(self, ev):
        # d (string nozzle -> drive head at a buffer reference, constant) from the job's first used buffer
        # reference: there the nozzle has n0 + scale0 * E (E small: the start scale's error hardly counts). The
        # intercept of a fit would put the slope's error of the extrapolation to E = 0 into every joint
        if ev['kind'] == 'enc' or not self.loaded:
            return
        if self.fit_d is None or self.fit_d_id == ev['id']:
            self.fit_d = ev['f'] - (self.n0 + self.scale0 * ev['e'])
            self.fit_d_id = ev['id']
    # monitor (0.5 s): drain rate, starvation, heartbeat, encoder track
    def _monitor(self, eventtime):
        if self.state in ACTIVE and self.inp is not None and self.inp.encoder is not None:
            enc = self._enc()
            self.enc_samples.append((eventtime, enc))
            self.enc_samples = [s for s in self.enc_samples if s[0] >= eventtime - 5.]
            s = self.enc_samples
            self.rate = (s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]) if s[-1][0] - s[0][0] > 0.5 else 0.
            low = self._pressed(self.inp.btn_buffer_min)
            if not low:
                self.min_since = None
            elif self.min_since is None:
                self.min_since = eventtime
            # a calibration presses buffer_min on purpose (the refill starts at once)
            self.starved = (self.loaded and low and self.end_cut is None
                            and not (self.calibrating and eventtime - self.min_since < 3.))
            if self.starved:
                self.warnings['starved'] = "buffer empty: the printer pulls against the P3"
            else:
                self.warnings.pop('starved', None)
            if self.loaded and self.syncs and eventtime - self.syncs[-1][0] > self.sync_timeout:
                self.warnings['link'] = "no JOB_SYNC for %.0f s" % (eventtime - self.syncs[-1][0],)
            else:
                self.warnings.pop('link', None)
            nj = self._next_joint()
            if not self.plan_complete and nj is None and self.loaded and self.segments:
                left = self._target_c(self._plan_total()) - self._blade_c()
                if left < self.lookahead_warn:
                    self.warnings['plan'] = "plan ends %.0f mm ahead of the blade: segments needed" % (left,)
                else:
                    self.warnings.pop('plan', None)
            else:
                self.warnings.pop('plan', None)
            self._track_point(eventtime)
            self._feed_check(eventtime)
            self._runout_check(eventtime)
        return eventtime + 0.5
    def _runout_pending(self):
        # the feeding input's presence switch is free while printing (a runout once it stays free runout_delay s):
        # nothing is fed meanwhile
        return (self.runout_on and self.swap is None and self.cur is not None and self.end_cut is None
                and not self.end_request and ((self.loaded and self.state in ('running', 'paused'))
                                              or self._prep_watch()) and self._switch_free())
    def _switch_free(self):
        # the feeding input's presence switch counts as free from a free reading on until it has read present again
        # for runout_delay s without a break: the end of a spool can flicker at the switch, and every feed between
        # the flickers took the tail further, past the ingoing gear (P3 2026-12-24: 34 s of stop and go, then the
        # rest could not be driven back)
        now = self.reactor.monotonic()
        if not self.inp._detected(self.cur):
            self.switch_free_at = (self.cur, now)
            return True
        f = self.switch_free_at
        return f is not None and f[0] == self.cur and now - f[1] < self.runout_delay
    def _runout_check(self, eventtime):
        # the feeding input's presence switch free for runout_delay s while printing: its spool ran out
        if (not self.runout_on or self.swap is not None or self.cur is None or self.splice_started is not None
                or not self._runout_watch() or not self._switch_free()):
            self.runout_since = None
        elif self.runout_since is None:
            self.runout_since = eventtime
        elif eventtime - self.runout_since >= self.runout_delay:
            self.runout_since = None
            self._swap_request(self.cur, 'runout')
            return
        self._runout_check_later(eventtime)
    def _runout_check_later(self, eventtime):
        # inputs the plan still needs, not feeding (parked, e.g. cut at a splice switch-over): their switch free for
        # runout_delay s = ran out (only one that had filament in this job: an input still to be loaded is no
        # runout, the exchange before its splice asks for it). During a splice a free switch counts at once and is
        # kept: the cut input's park pulls the rest of a spool that ended at the switch-over back over its switch.
        # The exchange (no cut) is requested once the splice is over
        if not self.runout_on or not self._runout_watch():
            self.runout_idle = {}
            self.runout_latched = set()
            return
        for k in range(self.inp.active):
            if self.inp._detected(k):
                self.seen_detected.add(k)
        later = set(s[0] for s in self.segments[self.joints_made + 1:])
        if self.splice_started is None:
            later.discard(self.cur)
        for k in list(self.runout_idle):
            if k not in later or self.inp._detected(k):
                del self.runout_idle[k]
        for k in sorted(later):
            if k in self.seen_detected and not self.inp._detected(k):
                self.runout_idle.setdefault(k, eventtime)
                if self.splice_started is not None and (self.swap is None or self.swap['input'] != k):
                    if k not in self.runout_latched:
                        logging.info("p3_job: input %d: presence switch free during the splice", k + 1)
                    self.runout_latched.add(k)
        if self.swap is not None or self.splice_started is not None or not self._runout_watch():
            return
        for k in sorted(self.runout_latched):
            self.runout_latched.discard(k)
            if k in later and k != self.cur:
                self.runout_idle.pop(k, None)
                self._swap_request(k, 'runout')
                return
        for k, t in sorted(self.runout_idle.items()):
            if eventtime - t >= self.runout_delay and k != self.cur:
                del self.runout_idle[k]
                self._swap_request(k, 'runout')
                return
    # stop
    def _check_stop(self):
        if self.inp.stop_request:
            raise p3_inputs._Stopped("JOB: stopped")
    def _sleep(self, t):
        end = self.reactor.monotonic() + t
        while True:
            self._check_stop()
            now = self.reactor.monotonic()
            if now >= end:
                return
            self.reactor.pause(min(end, now + 0.1))
    def _set(self, step, msg=''):
        self.step = step
        self.message = msg
        self.inp.prompt = 'job: ' + (msg or step)
        logging.info("p3_job: %s %s", step, msg)
    def _fail(self, msg):
        raise self.printer.command_error("JOB: " + msg)
    # background task
    def _start_task(self, func):
        self.task_running = True
        self.inp.stop_request = False
        def run(eventtime):
            try:
                func()
            except p3_inputs._Stopped:
                self.state = 'aborted'
                self.error = 'stopped at %s' % (self.step,)
            except self.printer.command_error as e:
                self.state = 'error'
                self.error = str(e)
                logging.info("p3_job: error: %s", e)
            except Exception as e:
                logging.exception("p3_job: internal error")
                self.state = 'error'
                self.error = 'internal error: %s' % (e,)
            finally:
                self.task_running = False
                self.splice_started = None
                self.inp.stop_request = False
                self.inp.busy = 0
                self.inp.prompt = ''
                try:
                    self.sp._heater_off()
                    self.sp._fans(False)
                except Exception:
                    logging.exception("p3_job: heater off")
                if self.state in ('ended', 'aborted', 'error'):
                    self._motors(False)
                    if self.state != 'ended' or self.sp.head > 0.:
                        self.inp.lock = "job %s: JOB_UNLOAD (or clear the path by hand, then JOB_RESET)" % (
                            self.state,)
                if self.state == 'idle':
                    self.inp.lock = ''
                    if self.usage is not None:
                        self.usage.session_end()
        self.reactor.register_callback(run)
    def _motors(self, on):
        try:
            self.inp._settle()
            self.inp.mstepper.do_enable(on)
            self.inp.out_stepper.do_enable(on)
        except Exception:
            logging.exception("p3_job: motors")
    def _prepare(self):
        inp, sp = self.inp, self.sp
        a = self.segments[0][0]
        self._set('home', 'cam, blade and inputs')
        if self._pressed(inp.btn_home) or self._pressed(inp.btn_home2):
            self._fail("filament in the path (home_1/home_2): clear it first")
        gcode = self.printer.lookup_object('gcode')
        gcode.run_script_from_command("CAM_HOME")
        if self._ended_early('the cam homed'):
            return False
        runout_home = set()
        for i in sorted(set(s[0] for s in self.segments)):
            self._check_stop()
            if not inp._detected(i):
                self._fail("input %d has no filament" % (i + 1,))
            if not inp.inputs[i]['homed']:
                try:
                    gcode.run_script_from_command("INPUT_HOME INPUT=%d" % (i + 1,))
                except self.printer.command_error:
                    if self.end_request or inp._detected(i) or not self.runout_on:
                        raise
                    # its spool ran out on the way to home_1: the first input is exchanged below, another one
                    # when its splice needs it (missing)
                    logging.info("p3_job: input %d ran out while homing", i + 1)
                    inp.inputs[i]['error'] = ''
                    runout_home.add(i)
                if self._ended_early('input %d homed' % (i + 1,)):
                    return False
        for i in self.spares:
            # stand-ins for an automatic exchange: to their park positions now (not needed: not an error)
            self._check_stop()
            if i in runout_home or any(s[0] == i for s in self.segments):
                continue
            if not inp._detected(i):
                logging.info("p3_job: spare input %d has no filament: not loaded", i + 1)
                continue
            if inp.inputs[i]['homed']:
                continue
            self._set('home', 'spare input %d (automatic exchange)' % (i + 1,))
            try:
                gcode.run_script_from_command("INPUT_HOME INPUT=%d" % (i + 1,))
            except self.printer.command_error as e:
                if self.end_request:
                    raise
                logging.info("p3_job: spare input %d not loaded: %s", i + 1, e)
                inp.inputs[i]['error'] = ''
            if self._ended_early('spare input %d homed' % (i + 1,)):
                return False
        inp.lock = "a print job runs (JOB_ABORT to stop it)"
        self.cur = a
        inp.busy = a + 1
        sp.cur = a
        self._set('feed', 'input %d to home_1' % (a + 1,))
        inp._select(a)
        ms = inp.mstepper
        ms.do_enable(True)
        ms.do_set_position(0.)
        try:
            if a in runout_home:
                raise self.printer.command_error("ran out while homing")
            trig = inp._home1_edge(a)
        except self.printer.command_error:
            if self.end_request or inp._detected(a) or not self.runout_on:
                raise
            # the first spool ran out before the tip reached home_1: its rest goes back out, the new filament is
            # loaded as at the start (the exchange, run by the job loop)
            inp.inputs[a]['error'] = ''
            inp.busy = 0
            sp.head, sp.joints = 0., []
            self.state = 'preparing'
            self._swap_request(a, 'runout')
            self.swap.update(cut=False, whole=True)
            if self.usage is not None:
                self.usage.session_begin()
            return None
        if self.end_request:
            # ended while the first input was fed to home_1: back to its park position, the path stays empty
            self._set('park', 'job ended before loading: parking input %d' % (a + 1,))
            inp._park(a, trig)
            self.cur = None
            self._ended_early('input %d parked again' % (a + 1,))
            return False
        inp._set_zero(trig)
        sp.head, sp.joints = 0., []
        inp.encoder.offset_steps = inp.encoder.steps
        if self.usage is not None:
            self.usage.session_begin()
    def _ended_early(self, what):
        # JOB_END during the preparation (the print was cancelled before it started): nothing is in the path yet,
        # stop after the current homing instead of going on to the splices
        if not self.end_request:
            return False
        self._finish_idle('job ended before loading (%s): nothing in the path' % (what,))
        return True
    def _run(self):
        if self._prepare() is False:
            return
        if not self.end_request:
            self.state = 'preparing'
        self._loop()
    def _phase_target(self):
        # what the preparation still needs: ('encoder' | 'fill' | 'push', dist, cond) or None
        inp = self.inp
        if self.tip_at_encoder is None:
            # limits count from the start of the phase (splices may interrupt it)
            limit = self.max_to_encoder - self.sp.head
            return 'encoder', limit, (lambda: self._enc() >= 0.5)
        if self.ref is None:
            if self.fill_start is None:
                self.fill_start = self.sp.head
            cond, seen = self._max_cond()
            return 'fill', self.max_fill - (self.sp.head - self.fill_start), cond, seen
        if self.state == 'preparing':
            return 'push', self.load_out_job - self._enc(), None
        if self.state == 'loading' and abs(self.push_extra) > 0.05:
            return 'push', self.push_extra, None
        return None
    def _must_hold(self, R):
        # a splice pushes the string on: with the tip just before the extruder it would go past the gears (free tip,
        # full buffer). Such a splice waits: the tip goes to the extruder first, the string comes back later.
        # Only with the printer's stored calibration (else nobody knows where the gears are)
        if (self.stored_cal is None or self.gripped or self.loaded or self.tip_at_encoder is None
                or self.state not in ('preparing', 'loading')):
            return False
        enc = self._enc()
        goal = self.load_out_job if self.state == 'preparing' else enc + self.push_extra
        limit = self.load_out_job                       # the printer takes the tip in from there
        return enc + R <= max(goal, enc) + 0.3 and enc + R + self._splice_push() + self.hold_margin > limit
    def _cut_back(self, over):
        # the extruder holds the tip: the drive pulls the string back until the blade is at the cut position again,
        # the buffer loop gets shorter. Never further back than the string was after the last splice
        inp = self.inp
        room = self._level() - self._buf_min() - self.back_min
        back = min(over, max(0., room))
        self._set('back', 'back to the cut position for joint %d (%.0f mm)' % (self.joints_made + 1, back))
        self._check_stop()
        inp.busy = self.cur + 1
        inp._settle()
        e0 = self._enc()
        if back > 0.05:
            self.sp._sync(-back, self.tip_back_speed)
            inp._settle()
        slip = e0 - self._enc()
        if slip > self.back_slip:
            self._fail("going back to the cut position pulled the filament %.0f mm out of the printer: the extruder"
                       " does not hold it" % (slip,))
        if over - back > 0.5:
            self.warnings['hold'] = "joint %d %.0f mm late: the buffer had no more room to go back" % (
                self.joints_made + 1, over - back)
        self.cut_hold = False
        self.cut_gate = True
        logging.info("p3_job: back %.1f of %.1f mm for joint %d, encoder %.1f mm back, buffer %.1f", back, over,
                     self.joints_made + 1, slip, self._level())
    def _loop(self):
        inp, sp = self.inp, self.sp
        while True:
            self._check_stop()
            if self.end_request:
                if self.end_cut == 'done':
                    self._finish_idle()
                    return
                self.state = 'ended'
                self._set('ended', 'job over: JOB_CUTOFF cuts the string off' if self.end_cut is None
                          else 'job over: JOB_CUTOFF pushes the cut piece out')
                return
            if self.swap is not None and self.swap.get('wait_grip') and (self.gripped or self.loaded):
                self.swap['wait_grip'] = False
                logging.info("p3_job: exchange %d: the printer holds the filament, the exchange goes on",
                             self.swap['n'])
            if self.swap is not None and not self.swap.get('wait_splice') and not self.swap.get('wait_grip'):
                self._swap_run()
                continue
            if self._runout_pending():
                inp.busy = 0
                if self.step != 'runout':
                    self._set('runout', 'input %d: its presence switch is free, feeding stopped' % (self.cur + 1,))
                self._sleep(0.1)
                continue
            if self.paused and self.state in ('running', 'loading', 'paused'):
                self._sleep(0.3)
                continue
            if self.end_cut is not None:
                self._end_push_step()
                continue
            nj = self._next_joint()
            R = nj[0] - self._blade_c() if nj else None
            if R is not None and not self.cut_hold and self._must_hold(R):
                self.cut_hold = True
                logging.info("p3_job: joint %d waits for the extruder: cut %.1f mm ahead, tip %.1f mm past the encoder,"
                             " the splice pushes %.1f mm", self.joints_made + 1, R, self._enc(), self._splice_push())
            if self.cut_hold:
                if not (self.gripped or self.loaded):
                    R = None                            # push on to the extruder, past the cut position
                elif R is not None and R < -0.3:
                    self._cut_back(-R)
                    continue
                else:
                    self.cut_hold = False               # (gripped before the cut position: the usual way)
                    self.cut_gate = True
            if self.cut_gate and R is not None and R <= 0.3:
                need = self._level() - (self._fill_target() - self._splice_push())
                if need > 0.5:
                    self.inp.busy = 0
                    self._set('wait', 'room for the splice: the printer uses %.0f mm first' % (need,))
                    self._sleep(0.2)
                    continue
            if R is not None and R <= 0.3:
                if nj[1] != self.cur and not inp._detected(nj[1]) and (self.loaded or self._prep_watch()):
                    if self.swap is not None:           # (waits for this splice: the exchange cuts after all)
                        self.swap.update(cut=True, wait_splice=False)
                    else:
                        self._swap_request(nj[1], 'missing')    # (the cut waits: after the exchange, as planned)
                    continue
                self.cut_gate = False
                self._splice_next(nj)
                if self.swap is not None and self.swap.get('wait_splice'):
                    self.swap['wait_splice'] = False    # (the input to exchange is cut and parked now)
                continue
            if R is None and self.state == 'running':
                ce = self._end_cut_c()
                if ce is not None:
                    R = ce - self._blade_c()
                    if R <= 0.3:
                        self._last_cut()
                        continue
            ph = self._phase_target()
            if ph is not None:
                what = ph[0]
                dist = ph[1] if R is None else min(ph[1], R)
                if what == 'encoder':
                    self._set('feed', 'tip to the encoder')
                    if not self.enc_zeroed:
                        inp.encoder.offset_steps = inp.encoder.steps
                        self.enc_zeroed = True
                    elif self._enc() >= 0.5:
                        # a splice interrupted this phase and moved the tip onto the wheel (compression): it
                        # counted already, zeroing again would lose that
                        inp._settle()
                        self.tip_at_encoder = round(sp.head - self._enc(), 1)
                        continue
                    moved, at = self._feed(dist, self.encoder_speed, ph[2])
                    if at is not None or self._enc() >= 0.5:
                        inp._settle()
                        self.tip_at_encoder = round(sp.head - self._enc(), 1)
                    elif self._feed_stopped():
                        continue                    # (a runout / exchange stopped the feed: not the encoder)
                    elif R is None or moved < R - 0.5:
                        self._fail("encoder did not turn within %.0f mm" % (self.max_to_encoder,))
                elif what == 'fill':
                    self._set('fill', 'filling the buffer')
                    head0 = sp.head
                    moved, at = self._feed(dist, self.feed_speed, ph[2])
                    if at is not None:
                        self._max_event(head0, at, ph[3], moved)
                    elif self._feed_stopped():
                        continue                    # (a runout / exchange stopped the feed: not the buffer)
                    elif R is None or moved < R - 0.5:
                        self._fail("buffer_max not reached within %.0f mm" % (self.max_fill,))
                elif self.state == 'loading' and ph[1] < 0.:
                    # back (loading wizard): the free tip moves back only once the buffer loop is short: the drive
                    # retracts until the encoder sees the tip back by `back` mm (at most the loop + back), never
                    # behind the load_out position
                    back = min(-ph[1], max(0., self._enc() - self.load_out_job))
                    self.push_extra = 0.
                    if back > 0.05:
                        self._set('push', 'tip back %.0f mm' % (back,))
                        self._check_stop()
                        self.inp.busy = self.cur + 1
                        goal = self._enc() - back
                        self.sp._sync(-(back + self.buffer_capacity), self.tip_back_speed,
                                      cond=lambda: self._enc() <= goal + 0.2)
                        inp._settle()
                    self._set('loading', 'waiting for the printer to load')
                elif self.state == 'loading':
                    self._set('push', 'pushing the tip %.0f mm further' % (dist,))
                    self._feed(dist, self.push_speed or self.feed_speed)
                    self.push_extra = max(0., self.push_extra - dist)
                    if self.push_extra <= 0.05:
                        self._set('loading', 'waiting for the printer to load')
                else:
                    self._set('push', 'tip %.0f mm past the encoder' % (self.load_out_job,))
                    if dist > 0.05:
                        # fast up to load_check_length before the stop, then slowly; the encoder checks both
                        zone = ph[1] - self.load_check_length
                        d = min(dist, zone) if zone > 0.5 else dist
                        v = self.feed_speed if zone > 0.5 else min(self.load_check_speed, self.feed_speed)
                        if self._push_checked(d, v) < d - 0.05 or d < dist - 0.05:
                            continue
                    if R is None or R >= ph[1]:
                        self.state = 'loading'
                        self._set('loading', 'waiting for the printer to load')
                continue
            if self.state == 'loading' and not self.gripped:
                # the tip is free: feeding would push it out, not fill the buffer
                self.inp.busy = 0
                self._sleep(0.2)
                continue
            level = self._level()
            if self.state == 'loading':
                # gripped: the buffer load_reserve below full, in both directions (the extruder may go back)
                # (a cut only with room for the splice's push)
                target = self._buf_max() - self.load_reserve
                # (the cut: its push must fit under the fill level; the drain brings it back to the loading level)
                cut_room = None if level is None else self._fill_target() - self._splice_push() - level
                if level is not None and level > target + 10.:
                    self._drain(level - target)
                elif R is not None and cut_room is not None and R <= cut_room + 0.5:
                    self._set('feed', 'to the cut for joint %d' % (self.joints_made + 1,))
                    self._feed(R, self._refill_v())
                elif level is not None and level < target - 10. and (R is None or R > target - level
                                                                      or cut_room > 1.):
                    lim = target - level
                    if R is not None and R <= lim:
                        lim = cut_room
                    if R is not None:
                        lim = min(lim, max(0., R - 1.))    # never up to the cut: that needs room first
                    self._set('refill', 'buffer %.0f mm below the loading level' % (target - level,))
                    self._feed(lim, self._refill_v())
                else:
                    self.inp.busy = 0
                    self._set('loading', 'waiting for the printer to load')
                    self._sleep(0.2)
                continue
            # running: buffer calibration on buffer_min when due and no splice comes soon
            if self._cal_due():
                why = self._cal_blocked()
                if why is None:
                    self._calibrate_min()
                    continue
                if self._cal_force_due():
                    fwhy = self._cal_blocked(forced=True)
                    if fwhy is None:
                        self._calibrate_min(forced=True)
                        continue
                    why = 'forced calibration waits: ' + fwhy
                self.cal_skipped = why
            # keep the buffer below full, with room for the next splice's push, cut where the plan says
            level = self._level()
            target = self._fill_target()
            room = target - level
            cut_room = room - self._cut_reserve(last=self._next_joint() is None)
            end_room = self._end_room(level)
            if end_room is not None and R is None:
                if end_room > self.refill_margin:
                    self._set('refill', 'plan end: buffer %.0f mm below what the print still needs' % (end_room,))
                    cond, seen = self._max_cond()
                    head0 = sp.head
                    moved, at = self._feed(end_room, self._refill_v(), cond)
                    if at is not None:
                        self._max_event(head0, at, seen, moved)
                    self.calibrating = False
                    continue
                self.inp.busy = 0
                self._set('wait', 'plan end: buffer holds the rest of the print')
                self._sleep(0.2)
                continue
            if R is not None and R <= cut_room + 0.5:
                self._set('feed', 'to the cut for joint %d' % (self.joints_made + 1,) if self._next_joint()
                          else 'to the last cut (%.0f mm past the print)' % (self.end_out_job,))
                self._feed(R, self._refill_v())
                continue
            if R is not None and R <= room + 0.5:
                # the cut comes within this fill: up to the level the splice's push still fits on
                if cut_room > self.refill_margin:
                    self._set('refill', 'buffer %.0f mm below the level before the cut' % (cut_room,))
                    self._feed(cut_room, self._refill_v())
                    continue
                self.inp.busy = 0
                self._set('wait', 'room for the splice: the printer uses %.0f mm first' % (R - max(0., cut_room),))
                self._sleep(0.2)
                continue
            if room > self.refill_margin:
                self._set('refill', 'buffer %.0f mm below the fill level' % (room,))
                cond, seen = self._max_cond()
                head0 = sp.head
                enc0 = self._enc()
                if self.cal_sensor == 'max':
                    lim = room + self.buffer_capacity      # up to the buffer_max edge (a reference)
                else:
                    lim = room                             # up to the fill level; buffer_max only as a stop
                if R is not None:
                    lim = min(lim, max(0., R - 1.))        # never up to the cut: that waits for room first
                # fast up to `approach` below the fill level (estimate), the rest slowly
                fast = max(0., min(lim, room - self.approach))
                moved, at = self._feed(fast, self._refill_v(), cond) if fast > 0.5 else (0., None)
                if at is None and lim - moved > 0.05:
                    # (the buffer fills at approach_speed: the printer's own rate on top)
                    # (buffer_max mode ends every refill at the sensor: half of it, retractions push in on top)
                    # (the printer's rate only in buffer_min mode, where the sensor is just a stop: in buffer_max
                    # mode every refill ends at the sensor and the rate may drop meanwhile)
                    if self.cal_sensor == 'max':
                        slow = self.approach_speed
                    else:
                        # (its recent peak: right after a splice it is still slow. lim ends at the fill level)
                        slow = min(self._refill_v(), self.approach_speed + max(0., self._cal_rate()))
                    m2, a2 = self._feed(lim - moved, slow, cond)
                    if a2 is not None:
                        at = moved + a2
                    moved += m2
                if self.swap is not None:
                    continue                    # (stopped for a filament exchange: not a feed problem)
                if at is not None:
                    self._max_event(head0, at, seen, moved)
                    self.warnings.pop('feed', None)
                elif self.cal_sensor != 'max' and moved >= lim - 0.5:
                    self.warnings.pop('feed', None)
                elif R is None or moved < R - 0.5:
                    # not full: either the printer took it (faster than the feed) or the filament is stuck
                    inp._settle()
                    kept = moved - (self._enc() - enc0)
                    if kept > room + self.buffer_capacity:
                        self._fail("buffer_max not reached: %.0f mm fed, only %.0f mm left through the encoder"
                                   % (moved, moved - kept))
                    self.warnings['feed'] = "the printer takes more than the P3 feeds (%.0f mm/s)" % (
                        self._refill_v(),)
                    self.calibrating = False
                continue
            self.inp.busy = 0
            self._set('wait', 'buffer at the fill level' if self.state != 'loading'
                      else 'waiting for the printer to load')
            self._sleep(0.2)
    def _end_room(self, level):
        # plan end: how far the buffer is below the rest of the print + end_reserve (None: not the plan end, or
        # the rest needs a full buffer anyway). Also after a buffer_min calibration there (its reference still
        # counts for the scale saved for the next print; refilling to full would overfill at the end retraction)
        if (not self.plan_complete or self.last_e is None or level is None
                or self._next_joint() is not None):
            return None
        need = self.scale * max(0., self._plan_total() - self.last_e) + self._buf_min() + self.end_reserve
        if need >= self._fill_target():
            return None
        return need - level
    def _splice_next(self, nj):
        inp, sp = self.inp, self.sp
        c_target, b, J = nj
        a = self.cur
        heat, comp, cool, key = self._splice_values(a, b)
        k = self.joints_made + 1
        self.calibrating = False
        self.splice_started = self.reactor.monotonic()
        self.splice_head0 = self.sp.head
        self._set('cut', 'joint %d: input %d -> %d' % (k, a + 1, b + 1))
        inp.busy = a + 1
        tail, trig = sp._cut(a)
        self.splice_cut_at = self.reactor.monotonic()
        c = sp.head - tail
        sp._align_and_park(a, tail, trig)
        self._set('splice', 'joint %d: input %d -> %d (%s: %.1f s, %.1f mm, %.1f s)'
                  % (k, a + 1, b + 1, key, heat, comp, cool))
        sp._splice(b, heat, comp, cool)
        self.cur = b
        self.joints_made = k
        self.joint_c.append(round(c, 2))
        self.splices += 1
        took = self.reactor.monotonic() - self.splice_started
        self.splice_times = (self.splice_times + [round(took, 1)])[-10:]
        moves = cool + sum(d / v for v, d, f in sp.moves) + 1.
        self.splice_marks = (self.splice_marks + [(self.splice_cut_at - self.splice_started, took - moves, took)])[-5:]
        self.splice_cut_at = None
        self.splice_started = None
        if self.usage is not None:
            self.usage.add_splice()
            self.usage.end_of_procedure()
        raw = self._target_c(J)
        if c_target > raw + 0.5:
            self.warnings['catch_up'] = ("joint %d %.0f mm late (min_segment %.0f): the next joints take the rest"
                                         % (k, c_target - raw, self.min_segment))
        else:
            self.warnings.pop('catch_up', None)
        logging.info("p3_job: joint %d at c %.2f (target %.2f, plan %.2f, J %.1f), %.1f s", k, c, c_target, raw, J,
                     took)
    def _unload(self, force):
        inp, sp = self.inp, self.sp
        self.state = 'unloading'
        a = self.cur
        inp.busy = a + 1
        inp._select(a)
        inp.mstepper.do_enable(True)
        inp.out_stepper.do_enable(True)
        self._set('unload', 'retracting the string into input %d' % (a + 1,))
        limit = sp.head + self.unload_extra
        moved, at = self._feed_back(limit)
        inp._settle()
        if self._pressed(inp.btn_home):
            self._fail("home_1 did not release while unloading")
        inp._move(a, -inp.back_off, inp.approach_speed)
        try:
            trig = inp._edge(a, inp.home_endstop, 'home_1', inp.run_on(self.unload_speed) + inp.chunk + inp.back_off + 5.,
                             inp.approach_speed, True)
        except p3_inputs._Stopped:
            raise
        except self.printer.command_error:
            self._fail("home_1 not found again after unloading")
        inp._park(a, trig)
        sp.head, sp.joints = 0., []
        self.segments, self.plan_complete = [], False
        self.state = 'idle'
        self._set('idle', 'unloaded, input %d parked' % (a + 1,))
        self._motors(False)
    def _feed_back(self, limit):
        inp, sp = self.inp, self.sp
        return sp._sync(-limit, self.unload_speed, cond=lambda: not self._pressed(inp.btn_home))
    def _purge_to_clear(self):
        left = self._joints_in_path()
        if not left:
            return 0.
        cn = self._target_c(self.last_e) if self.loaded and self.last_e is not None else self.n0
        return round((max(left) - cn) / max(0.5, self.scale) + 10., 1)
    def _joints_in_path(self):
        # joints the printer has not consumed yet (c beyond the nozzle)
        if not self.joint_c:
            return []
        cn = self._target_c(self.last_e) if (self.loaded and self.last_e is not None) else None
        if cn is None:
            return list(self.joint_c)
        return [c for c in self.joint_c if c > cn]
    # filament exchange while printing (see the top of the file)
    def _swap_request(self, i, reason):
        self.runout_latched.discard(i)
        self.runout_idle.pop(i, None)
        self.swap_n += 1
        cut = i == self.cur
        self.swap = {'n': self.swap_n, 'input': i, 'reason': reason, 'cut': cut, 'stage': 'start', 'action': None,
                     'message': '', 'tries': 0, 'c': None}
        if cut:
            self.calibrating = False
        if not self.loaded:
            self.swap['prep'] = True
            if cut and self.joints_made == 0 and self.sp.head < self.sp.outgoing_gear - 1.:
                # ran out right at the start: the string has not reached the outgoing drive (a cut piece there
                # could not be moved on): all of it is this spool's, it goes back out whole and the new filament is
                # loaded as at the job start
                self.swap.update(cut=False, whole=True)
        logging.info("p3_job: filament exchange %d: input %d (%s)%s%s", self.swap_n, i + 1, reason,
                     ', cut' if cut else '', ' (preparation)' if not self.loaded else '')
    def _swap_set(self, stage, msg):
        self.swap['stage'] = stage
        self.swap['message'] = msg
        self._set('swap', msg)
    def _swap_wait(self, stage, msg, actions, auto=None):
        # the user: the input's button (press) or JOB_SWAP ACTION=; returns the action, None when the job ends.
        # auto(): True = actions[0] without a press
        sw = self.swap
        sw['action'] = None
        self._swap_set(stage, msg)
        self.inp.busy = 0
        while True:
            self._check_stop()
            if self.end_request:
                return None
            if auto is not None and sw['action'] is None and auto():
                return actions[0]
            a = sw['action']
            if a is not None:
                sw['action'] = None
                if a == 'press':
                    return actions[0]
                if a == 'use':
                    j = sw.get('use')
                    if j is not None and j != sw['input'] and self.inp._detected(j):
                        return a
                    self._swap_set(stage, '%s (input %d has no filament: insert it first)' % (msg, (j or 0) + 1))
                    continue
                if a in actions:
                    return a
            self.reactor.pause(self.reactor.monotonic() + 0.1)
    def _swap_room(self, feed):
        # mm the printer still has to take from the buffer before the cut: the cut and the splice push the cut piece
        # (and feed mm more first) into it, the printer may stand still meanwhile
        level = self._level()
        if level is None:
            return 0.
        return level - (self._fill_target() - self._splice_push() - feed)
    def _swap_run(self):
        inp, sp = self.inp, self.sp
        sw = self.swap
        i = sw['input']
        what = {'runout': 'input %d ran out' % (i + 1,), 'manual': 'input %d: exchange' % (i + 1,),
                'missing': 'input %d has no filament (the next splice needs it)' % (i + 1,)}[sw['reason']]
        try:
            if sw.get('whole'):
                return self._swap_whole(i, what)
            if sw['cut'] and sw['c'] is None:
                # the string: never closer than min_segment to the last joint (it would stop in the outgoing gear's
                # nip while the new filament is spliced)
                short = (self.joint_c[-1] + self.min_segment - self._blade_c()) if self.joint_c else 0.
                short = max(0., short)
                if not sw.get('first_checked'):
                    sw['first_checked'] = True
                    if self._swap_splice_first(sw, short, what):
                        return
                if not self.gripped and not self.loaded:
                    r = self._swap_prep_room(sw, short, what)
                    if r == 'grip':
                        return
                    short = r
                while True:
                    self._check_stop()
                    if self.end_request:
                        return self._swap_end()
                    need = self._swap_room(short) if (self.gripped or self.loaded) else 0.
                    if need <= 0.5:
                        break
                    inp.busy = 0
                    self._swap_set('room', '%s: room for the cut, the printer uses %.0f mm first' % (what, need))
                    self._sleep(0.2)
                if short > 0.05:
                    self._swap_set('cut', '%s: %.0f mm on to the last joint\'s distance' % (what, short))
                    self.swap_feeding = True
                    try:
                        self._feed(short, self.feed_speed)
                    finally:
                        self.swap_feeding = False
                    inp._settle()
                self._swap_set('cut', '%s: cutting' % (what,))
                inp.busy = i + 1
                inp._select(i)
                self.splice_started = self.reactor.monotonic()
                self.splice_head0 = sp.head
                try:
                    tail, trig = sp._cut(i)
                    sw['c'] = round(sp.head - tail, 2)
                    sp._align_and_park(i, tail, trig)
                finally:
                    self.splice_started = None
                logging.info("p3_job: exchange %d: input %d cut at c %.2f, parked", sw['n'], i + 1, sw['c'])
            # the old filament out of the input
            if not sw['cut'] and not inp._detected(i) and sw['reason'] != 'runout':
                pass                            # (an input without filament: nothing to eject)
            elif sw['reason'] == 'runout' or sw['tries']:
                while True:
                    auto = (lambda: True) if self._swap_auto_on() and not sw['tries'] else None
                    a = self._swap_wait('eject_wait' if not sw['tries'] else 'eject_failed', (
                        '%s: press %d to drive the rest back out of the input' % (what, i + 1)) if not sw['tries']
                        else sw['message'], ('eject', 'skip'), auto)
                    if a is None:
                        return self._swap_end()
                    if a == 'use':
                        return self._swap_use(sw['use'])
                    if a == 'skip' or self._swap_eject(i, what):
                        break
            else:
                if not self._swap_eject(i, what):
                    while True:
                        a = self._swap_wait('eject_failed', sw['message'], ('eject', 'skip'))
                        if a is None:
                            return self._swap_end()
                        if a == 'use':
                            return self._swap_use(sw['use'])
                        if a == 'skip' or self._swap_eject(i, what):
                            break
            self._swap_new(i, True)
        except BaseException:
            self.swap_feeding = False
            raise
    def _swap_whole(self, i, what):
        # (preparation, the string short of the outgoing drive) out whole, then a new first load: input i again or
        # the one the user chose (it takes input i's pieces)
        inp, sp, sw = self.inp, self.sp, self.swap
        use = None
        while True:
            a = self._swap_wait('eject_wait' if not sw['tries'] else 'eject_failed', (
                '%s before the print: press %d to drive it all back out of the input' % (what, i + 1))
                if not sw['tries'] else sw['message'], ('eject', 'skip'))
            if a is None:
                return self._swap_end()
            if a == 'use':
                use = sw['use']                 # (input i's filament is in the path: out first all the same)
            if a == 'skip' or self._swap_eject(i, what):
                break
        sp.head, sp.joints = 0., []
        k = i                                   # (cur stays: the input bar answers the exchange meanwhile)
        if use is not None:
            sw['old'], sw['input'] = i, use
            self._subst_input(i, use)
            k = use
        msg = 'insert the new filament into input %d (it turns orange), then press %d' % (k + 1, k + 1)
        wait = use is None
        while True:
            if wait:
                a = self._swap_wait('load_wait', msg, ('load',))
                if a is None:
                    return self._swap_end()
                if a == 'use':
                    j = sw['use']
                    sw['old'], sw['input'] = sw.get('old', i), j
                    self._subst_input(k, j)
                    k = j
            wait = True
            self._swap_set('load', 'input %d: loading the filament to home_1' % (k + 1,))
            inp.busy = k + 1
            try:
                inp._check_start(k)
                inp._select(k)
                ms = inp.mstepper
                ms.do_enable(True)
                ms.do_set_position(0.)
                inp.inputs[k]['homed'] = False
                trig = inp._home1_edge(k)
            except self.printer.command_error as e:
                inp.inputs[k]['error'] = ''
                msg = 'loading failed (%s): pull it back a little, press %d to try again' % (e, k + 1)
                continue
            finally:
                inp.busy = 0
            break
        inp._set_zero(trig)
        sp.head, sp.joints = 0., []
        self.cur = k
        sp.cur = k
        inp.encoder.offset_steps = inp.encoder.steps
        # the preparation starts over from the tip at home_1
        self.enc_zeroed = False
        self.tip_at_encoder = None
        self.ref = None
        self.fill_start = None
        self.push_extra = 0.
        self.state = 'preparing'
        logging.info("p3_job: exchange %d: the string went out whole, input %d loaded to home_1 again", sw['n'], k + 1)
        return self._swap_done(k)
    def _swap_new(self, i, wait):
        # the new filament at input i: waits for its button (wait), loads it, splices it on after a cut
        inp, sp, sw = self.inp, self.sp, self.swap
        auto = self._swap_auto_on()
        msg = ('insert the new filament into input %d: it loads by itself (or press %d)' if auto else
               'insert the new filament into input %d (it turns orange), then press %d') % (i + 1, i + 1)
        while True:
            if wait:
                a = self._swap_wait('load_wait', msg, ('load',), self._swap_seen_for(i) if auto else None)
                if a is None:
                    return self._swap_end()
                if a == 'use':
                    return self._swap_use(sw['use'])
            wait = True
            err = self._swap_load(i)
            if err is None:
                break
            msg = '%s; press %d to try again' % (err, i + 1)
        if sw['cut']:
            old = sw.get('old', i)
            heat, comp, cool, key = self._splice_values(old, i)
            self._swap_set('splice', 'input %d: splicing the new filament on (%s)' % (i + 1, key))
            inp.busy = i + 1                    # (the cam moves for the job only with an input busy: p3_cam)
            self.splice_started = self.reactor.monotonic()
            self.splice_head0 = sp.head
            try:
                sp._splice(i, heat, comp, cool)
            finally:
                self.splice_started = None
            self.cur = i
            self.joint_c.append(sw['c'])
            self.swap_c.append(sw['c'])
            self.splices += 1
            if self.usage is not None:
                self.usage.add_splice()
                self.usage.end_of_procedure()
        elif self.cur is not None:
            self._select_busy(self.cur)     # (the input that feeds: the next feed drives it again)
        self._swap_done(i)
    def _swap_auto_on(self):
        # automatic eject / load: while printing (the printer prints on at a low speed meanwhile)
        return self.swap_auto and self.loaded and self.state in ('running', 'paused')
    def _swap_seen_for(self, i):
        # auto(): input i's switch has seen filament for swap_auto_delay s without a break (it was free first: the
        # old rest is out; an error message of a failed load waits for a press)
        st = {'since': None, 'free': not self.inp._detected(i)}
        def auto():
            if not self.inp._detected(i):
                st['since'], st['free'] = None, True
                return False
            now = self.reactor.monotonic()
            if st['since'] is None:
                st['since'] = now
            return st['free'] and now - st['since'] >= self.swap_auto_delay
        return auto
    def _select_busy(self, i):
        # the cam to input i: while the job holds the path the cam only moves with an input busy (p3_cam._job_check)
        inp = self.inp
        if inp.busy:
            return inp._select(i)
        inp.busy = i + 1
        try:
            inp._select(i)
        finally:
            inp.busy = 0
    def _swap_done(self, i):
        sw = self.swap
        for k in (i, sw.get('old')):
            self.runout_latched.discard(k)
            self.runout_idle.pop(k, None)
        self.swap_done = sw['n']
        logging.info("p3_job: exchange %d: input %d done", sw['n'], i + 1)
        goes_on = 'the print goes on' if self.loaded else 'the preparation goes on'
        if 'old' in sw:
            self._set('swap', 'input %d takes the pieces of input %d from now on%s, %s' % (
                i + 1, sw['old'] + 1, ' (spliced on)' if sw['cut'] else '', goes_on))
        else:
            self._set('swap', 'input %d: new filament %s, %s' % (i + 1, 'spliced on' if sw['cut'] else 'in', goes_on))
        self.swap = None
    def _swap_use(self, j):
        # the user chose input j in place of the exchanged input: all its pieces still to come (and those the host
        # sends later) are j's; after a cut j is loaded and spliced on, else nothing moves. The rest of the old
        # filament stays in its input
        sw = self.swap
        i = sw['input']
        sw['old'], sw['input'] = i, j
        n = self._subst_input(i, j)
        logging.info("p3_job: exchange %d: input %d replaces input %d (%d pieces)", sw['n'], j + 1, i + 1, n)
        if not sw['cut']:
            if self.cur is not None:
                self._select_busy(self.cur)
            return self._swap_done(j)
        return self._swap_new(j, False)
    def _subst_input(self, i, j):
        # pieces of input i not cut yet -> input j (the one at the nozzle too when i feeds: its rest is spliced
        # over to j); neighbours of the same input merge (that joint goes). Returns the pieces changed
        for k, v in list(self.subst.items()):
            if v == i:
                self.subst[k] = j
        self.subst[i] = j
        k0 = self.joints_made
        first = k0 if self.cur == i else k0 + 1
        segs = [list(x) for x in self.segments]
        n = 0
        for k in range(first, len(segs)):
            if segs[k][0] == i:
                segs[k][0] = j
                n += 1
        out = segs[:k0]
        for x in segs[k0:]:
            if len(out) > k0 and out[-1][0] == x[0]:
                out[-1][1] += x[1]
            else:
                out.append(x)
        self.segments = out
        return n
    def _swap_prep_room(self, sw, short, what):
        # preparation, the tip free: nothing takes filament, the cut piece's push (feed to the last joint's
        # distance + the splice) moves the tip on instead. Before the extruder (printer's stored calibration
        # only) it must stay hold_margin short of the load position: the string goes back first, as far as the
        # last joint allows (min_segment before the blade). Not far enough: the exchange waits until the printer
        # holds the filament ('grip'), then it goes on as while printing. Returns the feed to the last joint's
        # distance after the move back
        if self.state == 'loading':
            # the tip waits at the load position: the printer may be taking it in already (its extruder can hold
            # it before the host knows): never pulled back there. The exchange waits for the grip
            sw['wait_grip'] = True
            self._swap_set('room', '%s: waits until the printer holds the filament' % (what,))
            logging.info("p3_job: exchange %d waits for the printer's grip (tip at the load position)", sw['n'])
            return 'grip'
        if self.stored_cal is None or self.tip_at_encoder is None:
            return short
        enc = self._enc()
        over = enc + short + self._splice_push() + self.hold_margin - self.load_out_job
        if over <= 0.:
            return short
        slack = self._swap_back_slack()
        if slack < over:
            # the tip is pushed on to the load position (a few cm of the rest), the printer takes it, then the cut
            sw['wait_grip'] = True
            self._swap_set('room', '%s: waits until the printer holds the filament (a joint is too close to the'
                                   ' blade to pull the string back %.0f mm)' % (what, over))
            logging.info("p3_job: exchange %d waits for the grip: the tip would go %.1f mm too far, the string can go"
                         " back %.1f mm", sw['n'], over, max(0., slack))
            return 'grip'
        self._swap_set('room', '%s: the string %.0f mm back first (the splice pushes the free tip on)' % (what, over))
        self.inp.busy = self.cur + 1
        goal = enc - over
        self.sp._sync(-(over + self.buffer_capacity), self.tip_back_speed, cond=lambda: self._enc() <= goal + 0.2)
        self.inp._settle()
        back = enc - self._enc()
        logging.info("p3_job: exchange %d: the string %.1f mm back before the cut (tip %.1f -> %.1f mm past the"
                     " encoder)", sw['n'], back, enc, enc - back)
        # (the buffer loop gave its slack first: filled again before the tip is pushed on, else the push's
        # encoder check takes the refill for a blocked path)
        self.ref = None
        self.fill_start = None
        if self.joint_c:
            short = max(0., self.joint_c[-1] + self.min_segment - self._blade_c())
        return short
    def _swap_back_slack(self):
        # how far the string may go back before the cut: the last joint stays min_segment ahead of the blade
        return (self._blade_c() - (self.joint_c[-1] + self.min_segment)) if self.joint_c else 1e9
    def _swap_splice_first(self, sw, short, what):
        # the next planned cut is so close that a joint of the exchange before it would make it late (min_segment):
        # the planned splice first (it cuts and parks the input anyway), then the exchange without a cut. A spool that
        # ran out: only as far as its rest surely reaches past the blade (from its presence switch, at least the park
        # length before home_1, less what the stopped feed ran on)
        nj = self._next_joint()
        if nj is None or nj[1] == sw['input'] or not self.inp._detected(nj[1]):
            return False
        R = nj[0] - self._blade_c()
        lim = short + self.min_segment
        if sw['reason'] == 'runout':
            reach = (self.inp._park_len(sw['input']) + self._geo('cutter_blade', -20.6)
                     - self.inp.run_on(self._refill_v()) - self.swap_clearance)
            lim = min(lim, reach)
        if R > lim:
            return False
        sw['cut'] = False
        sw['wait_splice'] = True
        self._swap_set('splice_first', '%s: the planned splice to input %d first (%.0f mm)' % (what, nj[1] + 1, R))
        logging.info("p3_job: exchange %d: the planned joint %d first (cut %.1f mm ahead)", sw['n'],
                     self.joints_made + 1, R)
        return True
    def _swap_end(self):
        # the print ended during the exchange: after the cut the string's tail is in the splice core, the input
        # parked; JOB_CUTOFF only pushes that piece out (no second cut)
        sw = self.swap
        if sw['cut'] and sw['c'] is not None and self.end_cut is None:
            self.end_cut = 'push'
            self.end_left = self.sp.outgoing_gear + self.sp.grip - self.sp.splice_at
            self.end_trig = None
        logging.info("p3_job: exchange %d ended with the job (%s)", sw['n'], sw['stage'])
        self.swap = None
    def _swap_eject(self, i, what):
        # the rest of the old filament back out of input i: until the presence switch has seen it and is free again
        inp, sw = self.inp, self.swap
        sw['tries'] += 1
        self._swap_set('eject', '%s: driving the rest back out of the input' % (what,))
        inp.busy = i + 1
        inp._select(i)
        ms = inp.mstepper
        ms.do_enable(True)
        fail = None
        try:
            if not inp._detected(i):
                # ran out: the rest's end is past the presence switch, it comes back to it first
                moved, at = inp._flow(i, [(ms, 1.)], -self.swap_eject_max, inp.unload_speed,
                                      cond=lambda: inp._detected(i))
                inp._settle()
                if at is None and not inp._detected(i):
                    fail = "nothing came back to the switch in %.0f mm" % (abs(moved),)
                else:
                    # its end clear of the switch lever first (an end at the lever can flicker: the unload would
                    # take a flicker for the string's tip passing)
                    inp._move(i, -self.swap_eject_clear, inp.unload_speed)
                    inp._settle()
            if fail is None:
                inp._do_unload(i)
                inp._settle()
                if inp._detected(i):
                    fail = "input %d still detects filament" % (i + 1,)
        except self.printer.command_error as e:
            fail = str(e)
        inp.busy = 0
        inp.inputs[i]['homed'] = False
        inp.inputs[i]['error'] = ''
        if fail is not None:
            sw['message'] = ('eject failed (%s): press %d to try again, or take it out by hand and skip'
                             % (fail, i + 1))[:160]
            logging.info("p3_job: exchange %d: %s", sw['n'], sw['message'])
            return False
        return True
    def _swap_load(self, i):
        # the new filament: homed to its park position when the path is free for it (cut), else only detected (the
        # string of the input that feeds is in the path: homed at its next splice). Returns None or what went wrong
        inp = self.inp
        if not inp._detected(i):
            return 'no filament at input %d' % (i + 1,)
        if not self.swap['cut']:
            inp.inputs[i]['homed'] = False
            return None
        self._swap_set('load', 'input %d: loading the new filament' % (i + 1,))
        inp.busy = i + 1
        inp._select(i)
        ms = inp.mstepper
        ms.do_enable(True)
        ms.do_set_position(0.)
        inp.inputs[i]['homed'] = False
        # position unknown: searched to home_1 (homing moves: the drive stops at the trigger, the string's tail
        # waiting at splice_at in the core is not reached)
        v = inp.search_speed
        try:
            inp._check_start(i)
            inp._feed_to_home(i, v)
            inp._home_edge_and_park(i)
        except self.printer.command_error as e:
            inp.inputs[i]['error'] = ''
            return 'loading failed (%s): pull it back a little' % (e,)
        finally:
            inp.busy = 0
        return None
    cmd_JOB_SWAP_help = ("Filament exchange while printing: JOB_SWAP INPUT=<n> [ACTION=start (default without one) |"
                         " eject | skip (taken out by hand) | load | use (INPUT takes the exchanged input's pieces)]")
    def cmd_JOB_SWAP(self, gcmd):
        i = gcmd.get_int('INPUT', minval=1, maxval=self.inp.active) - 1
        sw = self.swap
        action = gcmd.get('ACTION', 'start' if sw is None else 'press').lower()
        if action == 'start':
            if sw is not None:
                raise gcmd.error("JOB_SWAP: input %d is being exchanged" % (sw['input'] + 1,))
            if not self._swap_touchable():
                raise gcmd.error("JOB_SWAP: no print running (job %s)" % (self.state,))
            self._swap_request(i, 'manual')
            gcmd.respond_info("JOB: exchanging input %d" % (i + 1,))
            return
        if action == 'use':
            # INPUT = the input to use in place of the one being exchanged
            if sw is None or sw['input'] == i:
                raise gcmd.error("JOB_SWAP: ACTION=use needs an exchange of another input")
            if sw['stage'] not in SWAP_CHOOSE:
                raise gcmd.error("JOB_SWAP: the exchange of input %d is busy (%s)" % (sw['input'] + 1, sw['stage']))
            sw['use'] = i
            sw['action'] = 'use'
            gcmd.respond_info("JOB: input %d in place of input %d" % (i + 1, sw['input'] + 1))
            return
        if sw is None or sw['input'] != i:
            raise gcmd.error("JOB_SWAP: input %d is not being exchanged" % (i + 1,))
        if action not in ('press', 'eject', 'skip', 'load'):
            raise gcmd.error("JOB_SWAP: ACTION=%s unknown" % (action,))
        sw['action'] = action
        gcmd.respond_info("JOB: exchange input %d: %s" % (i + 1, action))
    # commands
    cmd_JOB_ADD_SEGMENTS_help = "Add segments to the splice plan: SEGMENTS=<input>:<mm>,... [LAST=0|1]"
    def cmd_JOB_ADD_SEGMENTS(self, gcmd):
        if self.state not in ('idle',) + ACTIVE:
            raise gcmd.error("JOB_ADD_SEGMENTS: job %s (JOB_RESET / JOB_UNLOAD first)" % (self.state,))
        if self.plan_complete:
            raise gcmd.error("JOB_ADD_SEGMENTS: the plan is already complete (LAST=1)")
        new = self._parse_segments(gcmd.get('SEGMENTS'), self.inp.active)
        for x in new:
            x[0] = self.subst.get(x[0], x[0])      # an exchange chose another input for this one
        segs = [list(s) for s in self.segments]
        for s in new:
            if segs and segs[-1][0] == s[0]:
                segs[-1][1] += s[1]             # same input again: no joint
            else:
                segs.append(s)
        prev_segments = self.segments
        self.segments = segs
        err = self._check_plan(first=self.state != 'idle')     # idle: LEAD comes with JOB_START
        if err is None and self.state in ACTIVE and self.sp.head > 0. and prev_segments:
            # the joint the new segments add at the old plan end must still be ahead of the blade. Only that one:
            # the joints already planned are not changed by appending, and the blade passes a joint's target for a
            # moment in every splice cycle (cut position, align, push), so checking the next joint refused chunks
            # at random and the rest of the plan was lost
            t = self._joint_targets()
            k = len(prev_segments) - 1
            if k < len(t) and k >= self.joints_made:
                c = self._target_c(t[k][0])
                if self.joint_c and k == self.joints_made and k > 0:
                    c = max(c, self.joint_c[-1] + self.min_segment)
                if c < self._blade_c() - 0.5:
                    err = "too late, the blade is already %.0f mm past the joint at the end of the plan" % (
                        self._blade_c() - c,)
        if err is not None:
            self.segments = prev_segments
            raise gcmd.error("JOB_ADD_SEGMENTS: " + err)
        self.plan_complete = bool(gcmd.get_int('LAST', 0, minval=0, maxval=1))
        gcmd.respond_info("JOB: %d segments, %.0f mm planned%s" % (
            len(self.segments), self._plan_total(), " (complete)" if self.plan_complete else ""))
    cmd_JOB_START_help = "Start the print job: JOB_START [MATERIALS=<input>:<name>,...] [LEAD=0] [SCALE=<a>]" \
                         " [LOAD_OUT=<mm>] [END_OUT=<mm>: last cut past the plan, 0 = none] [NAME=<id>]" \
                         " [TO_EXTRUDER=<mm> PATH=<mm>: the printer's stored calibration, shown while loading]" \
                         " (segments from JOB_ADD_SEGMENTS)"
    def cmd_JOB_START(self, gcmd):
        if self.state != 'idle':
            raise gcmd.error("JOB_START: job %s" % (self.state,))
        if not self.segments:
            raise gcmd.error("JOB_START: no segments (JOB_ADD_SEGMENTS first)")
        inp = self.inp
        if inp.busy or inp.lock or self.sp.running or self.sp.session is not None:
            raise gcmd.error("JOB_START: the P3 is busy (%s)" % (inp.lock or 'another procedure',))
        segs, complete = self.segments, self.plan_complete
        self.scale_review = None        # not answered: the new value stays pending (SAVE_CONFIG)
        self._reset_job()
        self.segments, self.plan_complete = segs, complete
        mats = gcmd.get('MATERIALS', '')
        for part in [p for p in mats.split(',') if p.strip()]:
            m = re.match(r'^(\d+):(.+)$', part.strip())
            if not m:
                raise gcmd.error("JOB_START: bad material '%s' (input:name)" % (part,))
            self.materials[int(m.group(1)) - 1] = m.group(2)
        self.lead = gcmd.get_float('LEAD', 0., minval=0., maxval=5000.)
        self.job_offset = gcmd.get_float('SPLICE_OFFSET', None)    # the offset the host planned this job with
        self.n0 = self.lead
        self.scale = gcmd.get_float('SCALE', self.scale_default, minval=1. - self.max_scale_dev,
                                    maxval=1. + self.max_scale_dev)
        self.scale0 = self.scale
        self.job_name = gcmd.get('NAME', '')
        # SPARES=5,6: stand-ins for an automatic exchange (the printer host's swap_match): homed while preparing
        sp_ = [x for x in gcmd.get('SPARES', '').split(',') if x.strip()]
        try:
            self.spares = sorted(set(int(x) - 1 for x in sp_ if 1 <= int(x) <= self.inp.active))
        except ValueError:
            raise gcmd.error("JOB_START: SPARES=<input>,<input>...")
        self.match_ask = None
        self.load_out_job = gcmd.get_float('LOAD_OUT', self.load_out, minval=0., maxval=3000.)
        # END_OUT=0: no last cut (the job runs past its plan, e.g. a calibration; JOB_CUTOFF after it)
        self.end_out_job = gcmd.get_float('END_OUT', self.end_out, minval=0., maxval=1000.)
        # the printer's stored calibration (encoder -> extruder gears / -> nozzle), shown while loading by hand
        te = gcmd.get_float('TO_EXTRUDER', None, minval=0., maxval=5000.)
        pa = gcmd.get_float('PATH', None, minval=0., maxval=5000.)
        self.cal_hotend = gcmd.get_float('HOTEND', None, minval=0., maxval=5000.)
        self.stored_cal = None if te is None or pa is None else {'to_extruder': te, 'path': pa}
        err = self._check_plan()
        if err is not None:
            raise gcmd.error("JOB_START: " + err)
        for i, j in enumerate(self._joint_targets()):
            self._splice_values(self.segments[i][0], j[1])        # settings valid for every pair
        self.state = 'preparing'
        self._start_task(self._run)
        gcmd.respond_info("JOB: started (%d segments, first input %d)" % (len(self.segments),
                                                                          self.segments[0][0] + 1))
    cmd_JOB_LOADED_help = "The printer has loaded the filament; the print starts at E=0:" \
                          " JOB_LOADED [NOZZLE=<string mm at the nozzle>] | [PATH=<encoder to nozzle mm>]"
    def cmd_JOB_LOADED(self, gcmd):
        if self.state not in ('loading', 'running', 'paused') or self.loaded:
            raise gcmd.error("JOB_LOADED: job %s%s" % (self.state, ' (already loaded)' if self.loaded else ''))
        path = gcmd.get_float('PATH', None, minval=0.)
        if path is not None:
            self.n0 = self._enc() - path
        else:
            self.n0 = gcmd.get_float('NOZZLE', self.n0)
        if self.joints_made and abs(self.n0 - self.lead) > 5.:
            self.warnings['load'] = ("string at the nozzle %.0f mm, the joints made before loading assumed %.0f"
                                     % (self.n0, self.lead))
        if self.joints_made:
            first = self.joint_c[0]
            if first < self.n0 - 1.:
                raise gcmd.error("JOB_LOADED: the first joint (%.0f) is already past the nozzle (%.0f)"
                                 % (first, self.n0))
        self.loaded = True
        self.syncs = [(self.reactor.monotonic(), 0.)]
        self.last_e = 0.
        self.state = 'running'
        gcmd.respond_info("JOB: loaded, string at the nozzle %.1f mm from the tip" % (self.n0,))
    cmd_JOB_SYNC_help = ("Printer plan position (filament consumed since the print start): JOB_SYNC E=<mm>"
                         " [T=<time of E on this host's clock>]")
    def cmd_JOB_SYNC(self, gcmd):
        e = gcmd.get_float('E')
        t = gcmd.get_float('T', None)
        if not self.loaded or self.state not in ACTIVE + ('ended', 'aborted', 'error'):
            return                          # (after the end: purges before JOB_UNLOAD still count)
        now = self.reactor.monotonic()
        if t is not None and now - 10. < t <= now + 0.05:
            now = min(t, now)               # the printer host knows when it read E (clock offset measured there)
        if self.syncs and now <= self.syncs[-1][0]:
            return
        if self.last_e is not None and e < self.last_e - 50.:
            self.warnings['sync'] = "E went back %.1f mm" % (self.last_e - e,)
        self.syncs.append((now, e))
        self.syncs = [s for s in self.syncs if s[0] >= now - 60.][-200:]
        self.last_e = e
        if not self.enc_track or e - self.enc_track[-1][0] >= 10.:
            self.enc_track = (self.enc_track + [[round(e, 1), round(self._enc(), 1)]])[-200:]
    cmd_JOB_REF_help = "The printer's E at a buffer reference (status ref_pending): JOB_REF ID=<id> E=<mm>"
    def cmd_JOB_REF(self, gcmd):
        rid = gcmd.get_int('ID')
        e = gcmd.get_float('E')
        for ev in reversed(self.events):
            if ev.get('id') == rid:
                if not ev['exact']:
                    logging.info("p3_job: buffer reference %d: E %s -> %.2f (printer)", rid, ev['e'], e)
                    self._correct_event(ev, e)
                return
    cmd_JOB_FEED_help = "While the job waits for loading: push the tip further out (LENGTH > 0) or back (< 0, only" \
                        " what was pushed beyond LOAD_OUT and only before the extruder holds it): JOB_FEED LENGTH=<mm> [SPEED=<mm/s>];" \
                        " JOB_FEED GRIPPED=1: the printer's extruder holds the tip now"
    def cmd_JOB_FEED(self, gcmd):
        if self.state != 'loading' or self.loaded:
            raise gcmd.error("JOB_FEED: only while the job waits for loading (job %s)" % (self.state,))
        if gcmd.get_int('GRIPPED', 0):
            self.gripped = True
        length = gcmd.get_float('LENGTH', 0., minval=-500., maxval=500.)
        if length:
            self.push_speed = gcmd.get_float('SPEED', None, above=0., maxval=self.feed_speed)
        if length < 0.:
            if self.gripped:
                raise gcmd.error("JOB_FEED: the printer's extruder holds the filament, no retracting now")
            room = self._enc() + self.push_extra - self.load_out_job
            if room < 0.5:
                raise gcmd.error("JOB_FEED: the tip is at the load position (%.0f mm past the encoder), no further back"
                                 % (self.load_out_job,))
            length = max(length, -room)
        self.push_extra += length
    REQUESTS = {'extrude': ('LENGTH',), 'grab_test': ('LENGTH',), 'color_seen': (), 'load_retry': (), 'heat': ('TEMP',),
                'cool': (), 'calibrate': ('A', 'B', 'LOAD_OUT', 'MATERIAL'),
                'extruder_cal': ('A', 'LOAD_OUT', 'MATERIAL'), 'cal_save': (), 'cal_discard': (),
                'to_color': ('HOTEND', 'TEMP'), 'match_ok': (), 'match_abort': ()}
    cmd_JOB_REQUEST_help = "Screen wizard -> printer host: JOB_REQUEST ACTION=extrude|grab_test LENGTH=<mm> | color_seen |" \
                           " load_retry | heat TEMP=<C> | cool | calibrate A= B= LOAD_OUT= MATERIAL= |" \
                           " extruder_cal A= LOAD_OUT= MATERIAL= | cal_save | cal_discard |" \
                           " to_color HOTEND=<mm extruder -> nozzle> TEMP="
    def cmd_JOB_REQUEST(self, gcmd):
        action = gcmd.get('ACTION').lower()
        if action not in self.REQUESTS:
            raise gcmd.error("JOB_REQUEST: ACTION must be one of %s" % (', '.join(sorted(self.REQUESTS)),))
        params = {}
        for k in self.REQUESTS[action]:
            if k == 'MATERIAL':
                params[k.lower()] = self._mat_key(gcmd.get(k, 'PLA')).upper()
            elif k in ('A', 'B'):
                params[k.lower()] = gcmd.get_int(k, minval=1, maxval=8)
            elif k == 'LENGTH':
                params['length'] = gcmd.get_float(k, minval=-50., maxval=200.)
            elif k == 'TEMP':
                params['temp'] = gcmd.get_float(k, minval=0., maxval=320.)
            else:
                params[k.lower()] = gcmd.get_float(k, minval=0., maxval=3000.)
        if action in ('extrude', 'grab_test') and abs(params['length']) < 0.01:
            raise gcmd.error("JOB_REQUEST: %s needs LENGTH (negative: the extruder retracts)" % (action,))
        if action in ('calibrate', 'extruder_cal') and self.state not in ('idle', 'done'):
            raise gcmd.error("JOB_REQUEST: %s only without a job (job %s)" % (action, self.state))
        self.req_seq += 1
        self.requests = (self.requests + [[self.req_seq, action, params]])[-5:]
        self.req_msg = ''
    cmd_JOB_REQUEST_DONE_help = "The printer host handled a screen request: JOB_REQUEST_DONE ID=<id> [MSG=<text>]"
    def cmd_JOB_REQUEST_DONE(self, gcmd):
        rid = gcmd.get_int('ID')
        self.requests = [r for r in self.requests if r[0] != rid]
        self.req_msg = gcmd.get('MSG', '')
    cmd_JOB_CAL_help = "Extruder calibration result from the printer host, for the screen: JOB_CAL TO_EXTRUDER=<mm>" \
                       " PATH=<mm> [OLD_TO_EXTRUDER=<mm> OLD_PATH=<mm>] (waits for save / discard) |" \
                       " JOB_CAL STATE=saved|discarded | JOB_CAL EXPECT=<mm encoder -> nozzle> MARGIN=<mm>" \
                       " AUTO=0|1 (where the colour change is expected; AUTO=1: the printer extrudes by itself) |" \
                       " JOB_CAL SCALE_MAX= SCALE_SPAN= SCALE_REFS= TUBE= HOTEND= (scale step, lengths saved)"
    def cmd_JOB_CAL(self, gcmd):
        st = gcmd.get('STATE', '')
        if st:
            if self.ext_cal is None or st not in ('saved', 'discarded'):
                raise gcmd.error("JOB_CAL: no result, or STATE not saved / discarded")
            self.ext_cal = dict(self.ext_cal, state=st)
            return
        ex = gcmd.get_float('EXPECT', None, minval=0., maxval=9000.)
        if ex is not None:
            self.cal_expect = {'path': ex, 'margin': gcmd.get_float('MARGIN', 10., minval=0., maxval=100.),
                               'auto': bool(gcmd.get_int('AUTO', 0))}
            return
        if gcmd.get_float('SCALE_MAX', None) is not None:
            self.cal_run = {k.lower(): gcmd.get_float(k, 0., minval=0., maxval=9000.)
                            for k in ('SCALE_MAX', 'SCALE_SPAN', 'SCALE_REFS', 'TUBE', 'HOTEND')}
            return
        te = gcmd.get_float('TO_EXTRUDER', minval=0., maxval=5000.)
        pa = gcmd.get_float('PATH', minval=te, maxval=5000.)
        self.ext_cal = {'state': 'wait', 'to_extruder': te, 'path': pa,
                        'old_to_extruder': gcmd.get_float('OLD_TO_EXTRUDER', None, minval=0., maxval=5000.),
                        'old_path': gcmd.get_float('OLD_PATH', None, minval=0., maxval=5000.)}
    cmd_JOB_HOST_help = "The printer host's nozzle data for the screen: JOB_HOST NOZZLE= TARGET= MIN= PRINTING=0|1"
    def cmd_JOB_HOST(self, gcmd):
        # HEAT: the print file's nozzle temperature, ASK=1: the printer host asks to heat the nozzle for loading,
        # ASK=2: the extruder did not take the filament: try again (JOB_REQUEST ACTION=load_retry) or stop
        self.host_info = {'nozzle': gcmd.get_float('NOZZLE', None), 'target': gcmd.get_float('TARGET', None),
                          'min': gcmd.get_float('MIN', None), 'printing': bool(gcmd.get_int('PRINTING', 0)),
                          'heat': gcmd.get_float('HEAT', 0.), 'ask': gcmd.get_int('ASK', 0),
                          'offset': gcmd.get_float('OFFSET', None)}     # its splice_offset (moonraker.conf)
        self.host_seen = self.reactor.monotonic()
    cmd_JOB_MATCH_ASK_help = "The printer host asks (screen): automatic filament exchange with these inputs:" \
                             " JOB_MATCH_ASK MATCH=<input>-<rrggbb>-<material>-<in>.<in>,... [EMPTY=<in>.<in>] |" \
                             " CLEAR=1 (answer: JOB_REQUEST ACTION=match_ok|match_abort)"
    def cmd_JOB_MATCH_ASK(self, gcmd):
        if gcmd.get_int('CLEAR', 0):
            self.match_ask = None
            return
        rows = []
        for part in [x for x in gcmd.get('MATCH').split(',') if x]:
            f = part.split('-')
            if len(f) != 4:
                raise gcmd.error("JOB_MATCH_ASK: MATCH=<input>-<rrggbb>-<material>-<in>.<in>,...")
            rows.append({'input': int(f[0]), 'colour': '#' + f[1], 'material': f[2],
                         'with': [int(k) for k in f[3].split('.') if k]})
        self.match_ask = {'rows': rows, 'empty': [int(k) for k in gcmd.get('EMPTY', '').split('.') if k]}
    cmd_JOB_PREP_help = "The printer host's pre-processing of a print file (check + splice plan), for the screen:" \
                        " JOB_PREP PERCENT=<0..100> [FILE=<name>]"
    def cmd_JOB_PREP(self, gcmd):
        self.prep_info = {'percent': gcmd.get_int('PERCENT', minval=0, maxval=100),
                          'file': gcmd.get('FILE', (self.prep_info or {}).get('file') or ''),
                          't': self.reactor.monotonic()}
    cmd_JOB_SHIFT_help = "The printer extruded E mm outside the plan (macros): the joints not cut yet move by it:" \
                         " JOB_SHIFT E=<mm>"
    def cmd_JOB_SHIFT(self, gcmd):
        if self.state not in ACTIVE or not self.segments:
            raise gcmd.error("JOB_SHIFT: job %s" % (self.state,))
        d = gcmd.get_float('E')
        # the segment at the nozzle, but never one whose end joint is already cut
        k, J = 0, 0.
        e = self.last_e or 0.
        for k, sg in enumerate(self.segments):
            J += sg[1]
            if J > e:
                break
        k = max(k, self.joints_made)
        if k >= len(self.segments):
            return
        if self.segments[k][1] + d <= 0.:
            raise gcmd.error("JOB_SHIFT: segment %d would be %.1f mm" % (k + 1, self.segments[k][1] + d))
        self.segments[k][1] += d
        self.shift += d
        gcmd.respond_info("JOB: segment %d %+.1f mm (shift %+.1f in all)" % (k + 1, d, self.shift))
    cmd_JOB_PAUSE_help = "Hold feeding and splicing (a running splice finishes)"
    def cmd_JOB_PAUSE(self, gcmd):
        if self.state not in ('loading', 'running'):
            raise gcmd.error("JOB_PAUSE: job %s" % (self.state,))
        self.paused = True
        self.state = 'paused'
    cmd_JOB_RESUME_help = "Allow feeding and splicing again"
    def cmd_JOB_RESUME(self, gcmd):
        if self.state != 'paused':
            raise gcmd.error("JOB_RESUME: job %s" % (self.state,))
        self.paused = False
        self.state = 'running' if self.loaded else 'loading'
    cmd_JOB_END_help = "Print over: stop producing (then JOB_UNLOAD)"
    def cmd_JOB_END(self, gcmd):
        if self.state not in ACTIVE:
            raise gcmd.error("JOB_END: job %s" % (self.state,))
        self.end_request = True
        self.paused = False
        self.state = 'ending'
        # the fitted scale is the start value of the next job (joints made before loading use it); with the
        # encoder track from the buffer references over a long span, not the track's local window
        rs = self._ref_scale() if self.track_on else None
        if rs is not None:
            self.scale = rs
        if self.fit is not None and 'scale' not in self.warnings:
            old_default, old_sigma = self.scale_default, self.scale_sigma_default
            self.scale_default = round(self.scale, 5)
            self.scale_sigma_default = min(self.scale_sigma_default, 0.002)
            cf = self.printer.lookup_object('configfile')
            if self.scale_review is None:
                # what to go back to on discard: the values before (in the file's SAVE_CONFIG block or pending)
                self.scale_review = {'old': old_default, 'old_sigma': old_sigma, 'before': self._autosave_get()}
            self.scale_review.update(new=round(self.scale, 5), n=self.fit['n'])
            cf.set(self.name, 'scale', "%.5f" % (self.scale,))
            cf.set(self.name, 'scale_sigma', "%.4f" % (self.scale_sigma_default,))
            if self.enc_k_n:
                # the encoder scale measured on the buffer_min references: the next job's start value
                self.scale_review.setdefault('old_k', self.enc_k_default)
                self.enc_k_default = round(self.enc_k, 5)
                cf.set(self.name, 'encoder_scale', "%.5f" % (self.enc_k,))
            gcmd.respond_info("JOB: scale %.5f from %d buffer references (SAVE_CONFIG to keep)"
                              % (self.scale, self.fit['n']))
    def _autosave_get(self):
        a = getattr(self.printer.lookup_object('configfile'), 'autosave', None)
        if a is None:
            return {}
        fc, pend = a.fileconfig, a.status_save_pending.get(self.name) or {}
        return {k: (fc.get(self.name, k) if fc.has_section(self.name) and fc.has_option(self.name, k) else None,
                    k in pend) for k in ('scale', 'scale_sigma', 'encoder_scale')}
    def _review_check(self, gcmd, cmd):
        if self.scale_review is None:
            raise gcmd.error("%s: no fitted scale to save or discard" % (cmd,))
        if self.state in ACTIVE or self.task_running:
            raise gcmd.error("%s: job %s" % (cmd, self.state))
    cmd_JOB_SCALE_SAVE_help = "Keep the scale the last job fitted: SAVE_CONFIG (Klipper restarts)"
    def cmd_JOB_SCALE_SAVE(self, gcmd):
        self._review_check(gcmd, 'JOB_SCALE_SAVE')
        self.scale_review = None
        self.printer.lookup_object('gcode').run_script_from_command('SAVE_CONFIG')
    cmd_JOB_SCALE_DISCARD_help = "Forget the scale the last job fitted: the one before stays (no restart)"
    def cmd_JOB_SCALE_DISCARD(self, gcmd):
        self._review_check(gcmd, 'JOB_SCALE_DISCARD')
        r, self.scale_review = self.scale_review, None
        a = getattr(self.printer.lookup_object('configfile'), 'autosave', None)
        if a is None:
            r['before'] = {}
            pend = {}
        else:
            pend = dict(a.status_save_pending)
        sec = dict(pend.get(self.name) or {})
        for k, (val, was_pending) in r['before'].items():
            if val is None:
                if a.fileconfig.has_section(self.name) and a.fileconfig.has_option(self.name, k):
                    a.fileconfig.remove_option(self.name, k)
            else:
                a.fileconfig.set(self.name, k, val)
            if was_pending:
                sec[k] = val
            else:
                sec.pop(k, None)
        if sec:
            pend[self.name] = sec
        else:
            pend.pop(self.name, None)
        if a is not None:
            a.status_save_pending = pend
            a.save_config_pending = bool(pend)
        self.scale_default, self.scale_sigma_default = r['old'], r['old_sigma']
        self.enc_k_default = r.get('old_k', self.enc_k_default)
        gcmd.respond_info("JOB: scale %.5f discarded, %.5f stays" % (r['new'], r['old']))
    cmd_JOB_UNLOAD_help = "Retract the string into the current input and park it (after JOB_END; the printer" \
                          " has released the filament): JOB_UNLOAD [FORCE=0]"
    def cmd_JOB_UNLOAD(self, gcmd):
        if self.task_running or self.state not in ('ended', 'aborted', 'error'):
            raise gcmd.error("JOB_UNLOAD: job %s%s" % (self.state, ' (busy)' if self.task_running else ''))
        if self.cur is None:
            raise gcmd.error("JOB_UNLOAD: nothing loaded by this job")
        left = self._joints_in_path()
        force = gcmd.get_int('FORCE', 0, minval=0, maxval=1)
        if self.state != 'ended' and not force:
            raise gcmd.error("JOB_UNLOAD: the job ended with '%s' (%s): the string may be cut or half spliced;"
                             " check the path, then FORCE=1 (or clear it by hand and JOB_RESET)"
                             % (self.state, self.error))
        if left and not force:
            raise gcmd.error("JOB_UNLOAD: %d joint(s) still in the path (would be pulled into input %d):"
                             " purge %.0f mm through the printer first, or FORCE=1"
                             % (len(left), self.cur + 1, self._purge_to_clear()))
        self.error = ''
        self.inp.lock = "the job is unloading"
        self._start_task(lambda: self._unload(force))
        gcmd.respond_info("JOB: unloading")
    cmd_JOB_CUTOFF_help = "End of the print without retraction: cut the string at the P3, push the cut" \
                          " piece's tail to the outgoing gear, park the input; the rest stays in the printer and" \
                          " is pulled out there: JOB_CUTOFF [FORCE=0] [WAIT=<s>: the printer extrudes meanwhile," \
                          " the piece goes out as it makes room] [UNCLAMP=1: always ask to unclamp the tube first]"
    def cmd_JOB_CUTOFF(self, gcmd):
        if self.task_running or self.state not in ('ended', 'aborted', 'error'):
            raise gcmd.error("JOB_CUTOFF: job %s%s" % (self.state, ' (busy)' if self.task_running else ''))
        if self.cur is None:
            raise gcmd.error("JOB_CUTOFF: nothing loaded by this job")
        if self.state != 'ended' and not gcmd.get_int('FORCE', 0, minval=0, maxval=1):
            raise gcmd.error("JOB_CUTOFF: the job ended with '%s' (%s): check the path, then FORCE=1"
                             % (self.state, self.error))
        wait = gcmd.get_float('WAIT', 0., minval=0., maxval=600.)
        self.error = ''
        self.inp.lock = "the job is cutting off"
        self.unclamped = False
        ask = bool(gcmd.get_int('UNCLAMP', 0, minval=0, maxval=1))
        self._start_task(lambda: self._cutoff(wait, ask))
        gcmd.respond_info("JOB: cutting off")
    def _cutoff(self, wait=0., ask=False):
        # after the job (cancel / error, or a job ended before the last cut): cut now, push the piece out as
        # far as the buffer has room (the printer stands); the rest is pulled out at the printer. ask: always with
        # the tube unclamped (the printer retracts after it)
        inp, sp = self.inp, self.sp
        if self.end_cut is None:
            self.state = 'unloading'
            a = self.cur
            inp.busy = a + 1
            inp._select(a)
            self._motors(True)
            self._set('cut', 'cutting input %d off' % (a + 1,))
            tail, self.end_trig = sp._cut(a)
            self.end_left = sp.outgoing_gear + sp.grip - tail
            self.end_cut = 'push'
        self.state = 'unloading'
        until = self.reactor.monotonic() + wait
        while self.end_cut == 'push' and not ask:
            self._check_stop()
            if not self._end_push_step(stand=True):
                if self.reactor.monotonic() >= until:
                    break
                self._set('end', 'waiting for the printer to make room (%.0f mm to push)' % (self.end_left,))
                self._sleep(0.3)
        if self.end_cut != 'done' or ask:
            # no room left: the piece stays in the P3 (motors off, the printer side pulls it through). The cut
            # input is not spliced to it: home it from the cut position and retract it to its park position
            # (home_1 still sees the piece, so no home_1 check)
            if self.end_trig is not None:
                inp.busy = self.cur + 1
                sp._park_input(self.cur, self.end_trig, check=False)
                self.end_trig = None
            self._unclamp_push()
            return
        self._finish_idle()
    def _unclamp_push(self):
        # the cut piece is still gripped by the outgoing drive and the printer side holds the string: it goes out
        # only with the tube unclamped at the P3 (the user confirms with JOB_PUSH_OUT), then completely
        inp, sp = self.inp, self.sp
        self._motors(False)
        inp.busy = 0
        self.push_ok = False
        self._set('unclamp', 'input %d parked; unclamp the filament tube at the P3, then confirm (JOB_PUSH_OUT):'
                  ' the P3 pushes the cut piece out (%.0f mm)' % (self.cur + 1, self.end_left))
        until = self.reactor.monotonic() + self.unclamp_timeout
        while not self.push_ok:
            if self.reactor.monotonic() >= until:
                self._finish_idle('cut off: input %d parked; pull the rest out at the printer (the cut piece'
                                  ' follows through the P3)' % (self.cur + 1,))
                return
            self._sleep(0.3)
        self.push_ok = False
        self.unclamped = True
        self._motors(True)
        inp.busy = self.cur + 1
        d = self.end_left + self.push_out_extra
        self._set('end', 'pushing the cut piece out (%.0f mm)' % (d,))
        sp._out(d, self._refill_v())
        inp._settle()
        self.end_left = 0.
        self.end_cut = 'done'
        if self._pressed(inp.btn_home2) or self._pressed(inp.btn_home):
            self._fail("home_1/home_2 still see filament after pushing the cut piece out: a loose piece in the"
                       " splice core (stopped during a splice)? Take it out by hand, then JOB_RESET")
        self._motors(False)
        self._finish_idle('cut piece pushed out: take it out of the tube end, then clamp the tube again')
    cmd_JOB_CLEAR_PATH_help = "Filament in the path without a job (e.g. after a restart): JOB_CLEAR_PATH" \
                              " INPUT=<n> CUT=1: cut it at the blade, park the input, then (tube unclamped," \
                              " JOB_PUSH_OUT) push the cut piece out; CUT=0: pull the input's filament back and" \
                              " park it. An input without filament at its switch (ran out): FORCE=1 pulls back" \
                              " until home_1 is free and drives the rest out of the input (no cut, no park; the" \
                              " rest may be past its gear or loose in the path: can collide)"
    def cmd_JOB_CLEAR_PATH(self, gcmd):
        if self.task_running or self.state not in ('idle', 'aborted', 'error'):
            raise gcmd.error("JOB_CLEAR_PATH: job %s%s" % (self.state, ' (busy)' if self.task_running else ''))
        i = gcmd.get_int('INPUT', minval=1, maxval=self.inp.active) - 1
        cut = gcmd.get_int('CUT', 1, minval=0, maxval=1)
        if not (self._pressed(self.inp.btn_home) or self._pressed(self.inp.btn_home2)):
            raise gcmd.error("JOB_CLEAR_PATH: home_1 and home_2 are free: nothing in the path")
        if not self.inp._detected(i):
            if not gcmd.get_int('FORCE', 0, minval=0, maxval=1):
                raise gcmd.error("JOB_CLEAR_PATH: input %d has no filament at its switch (ran out?): FORCE=1 pulls"
                                 " back anyway and drives the rest out of the input (can collide)" % (i + 1,))
            self.error = ''
            self.inp.lock = "the path is being cleared"
            self._start_task(lambda: self._clear_path_empty(i))
            gcmd.respond_info("JOB: clearing the path (input %d ran out: pulling back, forced)" % (i + 1,))
            return
        self.error = ''
        self.inp.lock = "the path is being cleared"
        self._start_task(lambda: self._clear_path(i, cut))
        gcmd.respond_info("JOB: clearing the path (input %d, %s)" % (i + 1, 'cut' if cut else 'no cut'))
    def _clear_path(self, i, cut):
        inp, sp = self.inp, self.sp
        self.state = 'unloading'
        self.cur = sp.cur = i
        self.end_trig = None
        inp.busy = i + 1
        self._motors(True)
        cam = self.printer.lookup_object('p3_cam')
        if not cam.get_status(0)['homed']:
            self._set('cam', 'homing the cam (not the cutter: filament in the path)')
            self.printer.lookup_object('gcode').run_script_from_command('CAM_HOME CUTTER=0')
        inp._select(i)
        if cut:
            if not sp.cutter.homed:
                self._set('cut', 'homing the cutter (filament at the blade)')
                sp.cutter.home(what='JOB_CLEAR_PATH cutter', force=True)
            self._set('cut', 'cutting input %d off' % (i + 1,))
            tail, trig = sp._cut(i)
            # the input is not attached to the piece any more: parked from the cut position (home_1 still sees
            # the piece)
            sp._park_input(i, trig, check=False)
            self.end_left = sp.outgoing_gear + sp.grip - tail
            self.end_cut = 'push'
            self._unclamp_push()
            return
        self._set('back', 'pulling input %d back until home_1 is free' % (i + 1,))
        moved, at = inp._move2(i, -self.clear_max, inp.feed_speed, cond=lambda: not inp._home_triggered())
        if at is None:
            self._fail("home_1 still sees filament after pulling input %d back %.0f mm" % (i + 1, self.clear_max))
        inp._settle()
        self._set('park', 'homing input %d' % (i + 1,))
        inp.inputs[i]['homed'] = False          # (a stale flag would feed fast by the park length)
        inp._park(i, inp._home1_edge(i))
        self._motors(False)
        self._finish_idle('input %d parked: the path is clear' % (i + 1,))
    def _clear_path_empty(self, i):
        # (forced) input i's switch is free: its spool ran out, the rest is in the path. Both drives back until
        # home_1 is free, then the rest out of the input as in an exchange; if the ingoing gear does not hold it any
        # more nothing comes back: the user takes it out
        inp, sp = self.inp, self.sp
        self.state = 'unloading'
        self.cur = sp.cur = i
        self.end_trig = None
        inp.busy = i + 1
        self._motors(True)
        cam = self.printer.lookup_object('p3_cam')
        if not cam.get_status(0)['homed']:
            self._set('cam', 'homing the cam (not the cutter: filament in the path)')
            self.printer.lookup_object('gcode').run_script_from_command('CAM_HOME CUTTER=0')
        inp._select(i)
        self._set('back', 'pulling input %d back until home_1 is free (ran out, forced)' % (i + 1,))
        moved, at = inp._move2(i, -self.clear_max, inp.feed_speed, cond=lambda: not inp._home_triggered())
        inp._settle()
        if at is None:
            self._motors(False)
            self._fail("home_1 still sees filament after pulling input %d back %.0f mm: no drive holds the rest,"
                       " take it out by hand" % (i + 1, abs(moved)))
        self._set('back', 'driving the rest back out of input %d' % (i + 1,))
        moved, at = inp._flow(i, [(inp.mstepper, 1.)], -self.swap_eject_max, inp.unload_speed,
                              cond=lambda: inp._detected(i))
        inp._settle()
        came = at is not None or inp._detected(i)
        if came:
            inp._move(i, -self.swap_eject_clear, inp.unload_speed)
            inp._settle()
            inp._do_unload(i)
            inp._settle()
        inp.inputs[i]['homed'] = False
        inp.inputs[i]['error'] = ''
        self._motors(False)
        msg = ('input %d: the rest is out of the input' % (i + 1,) if came and not inp._detected(i) else
               'input %d: home_1 free, the rest did not come back to its switch: take it out by hand' % (i + 1,))
        if self._pressed(inp.btn_home2):
            msg += '; home_2 still sees filament'
        self._finish_idle(msg)
    def _last_cut(self):
        # end_out past the plan end: cut, the piece leaves the P3 while the printer uses it
        inp, sp = self.inp, self.sp
        a = self.cur
        self._set('cut', 'last cut, %.0f mm past the print' % (self.end_out_job,))
        inp.busy = a + 1
        tail, self.end_trig = sp._cut(a)
        self.end_left = sp.outgoing_gear + sp.grip - tail
        self.end_cut = 'push'
        self.last_cut_c = sp.head - tail
        logging.info("p3_job: last cut at c %.2f, piece %.1f mm to push out", sp.head - tail, self.end_left)
    def _end_push_step(self, stand=False):
        # one step of pushing the last cut piece out (outgoing drive only), never past the fill level.
        # The input is parked once home_1 is clear. Returns False when nothing could move (stand: the printer
        # does not use filament, waiting is pointless).
        inp, sp = self.inp, self.sp
        if self.end_cut != 'push':
            if not stand:
                inp.busy = 0
                self._set('end', 'last cut done: the rest of the print runs from the buffer')
                self._sleep(0.3)
            return False
        level = self._level()
        room = self._fill_target() - (level if level is not None else self._fill_target())
        if room < 2.:
            if stand:
                return False
            inp.busy = 0
            self._set('end', 'piece end: waiting for room in the buffer (%.0f mm to push)' % (self.end_left,))
            self._sleep(0.3)
            return True
        d = min(room, self.end_left)
        inp.busy = self.cur + 1
        self._set('end', 'pushing the cut piece out (%.0f mm left)' % (self.end_left,))
        sp._out(d, self._refill_v())
        inp._settle()
        self.end_left -= d
        if self.end_trig is not None and not self._pressed(inp.btn_home):
            sp._park_input(self.cur, self.end_trig)
            self.end_trig = None
        if self.end_left <= 0.05:
            if self._pressed(inp.btn_home2):
                self._fail("home_2 still sees filament after pushing the cut piece out")
            self.end_cut = 'done'
            self._motors(False)
        return True
    def _finish_idle(self, msg='done: pull the rest out at the printer'):
        sp = self.sp
        sp.head, sp.joints = 0., []
        self.segments, self.plan_complete = [], False
        self.state = 'idle'
        self.inp.busy = 0
        self._set('idle', msg)
        self._motors(False)
    cmd_JOB_PUSH_OUT_help = "Cut-off: the filament tube is unclamped at the P3, push the cut piece out completely"
    def cmd_JOB_PUSH_OUT(self, gcmd):
        if not self.task_running or self.step != 'unclamp':
            raise gcmd.error("JOB_PUSH_OUT: no cut piece waiting (step %s)" % (self.step,))
        self.push_ok = True
        gcmd.respond_info("JOB: pushing the cut piece out")
    cmd_JOB_ABORT_help = "Stop the job now (heater off, drives stop); the string stays in the path"
    def cmd_JOB_ABORT(self, gcmd):
        if self.state in ('idle',):
            raise gcmd.error("JOB_ABORT: no job")
        if self.task_running:
            self.inp.stop_request = True
            gcmd.respond_info("JOB: stopping")
        elif self.state in ACTIVE:
            self.state = 'aborted'
    cmd_JOB_RESET_help = "Forget the job (the path was cleared by hand): unlock the P3"
    def cmd_JOB_RESET(self, gcmd):
        if self.task_running:
            raise gcmd.error("JOB_RESET: the job runs (JOB_ABORT first)")
        if self.state in ACTIVE:
            raise gcmd.error("JOB_RESET: job %s (JOB_ABORT first)" % (self.state,))
        inp = self.inp
        if self._pressed(inp.btn_home) or self._pressed(inp.btn_home2):
            raise gcmd.error("JOB_RESET: filament at home_1/home_2: clear the path first")
        self._reset_job()
        self.segments, self.plan_complete = [], False
        self.sp.head, self.sp.joints = 0., []
        inp.lock = ''
        if self.usage is not None:
            self.usage.session_end()
        gcmd.respond_info("JOB: reset")
    cmd_JOB_SPLICE_SETTINGS_help = "Splice settings for a material pair (algorithm offsets, 0.5 s / 0.5 mm / 0.5 s" \
                                   " per unit): JOB_SPLICE_SETTINGS FROM=<material|ANY> TO=<material|ANY>" \
                                   " [HEAT] [COMPRESSION] [COOLING] (SAVE_CONFIG to keep)"
    def cmd_JOB_SPLICE_SETTINGS(self, gcmd):
        key = '%s_%s' % (self._mat_key(gcmd.get('FROM')), self._mat_key(gcmd.get('TO')))
        d = self.sp.defaults
        old = self.pairs.get(key, (d['heat'], d['compression'], d['cooling']))
        vals = (gcmd.get_float('HEAT', old[0], minval=-10., maxval=10.),
                gcmd.get_float('COMPRESSION', old[1], minval=-10., maxval=10.),
                gcmd.get_float('COOLING', old[2], minval=-10., maxval=10.))
        if vals != old or key not in self.pairs:
            heat = self.sp.heat_base + vals[0] * self.sp.step
            v = self.printer.lookup_object('gcode_macro ' + self.sp.heat_macro).variables
            if heat <= 0. or heat > float(v['max_time']):
                raise gcmd.error("JOB_SPLICE_SETTINGS: HEAT=%+.1f gives %.1f s, limit 0 ... %.1f s"
                                 % (vals[0], heat, float(v['max_time'])))
            self.pairs[key] = vals
            self.printer.lookup_object('configfile').set(self.name, 'pair_' + key,
                                                          "%.1f, %.1f, %.1f" % vals)
        gcmd.respond_info("JOB: splice settings %s: heat %+.1f, compression %+.1f, cooling %+.1f"
                          " (SAVE_CONFIG to keep)" % ((key,) + tuple(vals)))
    cmd_JOB_STATUS_help = "Report the print job"
    def cmd_JOB_STATUS(self, gcmd):
        st = self.get_status(self.reactor.monotonic())
        gcmd.respond_info("JOB %s (%s): joint %d/%d, input %s, E %s / %.0f, buffer %s, scale %.4f%s%s" % (
            st['state'], st['message'] or st['step'], st['joints_made'], st['joints_planned'],
            st['input'] or '-', '-' if st['e'] is None else '%.0f' % st['e'], st['plan_total'],
            '-' if st['buffer_level'] is None else '%.0f' % st['buffer_level'], st['scale'],
            (', error: ' + st['error']) if st['error'] else '',
            (', warnings: ' + '; '.join(st['warnings'].values())) if st['warnings'] else ''))
    def _first_min(self):
        # string from the tip to the first joint at least: the cut piece reaches past the outgoing gear's grip
        return self.sp.outgoing_gear + self.sp.grip - self._geo('cutter_blade', -20.6) - self.sp.kerf / 2.
    def capabilities(self):
        times = self.splice_times
        t = sum(times) / len(times) if times else self.splice_time_default
        usable = max(0., self._buf_max() - self._buf_min() - self.refill_margin)
        return {'feed_speed': self._refill_v(), 'splice_time': round(t, 1), 'buffer_usable': round(usable, 1),
                'max_rate': round(usable / t, 2) if t > 0. else 0., 'min_segment': self.min_segment,
                'min_segment_raised': (round(self.min_segment_cfg, 1) if self.min_segment > self.min_segment_cfg
                                       else None),
                'first_min': round(self._first_min(), 1) if self.sp is not None else None}
    def get_status(self, eventtime):
        if self.inp is None or self.sp is None:
            return {'state': self.state}
        nj = self._next_joint() if self.segments else None
        level = self._level() if self.ref is not None and self.inp.encoder is not None else None
        e = self.last_e
        # where the print is: the next joint the nozzle will see
        next_at_nozzle = None
        if e is not None:
            J = 0.
            for s in self.segments[:-1]:
                J += s[1]
                if J > e:
                    next_at_nozzle = round(J - e, 1)
                    break
        seg_idx = 0
        if e is not None:
            J = 0.
            for idx, s in enumerate(self.segments):
                J += s[1]
                seg_idx = idx
                if J > e:
                    break
        busy = 0.
        cut_wait = False
        cap = self.capabilities()
        if self.splice_started is not None:
            busy = max(0., cap['splice_time'] - (eventtime - self.splice_started))
        # usable: what the printer can rely on. During a buffer_min calibration (only started when the P3 can
        # refill completely before the next cut) the buffer counts as full: no slow-down for it.
        usable = None
        if level is not None:
            usable = level - self._buf_min()
            if self.splice_started is not None and self.splice_head0 is not None:
                # the splice's push (align + post-splice moves) still to come goes into the buffer too
                usable += max(0., self._splice_push() - (self.sp.head - self.splice_head0))
            elif self.state == 'running' and self.loaded:
                # a cut within the current fill: the P3 waits for room (level splice_push below the fill level,
                # the printer must use filament for it: cut_wait, no pause now), cuts there and splices: through
                # the splice the printer has that level plus the splice's push = the fill level
                ce = nj[0] if nj else self._end_cut_c()
                if ce is not None and self.end_cut is None:
                    r = ce - self._blade_c()
                    if r <= self._fill_target() - level + 0.5:
                        usable = self._fill_target() - self._buf_min() - (0. if nj else self._cut_reserve(True))
                        busy = cap['splice_time']
                        cut_wait = True
            if self.calibrating and self._cal_refill_ok(level):
                usable = max(usable, cap['buffer_usable'])
            elif self._end_room(level) is not None:
                usable = max(usable, cap['buffer_usable'])      # plan end: no splice, refills when needed
        limit = self._rate_limit(eventtime) if self.inp.encoder is not None else None
        margin = None
        if usable is not None:
            if self.rate > 0.05:
                margin = round(usable / self.rate - busy, 1)
            else:
                margin = 999.
        return {
            'load_blocked': self.load_blocked,
            'scale_review': None if self.scale_review is None else {
                k: self.scale_review[k] for k in ('new', 'old', 'n')},
            'state': self.state, 'step': self.step, 'message': self.message, 'error': self.error,
            'warnings': dict(self.warnings), 'name': self.job_name, 'paused': self.paused,
            'feed_stall': self.feed_stall,
            'swap': None if self.swap is None else {
                'n': self.swap['n'], 'input': self.swap['input'] + 1, 'reason': self.swap['reason'],
                'cut': self.swap['cut'], 'stage': self.swap['stage'], 'message': self.swap['message'],
                'old': self.swap['old'] + 1 if 'old' in self.swap else None,
                'prep': bool(self.swap.get('prep')), 'wait_grip': bool(self.swap.get('wait_grip')),
                'choices': [k + 1 for k in range(self.inp.active) if k != self.swap['input'] and self.inp._detected(k)]
                if self.swap['stage'] in SWAP_CHOOSE else []},
            'subst': dict((str(k + 1), v + 1) for k, v in self.subst.items()),
            'swap_done': self.swap_done, 'swap_c': list(self.swap_c)[-20:],
            'loaded': self.loaded, 'segments': len(self.segments), 'plan_complete': self.plan_complete,
            'plan_total': round(self._plan_total(), 1), 'segment': seg_idx + 1 if self.segments else 0,
            'segment_inputs': [s[0] + 1 for s in self.segments][:200],
            'seg_lengths': [round(s[1], 1) for s in self.segments][:200],
            'joints_made': self.joints_made, 'joints_planned': max(0, len(self.segments) - 1),
            'input': None if self.cur is None else self.cur + 1,
            'next_input': None if nj is None else nj[1] + 1,
            'next_cut_in': None if nj is None else round(nj[0] - self._blade_c(), 1),
            'next_joint_at_nozzle_in': next_at_nozzle,
            'e': None if e is None else round(e, 1),
            'progress': round(e / self._plan_total(), 4) if (e is not None and self._plan_total() > 0) else 0.,
            'materials': {str(k + 1): v for k, v in self.materials.items()},
            'buffer_level': None if level is None else round(level, 1), 'buffer_max': self._buf_max(),
            'drain_rate': round(self.rate, 2), 'printer_rate': round(self.rate_e(), 2) if self.syncs else 0.,
            'margin_s': margin, 'busy_s': round(busy, 1), 'cut_wait': cut_wait, 'stored_cal': self.stored_cal,
            'ext_cal': self.ext_cal, 'cal_expect': self.cal_expect, 'cal_hotend': self.cal_hotend,
            'cut_hold': self.cut_hold, 'cal_run': self.cal_run, 'unclamped': self.unclamped,
            'rate_limit': None if limit is None else round(limit, 2),
            'rate_pause': self.inp.encoder is not None and self._rate_pause(eventtime),
            'present': [k + 1 for k in range(self.inp.active) if self.inp._detected(k)],
            'match_ask': self.match_ask, 'spares': [k + 1 for k in self.spares],
            'active': self.inp.active,
            'usable_level': None if usable is None else round(usable, 1), 'starved': self.starved, 'splicing': self.splice_started is not None,
            'splice_step': self.sp.status.get('step', '') if self.splice_started is not None else '',
            'scale': round(self.scale, 5), 'n0': round(self.n0, 1), 'fit': self.fit,
            'splice_offset': {'next': self.offset_next, 'job': self.job_offset,
                              'default': self.host_info.get('offset')},
            'ref_events': [[x['e'], x['f'], 1 if x['used'] else 0] for x in self.events
                           if x['e'] is not None and x.get('kind') != 'enc'][-100:],   # buffer references only
            'ref_pending': [[x['id'], round(x['t'], 3)] for x in self.events
                            if not x['exact'] and x['t'] > eventtime - 30.][-5:],
            'ref_exact': len([x for x in self.events if x['exact']]),
            'push_pending': round(self.push_extra, 1), 'gripped': self.gripped, 'load_out': self.load_out_job,
            'requests': self.requests, 'request_msg': self.req_msg, 'request_session': self.req_session,
            'host': dict(self.host_info, age=None if self.host_seen is None else round(eventtime - self.host_seen, 1)),
            'prep': None if self.prep_info is None else {'percent': self.prep_info['percent'],
                                                         'file': self.prep_info['file'],
                                                         'age': round(eventtime - self.prep_info['t'], 1)},
            'calibration': {'sensor': self.cal_sensor, 'active': self.calibrating, 'count': self.cal_count,
                            'next_in': (None if self.cal_sensor != 'min' or self.last_e is None else round(
                                max(0., (self.cal_last_e if self.cal_last_e is not None else -1e9)
                                    + self._cal_step() - self.last_e), 1)),
                            'waiting': self.cal_skipped, 'forced': self.cal_force_count,
                            'force_in': (None if self.cal_force_interval <= 0. or self.last_e is None else round(
                                max(0., (self.cal_last_e or 0.) + self.cal_force_interval - self.last_e), 1)),
                            'encoder_scale': round(self.enc_k, 5), 'encoder_scale_n': self.enc_k_n},
            'enc_track': list(self.enc_track),
            'joint_c': list(self.joint_c)[-50:], 'joints_in_path': len(self._joints_in_path()),
            'splices': self.splices, 'splice_times': list(self.splice_times),
            'tip_at_encoder': self.tip_at_encoder, 'capabilities': cap,
            'path_cal_id': self.inp.path_cal_id,
            'encoder': round(self._enc(), 2) if self.inp.encoder is not None else None,
            'purge_to_clear': self._purge_to_clear(), 'shift': round(self.shift, 2),
            'pairs': {k: list(v) for k, v in self.pairs.items()},
        }

def load_config(config):
    return P3Job(config)
