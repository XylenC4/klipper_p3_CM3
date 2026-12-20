# Loading: a splice that falls just before the extruder waits until the extruder holds the tip, the P3 goes back to
# the cut position and splices once the buffer has room. Cuts at many distances before the extruder, on the simulated
# P3 and printer. usage: python3 tests/test_load_hold.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', 'sim')
g = {'__name__': 'sim_e2e_lib', '__file__': os.path.join(SIM, 'sim_e2e.py')}
exec(compile(open(os.path.join(SIM, 'sim_e2e.py')).read().split('# ---- scenarios')[0], 'sim_e2e.py', 'exec'), g)
P, OUT, job, W, HC = (g[k] for k in ('P', 'OUT', 'job', 'W', 'hostcore'))
GEAR, HOTEND, SCALE = 632.8, 147.6, 0.9191            # like the real printer: a splice falls due close to the gears
g['P_GEAR'] = GEAR; P.P_EN = GEAR + HOTEND
PATH0 = 879.3                                      # tip at the encoder: string past home_1 (+ the full buffer)
COMP = 3.5

def run(before, slip=False, manual=False):
    # the 2nd cut comes due with the tip `before` mm from the gears (encoder), by the first segments' lengths
    c = GEAR - before + PATH0 + job._buf_max() + 19.65
    segs = [(c - 400.) / SCALE, 400. / SCALE, 330., 330., 400.]
    lines = ['G28', 'M83', 'T0', 'SPLICER_PRINT_START']
    for k, l in enumerate(segs):
        if k:
            lines.append('T%d' % (k % 2,))
        x = 0.
        while l > 1e-6:
            e = min(5., l); l -= e; x = 60. - x
            lines.append('G1 X%.0f E%.4f F1200' % (x, e))
    lines.append('SPLICER_PRINT_END')
    store = {'to_extruder': GEAR, 'path': GEAR + HOTEND, 'scale': SCALE}
    drv = g['setup'](lines, a_true=SCALE, store=store, scale=SCALE, cfg={'auto_load': 0} if manual else None)
    core = g['HOST'].core
    st = job.get_status(g['clock'].t)
    store['path_cal_id'] = st.get('path_cal_id')
    core.on_p3_status(st, g['clock'].t + g['HOFF'])
    seen = {'hold': False, 'max_c': 0., 'max_loop': 0., 'min_loop': 1e9, 'late': None}
    back = job._cut_back
    def cut_back(over):
        assert OUT.grabbed, 'went back with a free tip'
        seen['back'] = over; return back(over)
    job._cut_back = cut_back
    real = job._splice_next
    def splice(nj):
        if not job.loaded and not OUT.grabbed:
            end = OUT.c_enc() + job._splice_push() + COMP
            seen['max_c'] = max(seen['max_c'], end)    # where the splice carries the free tip
        return real(nj)
    job._splice_next = splice
    def ext(mm):
        for l in ('M83', 'G1 E%.3f F300' % (mm,)): g['PR'].inject(l)
    def user(t):
        if manual and core.state == 'manual_load' and not job.requests and not g['PR'].busy():
            # by hand: to the gears, Gripped, extrude to the nozzle, Loaded
            if not job.gripped:
                if OUT.c_enc() < GEAR - 0.5 and not job.push_extra and job.step != 'push':
                    job.cmd_JOB_FEED(g['G'](LENGTH=min(10., GEAR - OUT.c_enc() + 1.)))
                elif OUT.c_enc() >= GEAR - 0.5 and not job.push_extra:
                    if not OUT.grabbed: ext(3.)
                    else: job.cmd_JOB_FEED(g['G'](GRIPPED=1))
            elif not job.cut_hold and OUT.c_enc() < GEAR + HOTEND - 0.5:
                ext(min(5., (GEAR + HOTEND - OUT.c_enc()) / SCALE))
            elif not job.cut_hold:
                core.cmd_loaded()
        seen['hold'] = seen['hold'] or job.cut_hold
        if OUT.grabbed and core.state in ('loading', 'printing'):
            seen['max_loop'] = max(seen['max_loop'], OUT.loop); seen['min_loop'] = min(seen['min_loop'], OUT.loop)
    drv.user = user
    if slip:
        def pulled(over):                              # the extruder lets go: the string comes back
            OUT.grabbed = False; OUT.loop = 0.
            return back(over)
        job._cut_back = pulled
    try:
        g['run_until'](lambda: core.state in ('done', 'error', 'cancelled'), 20000)
    finally:
        job._splice_next = real; job._cut_back = back
    return core, seen, g['arrival_errors']()

if __name__ == '__main__':
    dist = [float(x) for x in sys.argv[1:]] or [-5., 1., 13., 40., 75., 82., 95., 140.]
    if not sys.argv[1:]:
        # without it: the splice carries the tip past the gears (the fault of 2026-12-20)
        keep = job._must_hold; job._must_hold = lambda R: False
        try:
            core, seen, errs = run(13.)
        finally:
            job._must_hold = keep
        print('  not held: the splice carries the tip %.0f mm past the gears, buffer up to %.0f' % (seen['max_c'] - GEAR, seen['max_loop']))
        assert seen['max_c'] > GEAR + 50.
        # the extruder does not hold the filament: the P3 stops with the reason
        core, seen, errs = run(40., slip=True)
        print('  extruder slips: %s' % (job.error,))
        assert job.state == 'error' and 'does not hold' in job.error, (job.state, job.error)
        job.inp.lock = None
        core, seen, errs = run(13., manual=True)
        print('  manual load: %s, back %.0f mm, joints %s' % ('held' if seen['hold'] else 'NOT held', seen.get('back', 0.), ' '.join('%+.1f' % e for e in errs)))
        assert core.state == 'done' and seen['hold'] and 'back' in seen and seen['max_c'] <= GEAR + 3.5 and all(abs(e) < 3. for e in errs), (core.state, core.error, job.error, seen, errs)
    for before in dist:
        core, seen, errs = run(before)
        PR = g['PR']
        print('  cut due %5.0f mm before the extruder: %s, free tip at most %.0f (gears %.0f), buffer %.0f..%.0f, joints %s'
              % (before, 'held, back %.0f mm' % seen['back'] if 'back' in seen else 'held' if seen['hold'] else 'as before', seen['max_c'], GEAR,
                 seen['min_loop'], seen['max_loop'], ' '.join('%+.1f' % e for e in errs)))
        assert core.state == 'done' and job.state == 'idle' and not W.errors and not OUT.errors, (core.state, core.error, job.error, W.errors, OUT.errors)
        assert seen['max_c'] <= GEAR + 3.5, seen
        assert PR.starved == 0. and len(errs) == 4 and all(abs(e) < 3. for e in errs), (PR.starved, errs)
        push = job._splice_push() + job.hold_margin
        assert seen['hold'] == (-3. < before < push - 3.), (before, push, seen)
    print('loading with a held splice OK')
