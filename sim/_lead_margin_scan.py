"""（分析用）前車走廊：正常超車時 front_clear（停車距離內走廊到最近障礙的距離）的分布，分成「後車在附近」/「只有牆」。"""
import contextlib, io, json, os, sys
from concurrent.futures import ProcessPoolExecutor
HERE = os.path.dirname(os.path.abspath(__file__))

def job(a):
    vl, ve, seed, extra = a
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        sys.path.insert(0, HERE)
        import twocar
        from simros import SIM
        sc = twocar.Scenario(seed=seed, lead_s0=6.0 + 1.3 * (seed - 1), duration=90.0, echo='none',
                             lead_args=dict({'cruise_speed': f'{vl}', 'max_speed': f'{max(0.6, vl)}'}, **extra),
                             ego_args={'max_speed': f'{ve}'})
        rows = []
        w = sc.world
        sc.dom_lead.taps['/lead/status'].append(lambda m: rows.append((SIM.t, json.loads(m.data), w.trace[-1].get('pair', 9) if w.trace else 9)))
        r = sc.run()
    wall = [s.get('front_clear') for t, s, p in rows if s['mode'] == 'cruise' and p > 0.6 and s.get('front_clear') is not None]
    ego = [(s.get('front_clear'), p) for t, s, p in rows if s['mode'] == 'cruise' and p <= 0.6 and s.get('front_clear') is not None]
    stops = [(round(t, 1), s['reason'], round(p, 3)) for t, s, p in rows if s['mode'] == 'blocked']
    return dict(lead=vl, ego=ve, seed=seed, passes=r['passes'], coll=r['collisions'], min_pair=r['min_pair_m'],
                wall_min=min(wall, default=None), ego_min=min(ego, default=None), stops=stops[:6], nstop=len(stops))

if __name__ == '__main__':
    extra = eval(sys.argv[1]) if len(sys.argv) > 1 else {}
    todo = [(vl, ve, sd, extra) for sd in (1, 2) for vl in (0.2, 0.3, 0.4) for ve in (1.4, 1.8)]
    with ProcessPoolExecutor(8, max_tasks_per_child=1) as pool:
        for r in pool.map(job, todo):
            print(r, flush=True)
