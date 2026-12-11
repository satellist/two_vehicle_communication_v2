"""前車雷達防撞（路徑走廊）的驗證：正常網格、故障情境重複跑、壓力場景、batch 全部情境。

    python lead_corridor_check.py <tag> grid|fault|stress|batch|all [jobs=8] [reps=5] [lead_args="{'front_corridor': 'false'}"]

結果寫到 results/_lead_<tag>_<mode>.json（壓力場景的完整輸出在 results/_lead_<tag>_stress/），
不會動到 grid.json / batch.json / stress/。每個情境一個行程（模擬器有全域狀態）。
"""
import collections
import contextlib
import io
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
FAULT_CASE = '快：後車定位跳動 0.4 m（14.5~15.5 s）'
STRESS_CASES = ('slowservo_ego_L0.4_E1.4', 'slowservo_ego_L0.3_E1.0')


def lead_summary(sc):
    """前車的模式統計、停車次數（進入 blocked 的次數）、停車原因。"""
    st = [(t, s) for t, s in sc.rec['lead/lead/status'] if s.get('enabled')]
    modes = collections.Counter(s['mode'] for _, s in st)
    stops, reasons, prev = [], collections.Counter(), None
    for t, s in st:
        if s['mode'] == 'blocked' and prev != 'blocked':
            stops.append(round(t, 2))
            reasons[s['reason'].split(' ')[0]] += 1
        prev = s['mode']
    slow = sum(1 for _, s in st if s['mode'] not in ('cruise', 'blocked'))
    cruise = [s for _, s in st if s['mode'] == 'cruise']
    fc = [s['front_clear'] for s in cruise if s.get('front_clear') is not None]
    ff = [s['front'] for s in cruise if s.get('front') is not None]
    return dict(min_front_clear_cruise=min(fc, default=None), min_front_cruise=min(ff, default=None),
                min_lead_v_cmd_cruise=min((s['cmd_speed'] for t, s in st if s['mode'] == 'cruise' and t > 8.0),
                                          default=None),lead_modes=dict(modes), lead_stops=len(stops), lead_stop_t=stops, lead_stop_reasons=dict(reasons),
                lead_not_cruise=sum(v for k, v in modes.items() if k != 'cruise'), lead_slow=slow)


def run_scenario(kw):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        sys.path.insert(0, HERE)
        import twocar
        sc = twocar.Scenario(**kw)
        r = sc.run()
    out = dict(passes=r['passes'], pass_times=r['pass_times'], collisions=r['collisions'],
               first_collision_t=r['first_collision_t'], min_pair_m=r['min_pair_m'], min_wall_m=r['min_wall_m'],
               node_errors=r['node_errors'], stop_reasons=r['stop_reasons'])
    out.update(lead_summary(sc))
    return out


def grid_job(job):
    vl, ve, seed, extra = job
    kw = dict(seed=seed, lead_s0=6.0 + 1.3 * (seed - 1), duration=90.0, echo='none',
              lead_args=dict({'cruise_speed': f'{vl}', 'max_speed': f'{max(0.6, vl)}'}, **extra),
              ego_args={'max_speed': f'{ve}'})
    return dict(lead=vl, ego=ve, seed=seed, **run_scenario(kw))


def batch_job(item):
    import batch
    name, kw, extra = item
    kw = dict(batch.BASE, **kw)
    kw['lead_args'] = dict(kw.get('lead_args', {}), **extra)
    return dict(name=name, **run_scenario(kw))


def stress_job(item):
    name, rep, tag, extra = item
    sys.path.insert(0, HERE)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        import stress
        kw = stress.CASES[name]['kw']
        kw['lead_args'] = dict(kw.get('lead_args', {}), **extra)
        stress.OUT = os.path.join(RES, f'_lead_{tag}_stress', f'rep{rep}')
        o = stress.run_case(name)
    s = o['summary']
    lead = dict(lead_modes=o['result']['lead_modes'])
    return dict(name=name, rep=rep, passes=s['passes'], collisions=s['collisions'], min_pair_m=s['min_pair_m'],
                min_wall_lead=s['min_wall_lead'], **lead)


def main():
    tag, mode = sys.argv[1], sys.argv[2]
    opt = dict(jobs='8', reps='5', lead='0.2,0.3,0.4', ego='1.0,1.4,1.8', seeds='1,2,3', lead_args='{}')
    for a in sys.argv[3:]:
        k, v = a.split('=', 1)
        opt[k] = v
    jobs, reps = min(8, int(opt['jobs'])), int(opt['reps'])
    floats = lambda text: [float(x) for x in text.split(',')]     # noqa: E731
    modes = ('grid', 'fault', 'stress', 'batch') if mode == 'all' else (mode,)
    import ast
    extra = ast.literal_eval(opt['lead_args'])
    sys.path.insert(0, HERE)
    import batch
    for m in modes:
        with ProcessPoolExecutor(jobs, max_tasks_per_child=1) as pool:
            if m == 'grid':
                todo = [(vl, ve, int(sd), extra) for sd in floats(opt['seeds']) for vl in floats(opt['lead'])
                        for ve in floats(opt['ego'])]
                rows = list(pool.map(grid_job, todo))
            elif m == 'fault':
                rows = list(pool.map(batch_job, [(FAULT_CASE, batch.CASES[FAULT_CASE], extra)] * reps))
            elif m == 'batch':
                rows = list(pool.map(batch_job, [(n, kw, extra) for n, kw in batch.CASES.items()]))
            elif m == 'stress':
                rows = list(pool.map(stress_job, [(n, k, tag, extra) for n in STRESS_CASES for k in range(reps)]))
        path = os.path.join(RES, f'_lead_{tag}_{m}.json')
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(dict(tag=tag, mode=m, options=opt, rows=rows), f, ensure_ascii=False, indent=1)
        print(f'== {m}（{path}）')
        for r in rows:
            head = r.get('name') or f"L{r.get('lead')} E{r.get('ego')} s{r.get('seed')}"
            print(f"  {head}: passes={r['passes']} coll={r['collisions']} min_pair={r['min_pair_m']} "
                  f"lead_stops={r.get('lead_stops')} reasons={r.get('lead_stop_reasons')} modes={r.get('lead_modes')} "
                  f"clear={r.get('min_front_clear_cruise')} front={r.get('min_front_cruise')}",
                  flush=True)
        coll = [r for r in rows if r['collisions']]
        print(f'  合計 {len(rows)} 次：碰撞 {len(coll)}；超車 {sum(r["passes"] for r in rows)}；'
              f'最小車距 {min(r["min_pair_m"] for r in rows):.3f}；'
              f'前車停車總次數 {sum(r.get("lead_stops") or 0 for r in rows)}', flush=True)


if __name__ == '__main__':
    main()
