"""速度組合網格：前車車速 × 後車速度上限，每一格跑一次閉迴路模擬（各自一個行程，平行跑）。

    python grid.py                         預設網格，結果寫到 results/grid.json
    python grid.py out=results/x.json lead=0.3,0.5 ego=1.0,1.8 seeds=1,2 duration=90 jobs=8
    python grid.py sel="{'wait_s': 1.5}"   試驗用：覆寫 LaneSelector 的參數（不改程式）
    python grid.py ego_args="{'pair_clearance': '0.12'}" inset=0.10      試驗用：後車 launch 參數、超車道內縮量
    python grid.py map=syn_mirror maps_root=results/maps/overtake_maps    換地圖（預設 = twocar 的預設地圖）
      （pair_clearance / lead_bay 會改寫共用的前車路線檔，不同設定不要同時跑）

每一格回報：超車次數、碰撞、兩車最小間距、後車離牆最近距離、停車原因。
"""
import ast
import contextlib
import io
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))


def one(job):
    vl, ve, seed, s0, duration, sel, ego_extra, inset = job[:8]
    scene = job[8] if len(job) > 8 else {}           # 換地圖：map_id / maps_root（見 twocar.map_files）
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        import twocar
        if sel or inset is not None:
            import functools
            import lane_probe  # noqa: F401  （把車上的套件路徑加進 sys.path）
            from car_overtake import strategy
            if sel:
                strategy.LaneSelector.__init__ = functools.partialmethod(
                    _patched, strategy.LaneSelector.__init__, sel)
            if inset is not None:
                strategy.LaneMap.__init__ = functools.partialmethod(
                    _patched, strategy.LaneMap.__init__, dict(inset=inset))
        sc = twocar.Scenario(seed=seed, lead_s0=s0, duration=duration, echo='none',
                             lead_args={'cruise_speed': f'{vl}', 'max_speed': f'{max(0.6, vl)}'},
                             ego_args=dict({'max_speed': f'{ve}'}, **ego_extra), **scene)
        r = sc.run()
        notes = sorted({str(d.get('note') or '').split(':')[0] for _, d in sc.rec['ego/overtake/decision']} - {''})
    row = dict(lead=vl, ego=ve, seed=seed, s0=s0, passes=r['passes'], pass_times=r['pass_times'],
               collisions=len(r['collisions']), first_collision_t=r['first_collision_t'],
               min_pair=r['min_pair_m'], wall_ego=r['min_wall_m']['ego'], wall_lead=r['min_wall_m']['lead'],
               stops=r['stop_reasons'], modes=r['modes'], notes=notes, errors=r['node_errors'])
    if scene:
        row.update(map=scene.get('map_id'), ego_dist=r['ego_dist_m'], lead_dist=r['lead_dist_m'],
                   lead_modes=r['lead_modes'])
    return row


def _patched(self, original, sel, *args, **kw):
    original(self, *args, **{**kw, **sel})


def main():
    opt = dict(out='results/grid.json', lead='0.2,0.3,0.4,0.5,0.6', ego='1.0,1.4,1.8', seeds='1',
               duration='90', jobs='8', sel='{}', s0='6.0', ego_args='{}', inset='', map='', maps_root='')
    for a in sys.argv[1:]:
        k, v = a.split('=', 1)
        opt[k] = v
    floats = lambda text: [float(x) for x in text.split(',')]     # noqa: E731
    sel = ast.literal_eval(opt['sel'])
    extra, inset = ast.literal_eval(opt['ego_args']), float(opt['inset']) if opt['inset'] else None
    scene = {k: v for k, v in (('map_id', opt['map']), ('maps_root', opt['maps_root'] and os.path.abspath(
        opt['maps_root']))) if v}
    jobs = [(vl, ve, int(seed), float(opt['s0']) + 1.3 * (int(seed) - 1), float(opt['duration']), sel, extra, inset)
            + ((scene,) if scene else ())
            for seed in floats(opt['seeds']) for vl in floats(opt['lead']) for ve in floats(opt['ego'])]
    with ProcessPoolExecutor(int(opt['jobs']), max_tasks_per_child=1) as pool:      # 模擬器有全域狀態：每個行程只跑一次
        rows = list(pool.map(one, jobs))
    with open(os.path.join(HERE, opt['out']), 'w', encoding='utf-8') as f:
        json.dump(dict(options=opt, rows=rows), f, ensure_ascii=False, indent=1)
    print('前車  後車上限 seed  超車  碰撞  最小車距  後車離牆  停車 / 備註')
    for r in rows:
        print(f"{r['lead']:.1f}   {r['ego']:.1f}      {r['seed']}     {r['passes']}     {r['collisions']}     "
              f"{r['min_pair']:.3f}     {r['wall_ego']:.3f}     {r['stops'] or ''} {','.join(r['notes'])} {r['errors'] or ''}")
    bad = [r for r in rows if r['collisions']]
    print(f'{len(rows)} 格：碰撞 {len(bad)} 格；超車總次數 {sum(r["passes"] for r in rows)}；'
          f'最小車距 {min(r["min_pair"] for r in rows):.3f} m；後車離牆最近 {min(r["wall_ego"] for r in rows):.3f} m')


if __name__ == '__main__':
    main()
