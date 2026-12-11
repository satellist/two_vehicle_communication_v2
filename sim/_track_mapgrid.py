"""追蹤誤差修正的驗證網格：跟 mapgrid.py 一樣，另外可以用 fix= 打開 _track_fix.py 的實驗修正（monkeypatch，不改車上的檔案）。

    python _track_mapgrid.py maps=map_20261203_1713,syn_x130 lead=0.2,0.3,0.4,0.5 ego=1.0,1.4,1.8 seeds=1,2 jobs=8 \
        tag=track_x fix=steer,lag sel="{'...': ...}" params="{'stop_check': False}"
params：直接覆寫後車 overtaking_decision 節點的參數（型別要跟宣告的一樣；launch 沒有開放的參數也可以）。
結果寫到 results/maps/grid_<tag>.json（tag 請用 track_ 開頭），印出每張地圖的總表（含 lane_blocked / pass_wait / yield /
長時間停住的格數）。
"""
import ast
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import mapgrid

HERE = os.path.dirname(os.path.abspath(__file__))


def run(job):
    (fix, params), job = job[0], job[1:]
    import _track_fix
    _track_fix.install(fix)
    if params:
        import simros
        original = simros.Node.__init__

        def init(self, *a, **kw):
            original(self, *a, **kw)
            if self._sim_name == 'overtaking_decision':
                self._sim_overrides.update(params)
        simros.Node.__init__ = init
    import grid
    row = grid.one(job)
    row['fix'] = fix
    return row


def main():
    opt = dict(maps='', lead='0.2,0.3,0.4,0.5', ego='1.0,1.4,1.8', seeds='1,2', duration='90', jobs='8', tag='track',
               sel='{}', fix='', ego_args='{}', params='{}')
    for a in sys.argv[1:]:
        k, v = a.split('=', 1)
        opt[k] = v
    floats = lambda text: [float(x) for x in text.split(',')]     # noqa: E731
    maps = opt['maps'].split(',') if opt['maps'] else mapgrid.all_maps()
    sel = ast.literal_eval(opt['sel'])
    extra = ast.literal_eval(opt['ego_args'])        # 後車 launch 參數覆寫
    params = ast.literal_eval(opt['params'])         # 後車 overtaking_decision 節點參數覆寫（型別要跟宣告的一樣）
    jobs = []
    for m in maps:
        root = None if m == mapgrid.DEFAULT_MAP else mapgrid.TEST_ROOT
        L = mapgrid.map_length(m, root)
        scene = dict(map_id=m, **({'maps_root': root} if root else {}))
        for seed in floats(opt['seeds']):
            s0 = round(mapgrid.FRACTIONS[(int(seed) - 1) % len(mapgrid.FRACTIONS)] * L, 2)
            for vl in floats(opt['lead']):
                for ve in floats(opt['ego']):
                    jobs.append(((opt['fix'], params), vl, ve, int(seed), s0, float(opt['duration']), sel, extra, None, scene))
    with ProcessPoolExecutor(int(opt['jobs']), max_tasks_per_child=1) as pool:
        rows = list(pool.map(run, jobs))
    out = os.path.join(HERE, 'results', 'maps', f'grid_{opt["tag"]}.json')
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(dict(options=opt, rows=rows), f, ensure_ascii=False, indent=1)
    print(summary(rows))
    print('寫到', out)


def summary(rows):
    lines = ['地圖                         格數 碰撞 超車 有超車 兩車最近 後車離牆 離牆<0.07 lane_blocked pass_wait yield 長停(>15s)']
    for m in dict.fromkeys(r.get('map') or mapgrid.DEFAULT_MAP for r in rows):
        rs = [r for r in rows if (r.get('map') or mapgrid.DEFAULT_MAP) == m]
        stuck = sum(1 for r in rs if sum(r['stops'].get(k, 0) for k in ('yield', 'pass_wait')) > 150)
        lines.append(
            f"{m:28s} {len(rs):4d} {sum(1 for r in rs if r['collisions']):4d} {sum(r['passes'] for r in rs):4d} "
            f"{sum(1 for r in rs if r['passes']):6d}   {min(r['min_pair'] for r in rs):.3f}    {min(r['wall_ego'] for r in rs):+.3f}"
            f"   {sum(1 for r in rs if r['wall_ego'] < 0.07):5d}   {sum(1 for r in rs if 'lane_blocked' in r['notes']):9d}"
            f" {sum(1 for r in rs if r['stops'].get('pass_wait')):9d} {sum(1 for r in rs if r['stops'].get('yield')):5d}"
            f" {stuck:6d}")
    return '\n'.join(lines)


if __name__ == '__main__':
    main()
