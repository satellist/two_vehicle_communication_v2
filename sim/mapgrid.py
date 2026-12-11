"""多張地圖的速度組合網格（通用性驗證）：每張地圖 × 前車車速 × 後車上限 × 起點，各一個行程平行跑。

    python mapgrid.py                                  全部測試地圖（sim/results/maps）+ 預設地圖
    python mapgrid.py maps=syn_mirror,map_20261203_1708 lead=0.2,0.3 ego=1.4 seeds=1,2 jobs=8 tag=quick
    python mapgrid.py sel="{'shift_lat': 1.5}" tag=shift      試驗用：覆寫 LaneSelector 的參數（同 grid.py 的 sel=）

起點：每張地圖的長度不同，所以起點用「賽道長度的幾成」（seed 1 = 0.15 L、seed 2 = 0.55 L、seed 3 = 0.85 L …），
沿那張地圖的中心線。結果寫到 results/maps/grid_<tag>.json，並印出每張地圖的總表。
"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
TEST_ROOT = os.path.join(HERE, 'results', 'maps', 'overtake_maps')
DEFAULT_MAP = 'map_20261210_1737_cw_smooth'
FRACTIONS = (0.15, 0.55, 0.85, 0.35, 0.7)


def map_length(map_id, maps_root):
    import twocar
    files = twocar.map_files(map_id, maps_root)
    return twocar.Polyline.from_csv(files['centerline']).L


def run(job):
    import grid
    return grid.one(job)


def all_maps():
    names = sorted(m for m in os.listdir(TEST_ROOT) if os.path.isdir(os.path.join(TEST_ROOT, m, 'v1')))
    return [DEFAULT_MAP] + names


def main():
    opt = dict(maps='', lead='0.2,0.3,0.4,0.5', ego='1.0,1.4,1.8', seeds='1,2', duration='90', jobs='8', tag='all',
               sel='{}')
    for a in sys.argv[1:]:
        k, v = a.split('=', 1)
        opt[k] = v
    floats = lambda text: [float(x) for x in text.split(',')]     # noqa: E731
    maps = opt['maps'].split(',') if opt['maps'] else all_maps()
    import ast
    sel = ast.literal_eval(opt['sel'])
    jobs = []
    for m in maps:
        root = None if m == DEFAULT_MAP else TEST_ROOT
        L = map_length(m, root)
        scene = dict(map_id=m, **({'maps_root': root} if root else {}))
        for seed in floats(opt['seeds']):
            s0 = round(FRACTIONS[(int(seed) - 1) % len(FRACTIONS)] * L, 2)
            for vl in floats(opt['lead']):
                for ve in floats(opt['ego']):
                    jobs.append((vl, ve, int(seed), s0, float(opt['duration']), sel, {}, None, scene))
    with ProcessPoolExecutor(min(int(opt['jobs']), 10), max_tasks_per_child=1) as pool:   # 模擬器有全域狀態
        rows = list(pool.map(run, jobs))
    out = os.path.join(HERE, 'results', 'maps', f'grid_{opt["tag"]}.json')
    with open(out, 'w', encoding='utf-8') as f:
        json.dump(dict(options=opt, rows=rows), f, ensure_ascii=False, indent=1)
    print(summary(rows))
    print('寫到', out)


def summary(rows):
    lines = ['地圖                          前車  後車  seed  超車  碰撞  兩車最近  後車離牆  前車離牆  停車 / 備註']
    for r in rows:
        lines.append(f"{r.get('map') or DEFAULT_MAP:28s}  {r['lead']:.1f}   {r['ego']:.1f}   {r['seed']}     {r['passes']}     "
                     f"{r['collisions']}     {r['min_pair']:.3f}    {r['wall_ego']:.3f}    {r['wall_lead']:.3f}    "
                     f"{r['stops'] or ''} {','.join(r['notes'])} {r['errors'] or ''}")
    lines.append('')
    lines.append('每張地圖：格數、碰撞格數、超車總數、有超車的格數、兩車最近、後車離牆最近、前車離牆最近')
    for m in dict.fromkeys(r.get('map') or DEFAULT_MAP for r in rows):
        rs = [r for r in rows if (r.get('map') or DEFAULT_MAP) == m]
        lines.append(f"{m:28s} {len(rs):3d} 格  碰撞 {sum(1 for r in rs if r['collisions'])}  超車 {sum(r['passes'] for r in rs):3d}  "
                     f"有超車 {sum(1 for r in rs if r['passes'])}  兩車最近 {min(r['min_pair'] for r in rs):.3f}  "
                     f"後車離牆 {min(r['wall_ego'] for r in rs):.3f}  前車離牆 {min(r['wall_lead'] for r in rs):.3f}")
    return '\n'.join(lines)


if __name__ == '__main__':
    main()
