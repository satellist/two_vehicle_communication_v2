"""把幾個 grid_track_*.json 的總表並排印出來（修正前 / 修正後對照）。

    python _track_summary.py grid_track_c_0.json grid_track_final_c.json
欄位：碰撞格數、超車總次數、有超車的格數、兩車最近、後車離牆最小、離牆 < 0.07 的格數、
lane_blocked / pass_wait / yield 出現的格數、長停（yield + pass_wait 超過 15 s）、卡住（90 s 走不到 15 m）、程式錯誤格數。
"""
import json
import os
import sys

import mapgrid


def rows_of(name):
    path = name if os.path.isabs(name) else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'maps', name)
    return json.load(open(path, encoding='utf-8'))['rows']


def line(rs):
    stuck = sum(1 for r in rs if sum(r['stops'].get(k, 0) for k in ('yield', 'pass_wait')) > 150)
    return (f"{sum(1 for r in rs if r['collisions']):3d} {sum(r['passes'] for r in rs):4d} "
            f"{sum(1 for r in rs if r['passes']):3d}  {min(r['min_pair'] for r in rs):.3f} {min(r['wall_ego'] for r in rs):+.3f} "
            f"{sum(1 for r in rs if r['wall_ego'] < 0.07):3d} {sum(1 for r in rs if 'lane_blocked' in r['notes']):3d} "
            f"{sum(1 for r in rs if r['stops'].get('pass_wait')):3d} {sum(1 for r in rs if r['stops'].get('yield')):3d} "
            f"{stuck:3d} {sum(1 for r in rs if r['ego_dist'] < 15.0):3d} {sum(1 for r in rs if r['errors']):2d}")


def main():
    grids = [(os.path.basename(n), rows_of(n)) for n in sys.argv[1:]]
    print('各欄：碰撞 超車 有超車格 兩車最近 離牆最小 離牆<.07 lane_blocked pass_wait yield 長停>15s 卡住<15m 錯誤')
    maps = list(dict.fromkeys(r.get('map') or mapgrid.DEFAULT_MAP for _, rows in grids for r in rows))
    for m in maps:
        print(f'== {m}')
        for name, rows in grids:
            rs = [r for r in rows if (r.get('map') or mapgrid.DEFAULT_MAP) == m]
            if rs:
                print(f'  {name:42s} {len(rs):3d} 格 | {line(rs)}')


if __name__ == '__main__':
    main()
