"""（分析用）比較 lead_parked_probe 的結果：python _lead_parked_compare.py tagA tagB ..."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
data = {}
for tag in sys.argv[1:]:
    with open(os.path.join(HERE, 'results', f'_lead_parked_{tag}.json'), encoding='utf-8') as f:
        data[tag] = {(r['s'], r['side'], r['yaw'], r['gap']): r for r in json.load(f)['rows']}
keys = sorted(next(iter(data.values())))
print('s    side yaw  gap   | ' + ' | '.join(f'{t:>22}' for t in data))
for k in keys:
    cells = []
    for t in data:
        r = data[t].get(k)
        if r is None:
            cells.append(' ' * 22)
            continue
        flag = 'C' if r['collisions'] else ('S' if r['lead_stops'] else '-')
        cells.append(f"{r['min_pair']:.3f} {flag} stops={len(r['lead_stops'])} d={r['lead_dist']:5.2f}")
    print(f'{k[0]:<4} {k[1]:+d}  {k[2]:+4.0f} {k[3]:+.2f} | ' + ' | '.join(cells))
for t, rows in data.items():
    v = list(rows.values())
    print(f"{t}: n={len(v)} 碰撞={sum(1 for r in v if r['collisions'])} "
          f"<0.05={sum(1 for r in v if r['min_pair'] < 0.05)} <0.10={sum(1 for r in v if r['min_pair'] < 0.10)} "
          f"最小={min(r['min_pair'] for r in v):.3f} 有停={sum(1 for r in v if r['lead_stops'])} "
          f"停了又走(>1 次)={sum(1 for r in v if len(r['lead_stops']) > 1)}")
