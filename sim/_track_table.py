"""離線速度表（前車 v -> 後車超車至少要多快）：修正前 / 修正後，跟 grid 結果的超車次數對照。

    python _track_table.py [grid_track_c_0.json grid_track_c_1.json]
「預設」= 現在車上用的速度表（前車路線 / 可用空間 / preview 都沒變，速度表跟修正前一樣）；
「feasible_lane」= 試驗用、預設關的可行車道（左右各自的曲率上限 + 修形）時的速度表。
"""
import json, math, os, sys
import numpy as np
import lane_probe, mapgrid, twocar
from car_overtake.steering import SteerMap
from car_overtake.strategy import LaneSelector, speed_advice

MAPS = ['map_20261203_1713', 'map_20261203_1717', 'map_20261203_1708', 'syn_x130', 'map_20261203_1713_s06',
        'map_20261203_1717_s06', 'syn_mirror', mapgrid.DEFAULT_MAP]


def trim():
    try:
        import yaml
        return float(yaml.safe_load(open(os.path.join(twocar.EGO_ROOT, 'calibration', 'servo_trim.yaml'),
                                          encoding='utf-8'))['servo_center'])
    except Exception:  # noqa: BLE001
        return 0.5


def table(map_id, new):
    root = None if map_id == mapgrid.DEFAULT_MAP else mapgrid.TEST_ROOT
    wb = 0.15875 + 0.17125
    steer = SteerMap(trim()).kappa_max(wb, 0.9) if new else None
    lanes, _ = lane_probe.load(map_id, maps_root=root, kappa_max=0.9 * math.tan(0.42) / wb, steer_kappa=steer)
    base = root or os.path.join(twocar.EGO_ROOT, 'map', 'overtake_maps')
    planning = json.load(open(os.path.join(base, map_id, 'v1', 'planning.json')))
    common = dict(pair_clearance=0.12, lead_bay=0.25, follow_gap=1.2, return_gap=0.9,
                  path_length=float(planning['lookahead_m']),
                  lat_accel=1.5, feasible_lane=new)
    probe = LaneSelector(lanes, float(planning['speed_mps']), pass_speed=2.4, **common)
    return [(round(v, 2), probe.min_pass_speed(v)[0]) for v in (0.2, 0.3, 0.4, 0.5, 0.6)]


def main():
    grids = [json.load(open(os.path.join('results', 'maps', g), encoding='utf-8'))['rows'] for g in sys.argv[1:]]
    for m in MAPS:
        old, new = table(m, False), table(m, True)
        print(f'== {m}')
        for (v, a), (_, b) in zip(old, new):
            line = f'  前車 {v:.1f}: 預設 need {a}  feasible_lane need {b}'
            for name, rows in zip(sys.argv[1:], grids):
                cells = [r for r in rows if r['map'] == m and abs(r['lead'] - v) < 1e-6]
                by = {}
                for r in cells:
                    by.setdefault(r['ego'], []).append(r['passes'])
                line += '  | ' + name.replace('grid_track_', '').replace('.json', '') + ' ' + ' '.join(
                    f'{e:.1f}:{sum(p)}' for e, p in sorted(by.items()))
            print(line)
        print('  建議（預設，max_speed 1.4）：', speed_advice(old, 1.4)['lines'][0])


if __name__ == '__main__':
    main()
