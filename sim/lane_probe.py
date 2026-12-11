"""離線檢查超車車道：印出兩側可用空間，以及「前車在哪裡時開始超車可行」。"""
import json, os, sys
import numpy as np
import twocar
SRC = os.path.join(twocar.EGO_WS, 'src')
for pkg in ('f1tenth_overtaking_core', 'car_overtake'):
    sys.path.insert(0, os.path.join(SRC, pkg))
from f1tenth_overtaking_core.geometry import load_geometry
from car_overtake import fast_sampling
from car_overtake.strategy import LaneMap, LaneSelector


def load(map_id=twocar.MAP_NAME + '_cw_smooth', maps_root=None, bundle_id='v1', **kw):
    """maps_root：地圖資產的根目錄（None = 後車 map/overtake_maps）。"""
    b = os.path.join(maps_root or os.path.join(twocar.EGO_ROOT, 'map', 'overtake_maps'), map_id, bundle_id)
    man = json.load(open(os.path.join(b, 'bundle.json')))
    geo = load_geometry(os.path.join(b, 'geometry'), os.path.join(b, man['map_yaml']), inspect=True)
    z = np.load(os.path.join(b, 'domain', 'domain.npz'))
    md = json.load(open(os.path.join(b, 'domain', 'metadata.json')))
    fc = fast_sampling.fast_curve(geo)
    return LaneMap(fc.sample, geo.curve.L, z['lower'], z['upper'], md['step_m'], **kw), geo


if __name__ == '__main__':
    # python lane_probe.py [map_id] [maps_root=...] [cruise=1.0 pair_clearance=0.12 lead_bay=0.25]
    kw = dict(a.split('=', 1) for a in sys.argv[1:] if '=' in a)
    names = [a for a in sys.argv[1:] if '=' not in a]
    lanes, geo = load(*names[:1], maps_root=kw.pop('maps_root', None))
    sel = LaneSelector(lanes, float(kw.get('cruise', 1.0)), pair_clearance=float(kw.get('pair_clearance', 0.12)),
                       lead_bay=float(kw.get('lead_bay', 0.25)))
    print('sep %.3f span %.3f need %.3f' % (sel.sep, sel.span, sel.need))
    side = -1 if sel.zones[-1] and not sel.zones[1] else 1        # 印超車那一側（左 = 1，右 = -1）
    if side < 0:
        print('超車側：右（下面的 roomR / 超車道 都是右側）')
    lane = sel.pass_lane(side, 0.0)
    for s in np.arange(0, lanes.L, 0.2):
        print('s=%.1f k=%+.2f rawL=%.2f room%s=%.2f rawR=%.2f lead_line=%+.2f 超車道=%.2f %s' % (
            s, lanes.kappa_at(s), lanes._at(lanes.raw[1], s), 'L' if side > 0 else 'R', lanes.room_at(side, s),
            lanes._at(lanes.raw[-1], s), sel.line_at(s), lanes._at(lane, s),
            '可並排' if lanes.room_at(side, s) >= lanes._at(lane, s) - 0.03 else ''))
    # 前車以各種車速等速前進，後車原本跟在後面 gap 公尺：前車在哪些位置時開始超車可行
    for v_l in (0.5, 0.45, 0.4, 0.35, 0.3):
        for gap in (1.5,):
            ok_s = []
            for s_l in np.arange(0, lanes.L, 0.05):
                good = all(sel.preview(side, 0.0, gap, s_l - gap, 0.0, v_l, 0.0, v)[0] for v in (v_l, v_l + 0.05))
                if good:
                    ok_s.append(round(float(s_l), 2))
            print('前車 %.2f m/s、跟車距離 %.1f m：可以開始超車的前車位置 s =' % (v_l, gap),
                  ('%.2f ~ %.2f（共 %d 個取樣點）' % (ok_s[0], ok_s[-1], len(ok_s))) if ok_s else '沒有')
