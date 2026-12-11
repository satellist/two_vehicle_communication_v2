"""匯出前車的固定路線（x,y CSV），給前車的 Pure Pursuit 用。

前車不讓路：它沿這條固定的路線等速繞圈，不因為後車做任何反應。這條路線是：
  1. 超車地圖資產的參考線。超車系統的橫向座標 d 是相對於「它自己從地圖萃取、平滑過的參考線」，
     不是 map_to_centerline 的 <地圖>_centerline.csv；兩條線在彎道最多差 0.2 m。
  2. 在比較寬的路段往內側靠（最多 bay 公尺，見 strategy.LaneMap.lead_line），把外側留給後車當超車道。
     賽道很窄：前車走在正中間時，沒有任何一段夠寬可以並排。其餘路段就是參考線本身。

檔名 = 前車用的中心線檔名 + _overtake：<地圖>_centerline_overtake.csv（反方向跑時 <地圖>_centerline_reversed_overtake.csv）
    - 前車的 lead.launch.py 找的是「它的 centerline_csv 去掉 .csv + _overtake.csv」。資產是用哪一個方向建的，
      前車就要用同方向的那條中心線，所以匯出時比對方向：資產參考線跟 _centerline.csv 同方向就寫在它旁邊，
      跟 _centerline_reversed.csv 同方向就寫在那條旁邊。（以前一律寫 _centerline_overtake.csv：反方向的資產會把
      「反方向的路線」寫進正方向的檔名，前車拿到就逆向行駛；前車用 _reversed.csv 時則找不到檔、只走中心線。）
    - car_v2v 傳地圖包時會帶上所有 <地圖>_centerline*.csv，所以用 GUI「傳地圖」就會送到前車；
    - car_v2v 算賽道進度、比對中心線指紋仍然用原本的中心線（兩台一樣），不受影響。

    ros2 run car_overtake export_overtake_refline --bundle <maps_root>/<map_id>/<bundle_id> [--out x.csv]
（overtake.launch.py 啟動時會自動匯出一次，通常不用手動執行。）
"""
import argparse
import csv
import json
import os
import sys

import numpy as np
from scipy.interpolate import CubicSpline

from .strategy import LANE_INSET, PAIR_CLEARANCE, LaneMap, pair_geometry

SUFFIX = '_centerline_overtake.csv'
BODY = dict(ego_length=0.51, ego_width=0.27, lead_length=0.51, lead_width=0.27)   # 地圖資產預設的車身 m


def load_lanes(bundle_dir, inset=LANE_INSET):
    """只用 numpy / scipy 讀資產（不需要 overtaking_ros2），建立 LaneMap。"""
    with open(os.path.join(bundle_dir, 'geometry', 'centerline.csv'), newline='') as f:
        rows = list(csv.DictReader(f))
    xy = np.array([(float(r['x_m']), float(r['y_m'])) for r in rows])
    s = np.array([float(r['s_m']) for r in rows])
    with open(os.path.join(bundle_dir, 'domain', 'metadata.json')) as f:
        meta = json.load(f)
    length = float(meta['length_m'])
    if len(xy) < 8 or not np.isfinite(xy).all() or not (np.diff(s) > 0).all() or s[-1] >= length:
        raise ValueError(f'參考線資料不對：{bundle_dir}')
    spline = CubicSpline(np.r_[s, length], np.vstack([xy, xy[:1]]), bc_type='periodic')

    def sample(q):
        q = np.mod(np.asarray(q, float), length)
        p, d1, d2 = spline(q), spline(q, 1), spline(q, 2)
        speed = np.hypot(d1[:, 0], d1[:, 1])
        tangent = d1 / speed[:, None]
        kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed ** 3
        return p, tangent, np.arctan2(tangent[:, 1], tangent[:, 0]), kappa

    domain = np.load(os.path.join(bundle_dir, 'domain', 'domain.npz'))
    return LaneMap(sample, length, domain['lower'], domain['upper'], float(meta['step_m']), inset=inset)


def line_points(lanes, need, bay=0.25, step=0.02):
    """前車路線的 xy（每 step 一點）、各點的賽道進度 s、相對參考線的橫向偏移 d。"""
    offset = lanes.lead_line(need, bay) if bay > 0 else np.zeros(lanes.n)
    n = max(16, int(round(lanes.L / step)))
    s = np.arange(n) * lanes.L / n
    d = np.interp(s, lanes.s, offset, period=lanes.L)
    ref, tangent = lanes.sample(s)[:2]
    return ref + d[:, None] * np.column_stack((-tangent[:, 1], tangent[:, 0])), s, d


def describe(s, d):
    """路線哪裡靠邊的文字說明（給 log 看）。"""
    on = np.abs(d) > 0.05
    if not on.any():
        return '全程走參考線'
    start = int(np.flatnonzero(~on)[0]) if not on.all() else 0
    z = np.roll(on, -start)
    edges = np.flatnonzero(np.diff(np.r_[False, z, False].astype(int)))
    parts = []
    for a, b in zip(edges[::2], edges[1::2]):
        idx = (np.arange(a, b) + start) % len(s)
        peak = d[idx][np.argmax(np.abs(d[idx]))]
        parts.append(f's = {s[idx[0]]:.1f} ~ {s[idx[-1]]:.1f} m 往{"左" if peak > 0 else "右"}靠最多 {abs(peak):.2f} m')
    return '；'.join(parts) + '，其餘走參考線'


def base_map_stem(map_dir, map_id):
    """map_dir 裡檔名是 map_id 開頭的 .pbstream 中最長的那個（map_x_cw_smooth -> map_x）。"""
    stems = [f[:-len('.pbstream')] for f in os.listdir(map_dir) if f.endswith('.pbstream')]
    stems = [s for s in stems if map_id == s or map_id.startswith(s + '_')]
    return max(stems, key=len) if stems else None


def read_xy(path):
    pts = []
    with open(path, newline='') as f:
        for row in csv.reader(f):
            try:
                pts.append((float(row[0]), float(row[1])))
            except (ValueError, IndexError):
                continue          # 標題列 / 空行
    return np.array(pts)


def same_direction(lanes, xy, samples=48):
    """中心線 xy 的行駛方向跟資產參考線一樣嗎：沿參考線取樣，找中心線上最近的點，比較方向（多數決）。"""
    if len(xy) < 8:
        return False
    ref, tangent = lanes.sample(np.linspace(0.0, lanes.L, samples, endpoint=False))[:2]
    step = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)          # 每一點的前進方向（環狀）
    k = np.argmin(((ref[:, None, :] - xy[None, :, :]) ** 2).sum(axis=2), axis=1)
    return float(np.sum(np.sign(np.einsum('ij,ij->i', step[k], tangent)))) > 0.0


def lead_centerline(map_dir, stem, lanes):
    """map_dir 裡 <stem>_centerline*.csv（不含 *_overtake.csv）中，行駛方向跟資產一樣的那一條（完整路徑）。

    回傳 (路徑或 None, 所有候選)。_centerline.csv 優先，其次 _centerline_reversed.csv，再其次其他名稱。
    """
    names = sorted(f for f in os.listdir(map_dir)
                   if f.startswith(stem + '_centerline') and f.endswith('.csv') and not f.endswith(SUFFIX[len('_centerline'):]))
    order = {stem + '_centerline.csv': 0, stem + '_centerline_reversed.csv': 1}
    names.sort(key=lambda f: order.get(f, 2))
    for name in names:
        path = os.path.join(map_dir, name)
        if same_direction(lanes, read_xy(path)):
            return path, names
    return None, names


def overtake_csv_for(map_dir, stem, lanes):
    """前車路線要寫到哪裡：跟資產同方向的中心線旁邊（<中心線去掉 .csv>_overtake.csv）。找不到同方向的中心線就丟 ValueError。"""
    line, names = lead_centerline(map_dir, stem, lanes)
    if line is None:
        if not names:
            return os.path.join(map_dir, stem + SUFFIX)      # 沒有任何中心線檔：照舊（前車要自己指定 waypoint_csv）
        raise ValueError(f'{map_dir} 裡的 {", ".join(names)} 都跟超車地圖資產的行駛方向相反：'
                         f'前車的中心線要跟資產同方向（建資產時用的那一條），否則前車會逆向行駛。沒有匯出前車路線')
    return line[:-len('.csv')] + '_overtake.csv'


def export(bundle_dir, out_csv, step=0.02, pair_clearance=PAIR_CLEARANCE, bay=0.25, sizes=None):
    """寫出 CSV；內容沒變就不重寫。回傳 (點數, 有沒有寫檔, 路線說明)。

    sizes：兩台車的車身尺寸（ego_length / ego_width / lead_length / lead_width；0 或沒給 = 資產預設）。
    pair_clearance、bay、sizes 要跟後車 overtake.launch.py 用的一樣，後車才知道前車走哪一條線。
    """
    body = {k: (sizes or {}).get(k) or v for k, v in BODY.items()}
    need = pair_geometry(pair_clearance=pair_clearance, **body)[2]
    lanes = load_lanes(bundle_dir)
    pts, s, d = line_points(lanes, need, bay, step)
    text = 'x,y\n' + ''.join(f'{x:.6f},{y:.6f}\n' for x, y in pts)
    try:
        with open(out_csv, newline='') as f:
            if f.read() == text:
                return len(pts), False, describe(s, d)
    except OSError:
        pass
    with open(out_csv, 'w', newline='') as f:
        f.write(text)
    return len(pts), True, describe(s, d)


def export_for_map(maps_root, map_id, bundle_id, pair_clearance=PAIR_CLEARANCE, bay=0.25, sizes=None):
    """overtake.launch.py 用：匯出到 <maps_root 上一層>/<同方向的中心線>_overtake.csv（見檔頭）。
    回傳 (路徑, 說明) 或 None（找不到 .pbstream）；中心線全都跟資產反方向時丟 ValueError。"""
    map_dir = os.path.dirname(os.path.abspath(str(maps_root)))
    stem = base_map_stem(map_dir, map_id)
    if stem is None:
        return None
    bundle = os.path.join(str(maps_root), map_id, bundle_id)
    out = overtake_csv_for(map_dir, stem, load_lanes(bundle))
    note = export(bundle, out, pair_clearance=pair_clearance, bay=bay, sizes=sizes)[2]
    return out, note


def main(argv=None):
    ap = argparse.ArgumentParser(description='超車地圖資產 -> 前車的固定路線 CSV（給前車 Pure Pursuit）')
    ap.add_argument('--bundle', required=True, help='<maps_root>/<map_id>/<bundle_id>')
    ap.add_argument('--out', help='輸出檔；預設 <maps_root 上一層>/<地圖>_centerline_overtake.csv')
    ap.add_argument('--step', type=float, default=0.02, help='點距 m')
    ap.add_argument('--pair-clearance', type=float, default=PAIR_CLEARANCE, help='跟 overtake.launch.py 的 pair_clearance 一樣')
    ap.add_argument('--bay', type=float, default=0.25, help='寬的路段前車往內側靠多少 m（0 = 不靠，純參考線）')
    a = ap.parse_args(argv)
    bundle = os.path.abspath(os.path.expanduser(a.bundle))
    out = a.out
    if not out:
        map_id = os.path.basename(os.path.dirname(bundle))
        map_dir = os.path.dirname(os.path.dirname(os.path.dirname(bundle)))
        stem = base_map_stem(map_dir, map_id)
        if stem is None:
            print(f'{map_dir} 裡找不到對應 {map_id} 的 .pbstream，請用 --out 指定輸出檔', file=sys.stderr)
            return 1
        out = overtake_csv_for(map_dir, stem, load_lanes(bundle))
    n, wrote, note = export(bundle, os.path.expanduser(out), a.step, a.pair_clearance, a.bay)
    print(f'{"已寫出" if wrote else "內容相同，沒有重寫"}：{out}（{n} 點）\n{note}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
