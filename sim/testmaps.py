"""建「通用性測試」用的地圖資產（離線、不需要 ROS），放在 sim/results/maps/ 底下。

    python testmaps.py                 全部重建（已經有的跳過）
    python testmaps.py force           全部重建（覆蓋）
    python testmaps.py map_20261203_1708 syn_mirror      只建這幾張

為什麼不建到 yahboom_.../map/overtake_maps：
  - overtake.launch.py 沒給 map_id 時會用「最新建的那一份資產」，測試資產放進去會變成車上的預設地圖；
  - 資產裡的指紋是逐位元比對浮點數，Windows 上建的資產在 Jetson 上本來就載不進去。
所以這裡的資料夾結構跟車上一樣（<root>/<地圖>.pbstream、<地圖>_centerline*.csv、<root>/overtake_maps/<map_id>/v1），
只是 root 換成 sim/results/maps。.pbstream 是佔位檔（模擬只拿它算地圖指紋）。

測試地圖：
  其他天的實際地圖（照現場的指令建：build_overtake_map 預設參數、中心線 CSV 的方向）
  map_20261210_1737_ccw   1737 反方向（--reverse，中心線用 _reversed.csv）
  syn_mirror              1737 左右鏡像（彎道方向、內外側全部對調）
  syn_x130 / syn_x085     1737 整張放大 1.3 倍 / 縮小到 0.85 倍（賽道變寬 / 變窄、變長 / 變短）
  syn_narrow              1737 形狀不變、兩側牆各往內 5 cm（賽道窄 10 cm）
  <實際地圖>_s06          同一張實際地圖，參考線平滑 0.6（預設 0.3）
"""
import contextlib
import io
import os
import shutil
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, 'yahboom_20261210', '20261210_car', 'f1tenth-main', 'src')
MAP = os.path.join(ROOT, 'yahboom_20261210', '20261210_car', 'map')
OUT = os.path.join(HERE, 'results', 'maps')
for pkg in ('f1tenth_overtaking_core', 'overtaking_ros2', 'car_overtake'):
    if os.path.join(SRC, pkg) not in sys.path:
        sys.path.insert(0, os.path.join(SRC, pkg))
# build_map_assets 會用子行程跑核心的程式：子行程也要找得到套件
os.environ['PYTHONPATH'] = os.pathsep.join(
    [os.path.join(SRC, p) for p in ('f1tenth_overtaking_core', 'overtaking_ros2', 'car_overtake')]
    + [p for p in os.environ.get('PYTHONPATH', '').split(os.pathsep) if p])

from car_overtake import build_map_assets as B   # noqa: E402

# 名稱 -> (來源地圖, 變形, 反方向, 參考線平滑 m)
REAL = ['map_20261105_1722', 'map_20261112_1517', 'map_20261203_1708', 'map_20261203_1713', 'map_20261203_1717']
SPECS = {name: (name, None, False, 0.3) for name in REAL}
SPECS.update({
    'map_20261210_1737_ccw': ('map_20261210_1737', None, True, 0.6),
    'syn_mirror': ('map_20261210_1737', 'mirror', False, 0.6),
    'syn_x130': ('map_20261210_1737', ('scale', 1.3), False, 0.6),
    'syn_x085': ('map_20261210_1737', ('scale', 0.85), False, 0.6),
    'syn_x200': ('map_20261210_1737', ('scale', 2.0), False, 0.6),      # 大場地：看內側有沒有空間超車
    'syn_narrow': ('map_20261210_1737', ('erode', 1), False, 0.6),
})
# 同一張實際地圖、參考線平滑 0.6（跟現在部署的 map_20261210_1737_cw_smooth 一樣）：比較 build_overtake_map 預設 0.3 的差別
SPECS.update({name + '_s06': (name, ('same', 0), False, 0.6) for name in REAL})


def read_xy(path):
    rows = []
    for line in open(path, encoding='utf-8'):
        try:
            x, y = line.strip().split(',')[:2]
            rows.append((float(x), float(y)))
        except ValueError:
            continue
    return np.array(rows)


def write_xy(path, xy):
    with open(path, 'w', newline='') as f:
        f.write('x,y\n' + ''.join(f'{x:.9f},{y:.9f}\n' for x, y in xy))


def transform(img, meta, xy, how):
    """回傳 (影像, 原點, 中心線)。影像第 0 列 = 最上方（y 最大）。"""
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    h, w = img.shape
    if how == 'mirror':                  # x' = 2 ox + w res - x：影像左右翻轉，原點不變
        return img[:, ::-1].copy(), [ox, oy, 0.0], np.column_stack((2 * ox + w * res - xy[:, 0], xy[:, 1]))
    kind, k = how
    if kind == 'same':                   # 原封不動（只是換個名字，前車路線檔才不會跟原圖的互相覆蓋）
        return img, [ox, oy, 0.0], xy
    if kind == 'scale':                  # 以 map 原點為中心放大 k 倍（像素大小不變，最近鄰取樣）
        H, W = int(round(h * k)), int(round(w * k))
        cols = np.minimum(w - 1, np.floor((np.arange(W) + 0.5) / k).astype(int))
        rows_b = np.minimum(h - 1, np.floor((np.arange(H) + 0.5) / k).astype(int))   # 由下往上數
        out = img[(h - 1 - rows_b)[::-1]][:, cols]
        return out, [ox * k, oy * k, 0.0], xy * k
    if kind == 'erode':                  # 可行駛區域往內縮 k 像素（牆變厚）
        from scipy import ndimage as nd
        free = img >= 250
        free = nd.binary_erosion(free, iterations=int(k))
        out = np.where(free, 254, np.where(img >= 250, 0, img)).astype(np.uint8)
        return out, [ox, oy, 0.0], xy
    raise ValueError(how)


def build(name, force=False):
    src, how, reverse, smooth = SPECS[name]
    stem = src if how is None else name                  # 1737 反方向跟原圖共用同一個 .pbstream / 中心線
    target = os.path.join(OUT, 'overtake_maps', name, 'v1')
    if os.path.isdir(target) and not force:
        return name, 'exists', 0.0
    if os.path.isdir(os.path.dirname(target)):
        shutil.rmtree(os.path.dirname(target))
    os.makedirs(OUT, exist_ok=True)
    meta = yaml.safe_load(open(os.path.join(MAP, src + '.yaml')))
    img = B.read_pgm(os.path.join(MAP, meta['image']))
    if how is None:
        shutil.copy(os.path.join(MAP, src + '.pgm'), os.path.join(OUT, stem + '.pgm'))
        shutil.copy(os.path.join(MAP, src + '.yaml'), os.path.join(OUT, stem + '.yaml'))
        for suffix in ('_centerline.csv', '_centerline_reversed.csv'):
            if os.path.exists(os.path.join(MAP, src + suffix)):
                shutil.copy(os.path.join(MAP, src + suffix), os.path.join(OUT, stem + suffix))
    else:
        xy = read_xy(os.path.join(MAP, src + '_centerline.csv'))
        img, origin, xy = transform(img, meta, xy, how)
        B.write_pgm(os.path.join(OUT, stem + '.pgm'), img)
        with open(os.path.join(OUT, stem + '.yaml'), 'w') as f:
            yaml.safe_dump(dict(image=stem + '.pgm', mode='trinary', resolution=float(meta['resolution']),
                                origin=[float(v) for v in origin], negate=0, occupied_thresh=0.65,
                                free_thresh=0.25), f, sort_keys=False)
        write_xy(os.path.join(OUT, stem + '_centerline.csv'), xy)
    pb = os.path.join(OUT, stem + '.pbstream')
    if not os.path.exists(pb):
        with open(pb, 'w') as f:
            f.write(f'placeholder pbstream for simulation only: {stem}\n')
    centerline = os.path.join(OUT, stem + ('_centerline_reversed.csv' if reverse and os.path.exists(
        os.path.join(OUT, stem + '_centerline_reversed.csv')) else '_centerline.csv'))
    argv = ['--map-yaml', os.path.join(OUT, stem + '.yaml'), '--centerline', centerline,
            '--map-id', name, '--out-root', os.path.join(OUT, 'overtake_maps'),
            '--centering-smoothing', str(smooth)]
    if reverse and centerline.endswith('_centerline.csv'):
        argv.append('--reverse')
    t0 = time.time()
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            B.main(argv)
    except Exception as exc:  # noqa: BLE001
        return name, f'失敗：{exc}\n{buf.getvalue()[-1500:]}', time.time() - t0
    fix_windows_paths(os.path.join(OUT, 'overtake_maps', name), 'v1')
    return name, 'ok', time.time() - t0


def fix_windows_paths(map_dir, bundle_id):
    """Windows 上建的 bundle.json，file_hashes 的鍵是 domain\\domain.npz（反斜線）；
    verify_bundle 找 domain/domain.npz 會說 incomplete map bundle。改成斜線、重算 .sha256（只有 Windows 需要）。"""
    import hashlib
    import json
    p = os.path.join(map_dir, bundle_id, 'bundle.json')
    manifest = json.load(open(p, encoding='utf-8'))
    manifest['file_hashes'] = {k.replace('\\', '/'): v for k, v in manifest['file_hashes'].items()}
    with open(p, 'w', newline='\n') as f:
        f.write(json.dumps(manifest, indent=2) + '\n')
    sha = hashlib.sha256(open(p, 'rb').read()).hexdigest()
    with open(os.path.join(map_dir, bundle_id + '.sha256'), 'w') as f:
        f.write(sha + '\n')


if __name__ == '__main__':
    args = sys.argv[1:]
    force = 'force' in args
    names = [a for a in args if a not in ('force', 'fixpaths')] or list(SPECS)
    if 'fixpaths' in args:
        for n in names:
            fix_windows_paths(os.path.join(OUT, 'overtake_maps', n), 'v1')
        sys.exit(0)
    for n in names:
        name, status, dt = build(n, force)
        print(f'{name:28s} {status}  {dt:.1f} s', flush=True)
