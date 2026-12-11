"""當天新地圖檢查：建完超車地圖資產之後，在筆電上（不需要 ROS）一個指令確認這張地圖能不能超車、要用什麼速度。

    python sim/mapcheck.py <map_id> [前車車速 …] [選項]

    例：python sim/mapcheck.py map_20261211_1500
        python sim/mapcheck.py map_20261211_1500 0.3 0.4 max_speed=1.8
        python sim/mapcheck.py map_20261211_1500 yaml=…/map_20261211_1500.yaml centerline=…/map_20261211_1500_centerline.csv
            （還沒有資產：先在筆電上建，跟車上 build_overtake_map 一樣的步驟；反方向加 reverse=1）

選項：
    root=<…/overtake_maps>   資產在哪裡（沒給就依序找 後車 map/overtake_maps、sim/results/maps/overtake_maps）
    bundle=v1                資產版本
    max_speed=1.4            後車的 max_speed（launch / GUI 的「速度上限」，也是超車最高速）
    sim=1                    跑閉迴路模擬確認（0 = 只做離線分析，幾秒鐘）
    duration=90              每個模擬幾秒
    smoothing=0.3            用 yaml= 建資產時的參考線平滑（build_overtake_map 的 --centering-smoothing）

做的事：
  1. 讀資產 → 印出白話結論：賽道長度、最窄 / 最寬、可並排路段（在哪、多長、哪一側）、前車路線（靠邊多少、離牆多少）、
     「前車 X m/s → 後車上限至少要 Y m/s」的表、建議的前車車速和後車 max_speed
  2. 跑 4~6 個閉迴路模擬（建議的組合 × 2 個起點、更快的前車、使用者指定的車速；平行，約 1 分鐘）
  3. 存一張圖 sim/results/mapcheck_<map_id>.png（地圖、參考線、前車路線、超車道、可並排路段）
  4. 最後一行結論：可以上車測 / 只會跟車（原因）/ 有問題不要跑（原因）

模擬用的是資產的複本（sim/results/maps/mapcheck/），不會改到車上的地圖資料夾。
注意：資產如果是在 Jetson 上建的，這裡照樣讀得進來（模擬會略過浮點指紋比對）；反過來，筆電上建的資產不能拿去車上用。
"""
import contextlib
import io
import json
import math
import os
import shutil
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import twocar                                        # noqa: E402
import lane_probe                                    # noqa: E402  （把車上的套件路徑加進 sys.path）
from car_overtake import refline                     # noqa: E402
from car_overtake.strategy import LaneSelector, pair_geometry, speed_advice   # noqa: E402

STAGE = os.path.join(HERE, 'results', 'maps', 'mapcheck')
OUT = os.path.join(HERE, 'results')
SIDE = {1: '左', -1: '右'}
SEARCH = [os.path.join(twocar.EGO_ROOT, 'map', 'overtake_maps'), os.path.join(HERE, 'results', 'maps', 'overtake_maps')]
SPEEDS = [round(v, 2) for v in np.arange(0.2, 0.801, 0.05)]


# ------------------------------------------------------------------ 資產
def vehicle_limits():
    import yaml
    path = os.path.join(twocar.EGO_WS, 'src', 'overtaking_ros2', 'config', 'vehicle_model.yaml')
    m = yaml.safe_load(open(path, encoding='utf-8'))
    steer, wheelbase = min(m['s_max'], -m['s_min']), m['lf'] + m['lr']
    return math.tan(steer) / wheelbase, 0.9 * math.tan(steer) / wheelbase     # 車子的最大曲率、決策節點用的上限


def find_bundle(map_id, root, bundle_id):
    for r in ([root] if root else SEARCH):
        if os.path.isfile(os.path.join(r, map_id, bundle_id, 'bundle.json')):
            return os.path.abspath(r)
    return None


def build_asset(map_id, yaml_path, centerline, reverse, smoothing):
    """跟車上 build_overtake_map 一樣（同一支程式），建到 sim/results/maps/overtake_maps。"""
    import testmaps
    from car_overtake import build_map_assets as B
    out_root = os.path.join(HERE, 'results', 'maps', 'overtake_maps')
    if os.path.isdir(os.path.join(out_root, map_id)):
        shutil.rmtree(os.path.join(out_root, map_id))
    argv = ['--map-yaml', yaml_path, '--centerline', centerline, '--map-id', map_id, '--out-root', out_root,
            '--centering-smoothing', str(smoothing)] + (['--reverse'] if reverse else [])
    t0 = time.time()
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        B.main(argv)
    testmaps.fix_windows_paths(os.path.join(out_root, map_id), 'v1')
    print(f'建好資產：{os.path.join(out_root, map_id, "v1")}（{time.time() - t0:.1f} 秒）')
    return out_root


def stage(map_id, root, bundle_id):
    """把資產複製到 sim/results/maps/mapcheck/overtake_maps，旁邊放模擬要的中心線（= 資產的參考線，方向一定一致）
    和 .pbstream 佔位檔。模擬匯出的前車路線也寫在這裡，不會動到車上的地圖資料夾。"""
    dst_root = os.path.join(STAGE, 'overtake_maps')
    dst = os.path.join(dst_root, map_id)
    if os.path.isdir(dst):
        shutil.rmtree(dst)
    os.makedirs(dst_root, exist_ok=True)
    shutil.copytree(os.path.join(root, map_id, bundle_id), os.path.join(dst, bundle_id))
    sha = os.path.join(root, map_id, bundle_id + '.sha256')
    manifest = open(os.path.join(dst, bundle_id, 'bundle.json'), encoding='utf-8').read()
    if os.path.isfile(sha) and '\\\\' not in manifest:
        shutil.copy(sha, os.path.join(dst, bundle_id + '.sha256'))
    else:
        import testmaps
        testmaps.fix_windows_paths(dst, bundle_id)
    xy = twocar._read_xy(os.path.join(dst, bundle_id, 'geometry', 'centerline.csv'), ('x_m', 'y_m'))
    for name in os.listdir(STAGE):                   # 舊的中心線 / 路線檔（同名地圖）
        if name.startswith(map_id + '_centerline') or name == map_id + '.pbstream':
            os.remove(os.path.join(STAGE, name))
    with open(os.path.join(STAGE, map_id + '_centerline.csv'), 'w', newline='\n') as f:
        f.write('x,y\n' + ''.join(f'{x:.6f},{y:.6f}\n' for x, y in xy))
    with open(os.path.join(STAGE, map_id + '.pbstream'), 'w') as f:
        f.write(f'placeholder pbstream for mapcheck: {map_id}\n')
    return dst_root


# ------------------------------------------------------------------ 離線分析
def wrap_len(a, b, L, ds):
    return ((b - a) % L) + ds


def analyse(map_id, maps_root, bundle_id, max_speed, speeds):
    kappa_car, kappa_max = vehicle_limits()
    bundle = os.path.join(maps_root, map_id, bundle_id)
    planning = json.load(open(os.path.join(bundle, 'planning.json')))
    lanes, geo = lane_probe.load(map_id, maps_root=maps_root, bundle_id=bundle_id, kappa_max=kappa_max)
    cruise = float(planning['speed_mps'])
    common = dict(pair_clearance=0.12, lead_bay=0.25, follow_gap=1.2, return_gap=0.9,
                  path_length=float(planning['lookahead_m']), lat_accel=1.5)
    sel = LaneSelector(lanes, cruise, pass_speed=max_speed, **common)
    probe = LaneSelector(lanes, cruise, pass_speed=max(2.4, max_speed), **common)
    margin = float(planning['safety_margin_m'])
    half = float(planning['footprint_width_m']) / 2.0
    z = np.load(os.path.join(bundle, 'domain', 'domain.npz'))
    step = float(json.load(open(os.path.join(bundle, 'domain', 'metadata.json')))['step_m'])
    lo = np.interp(lanes.s, np.arange(len(z['lower'])) * step, np.where(np.isfinite(z['lower']), z['lower'], 0.0))
    hi = np.interp(lanes.s, np.arange(len(z['upper'])) * step, np.where(np.isfinite(z['upper']), z['upper'], 0.0))
    width = hi - lo + 2.0 * margin                   # 牆到牆（約）
    # 前車路線：離牆多遠（車身）、曲率
    line = sel.line
    lead_wall = np.minimum(hi - line, line - lo) + margin - half
    ref_wall = np.minimum(hi, -lo) + margin - half
    ref, tangent = lanes.sample(lanes.s)[:2]
    xy = ref + line[:, None] * np.column_stack((-tangent[:, 1], tangent[:, 0]))
    seg = np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)
    heading = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
    turn = (np.roll(heading, -1) - np.roll(heading, 1) + math.pi) % (2 * math.pi) - math.pi
    curv = np.abs(turn) / np.maximum(np.hypot(*(np.roll(xy, -1, axis=0) - np.roll(xy, 1, axis=0)).T), 1e-6)
    w = max(1, int(round(0.1 / lanes.ds)))
    curv = np.convolve(np.r_[curv[-w:], curv, curv[:w]], np.ones(2 * w + 1) / (2 * w + 1), 'valid')
    table = []
    for v in speeds:
        need, window = probe.min_pass_speed(v)
        table.append((v, need, window))
    zones = [(side, a, b, wrap_len(a, b, lanes.L, lanes.ds)) for side in (1, -1) for a, b in sel.zones[side]]
    return dict(lanes=lanes, sel=sel, cruise=cruise, width=width, lead_wall=lead_wall, ref_wall=ref_wall,
                lead_curv=curv, ref_kappa=np.abs(lanes.kappa), kappa_car=kappa_car, zones=zones, table=table,
                advice=speed_advice([(v, n) for v, n, _ in table], sel.pass_max), max_speed=max_speed,
                need_width=sel.need + 2.0 * (margin + lanes.inset), xy=xy, bundle=bundle)


def report(map_id, a):
    lanes, sel = a['lanes'], a['sel']
    L = lanes.L
    out = []
    p = out.append
    p(f'== 地圖 {map_id}')
    k_narrow, k_wide = int(np.argmin(a['width'])), int(np.argmax(a['width']))
    p(f'賽道一圈 {L:.1f} m；寬度（牆到牆，約）最窄 {a["width"][k_narrow]:.2f} m（s = {lanes.s[k_narrow]:.1f} m）、'
      f'最寬 {a["width"][k_wide]:.2f} m（s = {lanes.s[k_wide]:.1f} m）。兩台車並排大約要 {a["need_width"]:.2f} m 寬。')
    kmax = float(a['ref_kappa'].max())
    p(f'參考線最急的彎：半徑 {1 / max(kmax, 1e-6):.2f} m（車子最小迴轉半徑 {1 / a["kappa_car"]:.2f} m）'
      + ('' if kmax <= a['kappa_car'] else '：比車子轉得過去的還急，車子會切彎 / 往外偏；'
         '可以考慮重建資產時加大 --centering-smoothing（例如 0.6）'))
    if not a['zones']:
        p('可並排的路段：沒有。前車照它的路線走時，任何地方都不夠兩台車並排 → 後車只會跟車。')
    else:
        for side, s0, s1, length in a['zones']:
            x0, y0 = lanes.sample([s0])[0][0]
            x1, y1 = lanes.sample([s1])[0][0]
            p(f'可並排的路段：s = {s0:.1f} → {s1:.1f} m，長 {length:.1f} m，後車從前車的{SIDE[side]}側超'
              f'（地圖座標 ({x0:.1f}, {y0:.1f}) → ({x1:.1f}, {y1:.1f})）')
    p(f'前車的固定路線：{refline.describe(lanes.s, sel.line)}。')
    p(f'  前車車身離牆最近 {a["lead_wall"].min():.2f} m（走參考線的話 {a["ref_wall"].min():.2f} m）；'
      f'路線最急的彎半徑 {1 / max(a["lead_curv"].max(), 1e-6):.2f} m')
    p(f'後車：巡航 {a["cruise"]:.2f} m/s（地圖資產的速度），超車最高 max_speed = {a["max_speed"]:.2f} m/s')
    p('速度可行性（離線預演：前車等速走它的路線，後車從 1.2 m 後方跟車開始）：')
    for v, need, window in a['table']:
        if need is None:
            text = '超不過（再快也來不及在可並排路段裡超完）'
        elif need > a['max_speed'] + 1e-6:
            text = f'後車上限至少要 {need:.1f} m/s → 現在 {a["max_speed"]:.1f} 不夠，只會跟車'
        else:
            text = f'後車上限至少要 {need:.1f} m/s → 可以超（每圈有 {window:.1f} m 的起跑窗口）'
        p(f'  前車 {v:.2f} m/s：{text}')
    for line in a['advice']['lines']:
        p(line)
    return out


# ------------------------------------------------------------------ 模擬
def run_job(job):
    import grid
    return grid.one(job)


def simulate(map_id, maps_root, combos, duration):
    from concurrent.futures import ProcessPoolExecutor
    L = twocar.Polyline.from_csv(twocar.map_files(map_id, maps_root)['centerline']).L
    fractions = {1: 0.15, 2: 0.55, 3: 0.85}
    jobs = [(vl, ve, seed, round(fractions[seed] * L, 2), duration, {}, {}, None,
             dict(map_id=map_id, maps_root=maps_root)) for vl, ve, seed in combos]
    with ProcessPoolExecutor(min(6, len(jobs)), max_tasks_per_child=1) as pool:   # 模擬器有全域狀態：一個行程一個情境
        return list(pool.map(run_job, jobs))


def sim_combos(a, extra):
    adv, top = a['advice'], a['max_speed']
    combos = []
    if adv['recommend'] is not None:
        rec = adv['recommend']
        combos += [(rec, top, 1), (rec, top, 2)]
        faster = adv['first_fail']
        combos.append((faster if faster is not None else round(adv['lead_max'] + 0.1, 2), top, 1))
    else:
        combos += [(0.3, top, 1), (0.3, top, 2), (0.2, top, 1)]
    for v in extra:
        if all(abs(v - c[0]) > 1e-6 for c in combos):
            combos.append((v, top, 1))
    return combos[:6]


def judge(a, rows):
    problems, follow, notes = [], [], []
    passable = {round(v, 2) for v, need, _ in a['table'] if need is not None and need <= a['max_speed'] + 1e-6}
    if a['lead_wall'].min() < 0.05:
        problems.append(f'前車路線離牆只有 {a["lead_wall"].min():.2f} m')
    for r in rows:
        tag = f'前車 {r["lead"]:.2f} / 後車上限 {r["ego"]:.1f}（起點 {r["s0"]:.1f} m）'
        if r['collisions']:
            problems.append(f'{tag} 模擬撞車')
        if r['errors']:
            problems.append(f'{tag} 程式錯誤 {r["errors"][:2]}')
        if r['wall_ego'] < 0.03:
            problems.append(f'{tag} 後車離牆只剩 {r["wall_ego"]:.3f} m')
        if r['wall_lead'] < 0.05:
            problems.append(f'{tag} 前車離牆只剩 {r["wall_lead"]:.3f} m')
        lead_stop = {k: n for k, n in r.get('lead_modes', {}).items() if k != 'cruise'}
        if lead_stop:
            problems.append(f'{tag} 前車停過車 {lead_stop}（前車跟不上它的路線？）')
        stuck = sum(n for k, n in r['stops'].items())
        jam = sum(r['stops'].get(k, 0) for k in ('yield', 'pass_wait'))
        if jam > 150:       # 超車途中停住超過 15 秒：卡住了（不會撞，但要人處理）
            problems.append(f'{tag} 後車超車途中停住 {jam / 10:.0f} 秒（卡在超車道上，要人處理）')
        elif stuck > 30:
            notes.append(f'{tag} 後車停車 {stuck / 10:.0f} 秒 {r["stops"]}')
        ok_offline = round(r['lead'], 2) in passable
        if ok_offline and not r['passes']:
            notes.append(f'{tag}：離線表說可以超、模擬 {r.get("duration", 90):.0f} 秒內沒有超過')
        if not ok_offline and r['passes']:
            notes.append(f'{tag}：離線表說超不過、模擬卻超了 {r["passes"]} 次（多半是時機剛好，不影響安全）')
    if not a['zones']:
        follow.append('沒有可並排的路段（賽道不夠寬）')
    elif a['advice']['recommend'] is None:
        follow.append(a['advice']['reason'])
    else:
        rec = [r for r in rows if abs(r['lead'] - a['advice']['recommend']) < 1e-6]
        if rec and not any(r['passes'] for r in rec):
            follow.append('離線表說可以超，但建議車速的模擬都沒有超過（窗口太小）')
    return problems, follow, notes


# ------------------------------------------------------------------ 圖
def plot(map_id, a, lines, verdict, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from PIL import Image
    import yaml
    for name in ('Microsoft JhengHei', 'Noto Sans CJK TC', 'PingFang TC', 'Noto Sans TC'):
        if any(f.name == name for f in font_manager.fontManager.ttflist):
            plt.rcParams['font.sans-serif'] = [name]
            break
    plt.rcParams['axes.unicode_minus'] = False
    lanes, sel = a['lanes'], a['sel']
    manifest = json.load(open(os.path.join(a['bundle'], 'bundle.json')))
    meta = yaml.safe_load(open(os.path.join(a['bundle'], manifest['map_yaml'])))
    img = np.array(Image.open(os.path.join(a['bundle'], meta['image'])))
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    h, w = img.shape[:2]
    fig = plt.figure(figsize=(15.5, 8.2))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.05, 1])
    ax = fig.add_subplot(gs[0])
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, origin='upper', extent=[ox, ox + w * res, oy, oy + h * res])
    q = np.r_[lanes.s, lanes.s[0]]
    ref, tan = lanes.sample(q)[:2]
    normal = np.column_stack((-tan[:, 1], tan[:, 0]))
    ax.plot(ref[:, 0], ref[:, 1], color='#888888', lw=1.0, ls=(0, (3, 3)), label='參考線')
    line_xy = ref + lanes._at(sel.line, q)[:, None] * normal
    ax.plot(line_xy[:, 0], line_xy[:, 1], color='#f47230', lw=2.0, label='前車的固定路線')
    for side, s0, s1, length in a['zones']:
        lane_d = lanes.lane(side, sel.pass_lane(side, 0.0), q)
        lane_xy = np.where((np.abs(lane_d) > 0.03)[:, None], ref + lane_d[:, None] * normal, np.nan)
        ax.plot(lane_xy[:, 0], lane_xy[:, 1], color='#257de0', lw=1.6, label=f'後車超車道（{SIDE[side]}側）')
        zs = s0 + np.arange(0.0, length, lanes.ds)
        zd = lanes.lane(side, sel.pass_lane(side, 0.0), zs)
        zr, zt = lanes.sample(zs)[:2]
        zxy = zr + zd[:, None] * np.column_stack((-zt[:, 1], zt[:, 0]))
        ax.plot(zxy[:, 0], zxy[:, 1], color='#00b894', lw=7, alpha=0.45, solid_capstyle='butt')
        mid = zxy[len(zxy) // 2]
        ax.annotate(f'可並排 {length:.1f} m', mid, xytext=(8, 8), textcoords='offset points', color='#00866b',
                    fontsize=11, fontweight='bold')
    if a['zones']:
        ax.plot([], [], color='#00b894', lw=7, alpha=0.45, label='可並排的路段')
    p0, t0 = ref[0], tan[0]
    ax.annotate('', p0 + 0.6 * t0, p0, arrowprops=dict(arrowstyle='-|>', color='#191919', lw=1.6))
    ax.text(p0[0], p0[1], '  起點 s=0（箭頭 = 行駛方向）', fontsize=9, color='#191919')
    pts = ref
    ax.set_xlim(pts[:, 0].min() - 0.8, pts[:, 0].max() + 0.8)
    ax.set_ylim(pts[:, 1].min() - 0.8, pts[:, 1].max() + 0.8)
    ax.set_aspect('equal')
    ax.set_xlabel('x（m）')
    ax.set_ylabel('y（m）')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.08), ncol=3, fontsize=9, frameon=False)
    color = {'可以上車測': '#00866b', '只會跟車': '#b86e00', '有問題不要跑': '#c0392b'}[verdict[0]]
    ax.set_title(f'{map_id}：{verdict[0]}', fontsize=15, loc='left', color=color, fontweight='bold')
    tx = fig.add_subplot(gs[1])
    tx.axis('off')
    wrapped = []
    for line in lines + [''] + verdict[1]:
        line = line.replace('⚠', '!')                  # 中文字型沒有這個符號
        while len(line) > 46:
            wrapped.append(line[:46])
            line = '    ' + line[46:]
        wrapped.append(line)
    tx.text(0.0, 1.0, '\n'.join(wrapped[:58]), va='top', ha='left', fontsize=8.6, family='sans-serif',
            transform=tx.transAxes, color='#191919', linespacing=1.35)
    fig.savefig(path, dpi=110, bbox_inches='tight')
    plt.close(fig)


# ------------------------------------------------------------------ 主程式
def main(argv):
    opt = dict(root='', bundle='v1', max_speed='1.4', sim='1', duration='90', yaml='', centerline='', reverse='0',
               smoothing='0.3')
    names, extra = [], []
    for arg in argv:
        if '=' in arg:
            k, v = arg.split('=', 1)
            if k not in opt:
                raise SystemExit(f'不認得的選項 {k}（可以用：{", ".join(opt)}）')
            opt[k] = v
        else:
            try:
                extra.append(round(float(arg), 2))
            except ValueError:
                names.append(arg)
    if len(names) != 1:
        raise SystemExit(__doc__)
    map_id, bundle_id, max_speed = names[0], opt['bundle'], float(opt['max_speed'])
    t_start = time.time()
    if opt['yaml']:
        root = build_asset(map_id, opt['yaml'], opt['centerline'], opt['reverse'] == '1', float(opt['smoothing']))
    else:
        root = find_bundle(map_id, opt['root'], bundle_id)
        if root is None:
            raise SystemExit(f'找不到地圖資產 {map_id}/{bundle_id}（找過：{opt["root"] or SEARCH}）。'
                             f'先建資產，或用 yaml= centerline= 讓這支程式建')
    maps_root = stage(map_id, root, bundle_id)
    speeds = sorted(set(SPEEDS) | set(extra))
    a = analyse(map_id, maps_root, bundle_id, max_speed, speeds)
    lines = report(map_id, a)
    print('\n'.join(lines), flush=True)
    rows = []
    if opt['sim'] == '1':
        combos = sim_combos(a, extra)
        print(f'\n閉迴路模擬 {len(combos)} 組（每組 {float(opt["duration"]):.0f} 秒，平行跑）…', flush=True)
        rows = simulate(map_id, maps_root, combos, float(opt['duration']))
        lines.append('')
        lines.append('閉迴路模擬（前車 / 後車上限 / 起點 → 超車次數、碰撞、兩車最近、後車離牆、前車離牆）：')
        for r in rows:
            lines.append(f'  前車 {r["lead"]:.2f} / {r["ego"]:.1f} / s={r["s0"]:.1f}：超車 {r["passes"]} 次，碰撞 {r["collisions"]}，'
                         f'兩車最近 {r["min_pair"]:.2f} m，後車離牆 {r["wall_ego"]:.2f} m，前車離牆 {r["wall_lead"]:.2f} m'
                         + (f'，停車 {r["stops"]}' if r['stops'] else ''))
        print('\n'.join(lines[-len(rows) - 1:]), flush=True)
    problems, follow, notes = judge(a, rows)
    if problems:
        verdict = ('有問題不要跑', ['結論：有問題不要跑 — ' + '；'.join(problems)])
    elif follow:
        verdict = ('只會跟車', [f'結論：只會跟車 — {"；".join(follow)}。跑了也安全（不會硬超），但不會超車。'])
    else:
        adv = a['advice']
        verdict = ('可以上車測', [f'結論：可以上車測 — 前車 cruise_speed 用 {adv["recommend"]:.2f} m/s（不要超過 {adv["lead_max"]:.2f}），'
                                  f'後車 max_speed {max_speed:.1f} m/s。'])
    verdict[1].extend('注意：' + n for n in notes)
    if rows and not problems:
        verdict[1].append('（模擬沒有撞車；實車第一次跑仍然要有人在旁邊按緊急停止）')
    png = os.path.join(OUT, f'mapcheck_{map_id}.png')
    plot(map_id, a, lines, verdict, png)
    print('\n' + '\n'.join(verdict[1]))
    print(f'圖：{png}（總共 {time.time() - t_start:.0f} 秒）')
    return 0 if not problems else 2


if __name__ == '__main__':
    os.environ.setdefault('PYTHONIOENCODING', 'utf-8')
    sys.exit(main(sys.argv[1:]))
