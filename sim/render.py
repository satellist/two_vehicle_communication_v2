"""跑一次雙車模擬，把結果存到 sim/results/：數據 JSON、決策時間軸、軌跡圖 PNG、動畫 GIF。

    python render.py [名稱] [key=value ...]        例：python render.py overtake duration=75
"""
import ast
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                       # noqa: E402
from matplotlib import font_manager      # noqa: E402
from matplotlib.patches import Polygon   # noqa: E402
from PIL import Image                    # noqa: E402

import twocar                            # noqa: E402
from probe import lane_timeline          # noqa: E402
from world import rect_corners           # noqa: E402

for name in ('Microsoft JhengHei', 'Noto Sans CJK TC', 'PingFang TC', 'Noto Sans TC'):
    if any(f.name == name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.sans-serif'] = [name]
        break
plt.rcParams['axes.unicode_minus'] = False

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')
LEAD, EGO, PASS = '#f47230', '#257de0', '#00b894'      # 前車、後車、後車超車中
INK, MUTED, GRID = '#191919', '#666666', '#e7e7e7'
MODE_ZH = {'cruise': '巡航', 'follow': '跟車', 'pass': '超車', 'return': '回參考線', 'follow_wait': '等前車',
           'pass_wait': '超車暫停', 'yield': '停車'}


def body(car, row):
    x, y, yaw = row[:3]
    o = car.p.center_offset
    return np.array(rect_corners(x + o * np.cos(yaw), y + o * np.sin(yaw), yaw, car.p.length, car.p.width))


def setup(ax, sc, bounds):
    m = sc.world.map
    ax.imshow(m.img, cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=[m.ox, m.ox + m.w * m.res, m.oy, m.oy + m.h * m.res])
    ax.set_xlim(bounds[0], bounds[1])
    ax.set_ylim(bounds[2], bounds[3])
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])


def main():
    args = sys.argv[1:]
    name = args.pop(0) if args and '=' not in args[0] else 'overtake'
    kw = dict(lead_s0=6.0, duration=75.0, echo='error')
    for a in args:
        k, v = a.split('=', 1)
        try:
            kw[k] = ast.literal_eval(v)
        except Exception:
            kw[k] = v
    if 'map' in kw:                          # map=<map_id>（maps_root=… 可以指定資產根目錄）
        kw['map_id'] = kw.pop('map')
    if kw.get('maps_root'):
        kw['maps_root'] = os.path.abspath(kw['maps_root'])
    sc = twocar.Scenario(**kw)
    result = sc.run()
    os.makedirs(OUT, exist_ok=True)
    trace = sc.world.trace
    decisions = sc.rec['ego/overtake/decision']
    rows = lane_timeline(sc, limit=400)
    with open(os.path.join(OUT, name + '.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(scenario={k: v for k, v in kw.items()}, result=result, timeline=rows), f,
                  ensure_ascii=False, indent=1)
    with open(os.path.join(OUT, name + '_timeline.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(rows) + '\n' + json.dumps(result, ensure_ascii=False) + '\n')

    t = np.array([r['t'] for r in trace])
    lead = np.array([r['lead'] for r in trace])
    ego = np.array([r['ego'] for r in trace])
    pair = np.array([r.get('pair', np.nan) for r in trace])
    cl, ce = sc.lead.p.center_offset, sc.ego.p.center_offset
    lead_c = lead[:, :2] + cl * np.column_stack((np.cos(lead[:, 2]), np.sin(lead[:, 2])))
    ego_c = ego[:, :2] + ce * np.column_stack((np.cos(ego[:, 2]), np.sin(ego[:, 2])))
    pts = np.vstack((lead_c, ego_c))
    pad = 0.9
    bounds = (pts[:, 0].min() - pad, pts[:, 0].max() + pad, pts[:, 1].min() - pad, pts[:, 1].max() + pad)
    dec_t = np.array([d[0] for d in decisions]) if decisions else np.array([0.0])

    def mode_at(time):
        if not decisions:
            return ''
        return decisions[max(0, int(np.searchsorted(dec_t, time, side='right')) - 1)][1]['mode']

    v_lead = float(sc.cfg['lead_args'].get('cruise_speed', 0.3))
    v_max = float(sc.cfg['ego_args'].get('max_speed', 1.0))
    title = (f"前車等速 {v_lead:.2f} m/s 不讓路、後車上限 {v_max:.1f} m/s（模擬 {t[-1]:.0f} 秒）：\n"
             f"超車 {result['passes']} 次，碰撞 {len(result['collisions'])} 次，兩車最近 {result['min_pair_m']:.2f} m，"
             f"後車離牆最近 {result['min_wall_m']['ego']:.2f} m")

    # 前車的固定路線、後車的超車道（畫在地圖上當底）
    import lane_probe
    from car_overtake.strategy import LaneSelector
    lanes = lane_probe.load(sc.cfg['overtake_map_id'], maps_root=sc.cfg['maps_root'])[0]
    sel = LaneSelector(lanes, 1.0, pair_clearance=float(sc.cfg['ego_args'].get('pair_clearance', 0.12)),
                       lead_bay=float(sc.cfg['ego_args'].get('lead_bay', 0.25)))
    side = 1 if sel.zones[1] else -1
    q = np.r_[lanes.s, lanes.s[0]]
    ref, tan = lanes.sample(q)[:2]
    normal = np.column_stack((-tan[:, 1], tan[:, 0]))
    line_xy = ref + lanes._at(sel.line, q)[:, None] * normal
    lane_d = lanes.lane(side, sel.pass_lane(side, 0.0), q)
    lane_xy = np.where((np.abs(lane_d) > 0.03)[:, None], ref + lane_d[:, None] * normal, np.nan)

    def guides(ax):
        ax.plot(line_xy[:, 0], line_xy[:, 1], color=LEAD, lw=1.0, ls=(0, (4, 3)), alpha=0.75)
        ax.plot(lane_xy[:, 0], lane_xy[:, 1], color=EGO, lw=1.0, ls=(0, (4, 3)), alpha=0.75)

    # ---- 軌跡圖 ----
    fig = plt.figure(figsize=(15, 7.4))
    grid = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], hspace=0.28)
    ax = fig.add_subplot(grid[:, 0])
    setup(ax, sc, bounds)
    ax.plot(lead_c[:, 0], lead_c[:, 1], color=LEAD, lw=1.8, label='前車（等速、固定路線）')
    passing = np.array([mode_at(x) in ('pass', 'return') for x in t])
    ax.plot(ego_c[:, 0], ego_c[:, 1], color=EGO, lw=1.0, alpha=0.55, label='後車：巡航 / 跟車')
    seg = np.where(passing, ego_c[:, 0], np.nan), np.where(passing, ego_c[:, 1], np.nan)
    ax.plot(seg[0], seg[1], color=PASS, lw=2.4, label='後車：超車 / 回參考線')
    if result['pass_times']:                       # 並排最近的那一刻畫出兩台車
        k = int(np.nanargmin(np.where(t < result['pass_times'][0], pair, np.nan)))
        ax.add_patch(Polygon(body(sc.lead, lead[k]), color=LEAD, alpha=0.95))
        ax.add_patch(Polygon(body(sc.ego, ego[k]), color=EGO, alpha=0.95))
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.01), ncol=3, fontsize=9, frameon=False)
    ax.set_title(title, fontsize=11, loc='left', color=INK)

    def style(axis, ylabel, text):
        axis.set_title(text, fontsize=10, loc='left', color=INK)
        axis.set_ylabel(ylabel, color=MUTED, fontsize=9)
        axis.grid(color=GRID, lw=0.8)
        axis.tick_params(colors=MUTED, labelsize=9)
        for name in ('top', 'right'):
            axis.spines[name].set_visible(False)
        for name in ('left', 'bottom'):
            axis.spines[name].set_color('#c2c2c2')
        for pt in result['pass_times']:
            axis.axvline(pt, color=PASS, ls=(0, (4, 3)), lw=1.2)

    ax2 = fig.add_subplot(grid[0, 1])
    P = np.array(sc.progress)
    ax2.plot(P[:, 0], P[:, 3] - P[:, 1], color=EGO, lw=2)
    ax2.axhline(0, color='#c2c2c2', lw=1)
    style(ax2, '公尺', '後車領先前車幾公尺（沿賽道；負 = 在後面）　綠色虛線 = 完成一次超車')
    ax3 = fig.add_subplot(grid[1, 1], sharex=ax2)
    near = np.minimum(pair, 1.0)
    ax3.plot(t, near, color=LEAD, lw=2, label='兩車車身之間')
    ax3.plot(t, np.minimum(ego[:, 5], 1.0), color=EGO, lw=2, label='後車車身到牆')
    ax3.set_ylim(0, 1.0)
    ax3.set_xlabel('時間（秒）', color=MUTED, fontsize=9)
    style(ax3, '公尺', '最近距離（超過 1 m 的部分不畫）')
    ax3.legend(loc='upper right', fontsize=9, frameon=False, ncol=2)
    fig.savefig(os.path.join(OUT, name + '.png'), dpi=110, bbox_inches='tight')
    plt.close(fig)

    # ---- 動畫：一次完整的超車（開始跟車 → 拉出 → 並排 → 超過 → 回參考線）----
    modes = [mode_at(x) for x in t]
    starts = [k for k in range(1, len(t)) if modes[k] == 'pass' and modes[k - 1] != 'pass']
    done = [pt for pt in result['pass_times']]
    pick = int(kw.get('show_pass', 1)) - 1                  # show_pass=2：畫第二次超車
    if done:
        pick = min(max(pick, 0), len(done) - 1)
        begin = max([t[k] for k in starts if t[k] < done[pick]] or [done[pick] - 6.0])
        t0, t1 = max(0.0, begin - 5.0), min(t[-1], done[pick] + 2.5)
    else:
        t0, t1 = 0.0, min(t[-1], 30.0)
    fig, ax = plt.subplots(figsize=(7.2, 7.6), dpi=80)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.86, bottom=0.02)
    frames = []
    step = max(1, int(round(0.1 / max(1e-6, float(np.median(np.diff(t)))))))
    for k in range(0, len(t), step):
        if not t0 <= t[k] <= t1:
            continue
        ax.clear()
        setup(ax, sc, bounds)
        guides(ax)
        j = max(0, k - 60)
        ax.plot(lead_c[j:k + 1, 0], lead_c[j:k + 1, 1], color=LEAD, lw=1.6)
        ax.plot(ego_c[j:k + 1, 0], ego_c[j:k + 1, 1], color=PASS if modes[k] in ('pass', 'return') else EGO, lw=1.6)
        ax.add_patch(Polygon(body(sc.lead, lead[k]), color=LEAD))
        ax.add_patch(Polygon(body(sc.ego, ego[k]), color=EGO))
        ax.set_title(f'前車（橘）等速 {v_lead:.2f} m/s 不讓路　後車（藍）上限 {v_max:.1f} m/s　　t = {t[k]:5.1f} s\n'
                     f'後車：{MODE_ZH.get(modes[k], modes[k])}　車速 {ego[k, 3]:.2f} m/s　'
                     f'兩車之間 {min(pair[k], 9.99):.2f} m　離牆 {ego[k, 5]:.2f} m\n'
                     f'虛線：橘 = 前車的固定路線，藍 = 後車的超車道', fontsize=10.5, loc='left', color=INK)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()).convert(
            'P', palette=Image.ADAPTIVE, colors=64))
    plt.close(fig)
    if frames:
        frames[0].save(os.path.join(OUT, name + '.gif'), save_all=True, append_images=frames[1:] + [frames[-1]] * 12,
                       duration=100, loop=0, optimize=True)
    print(json.dumps(result, ensure_ascii=False))
    print('saved to', OUT, 'frames', len(frames))


if __name__ == '__main__':
    main()
