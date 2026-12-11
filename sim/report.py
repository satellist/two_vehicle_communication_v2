"""把 grid.py 的結果畫成一張表：前車車速 × 後車速度上限 → 超車次數、最近距離。

    python report.py [results/grid.json] [results/grid.png]
"""
import collections
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt          # noqa: E402
import numpy as np                       # noqa: E402
from matplotlib import font_manager      # noqa: E402
from matplotlib.colors import LinearSegmentedColormap   # noqa: E402

for name in ('Microsoft JhengHei', 'Noto Sans CJK TC', 'PingFang TC', 'Noto Sans TC'):
    if any(f.name == name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.sans-serif'] = [name]
        break
HERE = os.path.dirname(os.path.abspath(__file__))
INK, MUTED = '#191919', '#666666'
RAMP = LinearSegmentedColormap.from_list('blue', ['#cce3fd', '#84b9f3', '#338ced', '#1757ac'])   # 單一色相，淺 → 深


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'results', 'grid.json')
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(src)[0] + '.png'
    data = json.load(open(src, encoding='utf-8'))
    rows = data['rows']
    cells = collections.defaultdict(list)
    for r in rows:
        cells[(r['lead'], r['ego'])].append(r)
    leads, egos = sorted({r['lead'] for r in rows}), sorted({r['ego'] for r in rows})
    duration = float(data['options'].get('duration', 90))
    runs = len(next(iter(cells.values())))
    top = max(1.0, max(np.mean([r['passes'] for r in v]) for v in cells.values()))

    fig, ax = plt.subplots(figsize=(1.9 + 2.3 * len(egos), 1.9 + 0.92 * len(leads)))
    for i, vl in enumerate(leads):
        for j, ve in enumerate(egos):
            v = cells[(vl, ve)]
            mean = float(np.mean([r['passes'] for r in v]))
            hit = sum(r['collisions'] for r in v)
            face = '#f3f3f3' if mean == 0 else RAMP(0.15 + 0.85 * mean / top)
            ax.add_patch(plt.Rectangle((j + 0.03, i + 0.04), 0.94, 0.92, color=face, lw=0))
            ink = '#ffffff' if mean / top > 0.55 else INK
            head = '只跟車（不超）' if mean == 0 else f'超車 {mean:.1f} 次'
            ax.text(j + 0.5, i + 0.36, head, ha='center', va='center', fontsize=12, color=ink,
                    fontweight='bold' if mean else 'normal')
            ax.text(j + 0.5, i + 0.70, f"車距最小 {min(r['min_pair'] for r in v):.2f} m　離牆最小 {min(r['wall_ego'] for r in v):.2f} m"
                    + (f'\n碰撞 {hit} 次' if hit else ''), ha='center', va='center', fontsize=8.5, color=ink)
    ax.set_xlim(0, len(egos))
    ax.set_ylim(len(leads), 0)
    ax.set_xticks(np.arange(len(egos)) + 0.5, [f'{v:.1f} m/s' for v in egos], color=INK, fontsize=10)
    ax.set_yticks(np.arange(len(leads)) + 0.5, [f'{v:.1f} m/s' for v in leads], color=INK, fontsize=10)
    ax.xaxis.tick_top()
    ax.xaxis.set_label_position('top')
    ax.set_xlabel('後車的速度上限（max_speed）', color=MUTED, fontsize=10, labelpad=8)
    ax.set_ylabel('前車車速（等速、不讓路）', color=MUTED, fontsize=10)
    ax.tick_params(length=0)
    for spine in ax.spines.values():
        spine.set_visible(False)
    hits = sum(r['collisions'] for r in rows)
    fig.suptitle(f'各速度組合 {duration:.0f} 秒內的平均超車次數（閉迴路模擬，每格 {runs} 組起點，共 {len(rows)} 次）',
                 x=0.02, ha='left', fontsize=12, color=INK)
    fig.text(0.02, 0.012, f'全部 {len(rows)} 次模擬：碰撞 {hits} 次；兩車車身最近 {min(r["min_pair"] for r in rows):.2f} m；'
             f'後車車身離牆最近 {min(r["wall_ego"] for r in rows):.2f} m。「只跟車」= 策略判斷超不過，沒有硬超。模擬結果，未經實車驗證。',
             fontsize=8.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.035, 1, 0.95))
    fig.savefig(out, dpi=120)
    print('saved', out)


if __name__ == '__main__':
    main()
