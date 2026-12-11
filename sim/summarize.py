"""把 results/ 裡的驗證結果整理成 Markdown 表格（貼進說明文件用）。

    python summarize.py            # 讀 results/grid.json、grid_fine.json、batch.json、comm_check.json、stress/
"""
import collections
import glob
import json
import os

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results')


def load(name):
    path = os.path.join(HERE, name)
    return json.load(open(path, encoding='utf-8')) if os.path.exists(path) else None


def grid(name, title):
    data = load(name)
    if not data:
        return
    rows = data['rows']
    cells = collections.defaultdict(list)
    for r in rows:
        cells[(r['lead'], r['ego'])].append(r)
    leads, egos = sorted({r['lead'] for r in rows}), sorted({r['ego'] for r in rows})
    print(f"\n### {title}（{len(rows)} 次，各 {float(data['options'].get('duration', 90)):.0f} 秒）\n")
    print('| 前車車速 ＼ 後車速度上限 | ' + ' | '.join(f'{v:.1f} m/s' for v in egos) + ' |')
    print('| --- |' + ' --- |' * len(egos))
    for vl in leads:
        out = []
        for ve in egos:
            v = cells[(vl, ve)]
            p = [r['passes'] for r in v]
            out.append(('只跟車' if max(p) == 0 else '超車 ' + '/'.join(map(str, p)) + ' 次')
                       + f"（車距 ≥ {min(r['min_pair'] for r in v):.2f}，離牆 ≥ {min(r['wall_ego'] for r in v):.2f}）")
        print(f'| {vl:.2f} m/s | ' + ' | '.join(out) + ' |')
    print(f"\n合計：碰撞 {sum(r['collisions'] for r in rows)} 次，超車 {sum(r['passes'] for r in rows)} 次，"
          f"兩車車身最近 {min(r['min_pair'] for r in rows):.3f} m，後車離牆最近 {min(r['wall_ego'] for r in rows):.3f} m，"
          f"有停車的 {sum(1 for r in rows if r['stops'])} 次。")


def batch():
    data = load('batch.json')
    if not data:
        return
    rows = data.items() if isinstance(data, dict) else [(r.get('name'), r) for r in data]
    print('\n### 故障情境（各 90 秒）\n\n| 情境 | 超車 | 碰撞 | 兩車最近 m | 後車離牆最近 m | 因輸入失效 / 等待而停車（決策次數） |\n| --- | --- | --- | --- | --- | --- |')
    for name, r in rows:
        r = r.get('result', r)
        stops = '、'.join(f'{k}×{v}' for k, v in r['stop_reasons'].items()) or '—'
        print(f"| {name} | {r['passes']} | {len(r['collisions'])} | {r['min_pair_m']:.2f} | {r['min_wall_m']['ego']:.2f} | {stops} |")


def comm():
    data = load('comm_check.json')
    if not data:
        return
    print('\n### 通訊（前車 0.4 / 後車上限 1.4，各 60 秒；「舊」= 直線外插、資料年齡上限 0.12 s）\n')
    print('| 通訊狀況 | 版本 | 後車認為的前車位置誤差 p99（縱向 / 橫向 mm） | 資料年齡 平均 / p99 ms | 沒有前車資料的時間 | 每秒決策數 | 因輸入失效停車（次） | 超車 | 碰撞 |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- | --- |')
    for name, both in data.items():
        for version in ('舊', '新'):
            r = both[version]
            print(f"| {name} | {version} | {r['along_mm']['p99']} / {r['lateral_mm']['p99']} | {r['age_ms']['mean']} / {r['age_ms']['p99']} | "
                  f"{r['no_data_pct']} % | {r['decisions_per_s']} | {sum(r['stops_from_inputs'].values())} | {r['passes']} | {r['collisions']} |")


def stress():
    files = [f for f in glob.glob(os.path.join(HERE, 'stress', '*.json'))]
    if not files:
        return
    rows = [json.load(open(f, encoding='utf-8')) for f in files]
    rows = [r for r in rows if 'summary' in r]
    groups = collections.defaultdict(list)
    for r in rows:
        groups[r['name'].rsplit('_L', 1)[0]].append(r)
    print(f'\n### 壓力場景（{len(rows)} 個，各 90 秒；每種擾動 × 4 組速度：前車 0.3/後車 1.0、0.4/1.4、0.5/1.8、0.6/1.8）\n')
    print('| 擾動 | 超車（四組速度） | 碰撞 | 兩車最近 m | 後車離牆最近 m | 永久停住 |\n| --- | --- | --- | --- | --- | --- |')
    for name, v in groups.items():
        v.sort(key=lambda r: r['name'])
        s = [r['summary'] for r in v]
        print(f"| {name} | {' / '.join(str(x['passes']) for x in s)} | {sum(len(x['collisions']) for x in s)} | "
              f"{min(x['min_pair_m'] for x in s):.2f} | {min(x['min_wall_ego'] for x in s):.3f} | "
              f"{sum(1 for x in s if x.get('permanent_stop'))} |")
    s = [r['summary'] for r in rows]
    print(f"\n合計：碰撞 {sum(len(x['collisions']) for x in s)} 次，兩車最近 {min(x['min_pair_m'] for x in s):.3f} m，"
          f"後車離牆最近 {min(x['min_wall_ego'] for x in s):.3f} m，永久停住 {sum(1 for x in s if x.get('permanent_stop'))} 個。")


if __name__ == '__main__':
    grid('grid.json', '速度網格')
    grid('grid_fine.json', '速度網格（細）')
    batch()
    comm()
    stress()
