"""批次情境（故障注入、不同起點 / 車速 / 亂數種子），每個情境一個行程、平行跑。

    python batch.py [輸出.json] [只跑名稱含這些字的情境 ...]
"""
import contextlib
import io
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

BASE = dict(duration=90.0, echo='none', ego_args={'max_speed': '1.4'})             # 預設：前車 0.3、後車最高 1.4
FAST = dict(lead_args={'cruise_speed': '0.4'}, ego_args={'max_speed': '1.8'})      # 前車 0.4、後車最高 1.8
CASES = {
    '基本（前車 0.30、後車上限 1.4）': dict(lead_s0=6.0),
    '起點 s=1.0、seed 2': dict(lead_s0=1.0, seed=2),
    '起點 s=3.5、seed 3': dict(lead_s0=3.5, seed=3),
    '前車 0.25 m/s': dict(lead_s0=8.0, lead_args={'cruise_speed': '0.25'}),
    '前車 0.50 m/s（太快：預期只跟車）': dict(lead_s0=6.0, lead_args={'cruise_speed': '0.5'}),
    '後車上限只有 1.0（不夠快：預期只跟車）': dict(lead_s0=6.0, ego_args={'max_speed': '1.0'}),
    '掉包 20%': dict(lead_s0=6.0, radio=dict(loss=0.2)),
    '無線電中斷 3 s（超車途中 15.5~18.5 s）': dict(lead_s0=6.0, outages=[(15.5, 18.5)]),
    '前車定位跳動 0.5 m（15~16 s）': dict(lead_s0=6.0, lead_fault=dict(t0=15.0, t1=16.0, kind='jump', dx=0.5, dy=0.0)),
    '前車定位卡住（12~15 s）': dict(lead_s0=6.0, lead_fault=dict(t0=12.0, t1=15.0, kind='stuck')),
    '前車定位凍結（14~17 s）': dict(lead_s0=6.0, lead_fault=dict(t0=14.0, t1=17.0, kind='freeze')),
    '後車定位跳動 0.4 m（15.5~16.5 s，超車途中）': dict(lead_s0=6.0, ego_fault=dict(t0=15.5, t1=16.5, kind='jump', dx=0.0, dy=0.4)),
    # 較快的組合（前車 0.4、後車最高 1.8）加上同樣的擾動
    '快：基本（前車 0.40、後車上限 1.8）': dict(lead_s0=6.0, **FAST),
    '快：起點 s=2.0、seed 4': dict(lead_s0=2.0, seed=4, **FAST),
    '快：掉包 20%': dict(lead_s0=6.0, radio=dict(loss=0.2), **FAST),
    '快：無線電中斷 3 s（13~16 s）': dict(lead_s0=6.0, outages=[(13.0, 16.0)], **FAST),
    '快：無線電中斷 0.4 s × 3（超車途中）': dict(lead_s0=6.0, outages=[(14.0, 14.4), (15.2, 15.6), (37.5, 37.9)], **FAST),
    '快：前車定位跳動 0.5 m（14~15 s）': dict(lead_s0=6.0, lead_fault=dict(t0=14.0, t1=15.0, kind='jump', dx=0.5, dy=0.0), **FAST),
    '快：前車定位卡住（13~16 s）': dict(lead_s0=6.0, lead_fault=dict(t0=13.0, t1=16.0, kind='stuck'), **FAST),
    '快：後車定位跳動 0.4 m（14.5~15.5 s）': dict(lead_s0=6.0, ego_fault=dict(t0=14.5, t1=15.5, kind='jump', dx=0.0, dy=0.4), **FAST),
}
KEYS = ('passes', 'pass_times', 'collisions', 'min_pair_m', 'min_wall_m', 'modes', 'stop_reasons',
        'lead_modes', 'distrust', 'notes')


def one(item):
    name, kw = item
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        import twocar
        sc = twocar.Scenario(**dict(BASE, **kw))
        r = sc.run()
        dec = [d for _, d in sc.rec['ego/overtake/decision']]
    r['distrust'] = sorted({d.get('distrust', '') for d in dec} - {''})
    r['notes'] = sorted({str(d.get('note') or '') for d in dec} - {''})
    return name, r


if __name__ == '__main__':
    only = sys.argv[2:]
    todo = [(n, kw) for n, kw in CASES.items() if not only or any(o in n for o in only)]
    # 環境變數 BATCH_REPEAT=N：每個情境用 N 組不同的雜訊種子各跑一次（名稱後面加 #2、#3 …）
    repeat = int(os.environ.get('BATCH_REPEAT', '1'))
    todo = [(n if k == 0 else f'{n} #{k + 1}', dict(kw, seed=kw.get('seed', 1) + 10 * k))
            for n, kw in todo for k in range(repeat)]
    with ProcessPoolExecutor(min(int(os.environ.get('BATCH_JOBS', '10')), len(todo)), max_tasks_per_child=1) as pool:   # 模擬器有全域狀態：每個行程只跑一次
        out = dict(pool.map(one, todo))
    for name, r in out.items():
        print(name, '→', json.dumps({k: r[k] for k in KEYS}, ensure_ascii=False), flush=True)
    if len(sys.argv) > 1:
        with open(sys.argv[1], 'w', encoding='utf-8') as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
    hit = [n for n, r in out.items() if r['collisions']]
    print(f'{len(out)} 個情境：有碰撞的 {len(hit)} 個 {hit}；兩車最近 {min(r["min_pair_m"] for r in out.values()):.3f} m；'
          f'後車離牆最近 {min(r["min_wall_m"]["ego"] for r in out.values()):.3f} m')
