"""雙車通訊會不會拖累決策：量「後車以為前車在哪裡」的誤差、資料年齡、缺資料的比例、因通訊而停車的次數。

    python comm_check.py [輸出.json]          全部情境（各一個行程，平行跑）

每個情境跑兩次：新版（等轉率外插、資料年齡上限 0.15 s、丟棄重複 / 亂序封包）和
舊版的輸入處理（直線外插、上限 0.12 s），其餘程式相同。
量誤差時把前車的定位雜訊關掉，剩下的誤差就只來自通訊（延遲、掉包、外插）。
"""
import contextlib
import io
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor

SPEED = dict(lead_args={'cruise_speed': '0.4', 'max_speed': '0.6'}, ego_args={'max_speed': '1.4'})
CASES = {
    '正常（掉包 2%、延遲 2~6 ms）': dict(),
    '掉包 20%': dict(radio=dict(loss=0.2)),
    '掉包 40%': dict(radio=dict(loss=0.4)),
    '延遲固定多 50 ms': dict(radio=dict(loss=0.02, air_delay=(0.052, 0.056))),
    '延遲 2~80 ms 亂跳（會亂序）+ 掉包 5%': dict(radio=dict(loss=0.05, air_delay=(0.002, 0.080))),
    '短暫中斷 0.3 s × 6': dict(outages=[(12.0, 12.3), (14.5, 14.8), (16.0, 16.3), (30.0, 30.3), (36.5, 36.8), (38.0, 38.3)]),
}
T0 = 8.0


def stats(values):
    a = [abs(v) for v in values]
    if not a:
        return None
    a.sort()
    return dict(p50=round(1000 * a[len(a) // 2], 1), p99=round(1000 * a[int(0.99 * (len(a) - 1))], 1),
                max=round(1000 * a[-1], 1))


def one(job):
    name, kw, legacy = job
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        import twocar
        from simros import SIM
        cfg = dict(duration=60.0, lead_s0=6.0, echo='none',
                   lead_car={'loc_noise_xy': 0.0, 'loc_drift_xy': 0.0, 'loc_noise_yaw': 0.0}, **SPEED)
        cfg.update(kw)
        if legacy:
            cfg['ego_args'] = dict(cfg['ego_args'], opponent_max_age='0.12')

        def straight(module):        # 舊版：等速直線外插（車頭方向也用舊的）
            module.extrapolate_turn = lambda x, y, yaw, v, w, dt: (*module.extrapolate(x, y, yaw, v, dt), yaw)

        class Scenario(twocar.Scenario):
            def launch(self):
                if legacy:
                    self.ego_code.patches['car_overtake.inputs_node'] = straight
                super().launch()
        sc = Scenario(**cfg)
        belief, ages = [], []

        def on_opponent(m):          # 後車決策實際用的前車位置 vs 模擬裡前車真正的位置
            cx, cy = sc.lead.center()
            ex, ey = m.pose.pose.position.x - cx, m.pose.pose.position.y - cy
            c, s = math.cos(sc.lead.yaw), math.sin(sc.lead.yaw)
            belief.append((SIM.t + SIM.offset, ex * c + ey * s, -ex * s + ey * c, sc.lead.v))

        def on_json(m):
            d = json.loads(m.data)
            if d.get('pose_valid'):
                ages.append(d.get('age_ms', 0.0) / 1000.0)
        sc.dom_ego.taps['/overtaking/input/opponent_odom'].append(on_opponent)
        sc.dom_ego.taps['/v2v/opponent'].append(on_json)
        r = sc.run()
    rows = [b for b in belief if b[0] > T0]
    moving = [b for b in rows if b[3] > 0.15]
    times = [b[0] for b in rows]
    gaps = [b - a for a, b in zip(times, times[1:])]
    span = max(1e-6, times[-1] - times[0]) if len(times) > 1 else 1.0
    dec = [t for t, _ in sc.rec['ego/overtake/decision'] if t > T0]
    period = sorted(b - a for a, b in zip(dec, dec[1:]))
    link = [d for _, d in sc.rec['ego/v2v/link']]
    comm_stops = {k: v for k, v in r['stop_reasons'].items() if k not in ('follow_wait', 'pass_wait', 'yield')}
    return name, ('舊' if legacy else '新'), dict(
        along_mm=stats([b[1] for b in moving]), lateral_mm=stats([b[2] for b in moving]),
        age_ms=dict(mean=round(1000 * sum(ages) / max(1, len(ages)), 1),
                    p99=round(1000 * sorted(ages)[int(0.99 * (len(ages) - 1))], 1)) if ages else None,
        no_data_pct=round(100 * sum(max(0.0, g - 0.02) for g in gaps) / span, 2),
        longest_gap_ms=round(1000 * max(gaps), 0) if gaps else None,
        decisions_per_s=round(len(dec) / max(1e-6, dec[-1] - dec[0]), 2) if len(dec) > 1 else 0.0,
        decision_period_ms=dict(p50=round(1000 * period[len(period) // 2]), p99=round(1000 * period[int(0.99 * (len(period) - 1))]))
        if period else None,
        compute_ms=r.get('compute_wall_ms'), stale_drop=link[-1].get('stale_drop') if link else None,
        stops_from_inputs=comm_stops, strategy_stops={k: v for k, v in r['stop_reasons'].items() if k not in comm_stops},
        passes=r['passes'], collisions=len(r['collisions']), min_pair_m=r['min_pair_m'], min_wall_ego_m=r['min_wall_m']['ego'])


if __name__ == '__main__':
    jobs = [(n, kw, legacy) for n, kw in CASES.items() for legacy in (False, True)]
    with ProcessPoolExecutor(min(12, len(jobs)), max_tasks_per_child=1) as pool:
        results = list(pool.map(one, jobs))
    out = {}
    for name, version, row in results:
        out.setdefault(name, {})[version] = row
    print('情境 | 版本 | 前車位置誤差 縱向/橫向 p99 mm | 資料年齡 平均/p99 ms | 沒有前車資料的時間 % | 每秒決策數 | 因輸入失效停車 | 超車 | 碰撞 | 最小車距')
    for name, both in out.items():
        for version in ('舊', '新'):
            r = both[version]
            print(f"{name} | {version} | {r['along_mm'] and r['along_mm']['p99']} / {r['lateral_mm'] and r['lateral_mm']['p99']} | "
                  f"{r['age_ms'] and r['age_ms']['mean']} / {r['age_ms'] and r['age_ms']['p99']} | {r['no_data_pct']} | "
                  f"{r['decisions_per_s']} | {sum(r['stops_from_inputs'].values())} | {r['passes']} | {r['collisions']} | {r['min_pair_m']}")
    if len(sys.argv) > 1:
        with open(sys.argv[1], 'w', encoding='utf-8') as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
