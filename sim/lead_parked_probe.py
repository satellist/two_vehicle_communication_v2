"""前車雷達防撞的確定性檢查：後車不啟用、停在前車固定路線旁邊（斜停、離路線不同距離），
看前車照路線開過去時兩車最近多少、前車有沒有停。

    python lead_parked_probe.py <tag> [corridor=true|false] [jobs=8] [s=2.5,6.0] [gaps=...] [yaws=...]

gap = 後車車身離「前車沿路線開過去掃過的範圍」（直線時 = 前車車身側面）大約幾公尺；
負值 = 擋在路線上。結果寫到 results/_lead_parked_<tag>.json。
"""
import contextlib
import io
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))


def job(args):
    s_e, gap, side, yaw_deg, corridor = args
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        sys.path.insert(0, HERE)
        import twocar
        sc = twocar.Scenario(seed=1, duration=30.0, echo='none', lead_s0=s_e - 2.2, gap0=3.0,
                             t_enable_ego=1e9, lead_args={'cruise_speed': '0.4', 'front_corridor': corridor})
        # 前車實際追的路線（後車匯出的固定路線）
        cl = sc.cfg['lead_centerline'] or sc.cfg['centerline']
        lead_line = twocar.Polyline.from_csv(cl[:-4] + '_overtake.csv')
        cx0, cy0, _ = sc.center.at(s_e)
        sl, _ = lead_line.project(cx0, cy0)
        x, y, th = lead_line.at(sl)
        off = side * (0.135 + gap + 0.135)
        cx, cy = x - off * math.sin(th), y + off * math.cos(th)
        yaw = th + math.radians(yaw_deg)
        e = sc.ego
        e.x, e.y, e.yaw = cx - e.p.center_offset * math.cos(yaw), cy - e.p.center_offset * math.sin(yaw), yaw
        r = sc.run()
        st = [(t, s) for t, s in sc.rec['lead/lead/status'] if s.get('enabled')]
        stops = [round(t, 1) for (t0, a), (t, b) in zip(st, st[1:]) if b['mode'] == 'blocked' and a['mode'] != 'blocked']
        reasons = sorted({s['reason'].split(' ')[0] for _, s in st if s['mode'] == 'blocked'})
    return dict(s=s_e, gap=gap, side=side, yaw=yaw_deg, corridor=corridor, min_pair=r['min_pair_m'],
                collisions=r['collisions'], lead_stops=stops, reasons=reasons, lead_dist=r['lead_dist_m'],
                ego_wall=r['min_wall_m']['ego'])


def main():
    tag = sys.argv[1]
    opt = dict(corridor='true', jobs='8', s='2.5,6.0', gaps='-0.05,0.0,0.03,0.06,0.09,0.12,0.15',
               yaws='0,25,-25', sides='1,-1')
    for a in sys.argv[2:]:
        k, v = a.split('=', 1)
        opt[k] = v
    fl = lambda t: [float(x) for x in t.split(',')]     # noqa: E731
    todo = [(s, g, int(sd), y, opt['corridor']) for s in fl(opt['s']) for sd in fl(opt['sides'])
            for y in fl(opt['yaws']) for g in fl(opt['gaps'])]
    with ProcessPoolExecutor(min(8, int(opt['jobs'])), max_tasks_per_child=1) as pool:
        rows = list(pool.map(job, todo))
    with open(os.path.join(HERE, 'results', f'_lead_parked_{tag}.json'), 'w', encoding='utf-8') as f:
        json.dump(dict(options=opt, rows=rows), f, ensure_ascii=False, indent=1)
    for r in rows:
        print(f"s={r['s']} side={r['side']:+d} yaw={r['yaw']:+.0f} gap={r['gap']:+.2f}: min_pair={r['min_pair']:.3f} "
              f"coll={r['collisions']} stops={r['lead_stops']} {r['reasons']} lead_dist={r['lead_dist']}", flush=True)


if __name__ == '__main__':
    main()
