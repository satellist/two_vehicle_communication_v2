"""壓力測試：前車固定路線等速、不讓路；後車自己判斷超車。每次只跑一個場景（模擬器有全域狀態）。

    python stress.py list                 列出所有場景（編號 名稱）
    python stress.py run <名稱|編號> ...  跑一個（或幾個，依序）場景，結果寫到 results/stress/<名稱>.json
    python stress.py summary              把 results/stress/*.json 彙整成 results/stress/summary.md
    python stress.py show <名稱>          印出某個結果的決策時間軸（事件前後）

不修改任何被測程式：前車速度中途改變是送 /lead/config（GUI 用的同一個話題）；
前車突然停車是停掉 /lead/enable（GUI 的「啟用」按鈕）；通訊中斷 / 定位卡住是在世界模型裡注入。
"""
import collections
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'results', 'stress')
STRATEGY = os.path.join(os.path.dirname(HERE), 'yahboom_20261210', '20261210_car', 'f1tenth-main', 'src',
                        'car_overtake', 'car_overtake', 'strategy.py')
DUR = 90.0
LEAD_GAIN, EGO_GAIN = 4614.0, 4532.8


# ====================================================================================
# 場景
# ====================================================================================
def speeds(vl, ve):
    return dict(lead_args={'cruise_speed': f'{vl}', 'max_speed': f'{max(0.6, vl)}'},
                ego_args={'max_speed': f'{ve}'})


def build_cases():
    cases = collections.OrderedDict()
    # a. 速度格點
    for vl in (0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
        for ve in (1.0, 1.4, 1.8):
            cases[f'grid_L{vl}_E{ve}'] = dict(kw=speeds(vl, ve))
    # b. 可行組合的擾動
    feasible = [(0.3, 1.0), (0.4, 1.4), (0.5, 1.8), (0.6, 1.8)]
    for vl, ve in feasible:
        tag = f'L{vl}_E{ve}'
        base = speeds(vl, ve)

        def add(name, trig=None, post=None, **kw):
            d = dict(base)
            for k, v in kw.items():
                if k in ('lead_args', 'ego_args'):
                    d[k] = dict(base[k], **v)
                else:
                    d[k] = v
            cases[f'{name}_{tag}'] = dict(kw=d, trig=trig or [], post=post or {})

        # 起點 / 亂數種子
        add('seed2_s5_g1.2', seed=2, lead_s0=5.0, gap0=1.2)
        add('seed3_s7.5_g2.5', seed=3, lead_s0=7.5, gap0=2.5)
        add('seed4_s0.5_g1.6', seed=4, lead_s0=0.5, gap0=1.6)
        # 定位雜訊 / 偏差
        add('locnoise_lead', lead_car=dict(loc_noise_xy=0.02, loc_drift_xy=0.05, loc_noise_yaw=math.radians(1.0)))
        add('locnoise_ego', ego_car=dict(loc_noise_xy=0.02, loc_drift_xy=0.05, loc_noise_yaw=math.radians(1.0)))
        add('locbias_lead', lead_car=dict(loc_forward_bias=0.08, loc_lateral_bias=0.06))
        add('locbias_ego', ego_car=dict(loc_forward_bias=0.08, loc_lateral_bias=0.06))
        # 後車舵機 / 馬達反應慢
        add('slowservo_ego', ego_car=dict(servo_tau=0.15, servo_rate=3.0, servo_dead=0.06))
        add('slowmotor_ego', ego_car=dict(motor_tau=0.25, accel=1.0, decel=2.0))
        # 速度換算不準（實際比指令快 / 慢）
        add('egofast8', ego_car=dict(erpm_per_mps=EGO_GAIN / 1.08))
        add('egoslow8', ego_car=dict(erpm_per_mps=EGO_GAIN * 1.08))
        # （twocar 建前車時已經固定傳 erpm_per_mps=4614，不能再用 lead_car 覆寫：建好後改物理參數）
        add('leadfast10', post={'lead': dict(erpm_per_mps=LEAD_GAIN / 1.10)})
        add('leadslow10', post={'lead': dict(erpm_per_mps=LEAD_GAIN * 1.10)})
        # 前車速度中途改變（超車開始 1 秒後；/lead/config）
        add('leadspeedup_inpass', lead_args={'max_speed': f'{max(0.6, vl + 0.3)}'},
            trig=[dict(when='pass', delay=1.0, act='config', data={'cruise_speed': round(vl + 0.2, 2)})])
        add('leadslowdown_inpass', trig=[dict(when='pass', delay=1.0, act='config',
                                              data={'cruise_speed': round(max(0.1, vl - 0.2), 2)})])
        add('leadspeedup_t30', lead_args={'max_speed': f'{max(0.6, vl + 0.3)}'},
            trig=[dict(when='time', t=30.0, act='config', data={'cruise_speed': round(vl + 0.3, 2)})])
        # 通訊
        add('radioloss25', radio=dict(loss=0.25))
        add('outage2.5_inpass', trig=[dict(when='pass', delay=0.5, act='outage', dur=2.5)])
        add('outage3_alongside', trig=[dict(when='alongside', delay=0.0, act='outage', dur=3.0)])
        # 前車突然停車
        add('leadstop_approach', trig=[dict(when='follow', delay=0.5, act='stop', dur=6.0)])
        add('leadstop_alongside', trig=[dict(when='alongside', delay=0.0, act='stop', dur=6.0)])
        add('leadstop_perm_inpass', trig=[dict(when='pass', delay=0.8, act='stop', dur=1e9)])
        add('leadstuck_alongside', trig=[dict(when='alongside', delay=0.0, act='stuck', dur=3.0)])
    for c in cases.values():
        c.setdefault('trig', [])
        c['kw'] = dict(dict(duration=DUR, echo='error'), **c['kw'])
    return cases


CASES = build_cases()


# ====================================================================================
# 執行一個場景
# ====================================================================================
ENABLE_OFF = collections.defaultdict(list)     # 話題 -> [(t0, t1)]：這段時間 GUI 的「啟用」不送


def patch_enable(W, SIM):
    def enable(self, domain, topic, period, t_start, t_end=float('inf')):
        def fire():
            if t_start <= SIM.t < t_end and not any(a <= SIM.t < b for a, b in ENABLE_OFF[topic]):
                SIM.publish(domain, topic, W.M('std_msgs/Bool')(data=True))
        SIM.every(period, fire, domain=domain)
    W.World.enable = enable


def install_triggers(sc, trigs, SIM, W):
    """依後車的決策（或時間）觸發擾動。每個觸發只發生一次。"""
    fired = []
    rec = sc.rec['ego/overtake/decision']
    state = [dict(done=False, t_hit=None) for _ in trigs]

    def act(tr):
        now = SIM.t
        kind = tr['act']
        if kind == 'config':
            SIM.publish(sc.dom_lead, '/lead/config', W.M('std_msgs/String')(data=json.dumps(tr['data'])))
        elif kind == 'outage':
            sc.world.radio.outages.append((now, now + tr['dur']))
        elif kind == 'stop':
            ENABLE_OFF['/lead/enable'].append((now, now + tr['dur']))
            SIM.publish(sc.dom_lead, '/lead/enable', W.M('std_msgs/Bool')(data=False))
        elif kind == 'stuck':
            sc.lead.loc_fault = dict(t0=now, t1=now + tr['dur'], kind='stuck')
        fired.append(dict(tr, t_fired=round(now, 2)))

    def check():
        last = rec[-1][1] if rec else None
        for tr, st in zip(trigs, state):
            if st['done']:
                continue
            if st['t_hit'] is None:
                w = tr['when']
                hit = False
                if w == 'time':
                    hit = SIM.t >= tr['t']
                elif last is not None and SIM.t > 8.0:
                    mode, gap = last.get('mode'), last.get('gap', 99)
                    if w == 'pass':
                        hit = mode == 'pass'
                    elif w == 'alongside':
                        hit = mode == 'pass' and abs(gap) < 0.25
                    elif w == 'follow':
                        hit = mode == 'follow' and 0 < gap < 1.6
                if hit:
                    st['t_hit'] = SIM.t
            if st['t_hit'] is not None and SIM.t >= st['t_hit'] + tr.get('delay', 0.0):
                st['done'] = True
                act(tr)
    SIM.every(0.05, check)
    return fired


def runs(mask, t):
    """mask 為真的連續區段 [(t0, t1)]。"""
    out, start = [], None
    for m, tt in zip(mask, t):
        if m and start is None:
            start = tt
        if not m and start is not None:
            out.append((start, tt))
            start = None
    if start is not None:
        out.append((start, t[-1]))
    return out


def run_case(name):
    case = CASES[name]
    os.environ.setdefault('PYTHONIOENCODING', 'utf-8')
    sys.path.insert(0, HERE)
    import twocar
    import world as W
    from simros import SIM
    import probe
    patch_enable(W, SIM)
    mtime = os.path.getmtime(STRATEGY)
    t_wall = time.time()
    sc = twocar.Scenario(**case['kw'])
    for car, attrs in case.get('post', {}).items():
        for k, v in attrs.items():
            setattr(getattr(sc, car).p, k, v)
    fired = install_triggers(sc, case['trig'], SIM, W)
    r = sc.run()
    wall = time.time() - t_wall

    # ---- 摘要 ----
    tr = sc.world.trace
    t = np.array([row['t'] for row in tr])
    ev = np.array([row['ego'][3] for row in tr])
    lv = np.array([row['lead'][3] for row in tr])
    pair = np.array([row.get('pair', np.inf) for row in tr])
    ew = np.array([row['ego'][5] for row in tr])
    lw = np.array([row['lead'][5] for row in tr])
    t_go = case['kw'].get('t_enable_ego', 4.0) + 2.0
    stopped = runs((np.abs(ev) < 0.02) & (t > t_go), t)
    longest = max((b - a for a, b in stopped), default=0.0)
    final_stop = stopped[-1] if stopped and stopped[-1][1] >= t[-1] - 1e-6 else None
    perm = bool(final_stop and final_stop[1] - final_stop[0] >= 10.0)
    dec = sc.rec['ego/overtake/decision']
    notes, prev = collections.Counter(), ''
    for _, d in dec:
        n = str(d.get('note') or '')
        if n and n != prev:
            notes[n.split(':')[0] + (':' + n.split(':')[1] if ':' in n else '')] += 1
        prev = n
    distrust = collections.Counter()
    prev = ''
    for _, d in dec:
        n = str(d.get('distrust') or '')
        if n and n != prev:
            distrust[n] += 1
        prev = n
    modes_seq = collections.Counter(d.get('mode') for _, d in dec)
    pass_starts = sum(1 for (_, a), (_, b) in zip(dec, dec[1:]) if a.get('mode') != 'pass' and b.get('mode') == 'pass'
                      and a.get('mode') not in ('pass_wait',))
    # 事件：碰撞 / 太近
    events = []
    for k, row in enumerate(tr):
        why = []
        if row.get('pair', np.inf) < 0.15:
            why.append(f"pair={row['pair']:.3f}")
        for car in ('ego', 'lead'):
            if row[car][5] < 0.05 and row['t'] > 1.0:
                why.append(f"{car}_wall={row[car][5]:.3f}")
        if why:
            events.append((row['t'], why))
    # 合併成區段（相鄰 0.5 s 內算同一個）
    episodes = []
    for tt, why in events:
        if episodes and tt - episodes[-1]['t1'] <= 0.5:
            e = episodes[-1]
            e['t1'] = tt
            e['why'] = sorted(set(e['why']) | {w.split('=')[0] for w in why})
        else:
            episodes.append(dict(t0=tt, t1=tt, why=sorted({w.split('=')[0] for w in why})))
    L = sc.center.L
    for e in episodes:
        k0 = int(np.searchsorted(t, e['t0']))
        k1 = int(np.searchsorted(t, e['t1'])) + 1
        seg = slice(k0, k1)
        e['min_pair'] = round(float(pair[seg].min()), 3)
        e['min_ego_wall'] = round(float(ew[seg].min()), 3)
        e['min_lead_wall'] = round(float(lw[seg].min()), 3)
        row = tr[k0 + int(np.argmin(pair[seg]))] if 'pair' in e['why'] else tr[k0]
        for car in ('ego', 'lead'):
            x, y, yaw, v, delta, wc = row[car]
            s, d = sc.center.project(x + 0.17 * math.cos(yaw), y + 0.17 * math.sin(yaw))
            e[car] = dict(s=round(s % L, 2), d=round(d, 3), v=round(v, 2), steer=round(delta, 3), wall=round(wc, 3))
        e['t_at'] = round(row['t'], 2)
        e['decisions'] = [dict(t=round(tt, 2), **{k: d.get(k) for k in (
            'mode', 'speed', 'gap', 'side', 'ego_s', 'ego_d', 'ego_v', 'lead_s', 'lead_d', 'lead_v', 'note',
            'distrust', 'preview', 'rejected', 'need_speed')})
            for tt, d in dec if e['t0'] - 4.0 <= tt <= e['t1'] + 1.0][::2]
    for e in episodes:
        e['t0'], e['t1'] = round(e['t0'], 2), round(e['t1'], 2)

    table = [x[4] for x in SIM.logs if '後車超車' in x[4] or '超不過' in x[4] or '可以並排的路段' in x[4]]
    summary = dict(
        passes=r['passes'], pass_starts=pass_starts, collisions=r['collisions'], first_collision_t=r['first_collision_t'],
        min_pair_m=r['min_pair_m'], min_wall_ego=r['min_wall_m'].get('ego'), min_wall_lead=r['min_wall_m'].get('lead'),
        max_ego_v=round(float(ev.max()), 2), max_lead_v=round(float(lv.max()), 2),
        aborts=dict(notes), distrust=dict(distrust), decision_modes=dict(modes_seq),
        longest_ego_stop_s=round(longest, 2), ego_stops=[(round(a, 2), round(b, 2)) for a, b in stopped if b - a >= 2.0],
        permanent_stop=perm, final_stop_from=round(final_stop[0], 2) if final_stop else None,
        node_errors=len(r['node_errors']), triggers_fired=fired, episodes=len(episodes),
    )
    out = dict(name=name, kw=case['kw'], triggers=case['trig'], post=case.get('post', {}), strategy_mtime=mtime,
               strategy_mtime_iso=time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(mtime)),
               strategy_mtime_end=os.path.getmtime(STRATEGY),
               wall_s=round(wall, 1), summary=summary, result=r, events=episodes, speed_table_log=table,
               timeline=probe.lane_timeline(sc, limit=600))
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name + '.json'), 'w', encoding='utf-8') as f:
        json.dump(out, f, ensure_ascii=False, indent=1, default=lambda o: o.item() if hasattr(o, 'item') else str(o))
    s = summary
    print(f"{name}: passes={s['passes']} coll={s['collisions']} min_pair={s['min_pair_m']} "
          f"wall(e/l)={s['min_wall_ego']}/{s['min_wall_lead']} vmax={s['max_ego_v']} stop={s['longest_ego_stop_s']} "
          f"perm={s['permanent_stop']} ep={s['episodes']} aborts={s['aborts']} fired={fired} ({wall:.0f}s)", flush=True)
    return out


# ====================================================================================
# 彙整
# ====================================================================================
def summarize(out_dir=OUT):
    rows = []
    for name in CASES:
        p = os.path.join(out_dir, name + '.json')
        if not os.path.exists(p):
            continue
        with open(p, encoding='utf-8') as f:
            rows.append(json.load(f))
    lines = ['# 壓力測試結果', '',
             f'{len(rows)} / {len(CASES)} 個場景；每個 {DUR:.0f} s。標記：**C** 碰撞、**P** 永久停住、'
             '**N** 兩車 < 0.15 m 或離牆 < 0.05 m', '',
             '| 場景 | 超車 | 開始超車 | 碰撞 | 最小兩車 m | 最小離牆 後/前 m | 後車最高 m/s | 最長停車 s | 放棄 / 註記 | 不信任 | 標記 | strategy.py mtime |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for o in rows:
        s = o['summary']
        flag = ''.join(x for x, c in (('C', s['collisions']), ('P', s['permanent_stop']), ('N', s['episodes'])) if c)
        lines.append('| {} | {} | {} | {} | {} | {}/{} | {} | {}{} | {} | {} | {} | {} |'.format(
            o['name'], s['passes'], s['pass_starts'], ','.join(s['collisions']) or '-', s['min_pair_m'],
            s['min_wall_ego'], s['min_wall_lead'], s['max_ego_v'], s['longest_ego_stop_s'],
            ' (永久)' if s['permanent_stop'] else '',
            ', '.join(f'{k}×{v}' for k, v in s['aborts'].items()) or '-',
            ', '.join(f'{k}×{v}' for k, v in s['distrust'].items()) or '-', flag or '-',
            o['strategy_mtime_iso']))
    lines += ['', '## 事件', '']
    for o in rows:
        for e in o['events']:
            lines.append(f"- {o['name']} t={e['t0']}~{e['t1']} {e['why']} min_pair={e['min_pair']} "
                         f"ego={e['ego']} lead={e['lead']}")
    with open(os.path.join(out_dir, 'summary.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def show(name, pad=4.0):
    with open(os.path.join(OUT, name + '.json'), encoding='utf-8') as f:
        o = json.load(f)
    print(json.dumps(o['summary'], ensure_ascii=False))
    for e in o['events']:
        print('EVENT', json.dumps({k: v for k, v in e.items() if k != 'decisions'}, ensure_ascii=False))
        for d in e['decisions']:
            print('   ', json.dumps(d, ensure_ascii=False))
    print('\n'.join(o['timeline']))


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'list'
    names = list(CASES)
    if cmd == 'list':
        for i, n in enumerate(names):
            print(i, n)
    elif cmd == 'run':
        for a in sys.argv[2:]:
            run_case(names[int(a)] if a.isdigit() else a)
    elif cmd == 'summary':      # python stress.py summary [結果資料夾，預設 results/stress]
        summarize(sys.argv[2] if len(sys.argv) > 2 else OUT)
    elif cmd == 'show':
        show(sys.argv[2])
