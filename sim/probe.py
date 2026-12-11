"""跑一個場景，印出決策時間軸（連續相同的狀態合併成一行）。用法：python probe.py key=value ..."""
import sys, json, ast
import twocar


def timeline(sc, limit=80):
    rows, prev = [], None
    for d in sc.decisions:
        rej = ';'.join(f'{c}@{v}:{r}' for c, v, ok, r, *_ in d['options'] if not ok)[:110]
        key = (d['mode'], d['cid'], rej if d['mode'] in ('yield',) else '')
        if key != prev:
            rows.append(f"{d['t']:7.2f} {d['mode']:7s} cid={d['cid']} v={d['v']:.2f} gap={d['gap']:+.2f} "
                        f"ego(s={d['ego_s']:.2f},d={d['ego_d']:+.2f},v={d['ego_v']:.2f}) lead(d={d['lead_d']:+.2f},v={d['lead_v']:.2f}) {rej}")
            prev = key
    return rows[:limit]


def lane_timeline(sc, limit=80):
    rows, prev = [], None
    for t, d in sc.rec['ego/overtake/decision']:
        pv = d.get('preview') or {}
        key = (d['mode'], d.get('side'), d.get('note'), pv.get('reason'))
        if key != prev:
            rows.append(f"{t:7.2f} {d['mode']:11s} v={d['speed']:.2f} gap={d['gap']:+.2f} side={d.get('side')} "
                        f"ego(s={d['ego_s']:.2f},d={d['ego_d']:+.2f},v={d['ego_v']:.2f}) "
                        f"lead(s={d['lead_s']:.2f},d={d['lead_d']:+.2f},v={d['lead_v']:.2f}) "
                        f"{d.get('note', '')} pv={pv}")
            prev = key
    return rows[:limit]


if __name__ == '__main__':
    kw = {}
    for a in sys.argv[1:]:
        k, v = a.split('=', 1)
        try:
            kw[k] = ast.literal_eval(v)
        except Exception:
            kw[k] = v
    sc = twocar.Scenario(**kw)
    r = sc.run()
    print('\n'.join(lane_timeline(sc) if sc.rec['ego/overtake/decision'] else timeline(sc)))
    print(json.dumps(r, ensure_ascii=False))
