"""跑一個情境，印出後車離牆最近、兩車最近的那一刻前後的狀態。python trace_min.py key=value ..."""
import ast
import sys

import numpy as np

import twocar

kw = dict(lead_s0=6.0, duration=90.0, echo='error')
for a in sys.argv[1:]:
    k, v = a.split('=', 1)
    try:
        kw[k] = ast.literal_eval(v)
    except Exception:
        kw[k] = v
sc = twocar.Scenario(**kw)
r = sc.run()
tr = sc.world.trace
t = np.array([x['t'] for x in tr])
ego = np.array([x['ego'] for x in tr])
pair = np.array([x.get('pair', 9) for x in tr])
dec = sc.rec['ego/overtake/decision']
dt = np.array([d[0] for d in dec])


def ctx(time):
    d = dec[max(0, int(np.searchsorted(dt, time, side='right')) - 1)][1]
    return '%s cmd=%.2f gap=%+.2f ego(s=%.2f d=%+.2f v=%.2f) lead(s=%.2f d=%+.2f) %s' % (
        d['mode'], d['speed'], d['gap'], d['ego_s'], d['ego_d'], d['ego_v'], d['lead_s'], d['lead_d'], d.get('note') or '')


for name, arr in (('離牆', ego[:, 5]), ('車距', pair)):
    k = int(np.argmin(arr))
    print('最小', name, round(float(arr[k]), 3), 't=%.2f' % t[k])
    for kk in range(max(0, k - 30), min(len(t), k + 15), 5):
        print('   t=%.2f 離牆=%.3f 車距=%.3f v=%.2f | %s' % (t[kk], ego[kk, 5], pair[kk], ego[kk, 3], ctx(t[kk])))
notes = sorted({str(d.get('note') or '') for _, d in dec} - {''})
print({k: r[k] for k in ('passes', 'pass_times', 'collisions', 'min_pair_m', 'min_wall_m', 'modes', 'stop_reasons')}, notes,
      'max_v', round(float(ego[:, 3].max()), 2))
