import sys, json, time
import twocar
t0 = time.time()
sc = twocar.Scenario(duration=float(sys.argv[1]) if len(sys.argv) > 1 else 30.0, echo=sys.argv[2] if len(sys.argv) > 2 else 'warn')
print('build %.1fs' % (time.time() - t0))
r = sc.run()
print(json.dumps(r, ensure_ascii=False, indent=1))
print('wall %.1fs' % (time.time() - t0))
