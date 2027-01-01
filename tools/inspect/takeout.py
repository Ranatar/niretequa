"""rev. 0.27: what stands in a part's way when it is taken out straight along each axis (or put in from there).

Usage: python3 -I tools/inspect/takeout.py NAME [NAME ...] [--along X,Y,Z] [--far MM]
  several NAMEs go together, as one unit; --far: how far to follow it (60)"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
import parts as PT, bores  # noqa: E402

a = sys.argv[1:]; far = 60.0; dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
if '--far' in a:
    i = a.index('--far'); far = float(a[i + 1]); del a[i:i + 2]
if '--along' in a:
    i = a.index('--along'); dirs = [tuple(float(v) for v in a[i + 1].split(','))]; del a[i:i + 2]
if not a:
    sys.exit(__doc__)
ps = [p for p in PT.build(PT.State()) if p.kind != 'ref']
v, _ = bores.apply(ps, bores.plan(ps)[0], 'view'); M = {p.name: v.get(p.name, p.mesh) for p in ps}
for d in dirs:
    d = np.array(d, float) / np.linalg.norm(d); hit = {}
    for n in a:
        b = np.array(M[n].bounding_box()); e = d * far
        lo, hi = np.minimum(b[:3], b[:3] + e), np.maximum(b[3:], b[3:] + e)
        for q, m in M.items():
            c = np.array(m.bounding_box())
            if q in a or not ((c[:3] < hi).all() and (c[3:] > lo).all()):
                continue
            v0 = (M[n] ^ m).volume()
            for t in np.arange(.25, far, .5):
                if (M[n].translate(tuple(d * t)) ^ m).volume() - v0 > .05:
                    hit[q] = min(hit.get(q, 1e9), float(t)); break
    print(np.round(d, 2).tolist(), 'свободно' if not hit else ', '.join(f'{q} на {t:.1f} мм' for q, t in sorted(hit.items(), key=lambda x: x[1])))
