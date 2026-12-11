"""rev. 0.16f: what lies in a box -- the parts that enter it, with the volume inside and their motion. For checking
that the room for a new part is free. Reads the snapshot (tools/inspect/snapshot.py).

Usage: python3 -I tools/inspect/box.py '[x0,y0,z0,x1,y1,z1]' ['[...]' ...] [--snap PATH]"""
import os, sys, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import snap  # noqa: E402
import manifold3d as M  # noqa: E402

args = sys.argv[1:]
path = None
if '--snap' in args:
    i = args.index('--snap'); path = args[i + 1]; del args[i:i + 2]
if not args:
    sys.exit(__doc__)
D = snap.load(path)
for a in args:
    b = json.loads(a)
    lo, hi = np.array(b[:3], float), np.array(b[3:], float)
    cube = M.Manifold.cube(hi - lo).translate(lo)
    print(b)
    for k in D:
        c = snap.bbox(D, k)
        if (c[:3] < hi).all() and (c[3:] > lo).all():
            v = (snap.manifold_of(D, k) ^ cube).volume()
            if v > 0:
                print(f'   {k:40s} {v:9.3f} mm3  {D[k]["mov"]}')
