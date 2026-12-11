"""rev. 0.16f: the overlaps of parts with all others at rest, by volume (> 0.005 mm3). Reads the snapshot
(tools/inspect/snapshot.py); for overlaps in motion -- tools/inspect/sweep.py.

Usage: python3 -I tools/inspect/overlap.py NAME [NAME ...] [--snap PATH]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import snap  # noqa: E402

args = sys.argv[1:]
path = None
if '--snap' in args:
    i = args.index('--snap'); path = args[i + 1]; del args[i:i + 2]
if not args:
    sys.exit(__doc__)
D = snap.load(path)
for n in args:
    b, out = snap.bbox(D, n), []
    for k in D:
        if k == n:
            continue
        c = snap.bbox(D, k)
        if (c[:3] < b[3:] + 0.3).all() and (c[3:] > b[:3] - 0.3).all():
            v = (snap.manifold_of(D, n) ^ snap.manifold_of(D, k)).volume()
            if v > 0.005:
                out.append((k, round(v, 3)))
    print(n, out)
