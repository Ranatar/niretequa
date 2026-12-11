"""rev. 0.16f: a text section of the model by a plane x, y or z = LEVEL: every part cut gets a letter, the legend below.
For finding room for a new part and seeing what lies where. Reads the snapshot (tools/inspect/snapshot.py).

Usage: python3 -I tools/inspect/section.py AXIS LEVEL A0 A1 B0 B1 [STEP] [--snap PATH]
  AXIS x|y|z, LEVEL mm; A, B -- the other two axes in order (z: x, y; y: x, z; x: y, z); STEP mm, default 1
  e.g. python3 -I tools/inspect/section.py z 60 -230 -180 30 80 1"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import snap  # noqa: E402

args = sys.argv[1:]
path = None
if '--snap' in args:
    i = args.index('--snap'); path = args[i + 1]; del args[i:i + 2]
if len(args) < 6:
    sys.exit(__doc__)
ax, lev = args[0], float(args[1])
a0, a1, b0, b1 = map(float, args[2:6])
step = float(args[6]) if len(args) > 6 else 1.0
D = snap.load(path)
A = np.arange(a0, a1, step) + step / 2
B = np.arange(b0, b1, step) + step / 2
pt = {'z': lambda a, b: (a, b, lev), 'y': lambda a, b: (a, lev, b), 'x': lambda a, b: (lev, a, b)}[ax]
P = np.array([pt(a, b) for b in B for a in A])
lo, hi = P.min(0) - 0.1, P.max(0) + 0.1
grid = [['.'] * len(A) for _ in B]
legend, k = {}, 0
chars = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789#$%&*+=?@'
for n in D:
    c = snap.bbox(D, n)
    if not ((c[:3] <= hi).all() and (c[3:] >= lo).all()):
        continue
    inside = snap.trimesh_of(D, n).contains(P).reshape(len(B), len(A))
    if not inside.any():
        continue
    ch = chars[k % len(chars)]; k += 1
    legend[ch] = n
    for j in range(len(B)):
        for i in range(len(A)):
            if inside[j, i]:
                grid[j][i] = ch
for j in range(len(B) - 1, -1, -1):
    print(f'{B[j]:7.1f} ' + ''.join(grid[j]))
print('        ' + ''.join('|' if abs(a - round(a / 5) * 5) < step / 2 else ' ' for a in A), f'{a0}..{a1} step {step} (| every 5 mm)')
for ch, n in legend.items():
    print(f'  {ch} {n}')
