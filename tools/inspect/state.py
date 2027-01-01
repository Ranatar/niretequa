"""rev. 0.27: chosen parts in chosen states of the machine: what they run into, how far they stand from one another, what they touch.

Usage: python3 -I tools/inspect/state.py REGEX [STATE ...] [--gap 'A|B' ...] [--touch] [--raw] [--png OUT.png]
  REGEX    a Python regular expression on part names
  STATE    fields of parts.State: "frames={'R': 3.0}", "cycle=40, lock=1", "tier=1, pressed={-5: 1.0}"; or "cyc(150, 9, 6)" --
           the cycle at 150 deg to position 9, row 6. The rest state always goes first
  --gap    the distance between two parts in every state, mm
  --touch  the parts of other motions nearer than 0.06 mm: what may lead the chosen ones
  --raw    list allowed overlaps too (by default only those that are not allowed, and allowed ones that grow against rest)
  --png    a picture of the chosen parts in the last state"""
import os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
import parts as PT, scenarios as SC, checks, params as P  # noqa: E402

a = sys.argv[1:]; gaps, touch, raw, png = [], False, False, None
while '--gap' in a:
    i = a.index('--gap'); gaps.append(a[i + 1].split('|')); del a[i:i + 2]
if '--png' in a:
    i = a.index('--png'); png = a[i + 1]; del a[i:i + 2]
for f in ('--touch', '--raw'):
    if f in a:
        a.remove(f); touch |= f == '--touch'; raw |= f == '--raw'
if not a:
    sys.exit(__doc__)
R = re.compile(a[0]); env = dict(P=P, PT=PT, State=PT.State, cyc=lambda g, m, r, **k: SC.cycle_state(float(g), m, r, **k))
states = [('покой', PT.State())] + [(s, eval(s if s.startswith('cyc(') else f'State({s})', env)) for s in a[1:]]


def picture(ps, out):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    f = plt.figure(figsize=(11, 9)); ax = f.add_subplot(projection='3d'); B = []
    for i, p in enumerate(q for q in ps if R.search(q.name)):
        m = p.mesh.to_mesh(); V = np.asarray(m.vert_properties)[:, :3]; F = np.asarray(m.tri_verts); c = plt.cm.tab20.colors[i % 20]
        N = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); N /= np.linalg.norm(N, axis=1)[:, None] + 1e-9
        ax.add_collection3d(Poly3DCollection(V[F], facecolors=np.clip(np.outer(.45 + .55 * np.abs(N @ np.array([.4, -.5, .77])), c), 0, 1)))
        B.append((V.min(0), V.max(0))); f.text(.01, .98 - .022 * i, p.name, color=c, fontsize=9)
    lo, hi = np.min([b[0] for b in B], 0), np.max([b[1] for b in B], 0); c, r = (lo + hi) / 2, (hi - lo).max() / 2
    ax.set(xlim=(c[0] - r, c[0] + r), ylim=(c[1] - r, c[1] + r), zlim=(c[2] - r, c[2] + r)); ax.set_box_aspect((1, 1, 1)); ax.view_init(25, -60)
    f.savefig(out, dpi=80)


rest = {}
for tag, st in states:
    ps = [p for p in PT.build(st) if p.kind != 'ref']; by = {p.name: p for p in ps}; bb = np.array([p.mesh.bounding_box() for p in ps]); print('==', tag)
    for i, p in enumerate(ps):
        if not R.search(p.name):
            continue
        for j in np.nonzero((bb[:, :3] < bb[i, 3:] + .07).all(1) & (bb[:, 3:] > bb[i, :3] - .07).all(1))[0]:
            q = ps[j]
            if i == j or (R.search(q.name) and j < i):
                continue
            I = p.mesh ^ q.mesh; v = I.volume(); k = (p.name, q.name); al = checks.allowed(*k)
            if tag == 'покой':
                rest[k] = v
            if v > .03 and (raw or not al or v > rest.get(k, 0.0) + .1):
                print(f'  {k[0]} | {k[1]}: {v:.2f} мм3, в покое {rest.get(k, 0.0):.2f}{" (допускается)" if al else ""}', np.round(I.bounding_box(), 1))
            if touch and p.mov != q.mov and q.mov != 'fixed':
                g = p.mesh.min_gap(q.mesh, .1)
                if g <= .06:
                    print(f'  касание {k[0]} [{p.mov}] — {k[1]} [{q.mov}]: {g:.3f}')
    for x, y in gaps:
        print(f'  {x} — {y}: {by[x].mesh.min_gap(by[y].mesh, 60.0):.3f} мм')
if png:
    picture(ps, png)
