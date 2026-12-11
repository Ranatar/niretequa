"""rev. 0.16f: reading the snapshot of tools/inspect/snapshot.py -- the shared part of the inspection tools.

  load(path=None)       the snapshot: {name: dict(group, kind, mov, bom, mat, note, mesh=(V, F))}
  trimesh_of(D, n)      the part as a trimesh.Trimesh (cached)
  manifold_of(D, n)     the part as a manifold3d.Manifold (cached)
  bbox(D, n)            [xmin ymin zmin xmax ymax zmax]
  info(D, n)            one line: name, kind, motion, material, box, size
  near(D, n, m)         the parts whose boxes come within m mm of the part's box
  gap(D, a, b)          the least distance from a's surface to b, and the points of a closer than 0.05 mm"""
import os, sys, pickle
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402

DEFAULT = os.path.join(paths.GEN, 'inspect', 'parts.pkl')
FASTENER_WORDS = ('screw', 'insert', 'nut', 'T-nut', 'bracket', 'grub', 'washer')
_TM, _MF = {}, {}


def load(path=None):
    path = path or os.environ.get('TPM_SNAPSHOT') or DEFAULT
    if not os.path.exists(path):
        sys.exit(f'no snapshot {path}: run python3 -I tools/inspect/snapshot.py first')
    with open(path, 'rb') as f:
        return pickle.load(f)


def trimesh_of(D, n):
    import trimesh
    if n not in _TM:
        V, F = D[n]['mesh']
        _TM[n] = trimesh.Trimesh(V, F, process=False)
    return _TM[n]


def manifold_of(D, n):
    import manifold3d as M
    if n not in _MF:
        V, F = D[n]['mesh']
        _MF[n] = M.Manifold(M.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32)))
    return _MF[n]


def bbox(D, n):
    V = np.asarray(D[n]['mesh'][0])
    return np.r_[V.min(0), V.max(0)]


def _fmt(b):
    return '[' + ' '.join(f'{x:7.1f}' for x in b) + ']'


def info(D, n):
    d, b = D[n], bbox(D, n)
    return f"{n:34s} {d['kind']:6s} {str(d['mov']):10s} {str(d['mat'])[:14]:14s} box{_fmt(b)} size {_fmt(b[3:] - b[:3])}"


def near(D, n, m=8.0, fasteners=True):
    b, out = bbox(D, n), []
    for k in D:
        if k == n or (not fasteners and k.split()[0] in FASTENER_WORDS):
            continue
        c = bbox(D, k)
        if (c[:3] <= b[3:] + m).all() and (c[3:] >= b[:3] - m).all():
            out.append(k)
    return out


def gap(D, a, b, n=4000):
    import trimesh
    pts, _ = trimesh.sample.sample_surface(trimesh_of(D, a), n, seed=1)
    _, d, _ = trimesh.proximity.closest_point(trimesh_of(D, b), pts)
    return float(d.min()), pts[d < 0.05]
