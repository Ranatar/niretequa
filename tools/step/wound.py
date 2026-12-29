# -*- coding: utf-8 -*-
"""rev. 0.23: springs, housings and cords as exact bodies.

In the model a coil spring is a tube of its size, a clock spring a thick ring: the checks need no more. Here the wire itself is wound
in the same place (as the page draws it, webexport._helix): its thickness and the number of turns from the part's own note ("3x0.15",
"95 turns"), where the note is silent from the tube's wall and the page's rule for the pitch. A torsion spring's wire begins and ends
where its legs leave the coil. A clock spring is a band wound evenly between the arbor and the drum, as long as the note says.
A housing or a cord that bends smoothly is one round tube along a smooth curve (exact._sweep asks for it)."""
import math
import re

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.ShapeFix import ShapeFix_Solid
from OCP.TopAbs import TopAbs_EDGE, TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.collections import HArray1_double
from OCP.gp import gp_Pnt, gp_Trsf, gp_Vec

P3 = lambda p: gp_Pnt(*map(float, p))


def tube(C, r, T=None, up=None, around=10):
    """_tube() cut in pieces of a turn or so; where the kernel sews that badly, of another length"""
    import exact as X
    want = math.pi * r * r * float(np.linalg.norm(np.diff(np.asarray(C, float), axis=0), axis=1).sum())
    for long in (16, 20, 13, 28, 60, 120):
        try:
            o = _tube(C, r, T, up, around, long)
        except (RuntimeError, IndexError):
            continue
        if BRepCheck_Analyzer(o).IsValid() and abs(X.rough(o) / want - 1) < 0.025:
            return o
    raise RuntimeError('a wire that will not close')


def _tube(C, r, T, up, around, long):
    """a round wire of radius r along the smooth open curve through the points C (T: its tangents, if known), with flat ends"""
    from scipy.interpolate import CubicSpline, make_interp_spline
    import device_exact as DX
    import exact as X
    C = np.asarray(C, float); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))]
    if T is None:
        T = CubicSpline(s, C)(s, 1)
    T = T / np.linalg.norm(T, axis=1)[:, None]; e = np.zeros_like(C)
    if up is None:                                       # the frame carried along without a twist
        a = np.cross(T[0], np.eye(3)[int(np.argmin(abs(T[0])))]); e[0] = a / np.linalg.norm(a)
        for i in range(1, len(C)):
            v = e[i - 1] - (e[i - 1] @ T[i]) * T[i]; e[i] = v / np.linalg.norm(v)
    else:
        e = up - (up * T).sum(1)[:, None] * T; e /= np.linalg.norm(e, axis=1)[:, None]
    w = np.cross(T, e); f = 2 * math.pi * np.arange(around + 1) / around
    G = C[:, None] + r * (np.cos(f)[None, :, None] * e[:, None] + np.sin(f)[None, :, None] * w[:, None]); G[:, -1] = G[:, 0]
    D = CubicSpline(s, G, axis=0)(s, 1); cut = list(range(0, len(C) - 1, long)); cut = cut[:-1] if len(cut) > 1 and len(C) - 1 - cut[-1] < 5 else cut; cut.append(len(C) - 1); faces = []
    for a, b in zip(cut[:-1], cut[1:]):
        u = s[a:b + 1]; A = make_interp_spline(u, G[a:b + 1], k=3, axis=0, bc_type=([(1, D[a])], [(1, D[b])])); ac = A.c if A.c.shape[0] == len(u) + 2 else np.moveaxis(A.c, 0, 1)
        B = make_interp_spline(f, ac, k=3, axis=1, bc_type='periodic'); Q = B.c if B.c.shape[0] == len(u) + 2 else np.moveaxis(B.c, 0, 1)
        g = DX.bspline(Q[:, :around], [(u[0], 4)] + [(v, 1) for v in u[1:-1]] + [(u[-1], 4)], [(v, 1) for v in f], pv=True); faces.append(BRepBuilderAPI_MakeFace(g, 1e-6).Face())
    sew = BRepBuilderAPI_Sewing(1e-4)
    for x in faces:
        sew.Add(x)
    for i, x in ((0, faces[0]), (-1, faces[-1])):         # the ends: a flat face in the tube's own rim
        k = TopExp_Explorer(x, TopAbs_EDGE); best = None
        while k.More():
            c = BRepAdaptor_Curve(TopoDS.Edge(k.Current())); q = [c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * t) for t in (0.0, 0.31, 0.62)]
            d = max(abs(np.linalg.norm(np.array([p.X(), p.Y(), p.Z()]) - C[i]) - r) + abs((np.array([p.X(), p.Y(), p.Z()]) - C[i]) @ T[i]) for p in q)
            best = (d, k.Current()) if best is None or d < best[0] else best; k.Next()
        sew.Add(BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(TopoDS.Edge(best[1])).Wire(), True).Face())
    sew.Perform(); e_ = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL); fx = ShapeFix_Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell(e_.Current())).Solid()); fx.Perform(); o = X.solids(fx.Solid())[0]
    return o if X.rough(o) > 0 else o.Reversed()


def helix(p0, p1, r, w, turns, ph0=0.0, ends=None, per=14):
    """a wire w thick wound turns times on the outer radius r from p0 to p1; ends: places of its middle along the axis"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); L = np.linalg.norm(p1 - p0); u = (p1 - p0) / L
    e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    n = max(8, int(math.ceil(abs(turns) * per))); t = np.linspace(0, 1, n + 1); ph = ph0 + 2 * math.pi * turns * t; a, b = ends or (w / 2, L - w / 2); z = a + (b - a) * t; R = r - w / 2
    N = np.cos(ph)[:, None] * e1 + np.sin(ph)[:, None] * e2; C = p0 + z[:, None] * u + R * N
    T = 2 * math.pi * turns * R * (-np.sin(ph)[:, None] * e1 + np.cos(ph)[:, None] * e2) + (b - a) * u
    return tube(C, w / 2, T, up=N, around=8)


def band(p0, p1, r0, r1, t, length):
    """a clock spring: a band t thick, wound evenly from the arbor r0 to the drum r1"""
    import exact as X
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); u = p1 - p0; L = np.linalg.norm(u); u /= L; e1 = np.cross(u, np.eye(3)[int(np.argmin(abs(u)))]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    a, b = r0 + t / 2, r1 - t / 2; turns = min(length / (math.pi * (a + b)), (b - a) / (1.1 * t)); n = int(turns * 24); f = np.linspace(0, 1, n + 1); ph = 2 * math.pi * turns * f; rm = a + (b - a) * f
    side = lambda k: p0 + (rm + k * t / 2)[:, None] * (np.cos(ph)[:, None] * e1 + np.sin(ph)[:, None] * e2)
    I, O = side(-1), side(1); U = gp_Vec(*map(float, u * L)); faces = []

    def curve(P):
        H = X.HArray1_gp_Pnt(1, len(P)); K = HArray1_double(1, len(P))
        for i, p in enumerate(P):
            H.SetValue(i + 1, P3(p)); K.SetValue(i + 1, float(i))
        it = X.GeomAPI_Interpolate(H, K, False, 1e-7); it.Perform(); return it.Curve()

    def piece(c, k, m):                                  # a curve of its own: on the whole one every net takes a minute
        c = c.Copy(); c.Segment(float(k), float(m), 1e-9); return c

    def up(e):
        faces.append(TopoDS.Face(BRepPrimAPI_MakePrism(e, U).Shape()))
    ci, co = curve(I), curve(O); cut = [*range(0, n, 8), n]
    if n - cut[-2] < 3 and len(cut) > 2:
        del cut[-2]
    line = lambda k: BRepBuilderAPI_MakeEdge(P3(I[k]), P3(O[k])).Edge(); across = [line(k) for k in cut]; move = gp_Trsf(); move.SetTranslation(U)
    for j, (k, m) in enumerate(zip(cut[:-1], cut[1:])):   # a third of a turn at a time: over all turns at once the kernel's net runs through the neighbouring ones
        x, y = (BRepBuilderAPI_MakeEdge(piece(c, k, m)).Edge() for c in (ci, co)); mk = BRepBuilderAPI_MakeWire()
        for e in (across[j], y, across[j + 1], x):
            mk.Add(e)
        g = BRepBuilderAPI_MakeFace(mk.Wire(), True).Face(); faces += [g, TopoDS.Face(BRepBuilderAPI_Transform(g, move, True).Shape())]; up(x); up(y)
    up(across[0]); up(across[-1]); sew = BRepBuilderAPI_Sewing(1e-5)
    for x in faces:
        sew.Add(x)
    sew.Perform(); e_ = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL); fx = ShapeFix_Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell(e_.Current())).Solid()); fx.Perform(); o = X.solids(fx.Solid())[0]
    return (o if X.rough(o) > 0 else o.Reversed()), turns


NUM = r'(\d+(?:[.,]\d+)?)'
val = lambda s: float(s.replace(',', '.'))


def told(note, D):
    """(wire, turns) as the part's note has them, None where it does not say"""
    w = n = None
    for m in re.finditer(NUM + r'\s*[×x]\s*' + NUM + r'\s*мм', note):
        if abs(val(m[1]) - D) < 0.35 and val(m[2]) < 0.35 * D:
            w = val(m[2])
    m = re.search(r'проволока ' + NUM, note); w = val(m[1]) if m and not w else w
    m = re.search(r'(\d+)\s*(?:рабочих\s*)?витк', note); n = int(m[1]) if m else None
    return w, n


def coil_of(t, A=np.eye(4)):
    """the node of a tree that stands for the wound wire: (node, frame above it, p0, p1, outer radius, inner radius) in its frame"""
    if t.op == 'move':
        return coil_of(t.kids[0], A @ t.p)
    if t.op == 'sub' and len(t.kids) == 2:
        c = [_cyl(k) for k in t.kids]
        if all(c):
            return t, A, c[0][0], c[0][1], c[0][2], c[1][2]
    if t.op == 'cyl':
        r, _, z0, z1, _ = t.p; return t, A, np.array([0, 0, z0]), np.array([0, 0, z1]), r, None
    for k in t.kids:
        g = coil_of(k, A)
        if g:
            return g
    return None


def _cyl(t, A=np.eye(4)):
    if t.op == 'move':
        return _cyl(t.kids[0], A @ t.p)
    if t.op != 'cyl':
        return None
    r, _, z0, z1, _ = t.p; q = lambda z: (A @ [0, 0, z, 1])[:3]; return q(z0), q(z1), r


def rounded(P, d):
    """a chain of points with every corner bent on a parabola that begins and ends d from it (less where a side is short)"""
    P = [np.asarray(p, float) for p in P]; P = [q for i, q in enumerate(P) if i == 0 or np.linalg.norm(q - P[i - 1]) > 1e-4]; s = np.r_[0, np.cumsum([np.linalg.norm(b - a) for a, b in zip(P[:-1], P[1:])])]
    at = lambda x: np.array([np.interp(x, s, [q[k] for q in P]) for k in range(3)]); corner = []
    for i in range(1, len(P) - 1):
        u, v = P[i] - P[i - 1], P[i + 1] - P[i]
        if (u @ v) / (np.linalg.norm(u) * np.linalg.norm(v)) < math.cos(math.radians(32)):
            corner.append(i)
    out = []; x = 0.0; ends = [0.0] + [s[i] for i in corner] + [s[-1]]

    def run(a, b):                                       # the chain between two places: its own points, a straight side in steps
        q = [a] + [t for t in s if a + 1e-4 < t < b - 1e-4] + [b]
        return [at(t0 + (t1 - t0) * k / m) for t0, t1 in zip(q[:-1], q[1:]) for m in [max(1, int((t1 - t0) / (1.5 * d)))] for k in range(m)]
    for j, i in enumerate(corner):
        e = min(d, 0.48 * (ends[j + 1] - ends[j]), (0.48 if j + 1 < len(corner) else 0.95) * (ends[j + 2] - ends[j + 1])); a, b, c = at(s[i] - e), P[i], at(s[i] + e); out += run(x, s[i] - e)
        out += [(1 - t) ** 2 * a + 2 * t * (1 - t) * b + t * t * c for t in np.arange(8) / 8]; x = s[i] + e
    out += run(x, s[-1]); got = [out[0]]                  # no step much shorter than its neighbours: a spline would swing there
    for q in out[1:]:
        if np.linalg.norm(q - got[-1]) > 0.12 * d:
            got.append(q)
    if np.linalg.norm(got[-1] - P[-1]) < 0.12 * d:
        got.pop()
    return np.array(got + [P[-1]])


def evened(P):
    """a chain for a smooth curve: its long straight sides cut in steps, so that the curve keeps to them"""
    P = np.asarray(P, float); L = np.linalg.norm(np.diff(P, axis=0), axis=1); m = 1.6 * float(np.median(L)); U = np.diff(P, axis=0) / L[:, None]; w = np.r_[0, np.degrees(np.arccos(np.clip((U[:-1] * U[1:]).sum(1), -1, 1))), 0]; out = [P[0]]
    for i, l in enumerate(L):
        k = int(math.ceil(l / (0.5 * m))) if l > m else 2 if w[i] < 1 and w[i + 1] < 1 else 1
        out += [P[i] + (P[i + 1] - P[i]) * j / k for j in range(1, k + 1)]
    return np.array(out)


def one_wire(p, legs, w):
    """a torsion spring as a single wire: leg, coil, leg, bent where they meet"""
    node, A, p0, p1, r, ri = coil_of(p.mesh.t); u = p1 - p0; L = float(np.linalg.norm(u)); u /= L; W = (lambda x: (A @ [*x, 1.0])[:3]); I = np.linalg.inv(A); n = told(p.note or '', 2 * r)[1] or max(1.5, L / max(2.2 * w, L / 14.0))
    q = sorted(([(I @ [*g, 1.0])[:3] for g in l['pts']] for l in legs), key=lambda g: (g[0] - p0) @ u); q = [q[0], q[-1]]; e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    an = [math.atan2((g[0] - p0) @ e2, (g[0] - p0) @ e1) for g in q]; n = max(1, round(n - (an[1] - an[0]) / (2 * math.pi))) + (an[1] - an[0]) / (2 * math.pi); z = [float((g[0] - p0) @ u) for g in q]; m = max(8, int(n * 24)); t = np.linspace(0, 1, m + 1)
    if z[1] - z[0] < 0.6 * n * w:
        z = [min(z[0], w / 2), max(z[1], L - w / 2)]
    ph = an[0] + 2 * math.pi * n * t; H = p0 + (z[0] + (z[1] - z[0]) * t)[:, None] * u + (r - w / 2) * (np.cos(ph)[:, None] * e1 + np.sin(ph)[:, None] * e2)
    return tube(np.array([W(x) for x in rounded([*q[0][::-1], *H, *q[1]], 1.3 * w)]), w / 2, around=8), dict(wire=round(w, 3), turns=round(n, 2), one=True)


def wind(p, spec=None):
    """the wire of the spring p put in the place of its tube, in p's own tree; the tree is then built as any other. Returns what was
    wound, or None: a wire that is no coil"""
    if p.bom.startswith('wire_spring'):
        return None
    if spec:                                             # one leg that holds two parts is told twice
        spec = dict(spec, legs=[l for i, l in enumerate(spec['legs']) if l['pts'] not in [k['pts'] for k in spec['legs'][:i]]])
    legs = [l['pts'][0] for l in spec['legs']] if spec else None

    def put(t, s):
        for tr in (True, False):
            for sm in (True, False):
                for turn in (0.0, 0.7, 0.35):
                    t.memo['occ', turn, sm, tr] = (s, {})
    if spec and len(legs) == 2:
        s, what = one_wire(p, spec['legs'], spec['d'])
        if BRepCheck_Analyzer(s).IsValid():
            put(p.mesh.t, s); return what
    node, A, p0, p1, r, ri = coil_of(p.mesh.t); note = p.note or ''; L = float(np.linalg.norm(p1 - p0))
    if 'mainspring' in p.bom or p.bom.startswith('flat_spring'):
        m = re.search(NUM + r'\s*[×x]\s*' + NUM + r'\s*мм', note); l = re.search(NUM + r'\s*м(?![мА-Яа-я])', note[m.end():]); s, n = band(p0, p1, ri, r, val(m[2]), 1000 * val(l[1])); what = dict(band=val(m[2]), turns=round(n, 2))
    else:
        w, n = told(note, 2 * r); w = (spec and spec['d']) or w or (r - ri if ri else 0.25 * r); told_ = n is not None; n = n or max(1.5, L / max(2.2 * w, L / 14.0)); n = min(n, max(1.0, (L - w) / (1.02 * w))); ph = 0.0; ends = None
        if legs:
            I = np.linalg.inv(A); u = (p1 - p0) / L; e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
            q = sorted([(I @ [*g, 1.0])[:3] - p0 for g in legs], key=lambda g: g @ u); q = [q[0], q[-1]]; an = [math.atan2(g @ e2, g @ e1) for g in q]
            ph = an[0]; n = max(1, round(n - (an[1] - an[0]) / (2 * math.pi))) + (an[1] - an[0]) / (2 * math.pi); ends = (float(q[0] @ u), float(q[1] @ u))
        s = helix(p0, p1, r, w, n, ph, ends); what = dict(wire=round(w, 3), turns=round(n, 2), told=told_)
    if spec or 'band' in what:                           # (a clock spring: the holes of its ends are cut in the tree)
        put(node, s)
    else:                                                # the plain discs some tubes end with are the wire's last turns
        import exact as X
        put(p.mesh.t, X.moved(s, A))
    return what
