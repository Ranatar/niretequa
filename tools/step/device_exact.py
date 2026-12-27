# -*- coding: utf-8 -*-
"""rev. 0.22a: the coat of arms as an exact body.

The model takes the relief as a ready mesh (data/device/mire_nolmeo_v12_relief.stl, 134 thousand triangles). The same 47 parts, with
their names, are in data/device/mire_nolmeo_v12_parts.npz (device_scene.py took them from the author's scene). Here each is what it
was drawn as:
  the plate, the corner stars, the rays, the cut stones and their bezels, the trillions -- flat sides;
  the rim, the round mountings, the beads -- bodies of revolution;
  the two strands of the glass rope -- round closed tubes along a smooth curve;
  the phase stone -- an octagon of flat facets with the six fields of the phase portrait sunk in it as smooth hollows.
They are sunk and joined as case.device_relief does it."""
import json
import math
import os

import numpy as np
import exact as X
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeRevol
from OCP.Geom import Geom_BSplineSurface
from OCP.Geom2d import Geom2d_Line
from OCP.ShapeFix import ShapeFix_Solid
from OCP.TopAbs import TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from OCP.collections import Array1_double, Array1_int, Array2_gp_Pnt
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Dir2d, gp_Pnt2d

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'device', 'mire_nolmeo_v12_parts.npz')
STEP = 0.12          # mm between the samples of the stone's hollows
P3 = lambda p: gp_Pnt(*map(float, p))


def bspline(poles, ku, kv, du=3, dv=3, pu=False, pv=False):
    """a B-spline surface of an array of poles [i, j, xyz]; ku, kv: [(knot, multiplicity)]"""
    P = Array2_gp_Pnt(1, poles.shape[0], 1, poles.shape[1])
    for i in range(poles.shape[0]):
        for j in range(poles.shape[1]):
            P.SetValue(i + 1, j + 1, P3(poles[i, j]))
    out = []
    for k in (ku, kv):
        a, b = Array1_double(1, len(k)), Array1_int(1, len(k))
        for i, (t, m) in enumerate(k):
            a.SetValue(i + 1, float(t)); b.SetValue(i + 1, int(m))
        out.append((a, b))
    return Geom_BSplineSurface(P, out[0][0], out[1][0], out[0][1], out[1][1], du, dv, pu, pv)


def solid_of(faces, tol):
    sew = BRepBuilderAPI_Sewing(tol)
    for f in faces:
        sew.Add(f)
    sew.Perform(); e = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL); out = []
    while e.More():
        fx = ShapeFix_Solid(BRepBuilderAPI_MakeSolid(TopoDS.Shell(e.Current())).Solid()); fx.Perform(); out.append(fx.Solid()); e.Next()
    assert len(out) == 1, f'{len(out)} shells'
    s = out[0]
    return s if X.props(s)[0] > 0 else s.Reversed()


def flat_sided(V, T):
    """a body of flat sides: triangles lying in one plane to a micron are one side; a side drawn a little bent stays in two"""
    F = []; left = set(range(len(T))); n = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]); n /= np.linalg.norm(n, axis=1)[:, None]; edge = {}
    for i, t in enumerate(T):
        for a, b in zip(t, np.roll(t, -1)):
            edge[int(a), int(b)] = i
    while left:
        i0 = left.pop(); g = [i0]; todo = [i0]
        while todo:
            t = T[todo.pop()]
            for a, b in zip(t, np.roll(t, -1)):
                j = edge[int(b), int(a)]
                if j in left and np.abs((V[T[j]] - V[T[i0][0]]) @ n[i0]).max() < 1e-3:
                    left.discard(j); g.append(j); todo.append(j)
        nxt = {int(a): int(b) for i in g for a, b in zip(T[i], np.roll(T[i], -1)) if edge[int(b), int(a)] not in g}; ring = [next(iter(nxt))]
        while nxt[ring[-1]] != ring[0]:
            ring.append(nxt[ring[-1]])
        assert len(ring) == len(nxt); f = polygon(V[ring]); F += [f] if BRepCheck_Analyzer(f).IsValid() else [polygon(V[T[i]]) for i in g]
    return solid_of(F, 2e-3)


def polygon(P):
    mk = BRepBuilderAPI_MakeWire()
    for a, b in zip(P, np.roll(P, -1, 0)):
        mk.Add(BRepBuilderAPI_MakeEdge(P3(a), P3(b)).Edge())
    return BRepBuilderAPI_MakeFace(mk.Wire(), True).Face()


def turned(V, hollow=False, dome=0):
    """the body of revolution whose rings the points are; hollow: a ring; dome: that many top points of the profile lie on one curve"""
    c = (V[:, :2].min(0) + V[:, :2].max(0)) / 2; r = np.hypot(*(V[:, :2] - c).T); u = np.unique(np.c_[r, V[:, 2]].round(3), axis=0)
    u = np.array([(np.mean(r[k]), np.mean(V[k, 2])) for a, b in u for k in [(abs(r - a) < 2e-3) & (abs(V[:, 2] - b) < 2e-3)]])
    if hollow:
        m = u.mean(0); u = u[np.argsort(np.arctan2(u[:, 1] - m[1], u[:, 0] - m[0]))]
    else:                                               # from the axis below, by the outside, to the axis above
        m = np.array([0.0, (u[:, 1].min() + u[:, 1].max()) / 2]); u = u[np.argsort(np.arctan2(u[:, 1] - m[1], u[:, 0]))]
        u = np.vstack([[0, u[0, 1]], u, [0, u[-1, 1]]])
    at = lambda p: gp_Pnt(float(c[0] + p[0]), float(c[1]), float(p[1])); mk = BRepBuilderAPI_MakeWire(); n = len(u); i = 0
    while i < n:
        if dome and i == n - 1 - dome:                  # the curve ends where the flat of the top begins
            sp = X.spline(u[i:n - 1])
            for k in range(1, sp.NbPoles() + 1):
                q = sp.Pole(k); sp.SetPole(k, at((q.X(), q.Y())))
            mk.Add(BRepBuilderAPI_MakeEdge(sp).Edge()); i = n - 2
        else:
            mk.Add(BRepBuilderAPI_MakeEdge(at(u[i]), at(u[(i + 1) % n])).Edge()); i += 1
    return BRepPrimAPI_MakeRevol(BRepBuilderAPI_MakeFace(mk.Wire(), True).Face(), gp_Ax1(gp_Pnt(float(c[0]), float(c[1]), 0), gp_Dir(0, 0, 1))).Shape()


def tube_solid(C, r, every=2, around=12):
    """a closed round tube along the closed curve through the points C. One smooth surface, given in faces from crest to crest: where
    the wire goes into the plate, the whole meeting line lies inside one face, away from its seam (that runs on top)"""
    from scipy.interpolate import CubicSpline, make_interp_spline
    L = np.r_[0, np.cumsum(np.linalg.norm(np.roll(C, -1, 0) - C, axis=1))]; cs = CubicSpline(L, np.vstack([C, C[:1]]), bc_type='periodic')
    s = L[::every]; s = s if s[-1] == L[-1] else np.r_[s, L[-1]]; n = len(s) - 1; c, t = cs(s), cs(s, 1); t /= np.linalg.norm(t, axis=1)[:, None]
    e1 = np.cross([0, 0, 1.0], t); e1 /= np.linalg.norm(e1, axis=1)[:, None]; e2 = np.cross(t, e1); f = math.pi / 2 + 2 * math.pi * np.arange(around + 1) / around
    G = c[:, None] + r * (np.cos(f)[None, :, None] * e1[:, None] + np.sin(f)[None, :, None] * e2[:, None]); G[-1] = G[0]; G[:, -1] = G[:, 0]
    D = CubicSpline(s, G, axis=0, bc_type='periodic')(s, 1); z = c[:-1, 2]; top = z > (z.min() + z.max()) / 2; faces = []
    starts = [i for i in range(n) if top[i] and not top[i - 1]]; cut = []
    for i in starts:                                        # the middle of every raised stretch
        k = 0
        while top[(i + k) % n]:
            k += 1
        cut.append((i + k // 2) % n)
    cut.sort()
    for a, b in zip(cut, cut[1:] + [cut[0] + n]):
        ix = np.arange(a, b + 1); u = np.array([s[i % n] + (s[-1] if i >= n else 0) for i in ix])
        A = make_interp_spline(u, G[ix % n], k=3, axis=0, bc_type=([(1, D[a % n])], [(1, D[b % n])]))
        B = make_interp_spline(f, np.moveaxis(A.c, 0, 1) if A.c.shape[0] == around + 1 else A.c, k=3, axis=1, bc_type='periodic')
        Q = B.c if B.c.shape[0] == len(ix) + 2 else np.moveaxis(B.c, 0, 1)
        g = bspline(Q[:, :around], [(u[0], 4)] + [(v, 1) for v in u[1:-1]] + [(u[-1], 4)], [(v, 1) for v in f], pv=True)
        faces.append(BRepBuilderAPI_MakeFace(g, 1e-6).Face())
    return solid_of(faces, 1e-4)


def phase_stone(V, T):
    """an octagon: sides and bottom flat, the table and the eight facets of the crown each lowered by one and the same smooth depth"""
    from matplotlib.tri import LinearTriInterpolator, Triangulation
    from scipy.interpolate import RectBivariateSpline
    a8 = np.radians(22.5 + 45 * np.arange(8)); N = np.c_[np.cos(a8), np.sin(a8)]; ap = np.max(V[:, :2] @ N.T, 1); z = V[:, 2]; top = z.max()
    lv = [(ap[abs(z - q) < 2e-3].max(), z[abs(z - q) < 2e-3].mean()) for q in (0.581, 1.151, 1.413)]; rim, zr = lv[2]; hi = ap[z > top - 1e-4].max(); k = (top - zr) / (rim - hi)
    up = np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]])[:, 2] > 1e-9; up &= z[T].min(1) > zr - 2e-3
    tri = Triangulation(V[:, 0], V[:, 1], T[up]); x = np.linspace(-rim * 1.09, rim * 1.09, int(2.18 * rim / STEP)); gx, gy = np.meshgrid(x, x, indexing='ij')
    h = LinearTriInterpolator(tri, z)(gx, gy).filled(np.nan); ga = np.max(np.stack([gx, gy], -1) @ N.T, -1); d = np.minimum(h - np.minimum(top, top - k * (ga - hi)), 0)
    d[~np.isfinite(d) | (d > -1.5e-3)] = 0
    S = RectBivariateSpline(x, x, d, s=0); tx, ty = S.get_knots(); q = S.get_coeffs().reshape(len(tx) - 4, len(ty) - 4)
    gre = lambda t: (t[1:-3] + t[2:-2] + t[3:-1]) / 3; kn = lambda t: [(t[0], 4)] + [(v, 1) for v in t[4:-4]] + [(t[-1], 4)]
    ux, uy = np.meshgrid(gre(tx), gre(ty), indexing='ij'); v8 = np.radians(45 * np.arange(8)); D = np.c_[np.cos(v8), np.sin(v8)] / math.cos(math.pi / 8); faces = []

    def lid(P, plane):                                  # the piece of the lowered plane over the polygon P
        xy = np.array(P); lo, up_ = xy.min(0), xy.max(0); inside = (ux > lo[0] - .5) & (ux < up_[0] + .5) & (uy > lo[1] - .5) & (uy < up_[1] + .5)
        if np.abs(q[inside]).max() < 1e-9:
            return polygon(np.c_[xy, plane(xy[:, 0], xy[:, 1])])
        g = bspline(np.stack([ux, uy, plane(ux, uy) + q], -1), kn(tx), kn(ty)); g.Segment(float(lo[0] - .05), float(up_[0] + .05), float(lo[1] - .05), float(up_[1] + .05))
        mk = BRepBuilderAPI_MakeWire()
        for a, b in zip(xy, np.roll(xy, -1, 0)):
            mk.Add(BRepBuilderAPI_MakeEdge(Geom2d_Line(gp_Pnt2d(*map(float, a)), gp_Dir2d(*map(float, b - a))), g, 0.0, float(np.hypot(*(b - a)))).Edge())
        w = mk.Wire(); BRepLib.BuildCurves3d_s(w); return BRepBuilderAPI_MakeFace(g, w, True).Face()
    faces.append(lid(D * hi, lambda x_, y_: 0 * x_ + top))
    for i in range(8):                                  # facet i between the corners i and i+1
        j = (i + 1) % 8
        faces.append(lid([D[i] * hi, D[i] * rim, D[j] * rim, D[j] * hi], lambda x_, y_: top - k * (x_ * N[i, 0] + y_ * N[i, 1] - hi)))
        for (a0, z0), (a1, z1) in zip(lv[:-1], lv[1:]):
            faces.append(polygon(np.array([[*D[i] * a0, z0], [*D[j] * a0, z0], [*D[j] * a1, z1], [*D[i] * a1, z1]])))
    faces.append(polygon(np.c_[D * lv[0][0], np.full(8, lv[0][1])])); return solid_of(faces, 2e-3)


def parts():
    """[(name, exact body, its points in the scene)]"""
    Z = np.load(DATA); out = []
    for i, n in enumerate(json.loads(str(Z['names']))):
        if 'braid' in n:
            out.append((n, tube_solid(Z[f'c{i}'], float(Z[f'r{i}'])), None)); continue
        V, T = Z[f'v{i}'], Z[f't{i}']
        if n.startswith('Outer rim'):
            s = turned(V, hollow=True)
        elif 'cabochon' in n:
            s = turned(V, dome=5)
        elif 'round mounting' in n or 'silver bezel' in n:
            s = turned(V)
        elif 'vitreous' in n:
            s = phase_stone(V, T)
        else:
            s = flat_sided(V, T)
        out.append((n, s, V))
    return out


def moved(s, d):
    A = np.eye(4); A[:3, 3] = d; return X.moved(s, A)


def build(sink, corner):
    """the one printed body; sink: how deep the parts go into the plate; corner: the least corner of its box in the machine"""
    P = parts(); base = P[0][1]; V0 = P[0][2]; ztop = V0[:, 2].max(); s = base
    rest = [moved(b, (0, 0, -sink)) for _, b, _ in P[1:]]
    c = np.concatenate([v for n, _, v in P if n == 'Central crystal · dark and silver bezel']); r = 0.3 * float(np.ptp(c[:, 0])); m = (c.min(0) + c.max(0)) / 2
    stem = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(float(m[0]), float(m[1]), float(ztop - 0.2)), gp_Dir(0, 0, 1)), r, float(c[:, 2].min() - sink + 0.3 - ztop + 0.2)).Shape()
    rest.sort(key=lambda b: -X.faces(b))                 # the rope first, while the plate is simple
    for b in rest + [stem]:                              # one by one: a failure shows itself at once
        s = X.boolean('add', s, [b])
    return moved(s, np.asarray(corner, float) - V0.min(0))


def drawn(V, sink, corner, n=1500):
    """of the model's points V those that the author's relief has itself (not the ones where facets of two parts cut each other)"""
    import trimesh
    from scipy.spatial import cKDTree
    m = trimesh.load(os.path.join(os.path.dirname(DATA), 'mire_nolmeo_v12_relief.stl')); W = np.asarray(m.vertices); W = W - W.min(0) + corner
    T = cKDTree(np.vstack([W, W - [0, 0, sink]])); V = V[T.query(V)[0] < 2e-4]
    return V[np.random.default_rng(1).choice(len(V), min(n, len(V)), replace=False)]
