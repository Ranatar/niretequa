"""rev. 0.22: the trees of shadow.py played in OpenCascade: the printed parts as exact solids.

  * a cylinder of n sides was a circle through its vertices: it becomes that circle's cylinder; cones, balls, turned and swept
    bodies likewise;
  * a contour that was extruded is searched for arcs (arcs()): runs of equal sides turning by equal angles, their ends on one
    circle -- the sectors, the rounded corners, the dwells of the cams. The rest of it stays a chain of straight sides (the
    letters' outlines, the involutes: the model has no curve for them either);
  * the hull of round bodies standing side by side (a slot, a lug) is the hull of their circles, extruded; another hull is the
    polyhedron the model makes, its curved sides in facets -- counted in the report;
  * unions and cuts by the general fuse with a tolerance (FUZZY), a chain of them at once.

Checked against the model, not against itself (check()): the same tree is evaluated once more on manifold3d with FINE times the
sides on every circle that became exact; the volume and the area of the exact solid must agree with it, it must be one valid
body as the part is, and none of the part's own vertices may stand off it by more than the model's facets explain."""
import math, functools, collections, contextlib
import numpy as np
import manifold3d as _m3
from shapely.geometry import Polygon, Point, MultiPoint
from shapely.ops import unary_union
import shadow, curves
from shadow import Node

R = shadow.R
from OCP.gp import gp_Pnt, gp_Ax1, gp_Ax2, gp_Dir, gp_Trsf, gp_GTrsf, gp_Vec, gp_Mat, gp_XYZ, gp_Pln, gp_Circ
from OCP.BRepBuilderAPI import (BRepBuilderAPI_TransitionMode, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeVertex, BRepBuilderAPI_GTransform,
                                BRepBuilderAPI_Transform, BRepBuilderAPI_Sewing, BRepBuilderAPI_MakeSolid)
from OCP.GeomAPI import GeomAPI_Interpolate
from OCP.collections import Array1_gp_Pnt, HArray1_gp_Pnt
from OCP.Geom import Geom_BezierCurve
from OCP.BRepPrimAPI import (BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone, BRepPrimAPI_MakeSphere, BRepPrimAPI_MakePrism,
                             BRepPrimAPI_MakeRevol)
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections, BRepOffsetAPI_MakePipeShell
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.GC import GC_MakeArcOfCircle
from OCP.ShapeFix import ShapeFix_Shape, ShapeFix_Solid
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.TopAbs import TopAbs_REVERSED, TopAbs_FACE, TopAbs_SOLID, TopAbs_SHELL
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.collections import List_TopoDS_Shape as TopTools_ListOfShape

FUZZY = 2e-5
FINE = 8
MIN_CURVE = 3                    # sides in a row that make a smooth curve
SMOOTH = [True]
TRUE = [True]                     # letters and teeth by their own curves (curves.py)
CURVES = [()]                     # those of the section at hand
STAT = collections.Counter()      # mm of contour by what it became
TURN_MAX = math.radians(36)       # more than this between two sides is a corner
LOOSE = 0.006                    # mm a point may stand off the circle its run is taken for
MIN_ARC = 4                      # sides in a row that make an arc


# ------------------------------------------------------------------------------------------------ contours
def rounds(P):
    """a closed contour as its sides: [('l', p, q)] and [('a', p, mid, q, centre, r, n)] with n sides of the model in the arc"""
    P = np.asarray(P, float); d = np.linalg.norm(np.roll(P, -1, 0) - P, axis=1); P = P[d > 1e-6]; n = len(P)
    if n < 3:
        return []
    Q = np.roll(P, -1, 0); e = Q - P; L = np.linalg.norm(e, axis=1); a = np.arctan2(e[:, 1], e[:, 0])
    turn = (np.roll(a, -1) - a + math.pi) % (2 * math.pi) - math.pi             # at the end of side i
    ok = (np.abs(np.roll(L, -1) - L) < 2e-3 * L + 2e-5) & (np.abs(turn) > math.radians(0.2)) & (np.abs(turn) < math.radians(31))
    same = lambda i, j: abs(turn[i] - turn[j]) < 0.02 * abs(turn[j]) + 4e-5 / max(L[j], 1e-3)
    if n >= 12 and ok.all() and all(same(i, 0) for i in range(n)):
        c = P.mean(0); r = float(np.linalg.norm(P - c, axis=1).mean()); return [('c', P[0], c, r, n, bool(turn[0] > 0))]
    start = next((i for i in range(n) if not ok[i - 1] or not same(i - 1, i - 2) or not ok[i - 2]), 0)
    out = []; k = 0
    while k < n:
        i = (start + k) % n; m = 1
        while k + m < n and ok[(i + m - 1) % n] and same((i + m - 1) % n, i):
            m += 1
        if m >= MIN_ARC:
            p, q, mid = P[i], Q[(i + m - 1) % n], P[(i + m // 2) % n]
            A = np.array([mid - p, q - p]) * 2; b = np.array([mid @ mid - p @ p, q @ q - p @ p])
            c = np.linalg.solve(A, b); r = float(np.linalg.norm(p - c)); idx = [(i + j) % n for j in range(m + 1)]
            if np.abs(np.linalg.norm(P[idx] - c, axis=1) - r).max() < 2e-4:
                out.append(('a', p, mid, q, c, r, m)); k += m; continue
            m = 1
        else:
            m = 1
        out.append(('l', P[i], Q[i])); k += 1
    return out


@contextlib.contextmanager
def drawn(polys):
    """while the contours of a section are read: the curves it was drawn from"""
    old = CURVES[0]; CURVES[0] = tuple(getattr(polys, 'fc', ())) or old
    try:
        yield
    finally:
        CURVES[0] = old


def runs_on(l0, l1, w):
    """do two sides of lengths l0, l1 with the angle w between them stand for one smooth curve? A small rounded corner is drawn in
    three or four sides, a long bend in many"""
    w = abs(w); big, small = max(l0, l1), min(l0, l1)
    return w < (math.radians(62) if big < 0.32 else TURN_MAX) and big <= (8 if w < 0.26 else 4) * small


def smooth_open(P):
    """an open stretch of a contour: what bends evenly as smooth curves through its points, the rest straight"""
    P = np.asarray(P, float); P = P[np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-6]]; n = len(P) - 1
    if n < 1:
        return []
    e = np.diff(P, axis=0); L = np.linalg.norm(e, axis=1); a = np.arctan2(e[:, 1], e[:, 0]); out = []; k = 0
    on = lambda i: SMOOTH[0] and runs_on(L[i], L[i + 1], (a[i + 1] - a[i] + math.pi) % (2 * math.pi) - math.pi)
    while k < n:
        m = 1
        while k + m < n and on(k + m - 1):
            m += 1
        out += [('l', P[k + j], P[k + j + 1]) for j in range(m)] if m < 3 else [('s', P[k], P[k + m], spline(P[k:k + m + 1]), m, P[k:k + m + 1])]; k += m
    return out


def arcs(P):
    """the contour's sides: on the curves it was drawn from where they are known, else as bends() finds them"""
    h = HEALED.get((np.asarray(P, float).tobytes(), SMOOTH[0], TRUE[0]))
    if h is not None:
        return h
    if TRUE[0] and CURVES[0]:
        k = (np.asarray(P, float).tobytes(), id(CURVES[0]), SMOOTH[0])
        if k not in _TRACED:
            if len(_TRACED) > 4000:
                _TRACED.clear()
            T = curves.trace(P, CURVES[0]); _TRACED[k] = (T and _sides(T), CURVES[0])
        if _TRACED[k][0]:
            return _TRACED[k][0]
    return bends(P)


_TRACED = {}
HEALED = {}


def sampled(s, f=8):
    """a side of a contour as points, both ends with it"""
    if s[0] == 'l':
        return np.array([s[1], s[2]])
    if s[0] == 'b':
        return curves.Bez(s[3]).at(np.linspace(0, 1, 2 * f + 1))
    if s[0] == 's':
        c, n = s[3], s[4]; u0, u1 = c.FirstParameter(), c.LastParameter()
        return np.array([(q.X(), q.Y()) for q in (c.Value(u0 + (u1 - u0) * j / (n * f)) for j in range(n * f + 1))])
    p, m, q, c, r = s[1:6]; a = [math.atan2(*(x - c)[::-1]) for x in (p, m, q)]; u = (a[1] - a[0] + math.pi) % (2 * math.pi) - math.pi; g = 1 if u > 0 else -1; w = (g * (a[2] - a[0])) % (2 * math.pi) * g
    return np.array([c + r * np.array([math.cos(a[0] + w * j / 24), math.sin(a[0] + w * j / 24)]) for j in range(25)])


def loosen(rings, ok):
    """a face no net will take although nothing in it crosses: the one smooth side it is because of goes back to straight ones; if no
    one side is to blame, one after another does, the short ones first"""
    key = lambda P: (np.asarray(P, float).tobytes(), SMOOTH[0], TRUE[0]); old = {key(P): HEALED.get(key(P)) for P in rings}; S = {key(P): arcs(P) for P in rings}

    def straight(k, which):
        return [x for i, s in enumerate(S[k]) for x in ([('l', np.asarray(s[5][j], float), np.asarray(s[5][j + 1], float)) for j in range(len(s[5]) - 1)] if i in which else [s])]
    sides = sorted(((float(np.linalg.norm(np.diff(np.asarray(s[5], float), axis=0), axis=1).sum()), k, i) for k in S for i, s in enumerate(S[k]) if s[0] == 's'), key=lambda x: x[0])
    for _, k, i in sides:
        HEALED[k] = straight(k, {i})
        if ok():
            return True
        HEALED[k] = S[k]
    gone = {k: set() for k in S}
    for _, k, i in sides:
        gone[k].add(i); HEALED[k] = straight(k, gone[k])
        if ok():
            for _, q, j in reversed(sides):              # those that were not needed come back, the long ones first
                if j in gone[q]:
                    HEALED[q] = straight(q, gone[q] - {j})
                    if ok():
                        gone[q].discard(j)
                    else:
                        HEALED[q] = straight(q, gone[q])
            return ok()
    for k, h in old.items():
        if h is None:
            HEALED.pop(k, None)
        else:
            HEALED[k] = h
    return False


def heal(rings):
    """where smooth sides of a figure cross each other, those go back to the model's straight ones; True if any did"""
    import shapely
    from shapely import STRtree, LineString
    did = False
    for _ in range(8):
        own = []; G = []
        for r, P in enumerate(rings):
            for i, s in enumerate(arcs(P)):
                if s[0] == 'c':
                    return did
                own.append((r, i)); G.append(LineString(sampled(s)))
        T = STRtree(G); A, B = T.query(G, predicate='intersects'); bad = set()
        for a, b in zip(A, B):
            if a < b and own[a] != own[b]:
                x = G[a].intersection(G[b]); ends = [np.array(g.coords[k]) for g in (G[a], G[b]) for k in (0, -1)]
                if x.geom_type != 'Point' or min(np.linalg.norm(np.array(x.coords[0]) - e) for e in ends) > 1e-6:
                    bad |= {own[a], own[b]}
        if len(rings) > 1:                               # rings that all but touch: no net will go between them
            A, B = T.query(G, predicate='dwithin', distance=0.006); bad |= {own[k] for a, b in zip(A, B) if own[a][0] != own[b][0] for k in (a, b)}
        for r, P in enumerate(rings):                    # a side that swings away from a corner of the model's own contour
            mine = [k for k, o in enumerate(own) if o[0] == r]; D = np.array([[G[k].distance(x) for k in mine] for x in shapely.points(np.asarray(P, float)[:, :2])])
            bad |= {own[mine[int(np.argmin(d))]] for d in D if d.min() > 0.018}
        bad |= {o for o, g in zip(own, G) if not g.is_simple and not (len(arcs(rings[o[0]])) == 1)}
        hit = False
        for r, P in enumerate(rings):
            S = arcs(P); new = []
            for i, s in enumerate(S):
                if (r, i) in bad and s[0] == 's':
                    q = s[5]; new += [('l', np.asarray(q[j], float), np.asarray(q[j + 1], float)) for j in range(len(q) - 1)]; hit = True
                else:
                    new.append(s)
            if len(new) != len(S):
                HEALED[np.asarray(P, float).tobytes(), SMOOTH[0], TRUE[0]] = new
        if not hit:
            return did
        did = True
    return did


def _sides(T):
    out = []; put = lambda p, q: out.append(('l', p, q)) if np.linalg.norm(np.asarray(q) - p) > 1e-6 else None
    for kind, S in T:
        S = smooth_open(S) if kind == 'free' else [('s', x[1], x[2], spline(x[3]), len(x[3]) - 1, x[3]) if x[0] == 'p' else x for x in S]
        for x in S:
            if out and np.linalg.norm(x[1] - curves.end_of(out[-1])) > 1e-6:
                put(curves.end_of(out[-1]), x[1])          # two curves that pass each other by a hair: joined
            out.append(x)
    if np.linalg.norm(out[0][1] - curves.end_of(out[-1])) > 1e-6:
        put(curves.end_of(out[-1]), out[0][1])
    return out


def through3(p, m, q):
    """(centre, radius) of the circle through three points"""
    A = 2 * np.array([m - p, q - p]); d = np.linalg.det(A)
    if abs(d) < 1e-12:
        return None, 0.0
    c = np.linalg.solve(A, [m @ m - p @ p, q @ q - p @ p]); return c, float(np.linalg.norm(p - c))


def grown(P):
    """the contour read once more where its points stand unevenly (an outline set off from a polygon that stood for a circle): the
    longest runs of points on one circle to within LOOSE become its arcs, the rest as smooth_open"""
    P = np.asarray(P, float); P = P[np.linalg.norm(np.roll(P, -1, 0) - P, axis=1) > 1e-6]; e = np.roll(P, -1, 0) - P; L = np.linalg.norm(e, axis=1); a = np.arctan2(e[:, 1], e[:, 0]); n = len(P)
    turn = (np.roll(a, -1) - a + math.pi) % (2 * math.pi) - math.pi; P = np.roll(P, -int(np.argmax(np.maximum(np.abs(turn) * 5, L / L.max()))) - 1, 0)
    return grown_open(np.vstack([P, P[:1]]))


def grown_open(Q):
    e = np.diff(Q, axis=0); L = np.linalg.norm(e, axis=1); a = np.arctan2(e[:, 1], e[:, 0]); turn = (np.diff(a) + math.pi) % (2 * math.pi) - math.pi; n = len(L); out = []; free = [Q[0]]; i = 0

    def fits(i, k):                                      # sides i .. i+k-1
        X = Q[i:i + k + 1]; w = turn[i:i + k - 1]
        if k < 5 or i + k > n or np.abs(w).max() > math.radians(16) or w.min() < -0.02 and w.max() > 0.02 or abs(w.sum()) > 5.9:
            return None
        c, r = through3(X[0], X[len(X) // 2], X[-1])
        if c is None or r > 400 or np.abs(np.linalg.norm(X - c, axis=1) - r).max() > LOOSE or L[i:i + k].max() > 0.3 * r or abs(w.sum()) < math.radians(8):
            return None
        m = c + (lambda v: v / np.linalg.norm(v) * r)(X[len(X) // 2] - c); return ('a', X[0], m, X[-1], c, r, max(4, int(abs(w.sum()) / math.radians(6))))
    while i < n:
        best = None
        for k in (5, 8, 12, 20, 32):
            if fits(i, k):
                best = k; break
        if best:
            while best < n - i and fits(i, min(n - i, best * 2)):
                best = min(n - i, best * 2)
            hi = min(n - i, best * 2)
            while hi - best > 1:
                m = (best + hi) // 2
                best, hi = (m, hi) if fits(i, m) else (best, m)
            if len(free) > 1:
                out += smooth_open(free)
            out.append(fits(i, best)); i += best; free = [Q[i]]
        else:
            i += 1; free.append(Q[i])
    return out + (smooth_open(free) if len(free) > 1 else [])


def bends(P):
    """the shorter of the two readings"""
    S = _bends(P)
    if len(S) > 24 and SMOOTH[0] and sum(s[0] == 'l' for s in S) > 12:
        G = grown(P)
        if len(G) < 0.7 * len(S):
            return G
    return S


def _bends(P):
    """rounds(P), and what bends evenly without being a circle (a letter's outline, a branch, an involute) as one smooth curve
    through the model's points: ('s', p, q, curve, n)"""
    S = rounds(P)
    if len(S) > 40:                                      # the points of two outlines on one line: those that say nothing dropped
        q = np.array(Polygon(P).simplify(0.0015).exterior.coords)[:-1]
        if Polygon(P).exterior.is_ccw != Polygon(q).exterior.is_ccw:
            q = q[::-1]
        c = _ring(q); S = c if c else rounds(q)
    n = len(S)
    if not SMOOTH[0] or n < MIN_CURVE or S[0][0] == 'c':
        return S
    line = [s[0] == 'l' for s in S]; e = np.array([np.asarray(s[2]) - s[1] if s[0] == 'l' else (1.0, 0.0) for s in S], float)
    L = np.linalg.norm(e, axis=1); a = np.arctan2(e[:, 1], e[:, 0])
    def on(i):                                           # side i runs smoothly into the next
        j = (i + 1) % n
        return line[i] and line[j] and runs_on(L[i], L[j], (a[j] - a[i] + math.pi) % (2 * math.pi) - math.pi)
    J = [on(i) for i in range(n)]
    st = next((i for i in range(n) if not J[i - 1]), None)
    if st is None:                                       # smooth all round: cut at the longest way across, two curves
        st = 0; J[n // 2 - 1] = J[n - 1] = False
    out = []; k = 0
    while k < n:
        i = (st + k) % n; m = 1
        while k + m < n and J[(i + m - 1) % n]:
            m += 1
        if m < MIN_CURVE or not line[i]:
            out += [S[(i + j) % n] for j in range(m)]
        else:
            pts = [S[(i + j) % n][1] for j in range(m)] + [S[(i + m - 1) % n][2]]; G = grown_open(np.array(pts)) if m >= 8 else []
            out += G if 0 < len(G) <= 3 and any(g[0] == 'a' for g in G) else [('s', pts[0], pts[-1], spline(pts), m, pts)]
        k += m
    return out


def _ring(P):
    """[a circle], where all points lie on one, however unevenly"""
    if len(P) < 24:
        return None
    A = np.c_[2 * P, np.ones(len(P))]; x, y, k = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]; c = np.array([x, y]); r = math.sqrt(k + x * x + y * y)
    if np.abs(np.linalg.norm(P - c, axis=1) - r).max() > 2e-3 or np.linalg.norm(np.roll(P, -1, 0) - P, axis=1).max() > 0.5 * r:
        return None
    d = P[0] - c; return [('c', c + d / np.linalg.norm(d) * r, c, r, len(P), bool(np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1]) > 0))]


def spline(pts):
    """the curve through the points (and through nothing else: cubic, its parameter by the length of the chords)"""
    H = HArray1_gp_Pnt(1, len(pts))
    for i, p in enumerate(pts):
        H.SetValue(i + 1, gp_Pnt(float(p[0]), float(p[1]), 0.0))
    it = GeomAPI_Interpolate(H, False, 1e-7); it.Perform()
    return it.Curve()


CHOSEN = {}                                  # the sides the faces were really made with: the fine mesh of the check stands on the same ones


def refined(P, f, chosen=False):
    """the contour with f times the sides on its arcs (for the check)"""
    out = []; S = CHOSEN.get(np.asarray(P, float).tobytes()) if chosen else None
    for s in arcs(P) if S is None else S:
        if s[0] == 'l':
            out.append(s[1])
        elif s[0] == 'c':
            _, p, c, r, n, ccw = s; a0 = math.atan2(*(p - c)[::-1]); g = 1 if ccw else -1
            out += [c + r * np.array([math.cos(a0 + g * 2 * math.pi * j / (n * f)), math.sin(a0 + g * 2 * math.pi * j / (n * f))]) for j in range(n * f)]
        elif s[0] == 'b':
            out += list(curves.Bez(s[3]).at(np.arange(2 * f) / (2 * f)))
        elif s[0] == 's':
            c, n = s[3], s[4]; u0, u1 = c.FirstParameter(), c.LastParameter()
            out += [np.array([q.X(), q.Y()]) for q in (c.Value(u0 + (u1 - u0) * j / (n * f)) for j in range(n * f))]
        else:
            _, p, mid, q, c, r, n = s; a = [math.atan2(*(x - c)[::-1]) for x in (p, mid, q)]
            u = (a[1] - a[0] + math.pi) % (2 * math.pi) - math.pi; g = 1 if u > 0 else -1; w = (g * (a[2] - a[0])) % (2 * math.pi) * g
            out += [c + r * np.array([math.cos(a[0] + w * j / (n * f)), math.sin(a[0] + w * j / (n * f))]) for j in range(n * f)]
    return np.array(out)


def pt(p, z=0.0):
    return gp_Pnt(float(p[0]), float(p[1]), float(z))


def wire(P, z=0.0, f=lambda x, y, z: gp_Pnt(float(x), float(y), float(z)), exact=True):
    """the contour as a wire at height z (f puts its points in space)"""
    mk = BRepBuilderAPI_MakeWire(); S = arcs(P) if exact else [('l', P[i], P[(i + 1) % len(P)]) for i in range(len(P))]
    if S and S[0][0] == 'c':
        _, p, c, r, n, ccw = S[0]; q = 2 * c - p; o = np.array([-(p - c)[1], (p - c)[0]]) * (1 if ccw else -1)
        for x, y, w in ((p, q, c + o), (q, p, c - o)):
            mk.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(f(*x, z), f(*w, z), f(*y, z)).Value()).Edge())
        return mk.Wire()
    for s in S:
        if s[0] == 'l':
            mk.Add(BRepBuilderAPI_MakeEdge(f(*s[1], z), f(*s[2], z)).Edge())
        elif s[0] == 'b':
            H = Array1_gp_Pnt(1, len(s[3]))
            for i, q in enumerate(s[3]):
                H.SetValue(i + 1, f(q[0], q[1], z))
            mk.Add(BRepBuilderAPI_MakeEdge(Geom_BezierCurve(H)).Edge())
        elif s[0] == 's':
            c = s[3].Copy()
            for i in range(1, c.NbPoles() + 1):
                q = c.Pole(i); c.SetPole(i, f(q.X(), q.Y(), z))
            mk.Add(BRepBuilderAPI_MakeEdge(c).Edge())
        else:
            mk.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(f(*s[1], z), f(*s[2], z), f(*s[3], z)).Value()).Edge())
    return mk.Wire()


def nested(polys):
    """[(outer ring, [holes])] of contours by their nesting"""
    P = [np.asarray(p, float) for p in polys if len(p) >= 3]; S = [Polygon(p).buffer(0) for p in P]
    ar = lambda p: 0.5 * float(np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]))
    out = [i for i in range(len(P)) if ar(P[i]) > 0]; hol = [i for i in range(len(P)) if ar(P[i]) < 0]
    res = {i: [] for i in out}
    for h in hol:
        q = S[h]; host = [i for i in out if S[i].area > q.area and S[i].buffer(1e-6).contains(q)]           # all of the hole, not a point of it: an island may lie there
        res[min(host, key=lambda i: S[i].area)].append(h)
    return [(P[i], [P[h] for h in hs]) for i, hs in res.items()]


def face(o, holes, f=None, ex=True):
    kw = dict(exact=ex) if f is None else dict(f=f, exact=ex)
    mk = BRepBuilderAPI_MakeFace(wire(o, **kw), True)
    for h in holes:
        mk.Add(TopoDS.Wire(wire(h, **kw)))
    return mk.Face()


def figure(polys):
    """the contours as one clean figure (even-odd, whatever touches or crosses itself put right)"""
    import shapely
    w = Polygon()
    for p in polys:
        if len(p) >= 3:
            w = w.symmetric_difference(shapely.make_valid(Polygon(p)))
    return w


def planes(polys, z=0.0, exact=True):
    """the contours as flat faces at height z, each by itself: with smooth curves; if they would cross each other, with arcs only;
    if not so either, with straight sides; where rings touch, the figure is cut into clean ones"""
    area = lambda f: (lambda g: (BRepGProp.SurfaceProperties_s(f, g, 1e-6), g.Mass())[1])(GProp_GProps())       # to a given precision: by default a face with many-pieced edges is off by 0.1 %, and good curves were refused (rev. 0.23)
    up = lambda x, y, _: gp_Pnt(float(x), float(y), float(z))
    keep = SMOOTH[0], TRUE[0]; modes = [(ex, sm, tr) for ex, sm, tr in ((True, True, True), (True, True, False), (True, False, False), (False, False, False)) if (exact or not ex) and (keep[0] or not sm) and (not tr or keep[1] and CURVES[0])]
    out = []; groups = nested(polys); total = 0.0
    for o, hs in groups:
        rings = [o, *hs]; f = None
        def made(ex):
            want = figure([refined(p, 64) for p in rings]).area if ex else figure(rings).area; g = face(o, hs, f=up, ex=ex)
            good = BRepCheck_Analyzer(g).IsValid() and abs(area(g) - want) < 2e-4 * max(want, 1e-3) and abs(want / figure(rings).area - 1) < 0.05
            if good and ex:                              # and no corner of the model's own contour far from it
                import shapely
                D = shapely.MultiLineString([(lambda q: np.vstack([q, q[:1]]))(refined(p, 64)) for p in rings])
                if shapely.distance(shapely.points(np.concatenate([np.asarray(p, float)[:, :2] for p in rings])), D).max() > 0.02:
                    return None
            if good and ex and abs(meshed(g)[1] / want - 1) > 2e-3 and all(q[0] == 'l' for p in rings for q in arcs(p)):
                for p in rings:                          # a star of straight sides: the kernel's net fills it whole, and so would a program that shows the file; with a point in the middle of each side it does not
                    HEALED[np.asarray(p, float).tobytes(), SMOOTH[0], TRUE[0]] = [x for q in arcs(p) for x in (('l', q[1], (np.asarray(q[1]) + q[2]) / 2), ('l', (np.asarray(q[1]) + q[2]) / 2, q[2]))]
                g = face(o, hs, f=up, ex=ex); good = BRepCheck_Analyzer(g).IsValid() and abs(area(g) - want) < 2e-4 * want
            return g if good and abs(meshed(g)[1] / want - 1) < 2e-3 else None

        def sound(ex):
            try:
                return made(ex)
            except Exception:
                return None
        for ex, SMOOTH[0], TRUE[0], again in [m + (k,) for m in modes for k in ((0, 1, 2) if m[1] else (0,))]:
            try:
                if again == 1 and not heal(rings) or again == 2 and not loosen(rings, lambda: sound(ex) is not None):
                    continue
            except Exception:
                continue
            f = sound(ex)
            if f is not None:
                STAT['true' if TRUE[0] else 'smooth' if SMOOTH[0] else 'arcs' if ex else 'straight'] += 1
                for p in rings:
                    CHOSEN[np.asarray(p, float).tobytes()] = arcs(p) if ex else [('l', p[i], p[(i + 1) % len(p)]) for i in range(len(p))]
                break
        SMOOTH[0], TRUE[0] = keep
        if f is None:
            out = None; break
        out.append(f); total += figure(rings).area
    want = figure(polys)
    if out and abs(total - want.area) < 1e-4 * want.area:
        return out
    w = want.buffer(-2e-5, join_style=2).buffer(2e-5, join_style=2).simplify(1e-6); out = []
    for g in getattr(w, 'geoms', [w]):
        if g.area > 1e-6:
            out.append(face(np.array(g.exterior.coords)[:-1], [np.array(q.coords)[:-1] for q in g.interiors], f=up, ex=False))
    return out


# ------------------------------------------------------------------------------------------------ bodies
def solids(s):
    e = TopExp_Explorer(s, TopAbs_SOLID); out = []
    while e.More():
        out.append(e.Current()); e.Next()
    return out


def net(s, lin, ang):
    """(volume, surface, faces without a net, box) of the body's net of triangles"""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.BRep import BRep_Tool
    BRepTools.Clean_s(s); BRepMesh_IncrementalMesh(s, lin, False, ang, False); e = TopExp_Explorer(s, TopAbs_FACE); v = a = 0.0; bare = 0; lo = np.full(3, np.inf); hi = -lo
    while e.More():
        F = TopoDS.Face(e.Current()); L = TopLoc_Location(); T = BRep_Tool.Triangulation_s(F, L); e.Next()
        if T is None:
            bare += 1; continue
        G = L.Transformation(); n = T.NbNodes(); P = np.empty((n, 3))
        for i in range(1, n + 1):
            q = T.Node(i); P[i - 1] = q.X(), q.Y(), q.Z()
        if not L.IsIdentity():
            M = np.array([[G.Value(r, c) for c in (1, 2, 3, 4)] for r in (1, 2, 3)]); P = P @ M[:, :3].T + M[:, 3]
        K = np.array([T.Triangle(i).Get() for i in range(1, T.NbTriangles() + 1)]) - 1; lo = np.minimum(lo, P.min(0)); hi = np.maximum(hi, P.max(0))
        if F.Orientation() == TopAbs_REVERSED:
            K = K[:, ::-1]
        x, y, z = (P[K[:, k]] for k in range(3)); c = np.cross(y - x, z - x); a += np.linalg.norm(c, axis=1).sum() / 2; v += np.einsum('ij,ij->i', x, c).sum() / 6
    BRepTools.Clean_s(s); return float(v), float(a), bare, np.r_[lo, hi]


def meshed(s, lin=0.003, ang=0.12):
    """(volume, surface) by a fine net of triangles. The kernel's own integrals will not do: the plain ones miss bodies with curved
    walls by up to 2 % (sound bodies were taken for broken ones, rev. 0.23), those to a given precision never end on some faces"""
    return net(s, lin, ang)[:2]


def kinds(s):
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    e = TopExp_Explorer(s, TopAbs_FACE); out = set()
    while e.More():
        out.add(str(BRepAdaptor_Surface(TopoDS.Face(e.Current())).GetType()).split('_')[-1]); e.Next()
    return out


def rough(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return g.Mass()


_MEASURED = []


def measured(s):
    """meshed(), once for a body however moved"""
    if s.ShapeType() != TopAbs_SOLID:
        g = [measured(x) for x in solids(s)]; return sum(x[0] for x in g), sum(x[1] for x in g)
    for x, r in _MEASURED:
        if x.IsPartner(s):
            return r
    r = meshed(s); g = rough(s)
    if all(k in ('Plane', 'Cylinder', 'Cone', 'Sphere') for k in kinds(s)):       # there the integral is exact, and the net is not always (a comb's long back between its teeth)
        q = GProp_GProps(); BRepGProp.SurfaceProperties_s(s, q); r = (g, q.Mass())
    if abs(r[0] - g) > 5e-4 * abs(g):                    # one of the two has slipped: the net over a face can too. More nets: the one the integral agrees with, else the middle one of the three
        R = [r, meshed(s, 0.008, 0.2)]
        if min(abs(x[0] - g) for x in R) > 5e-4 * abs(g):    # both nets can slip alike (a comb with notches: 0.6 % too much)
            R.append(meshed(s, 0.0013, 0.07))
        near = min(R, key=lambda x: abs(x[0] - g)); r = near if abs(near[0] - g) < 5e-4 * abs(g) else sorted(R)[1]
    _MEASURED.append((s, r)); return r


def volume(s, eps=None):
    return measured(s)[0]


def forget(t):
    """all that was kept for one part"""
    for d in (_MEASURED, _TRACED, HEALED, CHOSEN):
        d.clear()
    todo = [t]; seen = set()
    while todo:
        n = todo.pop()
        if id(n) not in seen:
            seen.add(id(n)); n.memo.clear(); todo.extend(n.kids)


def props(s):
    """volume, surface, centre (the centre is only for telling pieces apart: the plain one does)"""
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); c = g.CentreOfMass(); return (*measured(s), np.array([c.X(), c.Y(), c.Z()]))


def compound(ss):
    c = TopoDS_Compound(); b = BRep_Builder(); b.MakeCompound(c)
    for s in ss:
        b.Add(c, s)
    return c


SINGLY = 0.35                                # the try in which many bodies are joined one by one: all at once the kernel may lose a piece (a comb of 34 teeth, rev. 0.23)


def boolean(kind, a, bs, pair=False):
    """pair: a step of a joining one by one, not to be taken apart again"""
    A, B = TopTools_ListOfShape(), TopTools_ListOfShape()
    for x in solids(a):
        A.Append(x)
    for b in bs:
        for x in solids(b):
            B.Append(x)
    A_, B_ = solids(a), [x for b in bs for x in solids(b)]
    if B.Size() == 0:
        return a
    if A.Size() == 0:
        return compound([s for b in bs for s in solids(b)]) if kind == 'add' else a
    if kind == 'add' and not pair and TURN[0] == SINGLY and A.Size() + B.Size() > 2:
        parts = A_ + B_; s = parts[0]
        for x in parts[1:]:
            s = boolean('add', s, [x], pair=True)
        return s
    last = None; va = sum(rough(x) for x in A_); vb = [rough(x) for x in B_]
    sane = lambda x: (lambda v: {'add': max([va] + vb) * (1 - 0.03) - 1e-9 <= v <= (va + sum(vb)) * (1 + 0.03), 'sub': va - sum(vb) - 0.03 * va <= v <= va * (1 + 0.03),
                                 'and': v <= va * (1 + 0.03)}[kind])(rough(x))
    for fuzzy in (FUZZY, 1e-6, 1e-4, 5e-6, 3e-4):      # a tangent meeting may leave a broken wire at one tolerance and none at the next
        op = {'add': BRepAlgoAPI_Fuse, 'sub': BRepAlgoAPI_Cut, 'and': BRepAlgoAPI_Common}[kind]()
        op.SetArguments(A); op.SetTools(B); op.SetFuzzyValue(fuzzy); op.SetRunParallel(False); op.SetNonDestructive(True); op.Build()
        if not op.IsDone():
            continue
        raw = op.Shape(); u = unify(raw); last = last or u
        for x in (u, raw):
            if BRepCheck_Analyzer(x).IsValid() and sane(x):
                return x
    if kind == 'add' and not pair and A.Size() + B.Size() > 2:            # one after another, in the other order
        parts = [x for b in reversed(bs) for x in solids(b)] + solids(a); s = parts[0]
        for x in parts[1:]:
            s = boolean('add', s, [x], pair=True)
        if BRepCheck_Analyzer(s).IsValid() and sane(s):
            return s
    if last is None:
        raise RuntimeError(f'{kind}: the boolean failed')
    return last


def unify(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, False); u.SetLinearTolerance(1e-5); u.SetAngularTolerance(1e-6)
    try:
        u.Build()
    except Exception:                                    # the kernel's own slip on some faces (a vector of no length): the body as the boolean left it
        return s
    return u.Shape()


def moved(s, A):
    M = A[:3, :3]; t = A[:3, 3]; g = M.T @ M; k = float(np.trace(g)) / 3
    if np.abs(g - k * np.eye(3)).max() < 1e-7:
        T = gp_Trsf()
        if abs(k - 1) < 1e-7 and np.linalg.det(M) > 0:
            U, _, Vt = np.linalg.svd(M); M = U @ Vt
            T.SetValues(*[float(x) for i in range(3) for x in (*M[i], t[i])]); return s.Moved(TopLoc_Location(T))
        T.SetValues(*[float(x) for i in range(3) for x in (*M[i], t[i])]); return BRepBuilderAPI_Transform(s, T, True).Shape()
    G = gp_GTrsf(); G.SetVectorialPart(gp_Mat(*[float(x) for x in M.ravel()])); G.SetTranslationPart(gp_XYZ(*map(float, t)))
    return BRepBuilderAPI_GTransform(s, G, True).Shape()


def polyhedron(m):
    """a body of ready triangles: its flat sides joined"""
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float); T = np.asarray(M.tri_verts)
    sew = BRepBuilderAPI_Sewing(1e-5)
    P = [gp_Pnt(*map(float, v)) for v in V]
    for a, b, c in T:
        mk = BRepBuilderAPI_MakeWire()
        for i, j in ((a, b), (b, c), (c, a)):
            if P[i].Distance(P[j]) < 1e-7:
                break
            mk.Add(BRepBuilderAPI_MakeEdge(P[i], P[j]).Edge())
        else:
            f = BRepBuilderAPI_MakeFace(mk.Wire(), True)
            if f.IsDone():
                sew.Add(f.Face())
    sew.Perform(); e = TopExp_Explorer(sew.SewedShape(), TopAbs_SHELL); out = []
    while e.More():
        s = BRepBuilderAPI_MakeSolid(TopoDS.Shell(e.Current())).Solid(); fx = ShapeFix_Solid(s); fx.Perform(); out.append(fx.Solid()); e.Next()
    s = compound(out)
    return unify(s) if len(T) < 6000 else s


def hull2(circles):
    """the hull of circles [(x, y, r, n)]: its contour, the arcs as long runs of short equal sides that arcs() finds again"""
    N = 1440
    if len(circles) == 1:
        x, y, r, _ = circles[0]; return np.array([(x + r * math.cos(2 * math.pi * i / 360), y + r * math.sin(2 * math.pi * i / 360)) for i in range(360)])
    pts = np.array([(x + r * math.cos(2 * math.pi * i / N), y + r * math.sin(2 * math.pi * i / N), k) for k, (x, y, r, _) in enumerate(circles) for i in range(N if r else 1)])
    H = MultiPoint(pts[:, :2]).convex_hull; ring = np.array(H.exterior.coords)[:-1]
    if not H.exterior.is_ccw:
        ring = ring[::-1]
    key = {(round(x, 9), round(y, 9)): int(k) for x, y, k in pts[::-1]}
    own = [key[round(x, 9), round(y, 9)] for x, y in ring]; run = [k for i, k in enumerate(own) if k != own[i - 1]]
    if len(run) < 2:
        return ring
    out = []; n = len(run); turn = []                          # the true tangents from circle to circle: the angle of each one's normal
    for i in range(n):
        (x0, y0, r0, _), (x1, y1, r1, _) = circles[run[i]], circles[run[(i + 1) % n]]; d = math.hypot(x1 - x0, y1 - y0)
        turn.append(math.atan2(y1 - y0, x1 - x0) - math.acos(max(-1.0, min(1.0, (r0 - r1) / d))))
    for i in range(n):
        x, y, r, _ = circles[run[i]]
        if not r:
            out.append((x, y)); continue
        w = (turn[i] - turn[i - 1]) % (2 * math.pi); m = max(8, int(w / math.radians(1)))
        if w < 1e-4 or w > 2 * math.pi - 1e-4:
            m, w = 0, 0.0
        out += [(x + r * math.cos(turn[i - 1] + w * k / max(m, 1)), y + r * math.sin(turn[i - 1] + w * k / max(m, 1))) for k in range(m + 1)]
    out = np.array(out)
    return out if abs(Polygon(out).area / H.area - 1) < 1e-4 and Polygon(out).is_valid else ring


def standing(t):
    """what a hull is made of, where it is a straight body: round bodies and boxes with one axis and one pair of ends, or round
    bodies one behind another on one line: (frame, z0, z1, circles) or None"""
    leaves = []

    def go(n, A):
        if n.op == 'move':
            go(n.kids[0], A @ n.p)
        elif n.op == 'add':
            for k in n.kids:
                go(k, A)
        else:
            leaves.append((n, A))
    for k in t.kids:
        go(k, np.eye(4))
    if any(n.op not in ('cyl', 'box') or n.op == 'cyl' and abs(n.p[0] - n.p[1]) > 1e-9 for n, _ in leaves):
        return None
    cy = [x for x in leaves if x[0].op == 'cyl']
    if not cy:
        return None
    A0 = cy[0][1]
    if np.abs(A0[:3, :3].T @ A0[:3, :3] - np.eye(3)).max() > 1e-7:
        return None
    I = np.linalg.inv(A0); C = []; Z = []
    for n, A in leaves:
        B = I @ A
        if n.op == 'cyl':
            r, _, z0, z1, seg = n.p; ax = B[:3, 2]; c = B[:3, 3]
            if abs(abs(ax[2]) - 1) > 1e-9:
                return None
            C.append((c[0], c[1], r, seg)); Z.append(sorted((c[2] + ax[2] * z0, c[2] + ax[2] * z1)))
        else:
            a, b = n.p; q = np.array([[x, y, z, 1.0] for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])]) @ B.T
            z = np.unique(np.round(q[:, 2], 6))
            if len(z) != 2:
                return None
            C += [(x, y, 0.0, 0) for x, y in q[:, :2]]; Z.append([float(z[0]), float(z[1])])
    Z = np.array(Z)
    if np.ptp(Z, axis=0).max() < 1e-5:
        return A0, Z[0][0], Z[0][1], C
    if len(cy) == len(leaves) and max(np.ptp([c[k] for c in C]) for k in (0, 1, 2)) < 1e-6:
        return A0, Z[:, 0].min(), Z[:, 1].max(), C[:1]
    return None


def flat(t, op):
    """a chain of one operation as a list: a + b + c, a - b - c"""
    if op == 'add':
        return [y for k in t.kids for y in (flat(k, 'add') if k.op == 'add' else [k])]
    k = t.kids[0]
    return (flat(k, 'sub') if k.op == 'sub' else [k]) + list(t.kids[1:])


def frustum(p, q, r0, r1):
    return BRepPrimAPI_MakeCone(gp_Ax2(p, gp_Dir(0, 0, 1)), r0, r1, q).Shape()


def stacked(ks):
    """two plates of one outline lying on each other (an inlay with its deeper middle) without a boolean: the figures they share go
    through both, the rest stay where they are; None where the plates are not like that"""
    if len(ks) != 2:
        return None
    pl = []
    for k in ks:
        A = np.eye(4)
        while k.op == 'move':
            A = A @ k.p; k = k.kids[0]
        if k.op != 'extrude' or np.abs(np.asarray(k.p[2]) - 1).max() > 1e-9:
            return None
        pl.append((A, k.p[0], k.p[1]))
    (A, a, ha), (B, b, hb) = pl; D = np.linalg.inv(A) @ B
    if np.abs(D[:3, :3] - np.eye(3)).max() > 1e-9 or np.abs(D[:2, 3]).max() > 1e-6:
        return None
    za, zb = (0.0, ha), (D[2, 3], D[2, 3] + hb)
    if min(za[1], zb[1]) < max(za[0], zb[0]) - 1e-6:
        return None
    sig = lambda g: tuple(sorted(tuple(np.round(np.r_[np.sort(np.asarray(q), 0)[[0, -1]].ravel(), len(q), np.asarray(q).mean(0)], 4)) for q in (g[0], *g[1])))
    ga, gb = {sig(g): g for g in nested(a)}, {sig(g): g for g in nested(b)}
    both = set(ga) & set(gb)
    if not both:
        return None
    fc = [*getattr(a, 'fc', ()), *getattr(b, 'fc', ())]

    def top(g, z):
        q = shadow.Polys([g[0], *g[1]]); q.fc = fc; return solids(_extrude(q, z[1] - z[0], np.ones(2), z[0]))
    out = [x for k in both for x in top(ga[k], (min(za[0], zb[0]), max(za[1], zb[1])))]
    ra, rb = ([x for k, g in G.items() if k not in both for x in top(g, z)] for G, z in ((ga, za), (gb, zb)))
    out += solids(boolean('add', compound(ra), [compound(rb)])) if ra and rb else ra + rb           # only what differs is fused
    return moved(compound(out), A)


TURN = [0.0]


def solid(t, rep):
    """the exact body of a tree; rep counts what stayed in facets"""
    key = ('occ', TURN[0], SMOOTH[0], TRUE[0])
    if key not in t.memo:
        r = {}; t.memo[key] = (_solid(t, r), r)
    s, r = t.memo[key]
    for k, v in r.items():
        rep[k] = rep.get(k, 0) + v
    return s


def _solid(t, rep):
    op = t.op
    if op == 'empty':
        return compound([])
    if op == 'box':
        a, b = t.p
        return BRepPrimAPI_MakeBox(gp_Pnt(*map(float, a)), gp_Pnt(*map(float, b))).Shape()
    if op == 'cyl':
        r0, r1, z0, z1, n = t.p; ax = gp_Ax2(gp_Pnt(0, 0, z0), gp_Dir(0, 0, 1), gp_Dir(math.cos(TURN[0]), math.sin(TURN[0]), 0))
        if n <= 6:                                            # a prism on purpose (a hexagon)
            ring = lambda r, z: [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
            return _extrude([np.array(ring(r0, 0))], z1 - z0, np.ones(2) * r1 / r0, z0, exact=False)
        return (BRepPrimAPI_MakeCylinder(ax, r0, z1 - z0) if abs(r0 - r1) < 1e-9 else BRepPrimAPI_MakeCone(ax, r0, r1, z1 - z0)).Shape()
    if op == 'ball':
        return BRepPrimAPI_MakeSphere(t.p[0]).Shape()
    if op == 'extrude':
        return _extrude(*t.p)
    if op == 'revolve':
        polys, deg, n = t.p; out = []
        for o, hs in nested(polys):
            f = face(o, hs, f=lambda x, y, z: gp_Pnt(max(0.0, float(x)), 0.0, float(y)))
            out += solids(BRepPrimAPI_MakeRevol(f, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), math.radians(deg), True).Shape())
        return compound(out)
    if op == 'sweep':
        return _sweep(*t.p)
    if op == 'move':
        return moved(solid(t.kids[0], rep), t.p)
    if op == 'add':
        ks = flat(t, 'add'); one = stacked(ks)
        if one is not None:
            return one
        ss = [solid(k, rep) for k in ks]; return boolean('add', ss[0], ss[1:]) if len(ss) > 1 else ss[0]
    if op == 'sub':
        ks = flat(t, 'sub'); ss = [solid(k, rep) for k in ks]; return boolean('sub', ss[0], ss[1:])
    if op == 'and':
        ss = [solid(k, rep) for k in t.kids]
        for x in ss[1:]:
            ss[0] = boolean('and', ss[0], [x])
        return ss[0]
    if op == 'pick':
        ss = solids(solid(t.kids[0], rep)); want = _centre(t.p)
        return min(ss, key=lambda s: np.linalg.norm(props(s)[2] - want[1]) + abs(props(s)[0] - want[0]) ** (1 / 3))
    if op == 'hull':
        g = standing(t)
        if g:
            A, z0, z1, C = g
            return moved(_extrude([hull2(C)], z1 - z0, np.ones(2), z0), A)
        if _round(t):
            rep['hull'] = rep.get('hull', 0) + 1
        return polyhedron(t.p)
    if op == 'poly':
        return polyhedron(t.p)
    if op == 'mesh':
        rep['mesh'] = rep.get('mesh', 0) + 1
        return polyhedron(t.p[0])
    raise ValueError(op)


def _round(t):
    return t.op in ('cyl', 'ball', 'revolve', 'sweep') or any(_round(k) for k in t.kids)


def _centre(m):
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float); T = np.asarray(M.tri_verts); a, b, c = (V[T[:, k]] for k in range(3))
    v = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6
    return v.sum(), (v[:, None] * (a + b + c) / 4).sum(0) / v.sum()


def _extrude(polys, h, top=np.ones(2), z0=0.0, exact=True):
    with drawn(polys):
        return _extruded(polys, h, top, z0, exact)


def _extruded(polys, h, top, z0, exact):
    out = []
    if np.abs(np.asarray(top) - 1).max() < 1e-9:
        for f in planes(polys, z0, exact):
            out += solids(BRepPrimAPI_MakePrism(f, gp_Vec(0, 0, h)).Shape())
        return compound(out)
    for o, hs in nested(polys):                                 # a taper: side by side the same sides below and above
        def loft(q):
            t = BRepOffsetAPI_ThruSections(True, True, 1e-6); t.CheckCompatibility(False)
            even = abs(top[0] - top[1]) < 1e-9
            if min(top) < 1e-6:
                t.AddWire(wire(q, z0, exact=False)); t.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(0, 0, z0 + h)).Vertex())
            else:
                t.AddWire(wire(q, z0, exact=exact and even)); t.AddWire(wire(q, z0 + h, f=lambda x, y, z: gp_Pnt(float(x * top[0]), float(y * top[1]), float(z)), exact=exact and even))
            t.Build(); return t.Shape()
        b = loft(o)
        out += solids(boolean('sub', b, [loft(q) for q in hs]) if hs else b)
    return compound(out)


def _sweep(P, r, seg, bore=None):
    """a wire of radius r along straight pieces, a ball at every bend: by a pipe with round corners; by a union if that fails.
    bore: a hole of this radius along it, open at both ends (rev. 0.25: the housings)"""
    if bore:
        Q = [np.asarray(p, float) for p in P]; u = lambda a, b: (b - a) / np.linalg.norm(b - a)
        Q[0], Q[-1] = Q[0] - 0.5 * u(Q[0], Q[1]), Q[-1] + 0.5 * u(Q[-2], Q[-1])
        return boolean('sub', _sweep(P, r, seg), [_sweep(Q, bore, seg)])
    P = [np.asarray(p, float) for p in P]; P = [p for i, p in enumerate(P) if i == 0 or np.linalg.norm(p - P[i - 1]) > 1e-6]
    L = [float(np.linalg.norm(b - a)) for a, b in zip(P[:-1], P[1:])]; ax = gp_Ax2(gp_Pnt(*map(float, P[0])), gp_Dir(*map(float, (P[1] - P[0]) / L[0])))
    U = [(b - a) / l for a, b, l in zip(P[:-1], P[1:], L)]
    if len(P) > 3 and min(a @ b for a, b in zip(U[:-1], U[1:])) > math.cos(math.radians(32)):          # it bends smoothly: one smooth tube
        import wound
        try:
            s = wound.tube(wound.evened(P), r)
            if BRepCheck_Analyzer(s).IsValid() and abs(meshed(s, 0.03 * r, 0.6)[0] / (0.95 * math.pi * r * r * sum(L)) - 1) < 0.06:
                return s
        except Exception:
            pass
    if len(P) > 2:
        try:
            mk = BRepBuilderAPI_MakeWire()
            for a, b in zip(P[:-1], P[1:]):
                mk.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(*map(float, a)), gp_Pnt(*map(float, b))).Edge())
            sh = BRepOffsetAPI_MakePipeShell(mk.Wire()); sh.SetTransitionMode(BRepBuilderAPI_TransitionMode.BRepBuilderAPI_RoundCorner)
            sh.Add(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(ax, r)).Edge()).Wire()); sh.Build(); sh.MakeSolid(); s = sh.Shape()
            v = props(s)[0]; want = math.pi * r * r * sum(L)
            if BRepCheck_Analyzer(s).IsValid() and 0.97 < v / want < 1.01:
                return s
        except Exception:
            pass
    parts = [BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*map(float, a)), gp_Dir(*map(float, (b - a) / l))), r, l).Shape() for a, b, l in zip(P[:-1], P[1:], L)]
    parts += [moved(BRepPrimAPI_MakeSphere(r).Shape(), np.block([[np.eye(3), p[:, None]], [np.zeros((1, 3)), 1]])) for p in P[1:-1]]
    return boolean('add', parts[0], parts[1:])


# ------------------------------------------------------------------------------------------------ the check
def fine(t, f=FINE):
    """the tree on manifold3d with f times the sides where the exact body has a curve"""
    k = ('fine', f)
    if k in t.memo:
        return t.memo[k]
    m = t.memo[k] = _fine(t, f); return m


def _fine(t, f):
    op = t.op; M = R.Manifold
    if op == 'empty':
        return M()
    if op == 'box':
        a, b = t.p; return M.cube(tuple(b - a)).translate(tuple(a))
    if op == 'cyl':
        r0, r1, z0, z1, n = t.p; return M.cylinder(z1 - z0, r0, r1, n * f if n > 6 else n).translate((0, 0, z0))
    if op == 'ball':
        return M.sphere(t.p[0], t.p[1] * f)
    if op == 'extrude':
        polys, h, top = t.p; taper = abs(top[0] - top[1]) > 1e-9 or min(top) < 1e-6
        with drawn(polys):
            return R.CrossSection([p if taper else refined(p, f, True) for p in polys], R.FillRule.EvenOdd).extrude(h, 0, 0.0, tuple(top))
    if op == 'revolve':
        polys, deg, n = t.p; return R.CrossSection([refined(p, f, True) for p in polys], R.FillRule.EvenOdd).revolve(n * f, deg)
    if op == 'move':
        return fine(t.kids[0], f).transform(t.p[:3, :4])
    if op in ('add', 'sub', 'and'):
        ks = [fine(k, f) for k in t.kids]; return R.Manifold.batch_boolean(ks, {'add': R.OpType.Add, 'sub': R.OpType.Subtract, 'and': R.OpType.Intersect}[op])
    if op == 'pick':
        ss = fine(t.kids[0], f).decompose(); v, c = _centre(t.p)
        return min(ss, key=lambda s: np.linalg.norm(_centre(s)[1] - c) + abs(s.volume() - v) ** (1 / 3))
    if op == 'hull':
        g = standing(t)
        if g:
            A, z0, z1, C = g; return R.CrossSection([hull2(C)]).extrude(z1 - z0).translate((0, 0, z0)).transform(A[:3, :4])
        return t.p
    if op == 'poly':
        return t.p
    if op == 'mesh':
        return t.p[0]
    if op == 'sweep':
        P, r, seg = t.p[:3]

        def rod(P, r):
            parts = []
            for a, b in zip(P[:-1], P[1:]):
                L = float(np.linalg.norm(np.asarray(b) - a)); z = (np.asarray(b) - a) / L; e = np.eye(3)[int(np.argmin(abs(z)))]
                x = np.cross(e, z); x /= np.linalg.norm(x); parts.append(M.cylinder(L, r, r, 64).transform(np.c_[x, np.cross(z, x), z, a]))
            return R.Manifold.batch_boolean(parts + [M.sphere(r, 64).translate(tuple(map(float, p))) for p in P[1:-1]], R.OpType.Add)
        return rod(P, r) - rod(P, t.p[3]) if len(t.p) > 3 else rod(P, r)
    raise ValueError(op)


def faces(s):
    e = TopExp_Explorer(s, TopAbs_FACE); n = 0
    while e.More():
        n += 1; e.Next()
    return n


def build(t, own=None):
    """(the exact shape, report)"""
    lo, hi = sorted((fine(t).volume(), fine(t, 1).volume()))              # between the model's own sides and eight times as many
    good = lambda s: BRepCheck_Analyzer(s).IsValid() and lo - 1e-3 * hi < volume(s) < hi + 4e-3 * hi
    for TRUE[0], SMOOTH[0], TURN[0] in ((True, True, 0.0), (True, True, 0.7), (True, True, SINGLY), (False, True, 0.0), (False, True, 0.7), (False, False, 0.0), (False, False, 0.7), (False, False, 1.9), (False, False, 2.6), (False, False, 3.5), (False, False, 4.4)):            # the seam of round bodies turned aside, where it met a tangent edge
        rep = {}
        try:
            s = solid(t, rep)
        except RuntimeError:
            continue
        if good(s):
            break
        if faces(s) > 1500:                              # healing a net of thousands of sides takes hours
            continue
        fx = ShapeFix_Shape(s); fx.Perform(); s = fx.Shape()
        if good(s):
            rep['fixed'] = 1; break
    else:
        s = polyhedron(own if own is not None else fine(t, 1)); rep = dict(facets=1)
    TURN[0] = 0.0; SMOOTH[0] = TRUE[0] = True; ss = solids(s)
    return (ss[0] if len(ss) == 1 else compound(ss)), rep


def again(t):
    """the fine meshes made before the body: some curves were given up while it was built"""
    todo = [t]; seen = set()
    while todo:
        n = todo.pop()
        if id(n) not in seen:
            seen.add(id(n)); [n.memo.pop(k) for k in list(n.memo) if k[0] == 'fine']; todo.extend(n.kids)


def check(s, t, m):
    """how the exact body s stands to the tree's fine mesh and to the part's own m"""
    again(t); v, a, c = props(s); f = fine(t); fv, fa = f.volume(), f.surface_area()
    n = len(solids(s)); own = [x for x in m.decompose() if x.volume() > 1e-6]
    return dict(valid=bool(BRepCheck_Analyzer(s).IsValid()), bodies=n, own=len(own), vol=v, dv=v / fv - 1, da=a / fa - 1, mesh=m.volume() / v - 1)


def where(t, tol=1e-3, depth=0, seen=None):
    """for the hand: the deepest operations whose exact volume leaves the fine mesh's"""
    seen = set() if seen is None else seen
    if id(t) in seen:
        return False
    seen.add(id(t)); below = [where(k, tol, depth + 1, seen) for k in t.kids]
    v, f = props(solid(t, {}))[0], fine(t).volume(); bad = abs(v - f) > tol * max(abs(f), 1e-6)
    if bad and not any(below):
        print('  ', t.op, 'exact', round(v, 4), 'fine', round(f, 4), str(t.p)[:300], [k.op for k in t.kids], [round(props(solid(k, {}))[0], 3) for k in t.kids][:8])
    return bad or any(below)


def facets(s):
    """edges where two flat sides meet at a shallow angle: what is left of a curve drawn as a chain (the measure of rev. 0.23)"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Plane
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_REVERSED
    from OCP.TopExp import TopExp
    from OCP.collections import IndexedMap_TopoDS_Shape_TopTools_ShapeMapHasher as Map
    M = Map(); TopExp.MapShapes_s(s, TopAbs_EDGE, M); E = collections.defaultdict(list); e = TopExp_Explorer(s, TopAbs_FACE)
    while e.More():
        F = TopoDS.Face(e.Current()); a = BRepAdaptor_Surface(F); n = None
        if a.GetType() == GeomAbs_Plane:
            d = a.Plane().Axis().Direction(); k = (-1 if F.Orientation() == TopAbs_REVERSED else 1) * (1 if a.Plane().Direct() else -1); n = np.array([d.X(), d.Y(), d.Z()]) * k
        x = TopExp_Explorer(F, TopAbs_EDGE)
        while x.More():
            E[M.FindIndex(x.Current())].append(n); x.Next()
        e.Next()
    return sum(1 for v in E.values() if len(v) == 2 and v[0] is not None and v[1] is not None and math.cos(math.radians(24.5)) < float(v[0] @ v[1]) < math.cos(math.radians(0.5)))


def box(s):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box(); BRepBndLib.AddOptimal_s(s, b, False, False); u, v = b.CornerMin(), b.CornerMax(); return np.array([u.X(), u.Y(), u.Z(), v.X(), v.Y(), v.Z()])
