"""Where the number NNDD of a printed part goes, and the same number on the part in the machine.

A number is debossed into a flat face of the part as it is printed. All flat faces are tried, at any height and any way
round (the old search knew only the topmost and the lowest plane and text along or across the bed), the tallest digits
first: one line, then two lines of two digits. A face is taken only if
  * the digits have MARGIN round them and FLOOR of solid under them (a thin part: SHALLOW);
  * nothing of the machine that moves against the part lies on it; a face with a fixed neighbour on it comes last (the
    number is read before the part is put in);
  * on the case, it is not seen from outside: the number is for the hands of the one who builds, the case's faces stay
    clean.
The digits are relief.seg_text's straight strokes. A stroke is a groove, so what must survive the nozzle is its width and
the walls between the strokes: 0.8 mm while the digits are 4 mm high and more, 0.5 mm in the smaller ones, 0.6 mm on the
bed (the first layer is squeezed out into the grooves). Under 2.6 mm (3 mm on the bed) the walls inside 0 and 8 would be
thinner than one line of a 0.4 mm nozzle: that is the smallest number there is.

A part without room for four digits has no number. The code combs (a band 1.6 mm wide and teeth of 2.2 mm) have notches
across the edge instead, as many as the comb's position on the font ring, 1 to 11, in fives (reader.comb_notches): a
line of the mark is then a row of '|'. The type blocks of the swap font sets have the set's number after their own, 1320-07.

place(...) -> a mark: dict(t=lines, h=height, s=stroke, d=depth, A=3x4 matrix from the text's plane (x right, y up, z out
of the part) to the mesh). register() finds how the printed piece lies in the machine; cut() debosses marks into a mesh.
gen/model/numbers.json {part: [marks in the machine's coordinates at rest]} is what the GLB, the STEP files and the two
pages take the numbers from."""
import numpy as np
from shapely import affinity
from shapely.geometry import Polygon, box as sbox
from shapely.ops import unary_union, polylabel
from shapely.prepared import prep
import geo
import relief

HEIGHTS = (6.0, 5.0, 4.0, 3.5, 3.0, 2.6)
BED_MIN = 3.0
MARGIN = 0.7
DEEP = (0.6, 1.2)           # depth of the digits, solid left under them
SHALLOW = (0.4, 0.8)        # a part too thin for that: two layers
NOTCH_PITCH = 2.4           # the notches of a code comb


def stroke(h, bed):
    return max(0.8, 0.13 * h) if h >= 4.0 else (0.6 if bed else 0.5)


def outline(lines, h, s):
    """the lines of digits as one shape about the origin; notches ('|||||||'): bars h long and s wide, a wider space after five"""
    if lines[0][0] == '|':
        x = [NOTCH_PITCH * (i + i // 5) for i in range(len(lines[0]))]
        return unary_union([sbox(a - x[-1] / 2 - s / 2, -h / 2, a - x[-1] / 2 + s / 2, h / 2) for a in x])
    step = 1.35 * h + 0.2
    gs = []
    for i, t in enumerate(lines):
        g = relief.seg_text(t, h, s)
        b = g.bounds
        gs.append(affinity.translate(g, -(b[0] + b[2]) / 2, -h / 2 + step * ((len(lines) - 1) / 2 - i)))
    return unary_union(gs)


def cutter(mark, over=0.6):
    """the solid that debosses the mark (it stands `over` out of the face)"""
    cs = geo.shapely_to_cs(outline(mark['t'], mark['h'], mark['s']))
    return cs.extrude(mark['d'] + over).translate((0, 0, -mark['d'])).transform(np.asarray(mark['A'], float))


def cut(mesh, marks):
    for k in marks:
        mesh = mesh - cutter(k)
    return mesh


# ---------------------------------------------------------------- the piece in the machine
def register(V, F, W, G, tol=0.03):
    """The rigid motion (R, t) that lays the piece (V, F) on the mesh (W, G) it is a part of: V @ R.T + t. Found from equal
    triangles, the largest first, and held against the vertices; None if there is none."""
    from scipy.spatial import cKDTree
    V, W = np.asarray(V, float), np.asarray(W, float)
    if len(V) == len(W) and np.abs(V - W).max() < 1e-6:
        return np.eye(3), np.zeros(3)

    def tri(X, H):
        T = X[H]
        L = np.stack([np.linalg.norm(T[:, (i + 2) % 3] - T[:, (i + 1) % 3], axis=1) for i in range(3)], 1)
        a = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
        k = np.argmin(L, 1)                                    # the shortest side first, the order round kept
        ix = (k[:, None] + np.arange(3)) % 3
        return np.take_along_axis(T, ix[:, :, None], 1), np.take_along_axis(L, ix, 1), a
    Tv, Lv, av = tri(V, F)
    Tw, Lw, aw = tri(W, G)
    kd, ends, own = cKDTree(Lw), cKDTree(W), cKDTree(V)
    rng = np.random.default_rng(0)
    some = lambda X: X if len(X) < 500 else X[rng.choice(len(X), 500, replace=False)]
    probe, back = some(V), some(W)                              # a wall is printed with its silver inlays: the mesh is then in the piece
    best = (0.0, None)
    for i in np.argsort(-av)[:60]:
        for j in sorted(kd.query_ball_point(Lv[i], 0.02), key=lambda j: abs(aw[j] - av[i]))[:40]:
            P, Q = Tv[i], Tw[j]
            cp, cq = P.mean(0), Q.mean(0)
            U, _, Vt = np.linalg.svd((P - cp).T @ (Q - cq))
            R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
            t = cq - R @ cp
            if np.abs(P @ R.T + t - Q).max() > tol:
                continue
            ok = max((ends.query(probe @ R.T + t, distance_upper_bound=tol)[0] < tol).mean(),
                     (own.query((back - t) @ R, distance_upper_bound=tol)[0] < tol).mean())
            if ok > best[0]:
                best = (ok, (R, t))
                if ok > 0.97:
                    return best[1]
    return best[1] if best[0] > 0.4 else None


# ---------------------------------------------------------------- the faces
def _planes(V, F):
    """the flat faces: (outward normal, a point, triangles), the largest first"""
    T = V[F]
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    a = np.linalg.norm(n, axis=1)
    keep = a > 1e-9
    T, n, a = T[keep], n[keep] / a[keep, None], a[keep] / 2
    d = (T[:, 0] * n).sum(1)
    key = np.round(np.c_[n * 200, d * 50]).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    A = np.bincount(inv, a)
    out = []
    for k in np.argsort(-A)[:24]:
        if A[k] < 12.0:
            break
        i = np.flatnonzero(inv == k)
        j = i[np.argmax(a[i])]
        out.append((n[j], T[j, 0], T[i], A[k]))
    return out


def _frame(n):
    """right-handed axes with z along n: on an upright face the digits stand; on a face looking up or down x is the bed's x"""
    if abs(n[2]) < 0.9:
        x = np.cross((0.0, 0.0, 1.0), n)
        x /= np.linalg.norm(x)
        return np.stack([x, np.cross(n, x), n], 1)
    x = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    x = x - n * (x @ n)
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(n, x), n], 1)


def _section(mesh, B, o, z):
    """the part cut `z` under the face, in the face's plane"""
    M = np.c_[B.T, -B.T @ o]                                    # world -> face
    cs = mesh.transform(M).slice(-z)
    ps = [Polygon(p) for p in cs.to_polygons() if len(p) > 2]
    g = None
    for p in sorted(ps, key=lambda p: -p.area):
        p = p.buffer(0)
        g = p if g is None else g.symmetric_difference(p)
    return g


def _fit(region, g, limit=500):
    """where the shape g goes in the region, nearest its widest place: (x, y) or None"""
    b = g.bounds
    w, h = b[2] - b[0], b[3] - b[1]
    pr = prep(region)
    for p in sorted(getattr(region, 'geoms', [region]), key=lambda p: -p.area)[:4]:
        if p.area < w * h or p.buffer(-0.49 * min(w, h)).is_empty:
            continue
        c = polylabel(p, 0.2)
        q = p.bounds
        X, Y = np.meshgrid(np.arange(q[0] + w / 2, q[2] - w / 2 + 1e-6, 0.8), np.arange(q[1] + h / 2, q[3] - h / 2 + 1e-6, 0.8))
        C = np.r_[[[c.x, c.y]], np.c_[X.ravel(), Y.ravel()]]
        for x, y in C[np.argsort(((C - (c.x, c.y)) ** 2).sum(1))[:limit]]:
            if pr.contains(sbox(x - w / 2, y - h / 2, x + w / 2, y + h / 2)):
                return float(x), float(y)
    return None


def _angles(region):
    """0 and the way the region's largest piece lies"""
    p = max(getattr(region, 'geoms', [region]), key=lambda p: p.area)
    r = p.minimum_rotated_rectangle
    if r.geom_type != 'Polygon':
        return [0.0]
    c = np.asarray(r.exterior.coords)
    e = c[1:3] - c[0:2]
    v = e[np.argmax((e ** 2).sum(1))]
    a = float(np.degrees(np.arctan2(v[1], v[0])))
    a = (a + 90) % 180 - 90
    return [a, 0.0, a + 90] if abs(a) > 1 else [0.0, 90.0]


def place(mesh, num, judge=None, only=None):
    """_place on the faces that print well; for want of them on a ceiling (looks down, not on the bed: digits there sag)"""
    return _place(mesh, num, judge, only, False) or _place(mesh, num, judge, only, True)


def _place(mesh, num, judge, only, ceiling):
    """A place for the number on the piece as it lies on the bed. judge(mark) -> 0 the face is free, 1 a fixed neighbour lies
    on it, None not here. only: the one way the face may look (the rear of a key cap)."""
    V, F = geo.to_arrays(mesh)
    V = np.asarray(V, float)
    F = np.asarray(F, np.int64)
    big, small = [h for h in HEIGHTS if h >= 4], [h for h in HEIGHTS if h < 4]
    two = num.split('-') if '-' in num else [num[:2], num[2:]]
    # what is printed as the top or the bottom comes out better than an upright side: a side only for want of these
    ways = [([num], big, 0), ([num], big, 1), (two, [4.0], 0), ([num], small, 0), ([num], small, 1), (two, small, 0), (two, small, 1)]
    bodies = len(mesh.decompose())
    spare = None
    for depth, floor in (DEEP, SHALLOW):
        faces, tries = [], {}
        for n, o, T, area in _planes(V, F):
            if only is not None and n @ np.asarray(only, float) < 0.99:
                continue
            if (n[2] < -0.99 and o[2] > 0.05 + V[:, 2].min()) != ceiling:
                continue
            B = _frame(n)
            P = (T - o) @ B[:, :2]
            flat = unary_union([Polygon(t).buffer(0.003, join_style=2) for t in P])
            r = flat
            for z in (depth * 0.5, depth + floor):
                g = _section(mesh, B, o, z)
                r = None if g is None else r.intersection(g)
                if r is None or r.is_empty:
                    break
            if r is None or r.is_empty:
                continue
            r = r.buffer(-MARGIN)
            if not r.is_empty:
                bed = n[2] < -0.99
                faces.append((abs(n[2]) < 0.99, B, o, r, bed, _angles(r)))
        for lines, heights, upright in ways:
            for h in heights:
                for up, B, o, r, bed, angs in faces:
                    if up != upright:
                        continue
                    if bed and h < BED_MIN or tries.get(id(r), 0) > 5:
                        continue
                    s = stroke(h, bed)
                    g = outline(lines, h, s)
                    for a in angs:
                        q = _fit(affinity.rotate(r, -a, origin=(0, 0)), g)
                        if q is None:
                            continue
                        c, k = np.cos(np.radians(a)), np.sin(np.radians(a))
                        R2 = np.array([[c, -k], [k, c]])
                        X = B[:, :2] @ R2
                        A = np.c_[X, B[:, 2], o + B[:, :2] @ (R2 @ np.array(q))]
                        m = dict(t=lines, h=h, s=s, d=depth, A=A)
                        v = 0 if judge is None else judge(m)
                        if v is None:
                            tries[id(r)] = tries.get(id(r), 0) + 1
                            continue
                        if v == 1 and spare is not None:
                            continue
                        if len(cut(mesh, [m]).decompose()) != bodies:
                            continue
                        if v == 0:
                            return m
                        spare = m
                        break
        if spare is not None:
            return spare
    return None


class Machine:
    """the parts at rest, to ask what lies on a face and what is seen from outside. parts: [(name, group of motion, Manifold)]"""
    def __init__(self, parts):
        self.name = [p[0] for p in parts]
        self.mov = {p[0]: p[1] for p in parts}
        self.mesh = [p[2] for p in parts]
        bb = np.array([m.bounding_box() for m in self.mesh]).reshape(-1, 2, 3)
        self.lo, self.hi = bb[:, 0], bb[:, 1]
        self.tri = {}

    def _tri(self, i):
        if i not in self.tri:
            V, F = geo.to_arrays(self.mesh[i])
            T = np.asarray(V, float)[np.asarray(F)]
            self.tri[i] = T[:, 0], T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
        return self.tri[i]

    def seen(self, o, d):
        """nothing stands before the point o looking along d"""
        with np.errstate(divide='ignore', invalid='ignore'):
            a, b = (self.lo - o) / d, (self.hi - o) / d
        near, far = np.nanmax(np.minimum(a, b), 1), np.nanmin(np.maximum(a, b), 1)
        for i in np.flatnonzero((far >= near) & (far > 0.05)):
            p, e1, e2 = self._tri(i)
            h = np.cross(d, e2)
            a = (e1 * h).sum(1)
            ok = np.abs(a) > 1e-12
            f = np.where(ok, 1 / np.where(ok, a, 1), 0)
            s = o - p
            u = f * (s * h).sum(1)
            q = np.cross(s, e1)
            v = f * (q * d).sum(1)
            t = f * (e2 * q).sum(1)
            if (ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 0.05)).any():
                return False
        return True

    def judge(self, names, laid, clean):
        """for place(): the marks of a piece that sits in the machine as `names`, laid there by the motions `laid`"""
        def f(mark):
            worst = 0
            b = outline(mark['t'], mark['h'], mark['s']).envelope.buffer(0.3)
            slab = geo.shapely_to_cs(b).extrude(0.3).translate((0, 0, 0.03))
            for n, Rt in zip(names, laid):
                if Rt is None:
                    continue
                A = np.asarray(moved(mark, *Rt)['A'])
                if clean and A[2, 2] > -0.9 and any(self.seen(A[:, 3] + A[:, 2] * 0.2, A[:, :3] @ np.array(v)) for v in _VIEWS):
                    return None
                S = slab.transform(A)
                bb = np.array(S.bounding_box()).reshape(2, 3)
                for i in np.flatnonzero(((self.lo < bb[1]) & (self.hi > bb[0])).all(1)):
                    if self.name[i] == n or self.name[i].startswith(n + ' '):
                        continue
                    if (S ^ self.mesh[i]).volume() > 1e-3:
                        if self.mov[self.name[i]] != self.mov[n]:
                            return None
                        worst = 1
            return worst
        return f


_VIEWS = [(x, y, 1.0) for x in (-0.7, 0.0, 0.7) for y in (-0.7, 0.0, 0.7)]


def carrier(mark, parts):
    """which of the parts [(name, Manifold)] the mark is cut into: a piece printed in two colours is several parts of the
    machine (a pillar and its silver base)"""
    c = cutter(mark, over=0.0)
    return max(parts, key=lambda p: (c ^ p[1]).volume())[0]


def flat_mark(text, h, x, y, z, d, below):
    """a mark on a level face at (x, y, z), to be read from above or from below"""
    s = -1.0 if below else 1.0
    return dict(t=[text], h=h, s=stroke(h, True), d=d, A=np.array([[s, 0, 0, x], [0, 1.0, 0, y], [0, 0, s, z]]))


def moved(mark, R, t):
    A = np.asarray(mark['A'], float)
    return dict(mark, A=np.c_[R @ A[:, :3], R @ A[:, 3] + t])


def side(mark):
    """which way the face looks on the bed"""
    z = np.asarray(mark['A'])[2, 2]
    return 'top' if z > 0.99 else 'bottom' if z < -0.99 else 'side'
