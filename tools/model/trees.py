"""rev. 0.19: the Two Trees in the middle of the case's side walls (case.py), silver relief: Laurelin on the right wall
(a spreading crown, drooping boughs with hanging clusters; the winding crank's axle comes out through its last fruit, the
Sun), Telperion on the left (a slender trunk, rising boughs with star blossoms; its last flower, the Moon, at the same
place). Both are drawn here, line by line, as 2D shapes in millimetres: u across (0 is the tree's axis), v up from the
niche's floor. No line is thinner than 0.9 mm (two passes of a 0.4 mm nozzle), no gap narrower than 0.5 mm."""
import math
import numpy as np
from shapely.geometry import Polygon, Point, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity

W, H = 130.0, 112.0                 # the niche: width, height (its head is a half circle)
LUM = (0.0, 99.0)                   # the Sun's and the Moon's centre (the crank's axle on the right wall)
GAP = 0.5


def bez(pts, n=40):
    """a Bezier curve of any degree, n + 1 points"""
    P = np.asarray(pts, float); t = np.linspace(0, 1, n + 1)[:, None]
    while len(P.shape) == 2:
        P = np.repeat(P[None], n + 1, 0)
    while P.shape[1] > 1:
        P = P[:, :-1] * (1 - t[..., None]) + P[:, 1:] * t[..., None]
    return P[:, 0]


def stroke(c, w0, w1, k=1.0):
    """a tapering line along the points c: w0 wide at its start, w1 at its end"""
    n = len(c); s = np.linspace(0, 1, n) ** k
    w = (w0 + (w1 - w0) * s) / 2
    d = np.gradient(c, axis=0); d /= np.linalg.norm(d, axis=1)[:, None] + 1e-12
    nn = np.column_stack([-d[:, 1], d[:, 0]])
    body = Polygon(np.vstack([c + nn * w[:, None], (c - nn * w[:, None])[::-1]])).buffer(0)
    return unary_union([body, Point(c[0]).buffer(w[0], 12), Point(c[-1]).buffer(w[-1], 12)])


def leaf(p, a, L, w, bulge=0.45):
    """a pointed leaf from p in the direction a (radians)"""
    t = np.linspace(0, 1, 14)
    e = np.sin(math.pi * t ** (math.log(0.5) / math.log(bulge))) ** 0.9 * w / 2
    q = np.vstack([np.column_stack([t * L, e]), np.column_stack([t * L, -e])[::-1]])
    g = Polygon(q).buffer(0.12)
    return affinity.translate(affinity.rotate(g, a, origin=(0, 0), use_radians=True), *p)


def along(c, s):
    """the point and the direction at the part s of the line c"""
    i = min(len(c) - 2, int(s * (len(c) - 1))); f = s * (len(c) - 1) - i
    d = c[i + 1] - c[i]
    return c[i] * (1 - f) + c[i + 1] * f, math.atan2(d[1], d[0])


def mirror(g):
    return affinity.scale(g, -1, 1, origin=(0, 0))


class Layers:
    """shapes laid one over another: what comes later keeps a gap round itself where asked (a weave), or gives way"""
    def __init__(self):
        self.g = Polygon()

    def over(self, s, gap=GAP):
        self.g = unary_union([self.g.difference(s.buffer(gap)), s])

    def add(self, s):
        self.g = unary_union([self.g, s])

    def fit(self, s, gap=GAP):
        """add s only if it stands clear of all there is"""
        if self.g.buffer(gap).intersects(s):
            return False
        self.g = unary_union([self.g, s]); return True


def clean(g):
    """no slivers, no gaps narrower than the nozzle can leave"""
    g = g.buffer(0.22).buffer(-0.44).buffer(0.22).buffer(0)
    ps = [p for p in (g.geoms if g.geom_type == 'MultiPolygon' else [g]) if p.area > 0.8]
    return MultiPolygon([Polygon(p.exterior, [h for h in p.interiors if Polygon(h).area > 0.5]) for p in ps]).simplify(0.03)


def roots(L, spread, w):
    for k, (x, y, b) in enumerate(((spread, 3.6, 9.0), (spread * 0.62, 2.9, 6.0), (spread * 0.3, 2.7, 3.0))):
        c = bez([(1.6 - 0.4 * k, 17.0 - 2 * k), (2.6, 7.5), (b, 5.5 - k), (x * 0.75, 5.2 - 1.6 * k), (x, y)])
        s = stroke(c, w * (1 - 0.15 * k), 1.0)
        for q in (s, mirror(s)):
            L.add(q)


def laurelin():
    """Laurelin: a stout trunk of two strands wound round each other, boughs that spread and droop, clusters of flowers
    hanging from them, broad leaves; the Sun in the crown's fork"""
    L = Layers()
    roots(L, 46.0, 4.6)
    # the trunk: two strands crossing twice
    t = np.linspace(0, 1, 60)
    def strand(sg):
        v = 9.0 + 45.0 * t
        return np.column_stack([sg * 3.7 * np.cos(math.pi * 2.0 * t) * (1 - 0.12 * t), v])
    a, b = strand(1), strand(-1)
    A, B = stroke(a, 5.0, 4.0), stroke(b, 5.0, 4.0)
    band = lambda v0, v1: Polygon([(-20, v0), (20, v0), (20, v1), (-20, v1)])
    foot, lo, hi = band(0, 13.5), band(13.5, 31.5), band(31.5, 80)
    L.add(unary_union([A.difference(B.buffer(0.6)).intersection(lo), B.intersection(lo), A.intersection(hi),
                       B.difference(A.buffer(0.6)).intersection(hi), unary_union([A, B]).intersection(foot)]))
    L.add(Polygon([(-5.6, 5.5), (5.6, 5.5), (5.0, 13.5), (-5.0, 13.5)]))
    # the boughs: up from the trunk's head, out and down
    H0 = [((2.8, 50.0), [(4, 66), (22, 80), (45, 70), (55.5, 54), (56.5, 35)], 3.6),
          ((2.4, 52.0), [(4, 74), (14, 97), (37, 95), (44, 76), (43.0, 62)], 3.4),
          ((3.2, 48.0), [(6, 58), (20, 64), (34, 56), (38.5, 45), (38.5, 31)], 3.2),
          ((3.0, 44.0), [(8, 50), (15, 48), (21.5, 41), (22, 34), (22, 28)], 2.6)]
    fork = bez([(2.2, 53.0), (3.5, 68), (16.0, 74), (19.0, 92), (17.0, 102), (13.5, 107.5)])
    curves = [bez([p0] + q, 60) for p0, q, w in H0]
    for c, (_, _, w) in zip(curves, H0):
        s = stroke(c, w, 1.0)
        L.add(s); L.add(mirror(s))
    s = stroke(fork, 2.8, 1.0); L.add(s); L.add(mirror(s))
    # the Sun: a ring of flames round the axle's hub
    sun = [Point(LUM).buffer(8.2, 48).difference(Point(LUM).buffer(6.8, 48))]
    for k in range(16):
        an = math.pi * 2 * k / 16 + math.pi / 2
        sun.append(leaf((LUM[0] + 7.8 * math.cos(an), LUM[1] + 7.8 * math.sin(an)), an, 3.6 if k % 2 == 0 else 2.6, 2.1, 0.3))
    L.over(unary_union(sun), 0.8)
    # clusters: beads on a stem, three rows narrowing to one
    def cluster(p, k):
        x, y = p; out = [stroke(np.array([[x, y], [x, y - 2.0]]), 1.0, 1.0)]
        rows = ((1, 0.0), (3, 2.5), (2, 5.0), (1, 7.2)) if k > 1 else ((2, 0.8), (1, 3.1))
        for n, dy in rows:
            for i in range(n):
                out.append(Point(x + (i - (n - 1) / 2) * 2.55, y - 2.6 - dy).buffer(1.33, 16))
        return unary_union(out)
    for c, k in ((curves[0], 2), (curves[1], 2), (curves[2], 2), (curves[3], 2)):
        q = cluster(tuple(c[-1]), k)
        L.add(q); L.add(mirror(q))
    for ci, ss in ((0, (0.55, 0.76)), (1, (0.72,)), (2, (0.62,))):
        for s_ in ss:
            p, an = along(curves[ci], s_)
            q = cluster((p[0], p[1] - 0.6), 1)
            if L.g.difference(stroke(curves[ci], H0[ci][2], 1.0)).buffer(0.4).intersects(q):
                continue
            L.add(q); L.add(mirror(q))
    # the leaves: on both sides of every bough
    for c, w in zip(curves + [fork], [3.6, 3.4, 3.2, 2.6, 2.8]):
        n = int(np.linalg.norm(np.diff(c, axis=0), axis=1).sum() / 4.6)
        for i in range(2, n):
            p, an = along(c, i / n)
            for sg in (1, -1):
                for ln, wd in ((7.2, 3.6), (5.6, 3.0), (4.2, 2.4)):
                    aa = an + sg * 0.95
                    st = (p[0] + math.cos(an + sg * math.pi / 2) * (w * (1 - i / n) + 1.0) * 0.4, p[1] + math.sin(an + sg * math.pi / 2) * (w * (1 - i / n) + 1.0) * 0.4)
                    q = leaf(st, aa, ln, wd)
                    tip = affinity.translate(leaf((0, 0), aa, ln * 0.72, wd), st[0] + math.cos(aa) * ln * 0.28, st[1] + math.sin(aa) * ln * 0.28)
                    if not L.g.buffer(0.45).intersects(tip) and not mirror(tip).buffer(0.45).intersects(tip) and inside(tip):
                        L.add(q); L.add(mirror(q)); break
    return clean(L.g.intersection(field()))


def telperion():
    """Telperion: a slender trunk, boughs rising like a lamp's arms, star blossoms at their ends, narrow leaves; the Moon
    over it"""
    L = Layers()
    roots(L, 34.0, 3.4)
    trunk = stroke(bez([(0, 8), (0, 30), (0, 60), (0, 84.5)]), 7.4, 1.6, 0.8)
    L.add(trunk)
    # a groove winding round the trunk
    for k in range(5):
        v = 17.0 + 8.0 * k; h = 3.2 - 0.3 * k
        L.g = L.g.difference(stroke(bez([(-h - 1.5, v), (-h * 0.2, v + 1.2), (h * 0.2, v + 4.2), (h + 1.5, v + 5.4)]), 0.65, 0.65))
    arms = [((0.8, 26.0), [(10, 27), (30, 24), (47, 30), (54.0, 44), (52.0, 57)], 2.9, 6.4),
            ((0.8, 36.0), [(9, 38), (25, 37), (37, 44), (41.0, 56), (38.5, 72)], 2.8, 6.4),
            ((0.8, 47.0), [(7, 49), (17, 50), (25, 58), (27.0, 72), (25.0, 87)], 2.6, 6.0),
            ((0.6, 60.0), [(4, 62), (10, 64), (13.5, 69), (13.5, 74), (12.0, 78.0)], 2.0, 4.4)]
    curves = [bez([p0] + q, 60) for p0, q, w, r in arms]
    for c, (_, _, w, _) in zip(curves, arms):
        s = stroke(c, w, 1.0); L.add(s); L.add(mirror(s))
    # star blossoms: eight petals round a bead
    def blossom(p, r, n=8, rot=math.pi / 2):
        out = [Point(p).buffer(r * 0.2, 16)]
        for k in range(n):
            an = rot + 2 * math.pi * k / n; rr = r if k % 2 == 0 else r * 0.72
            out.append(leaf((p[0] + math.cos(an) * r * 0.30, p[1] + math.sin(an) * r * 0.30), an, rr * 0.7, r * 0.34, 0.45))
        return unary_union(out)
    for c, (_, _, _, r) in zip(curves, arms):
        p = c[-1] + np.array([0.0, r * 0.55]); q = blossom(p, r)
        L.over(q, 0.5); L.over(mirror(q), 0.5)
    # buds on short stalks from the boughs
    for ci, s_, dv, r in ((0, 0.50, 9.5, 4.2), (1, 0.52, 10.0, 4.0), (0, 0.86, -99, 0)):
        if r == 0:
            continue
        p, an = along(curves[ci], s_)
        tip = np.array([p[0] + 0.5, p[1] + dv])
        s = stroke(bez([p, p + np.array([2.4, 3.0]), tip]), 1.2, 0.95); L.add(s); L.add(mirror(s))
        q = blossom(tip + np.array([0, r * 0.5]), r); L.over(q, 0.5); L.over(mirror(q), 0.5)
    # the Moon: a crescent holding an eight-rayed star
    x, y = LUM
    moon = Point(x, y).buffer(11.4, 64).difference(Point(x, y + 3.6).buffer(9.4, 64))
    L.over(moon, 0.6)
    s8 = []
    for k in range(8):
        an = math.pi / 2 + k * math.pi / 4
        s8.append(leaf((x, y + 1.6), an, 6.4 if k % 2 == 0 else 4.4, 2.0, 0.3))
    L.over(unary_union(s8 + [Point(x, y + 1.6).buffer(1.5, 16)]), 0.6)
    # the leaves: long and narrow, close to the bough
    for c, (_, _, w, _) in zip(curves, arms):
        n = int(np.linalg.norm(np.diff(c, axis=0), axis=1).sum() / 4.4)
        for i in range(2, n - 1):
            p, an = along(c, i / n)
            for sg in (1, -1):
                for ln, wd in ((9.0, 2.5), (7.0, 2.2), (5.2, 1.9)):
                    aa = an + sg * 0.62
                    off = (w * (1 - i / n) + 1.0) * 0.4
                    st = (p[0] + math.cos(an + sg * math.pi / 2) * off, p[1] + math.sin(an + sg * math.pi / 2) * off)
                    q = leaf(st, aa, ln, wd, 0.42)
                    tip = affinity.translate(leaf((0, 0), aa, ln * 0.7, wd, 0.42), st[0] + math.cos(aa) * ln * 0.3, st[1] + math.sin(aa) * ln * 0.3)
                    if not L.g.buffer(0.45).intersects(tip) and not mirror(tip).buffer(0.45).intersects(tip) and inside(tip):
                        L.add(q); L.add(mirror(q)); break
    return clean(L.g.intersection(field()))


def arch(d=0.0):
    r = W / 2 - d
    head = Point(0, H - W / 2).buffer(r, 96).intersection(Polygon([(-W, H - W / 2), (W, H - W / 2), (W, 2 * H), (-W, 2 * H)]))
    return unary_union([Polygon([(-r, d), (r, d), (r, H - W / 2), (-r, H - W / 2)]), head])


def scaled(name, h):
    """the tree and its niche for a niche h high: (tree, niche, the luminary's height)"""
    k = h / H; f = lambda g: affinity.scale(g, k, k, origin=(0, 0))
    return f({'laurelin': laurelin, 'telperion': telperion}[name]()), f(arch()), LUM[1] * k


def field():
    return arch(1.6)


def inside(g):
    return arch(2.6).contains(g)
