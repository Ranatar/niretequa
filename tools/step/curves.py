# -*- coding: utf-8 -*-
"""rev. 0.23: the curves the contours were drawn from. The builder turns a letter, an involute into a chain of points before it makes
a body of it; this module keeps the curve beside the points and finds it again in the finished contour.

  * a letter: the Bezier curves of the font file itself. The types and the legends are thickened for printing (tools/font/thicken.py:
    on a raster, then traced), so a contour follows the font only where the stroke was thick enough: there the font's own curve is
    taken, elsewhere the contour stays what the thickening made of it;
  * a tooth: the involute, the tip and root circles (geo._tooth_polar asked for many more points of the same tooth).

How a curve gets to its contour: every flat figure made from a glyph is remembered with the moves it went through (PROV, by the
figure's box), geo.shapely_to_cs hands the curves to the section, the section to the body (shadow.Polys.fc)."""
import math

import numpy as np

SAMPLES = 40             # places on a piece where the nearest one is looked for
UNIT_TOL = 1.3           # font units between the traced contour and the font's curve (the raster is 0.5, its simplification 0.6)


# ------------------------------------------------------------------------------------------------ pieces of a curve
class Bez:
    __slots__ = ('c',)

    def __init__(self, c):
        self.c = np.asarray(c, float)

    def at(self, t):
        t = np.asarray(t, float)[..., None]; q = [self.c[i] + 0 * t for i in range(len(self.c))]
        while len(q) > 1:
            q = [(1 - t) * a + t * b for a, b in zip(q[:-1], q[1:])]
        return q[0]

    def moved(self, A, b):
        return Bez(self.c @ A.T + b)

    def part(self, t0, t1):
        """its own control points between two places (either way round)"""
        def left(c, t):
            out = [c[0]]
            while len(c) > 1:
                c = (1 - t) * c[:-1] + t * c[1:]; out.append(c[0])
            return np.array(out)
        rev = t1 < t0
        a, b = (t1, t0) if rev else (t0, t1); c = self.c
        if b < 1:
            c = left(c, b)
        if a > 0:
            c = left(c[::-1], 1 - a / b)[::-1]
        c = c[::-1] if rev else c
        return ('l', c[0], c[-1]) if len(c) == 2 else ('b', c[0], c[-1], c)


class Arc:
    __slots__ = ('o', 'r', 'a', 'b')

    def __init__(self, o, r, a, b):
        self.o, self.r, self.a, self.b = np.asarray(o, float), float(r), float(a), float(b)

    def at(self, t):
        w = self.a + (self.b - self.a) * np.asarray(t, float); return self.o + self.r * np.stack([np.cos(w), np.sin(w)], -1)

    def moved(self, A, b):
        s = math.sqrt(abs(np.linalg.det(A)))
        if np.abs(A.T @ A - s * s * np.eye(2)).max() > 1e-9 * s * s:
            return Pts(self.at(np.linspace(0, 1, 33)) @ A.T + b)
        p, q, m = (self.at(t) @ A.T + b for t in (0.0, 1.0, 0.5)); o = A @ self.o + b; a0 = math.atan2(*(p - o)[::-1])
        w = (self.b - self.a) * (1 if np.linalg.det(A) > 0 else -1); return Arc(o, self.r * s, a0, a0 + w)

    def part(self, t0, t1):
        p, m, q = self.at(np.array([t0, (t0 + t1) / 2, t1])); return ('a', p, m, q, self.o, self.r, 8)


class Pts:
    """a smooth curve given by many of its exact points (an involute)"""
    __slots__ = ('p', 's')

    def __init__(self, p):
        from scipy.interpolate import CubicSpline
        self.p = np.asarray(p, float); u = np.r_[0, np.cumsum(np.linalg.norm(np.diff(self.p, axis=0), axis=1))]; self.s = CubicSpline(u / u[-1], self.p)

    def at(self, t):
        return self.s(np.asarray(t, float))

    def moved(self, A, b):
        return Pts(self.p @ A.T + b)

    def part(self, t0, t1):
        n = max(5, int(math.ceil(abs(t1 - t0) * (len(self.p) - 1)))); P = self.at(np.linspace(t0, t1, n + 1)); return ('p', P[0], P[-1], P)


class Chain:
    """a closed outline of pieces; tol: how far from it a contour made of it may run"""

    def __init__(self, pieces, tol):
        self.q, self.tol = list(pieces), tol; self._t = None

    def moved(self, A, b):
        return Chain([p.moved(A, b) for p in self.q], self.tol * math.sqrt(abs(np.linalg.det(A))))

    def table(self):
        if self._t is None:
            from scipy.spatial import cKDTree
            t = np.linspace(0, 1, SAMPLES + 1); X = [p.at(t) for p in self.q]; U = [i + t for i in range(len(self.q))]; n = 0.0; S = []
            for x in X:
                l = np.r_[0, np.cumsum(np.linalg.norm(np.diff(x, axis=0), axis=1))]; S.append(n + l); n += l[-1]
            self._t = (np.vstack(X), np.concatenate(U), np.concatenate(S), n); self._k = cKDTree(self._t[0])
        return self._t

    def near(self, P):
        """for each point: (distance, piece, place on it, length along the outline)"""
        X, U, S, n = self.table(); _, i = self._k.query(P); pc = np.minimum(i // (SAMPLES + 1), len(self.q) - 1); j = i - pc * (SAMPLES + 1); t = j / SAMPLES; out = np.zeros((len(P), 4))
        for k in np.unique(pc):
            w = pc == k; a, b = np.maximum(t[w] - 1.0 / SAMPLES, 0), np.minimum(t[w] + 1.0 / SAMPLES, 1); f = lambda s: np.linalg.norm(self.q[k].at(s) - P[w], axis=1); g = (math.sqrt(5) - 1) / 2
            for _ in range(34):
                c, e = b - g * (b - a), a + g * (b - a); m = f(c) < f(e); b, a = np.where(m, e, b), np.where(m, a, c)
            s = (a + b) / 2
            for end in (0.0, 1.0):
                s = np.where(f(np.full_like(s, end)) <= f(s) + 1e-12, end, s)
            base = k * (SAMPLES + 1); out[w] = np.c_[f(s), np.full(w.sum(), k), s, np.interp(s * SAMPLES, np.arange(SAMPLES + 1), S[base:base + SAMPLES + 1])]
        return out, n


# ------------------------------------------------------------------------------------------------ a contour on its curves
def _walk(ch, a, b, way):
    """the pieces of the outline from place a = (piece, t) to b, way +1 or -1"""
    n = len(ch.q); (i, t), (j, u) = a, b; out = []; i, j = int(i), int(j)
    for _ in range(2 * n + 2):
        last = i == j and (u - t) * way >= -1e-12
        e = u if last else (1.0 if way > 0 else 0.0)
        if abs(e - t) > 1e-9:
            out.append((i, t, e))
        if last:
            return out
        i = (i + way) % n; t = 0.0 if way > 0 else 1.0
    return None


def trace(P, chains):
    """the closed contour P as [('run', sides) | ('free', points)]: runs that follow one of the chains, as the chain's own pieces,
    and the open stretches between them; None where no chain is followed"""
    P = np.asarray(P, float); n = len(P); lo, hi = P.min(0), P.max(0); best = np.full(n, -1); info = [None] * n
    if n < 4 or not chains:
        return None
    Q = np.roll(P, -1, 0); L = np.linalg.norm(Q - P, axis=1); side = [None] * n
    for c, ch in enumerate(chains):
        X = ch.table()[0]
        if (X.min(0) > hi + ch.tol).any() or (X.max(0) < lo - ch.tol).any():
            continue
        N, full = ch.near(P); ok = N[:, 0] <= ch.tol; M, _ = ch.near((P + Q) / 2)
        ds = np.roll(N[:, 3], -1) - N[:, 3]; ds = (ds + full / 2) % full - full / 2
        good = ok & np.roll(ok, -1) & (np.abs(ds) <= 1.25 * L + 3 * ch.tol) & (np.abs(ds) >= 0.7 * L - 3 * ch.tol) & (M[:, 0] <= ch.tol + 0.13 * L)
        for i in np.nonzero(good)[0]:
            d = N[i, 0] + N[(i + 1) % n, 0]
            if side[i] is None or d < side[i][0]:
                side[i] = (d, c, ds[i], N[i], N[(i + 1) % n])
    # one run: neighbouring sides of one chain going one way
    way = [0 if s is None else (0.5 if abs(s[2]) < 2 * chains[s[1]].tol else math.copysign(1, s[2])) for s in side]
    link = lambda i, j: side[i] is not None and side[j] is not None and side[i][1] == side[j][1] and not (abs(way[i]) == 1 and abs(way[j]) == 1 and way[i] != way[j])
    J = [link(i, (i + 1) % n) for i in range(n)]
    st = next((i for i in range(n) if not J[i - 1]), None); runs = []
    if st is None:
        w = math.copysign(1, sum(s[2] for s in side)); ch = chains[side[0][1]]; k = [(i, 0.0, 1.0) if w > 0 else (i, 1.0, 0.0) for i in (range(len(ch.q)) if w > 0 else reversed(range(len(ch.q))))]
        return [('run', [ch.q[i].part(a, b) for i, a, b in k])]
    i = 0
    while i < n:
        a = (st + i) % n; m = 1
        while i + m < n and J[(a + m - 1) % n]:
            m += 1
        s = side[a]; seg = None
        if s is not None:
            ch = chains[s[1]]; tot = sum(side[(a + k) % n][2] for k in range(m)); e = side[(a + m - 1) % n]
            if m >= 2 and abs(tot) > 12 * ch.tol or m >= 1 and ch.tol < 1e-3 and abs(tot) > 1e-3:
                seg = _walk(ch, s[3][1:3], e[4][1:3], 1 if tot > 0 else -1)
        runs.append((a, m, seg and [ch.q[k].part(x, y) for k, x, y in seg])); i += m
    out = []
    for a, m, seg in runs:
        if seg:
            out.append(['run', seg])
        elif out and out[-1][0] == 'free':
            out[-1][1].extend(P[(a + k + 1) % n] for k in range(m))
        else:
            out.append(['free', [P[(a + k) % n] for k in range(m + 1)]])
    if not any(k == 'run' for k, _ in out):
        return None
    if len(out) > 1 and out[0][0] == out[-1][0] == 'free':
        last = out.pop(); out[0][1] = last[1] + out[0][1][1:]
    # the ends meet on the curves: an open stretch begins and ends where the runs beside it do
    N = len(out)
    for i in range(N):
        if out[i][0] == 'free':
            if out[i - 1][0] == 'run':
                out[i][1][0] = out[i - 1][1][-1][2] if out[i - 1][1][-1][0] != 'a' else out[i - 1][1][-1][3]
            if out[(i + 1) % N][0] == 'run':
                out[i][1][-1] = out[(i + 1) % N][1][0][1]
    return out


def end_of(s):
    return s[3] if s[0] == 'a' else s[2]


# ------------------------------------------------------------------------------------------------ where the curves come from
PROV = {}
_glyphs = {}


def key(g):
    return tuple(round(v, 5) for v in g.bounds)


def put(g, chains):
    if g is not None and not g.is_empty and chains:
        PROV[key(g)] = chains
    return g


def get(g):
    return PROV.get(key(g), []) if g is not None and not g.is_empty else []


def outline(gs, name):
    """the glyph's outlines as the font has them"""
    k = (id(gs), name)
    if k not in _glyphs:
        from fontTools.pens.basePen import BasePen
        got = []

        class Pen(BasePen):
            def _moveTo(self, p): got.append([]); self.a = self.b = p
            def _lineTo(self, p): self._add([self.b, p])
            def _curveToOne(self, p, q, r): self._add([self.b, p, q, r])
            def _qCurveToOne(self, p, q): self._add([self.b, p, q])
            def _closePath(self): self._add([self.b, self.a])
            _endPath = _closePath

            def _add(self, c):
                if np.ptp(np.asarray(c, float), axis=0).max() > 1e-9:
                    got[-1].append(Bez(c))
                self.b = c[-1]
        gs[name].draw(Pen(gs)); _glyphs[k] = ([g for g in got if g], gs)            # gs is kept: its id is the key
    return _glyphs[k][0]


def of_glyph(gs, name, tol):
    return [Chain(q, tol) for q in outline(gs, name)]


def affine(chains, A, b):
    A = np.asarray(A, float); b = np.asarray(b, float); return [c.moved(A, b) for c in chains]


def watch():
    """before the builder is read: the flat figures' moves carry the curves with them"""
    import shapely.affinity as AF, shapely.ops as OP
    sc, tr, ro, un = AF.scale, AF.translate, AF.rotate, OP.unary_union

    def origin(g, o):
        if isinstance(o, str):
            if o == 'centroid':
                return np.array(g.centroid.coords[0])
            b = g.bounds; return np.array([(b[0] + b[2]) / 2, (b[1] + b[3]) / 2])
        return np.asarray(getattr(o, 'coords', [o])[0], float)[:2]

    def scale(geom, xfact=1.0, yfact=1.0, zfact=1.0, origin='center'):
        r = sc(geom, xfact, yfact, zfact, origin); c = get(geom)
        if c:
            o = _origin(geom, origin); A = np.diag([xfact, yfact]).astype(float); put(r, affine(c, A, o - A @ o))
        return r

    def translate(geom, xoff=0.0, yoff=0.0, zoff=0.0):
        r = tr(geom, xoff, yoff, zoff); c = get(geom)
        return put(r, affine(c, np.eye(2), (xoff, yoff))) if c else r

    def rotate(geom, angle, origin='center', use_radians=False):
        r = ro(geom, angle, origin, use_radians); c = get(geom)
        if c:
            w = angle if use_radians else math.radians(angle); o = _origin(geom, origin); A = np.array([[math.cos(w), -math.sin(w)], [math.sin(w), math.cos(w)]]); put(r, affine(c, A, o - A @ o))
        return r

    def unary_union(geoms, *a, **k):
        gs = list(geoms) if not hasattr(geoms, 'geom_type') else geoms; r = un(gs, *a, **k)
        c = [x for g in (gs if isinstance(gs, list) else [gs]) if g is not None for x in get(g)]
        return put(r, c) if c else r
    _origin = origin
    AF.scale, AF.translate, AF.rotate, OP.unary_union = scale, translate, rotate, unary_union


def hooks():
    """after the builder is read (shadow.hooks)"""
    import geo, glyphgeom, thicken
    from shadow import CrossSection
    import typeblocks as TB, relief as RL, data as D, params as P
    import shapely.affinity as AF
    gg, sg = glyphgeom.glyph_geom, thicken.slug_geometry
    glyph_geom = lambda gs, name: put(gg(gs, name), of_glyph(gs, name, 2e-3))

    def slug_geometry(gs, name, em, pmin):
        g, o = sg(gs, name, em, pmin); return put(g, of_glyph(gs, name, UNIT_TOL)), o
    ts, tg, cs = TB.slug, RL.tengwar_geom, geo.shapely_to_cs
    TB.slug = lambda name: put(ts(name), of_glyph(D.GLYPHSET, name, UNIT_TOL))

    def tengwar_geom(item, em, pmin=0.8):
        s = em / 1000.0; c = []
        for name, x, y in TB.item_glyphs(item):
            c += affine(of_glyph(D.GLYPHSET, name, UNIT_TOL), np.eye(2) * s, (x * em / P.EM, y * em / P.EM))
        return put(tg(item, em, pmin), c)
    RL.tengwar_geom = tengwar_geom
    import sys
    for m in list(sys.modules.values()):
        for n, old, new in (('glyph_geom', gg, glyph_geom), ('slug_geometry', sg, slug_geometry)):
            if getattr(m, n, None) is old:
                setattr(m, n, new)

    def shapely_to_cs(g):
        x = cs(g); x.fc = get(g); return x
    geo.shapely_to_cs = shapely_to_cs
    # teeth: the same tooth in many points, told apart by its corners
    tp = geo._tooth_polar; dense = [False]; N = 48

    def tooth(z, m, add=1.0, ded=1.25, n=10, alpha=20.0, thick=0.45):
        if not dense[0]:
            return tp(z, m, add, ded, n, alpha, thick)
        rp = m * z / 2; ra = rp + add * m; rf = max(0.5, rp - ded * m); al = math.radians(alpha); rb = rp * math.cos(al); inv = lambda a: math.tan(a) - a
        half = thick * math.pi / z + inv(al); r0 = max(rb, rf); w = np.linspace(math.sqrt(max((r0 / rb) ** 2 - 1, 0)), math.sqrt((ra / rb) ** 2 - 1), N + 1)       # the roll: even steps of it are smooth
        fl = [(rb * math.sqrt(1 + v * v), half - (v - math.atan(v))) for v in w]; T = []
        if rf < r0:
            T.append(('l', [(rf, -fl[0][1]), (r0, -fl[0][1])]))
        T.append(('s', [(r, -a) for r, a in fl])); T.append(('c', [(ra, -fl[-1][1]), (ra, fl[-1][1])])); T.append(('s', [(r, a) for r, a in reversed(fl)]))
        if rf < r0:
            T.append(('l', [(r0, fl[0][1]), (rf, fl[0][1])]))
        T.append(('c', [(rf, fl[0][1]), (rf, 2 * math.pi / z - fl[0][1])])); return T
    geo._tooth_polar = tooth
    gp, bg = geo.gear_profile, geo.bevel_gear

    def outline_of(z, T, turn, spot):
        """the wheel's whole outline; turn: a tooth's (angle -> angle in the plane), spot: radius -> radius"""
        q = []
        for k in range(z):
            a0 = turn(k)
            for kind, S in T:
                X = [(spot(r), a0[0] + a * a0[1]) for r, a in S]
                if kind == 'c':
                    q.append(Arc((0, 0), X[0][0], X[0][1], X[1][1]))
                else:
                    xy = np.array([(r * math.cos(a), r * math.sin(a)) for r, a in X]); q.append(Bez(xy) if kind == 'l' else Pts(xy))
        return q

    def gear_profile(z, m, cx=0, cy=0, add=1.0, ded=1.25, pts_per_tooth=10, phase=0.0, alpha=20.0, thick=0.45):
        x = gp(z, m, cx, cy, add, ded, pts_per_tooth, phase, alpha, thick); dense[0] = True
        try:
            T = tooth(z, m, add, ded, 0, alpha, thick)
        finally:
            dense[0] = False
        x.fc = affine([Chain(outline_of(z, T, lambda k: (2 * math.pi * k / z + phase, 1.0), lambda r: r), 2e-3)], np.eye(2), (cx, cy)); return x
    geo.gear_profile = gear_profile

    def bevel_gear(z, m, apex, axis, toward, pitch_angle, face, back=3.0, hub_r=0.0, hub_len=0.0, phase=0.0, alpha=20.0, thick=0.45):
        d = math.radians(pitch_angle); R = m * z / 2; dz = R / math.tan(d); zv = z / math.cos(d); Rv = R / math.cos(d); dense[0] = True
        try:
            T = tooth(zv, m, alpha=alpha, thick=thick)
        finally:
            dense[0] = False
        spot = lambda r: (R + (r - Rv) * math.cos(d)) * dz / (dz - (r - Rv) * math.sin(d))
        CrossSection.birth = [Chain(outline_of(z, T, lambda k: (2 * math.pi * k / z + phase, zv / z), spot), 2e-3)]          # the next section is the teeth's
        try:
            return bg(z, m, apex, axis, toward, pitch_angle, face, back, hub_r, hub_len, phase, alpha, thick)
        finally:
            CrossSection.birth = None
    geo.bevel_gear = bevel_gear
