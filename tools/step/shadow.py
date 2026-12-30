"""rev. 0.22: the builder's operations written down as they are made. The model is built on manifold3d, a kernel of meshes: a
circle there is a polygon from the first call, and nothing in the finished part says it was a circle. This module stands in the
place of manifold3d while tools/step builds the machine (install(), before parts.py is read): every body is still the real
Manifold, and beside it goes the tree of the operations that made it -- boxes, cylinders, extrusions, unions, cuts, moves. exact.py
plays the tree again in OpenCascade. The builder's own code knows nothing of it and is not changed.

A body made of ready triangles (a relief, a stored plate) is a leaf 'mesh'; anything the tree has no word for is one too, with the
name of the call that made it (LOST), so that nothing passes for exact that is not."""
import sys, types, collections
import numpy as np
import manifold3d as R

LOST = collections.Counter()


class Node:
    __slots__ = ('op', 'kids', 'p', 'memo')

    def __init__(self, op, kids=(), p=None):
        self.op, self.kids, self.p, self.memo = op, tuple(kids), p, {}


def _w(m, t):
    x = Manifold.__new__(Manifold); x.m, x.t = m, t
    return x


def _leaf(m, why):
    LOST[why] += 1
    return _w(m, Node('mesh', p=(m, why)))


def _un(a):
    if isinstance(a, (Manifold, CrossSection)):
        return a.m
    if isinstance(a, (list, tuple)) and any(isinstance(x, (Manifold, CrossSection)) for x in a):
        return [_un(x) for x in a]
    return a


def _re(r, why):
    if isinstance(r, R.Manifold):
        return _leaf(r, why)
    if isinstance(r, R.CrossSection):
        return _c(r)
    if isinstance(r, (list, tuple)):
        return type(r)(_re(x, why) for x in r)
    return r


def _mat(M):
    A = np.eye(4); A[:3, :] = np.asarray(M, float)[:3, :4]
    return A


def _rot(v):
    x, y, z = np.radians(np.asarray(v, float)); c, s = np.cos, np.sin
    # exact quarters: cos 90 deg is 0
    q = lambda f, a: round(float(f(a)), 15) + 0.0
    X = np.array([[1, 0, 0], [0, q(c, x), -q(s, x)], [0, q(s, x), q(c, x)]])
    Y = np.array([[q(c, y), 0, q(s, y)], [0, 1, 0], [-q(s, y), 0, q(c, y)]])
    Z = np.array([[q(c, z), -q(s, z), 0], [q(s, z), q(c, z), 0], [0, 0, 1]])
    A = np.eye(4); A[:3, :3] = Z @ Y @ X
    return A


def _move(x, A, m):
    t = x.t
    if t.op == 'move':
        A = A @ t.p; t = t.kids[0]
    return _w(m, Node('move', (t,), A))


class Manifold:
    __slots__ = ('m', 't')

    def __init__(self, mesh=None):
        if mesh is None:
            self.m = R.Manifold(); self.t = Node('empty'); return
        self.m = R.Manifold(mesh); LOST['Manifold(mesh)'] += 1; self.t = Node('mesh', p=(self.m, 'mesh'))

    # makers
    @staticmethod
    def cube(size=(1, 1, 1), center=False):
        s = np.asarray(size, float); o = -s / 2 if center else np.zeros(3)
        return _w(R.Manifold.cube(tuple(s), center), Node('box', p=(o, o + s)))

    @staticmethod
    def cylinder(height, radius_low, radius_high=-1.0, circular_segments=0, center=False):
        r1 = radius_low if radius_high < 0 else radius_high
        m = R.Manifold.cylinder(height, radius_low, radius_high, circular_segments, center)
        n = circular_segments or R.get_circular_segments(max(radius_low, r1))
        z = -height / 2 if center else 0.0
        return _w(m, Node('cyl', p=(float(radius_low), float(r1), z, z + float(height), int(n))))

    @staticmethod
    def sphere(radius, circular_segments=0):
        return _w(R.Manifold.sphere(radius, circular_segments), Node('ball', p=(float(radius), int(circular_segments or 32))))

    @staticmethod
    def batch_boolean(ms, op):
        ms = list(ms); r = R.Manifold.batch_boolean([x.m for x in ms], op)
        k = {R.OpType.Add: 'add', R.OpType.Subtract: 'sub', R.OpType.Intersect: 'and'}[op]
        return _w(r, Node(k, [x.t for x in ms]) if len(ms) > 1 else ms[0].t)

    @staticmethod
    def batch_hull(ms):
        ms = list(ms); r = R.Manifold.batch_hull([x.m for x in ms])
        return _w(r, Node('hull', [x.t for x in ms], r))

    @staticmethod
    def hull_points(pts):
        r = R.Manifold.hull_points(pts)
        return _w(r, Node('poly', p=r))

    @staticmethod
    def compose(ms):
        return _w(R.Manifold.compose([x.m for x in ms]), Node('add', [x.t for x in ms]))

    # moves
    def translate(self, *a):
        v = a[0] if len(a) == 1 else a
        A = np.eye(4); A[:3, 3] = np.asarray(v, float)
        return _move(self, A, self.m.translate(tuple(float(x) for x in A[:3, 3])))

    def rotate(self, *a):
        v = a[0] if len(a) == 1 else a
        return _move(self, _rot(v), self.m.rotate(tuple(float(x) for x in v)))

    def scale(self, v):
        s = np.asarray(v, float) * np.ones(3)
        return _move(self, np.diag([*s, 1.0]), self.m.scale(tuple(s)))

    def mirror(self, n):
        k = np.asarray(n, float); k = k / np.linalg.norm(k); A = np.eye(4); A[:3, :3] -= 2 * np.outer(k, k)
        return _move(self, A, self.m.mirror(tuple(n)))

    def transform(self, M):
        M = np.asarray(M, float)
        return _move(self, _mat(M), self.m.transform(M[:3, :4]))

    # booleans
    def __add__(self, o):
        return _w(self.m + o.m, Node('add', (self.t, o.t)))

    def __sub__(self, o):
        return _w(self.m - o.m, Node('sub', (self.t, o.t)))

    def __xor__(self, o):
        return _w(self.m ^ o.m, Node('and', (self.t, o.t)))

    def hull(self):
        r = self.m.hull()
        return _w(r, Node('hull', (self.t,), r))

    def decompose(self):
        q = self.m.decompose()
        return [self] if len(q) == 1 else [_w(x, Node('pick', (self.t,), x)) for x in q]

    def simplify(self, *a):
        return _w(self.m.simplify(*a), self.t)

    def refine(self, n):
        return _w(self.m.refine(n), self.t)

    def as_original(self):
        return _w(self.m.as_original(), self.t)

    def split(self, o):
        a, b = self.m.split(o.m)
        return (_w(a, Node('and', (self.t, o.t))), _w(b, Node('sub', (self.t, o.t))))

    def __getattr__(self, k):
        f = getattr(self.m, k)
        if not callable(f):
            return f
        return lambda *a, **q: _re(f(*[_un(x) for x in a], **{n: _un(v) for n, v in q.items()}), 'Manifold.' + k)

    def __copy__(self):
        return self

    def __deepcopy__(self, memo):
        return self


def _c(r, fc=()):
    x = CrossSection.__new__(CrossSection); x.m = r; x.fc = list(fc)
    return x


class Polys(list):
    """a section's contours, with the curves they were drawn from (curves.py)"""
    fc = ()


def _polys(cs):
    p = Polys(np.array(q) for q in cs.m.to_polygons()); p.fc = list(cs.fc)
    return p


class CrossSection:
    """flat sections keep no tree: their contours are read when they become bodies, and the arcs in them found again (exact.arcs);
    fc: the curves they were drawn from, where that is known"""
    __slots__ = ('m', 'fc')
    birth = None

    def __init__(self, polys=None, fillrule=R.FillRule.Positive):
        self.m = R.CrossSection() if polys is None else R.CrossSection(polys, fillrule)
        self.fc = CrossSection.birth or []; CrossSection.birth = None

    @staticmethod
    def circle(radius, circular_segments=0):
        return _c(R.CrossSection.circle(radius, circular_segments))

    @staticmethod
    def square(size, center=False):
        return _c(R.CrossSection.square(size, center))

    @staticmethod
    def batch_boolean(cs, op):
        return _c(R.CrossSection.batch_boolean([x.m for x in cs], op))

    @staticmethod
    def batch_hull(cs):
        return _c(R.CrossSection.batch_hull([x.m for x in cs]))

    @staticmethod
    def hull_points(pts):
        return _c(R.CrossSection.hull_points(pts))

    def extrude(self, height, n_divisions=0, twist_degrees=0.0, scale_top=(1.0, 1.0)):
        r = self.m.extrude(height, n_divisions, twist_degrees, tuple(np.asarray(scale_top, float) * np.ones(2)))
        if twist_degrees:
            return _leaf(r, 'extrude with a twist')
        return _w(r, Node('extrude', p=(_polys(self), float(height), np.asarray(scale_top, float) * np.ones(2))))

    def revolve(self, circular_segments=0, revolve_degrees=360.0):
        r = self.m.revolve(circular_segments, revolve_degrees)
        return _w(r, Node('revolve', p=(_polys(self), float(revolve_degrees), int(circular_segments or 64))))

    def hull(self): return _c(self.m.hull())
    def __add__(self, o): return _c(self.m + o.m, [*self.fc, *o.fc])
    def __sub__(self, o): return _c(self.m - o.m, [*self.fc, *o.fc])
    def __xor__(self, o): return _c(self.m ^ o.m, [*self.fc, *o.fc])

    def _go(self, r, A, b=(0.0, 0.0)):
        return _c(r, [c.moved(np.asarray(A, float), np.asarray(b, float)) for c in self.fc])

    def translate(self, *a):
        v = a[0] if len(a) == 1 else a
        return self._go(self.m.translate(tuple(map(float, v))), np.eye(2), v)

    def scale(self, v):
        v = np.asarray(v, float) * np.ones(2)
        return self._go(self.m.scale(tuple(v)), np.diag(v))

    def rotate(self, deg):
        return self._go(self.m.rotate(deg), _rot((0, 0, deg))[:2, :2])

    def mirror(self, n):
        k = np.asarray(n, float); k = k / np.linalg.norm(k)
        return self._go(self.m.mirror(tuple(n)), np.eye(2) - 2 * np.outer(k, k))

    def __getattr__(self, k):
        f = getattr(self.m, k)
        if not callable(f):
            return f
        return lambda *a, **q: _re(f(*[_un(x) for x in a], **{n: _un(v) for n, v in q.items()}), 'CrossSection.' + k)


def install():
    """before anything of tools/model is read"""
    assert 'geo' not in sys.modules and 'parts' not in sys.modules
    mod = types.ModuleType('manifold3d')
    for k in dir(R):
        if not k.startswith('__'):
            setattr(mod, k, getattr(R, k))
    mod.Manifold, mod.CrossSection, mod.__version__ = Manifold, CrossSection, getattr(R, '__version__', '')
    mod.__spec__ = R.__spec__
    sys.modules['manifold3d'] = mod
    import curves
    curves.watch()


def hooks():
    """after geo.py and bmemo.py are read: two of their functions make a mesh of a body only to put its vertices in order, or build
    a tube triangle by triangle -- the tree goes on through them"""
    import geo, bmemo, sheaths, readcords
    bmemo.canon = lambda m: m
    old = geo.sweep_tube

    def sweep_tube(pts, r, seg=10, eps=1e-3, bore=None):
        x = old(pts, r, seg, eps, bore); P = [np.asarray(pts[0], float)]
        for p in pts[1:]:
            if np.linalg.norm(np.asarray(p, float) - P[-1]) >= eps:
                P.append(np.asarray(p, float))
        if len(P) > 1:
            LOST['Manifold(mesh)'] -= 1; x.t = Node('sweep', p=(P, float(r), int(seg)) + ((float(bore),) if bore else ()))
        return x
    geo.sweep_tube = sweep_tube
    import curves
    curves.hooks()
