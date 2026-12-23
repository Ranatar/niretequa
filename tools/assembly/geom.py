"""ТПМ-2, rev. 0.16b: collision geometry for the assembly planner. Each part is an FCL BVH of its mesh as the page
shows it, and a copy shrunk by EPS along the vertex normals: a part that only touches another (a pin in its bore, a
plate on its post) may slide along it or leave it; it is stopped only by going EPS or more into it."""
import numpy as np
import fcl
import trimesh

EPS = 0.05


def shrunk(v, f, eps=EPS):
    m = trimesh.Trimesh(v, f, process=True)
    n = m.vertex_normals
    return np.asarray(m.vertices - eps * n), np.asarray(m.faces)


def bvh(v, f):
    b = fcl.BVHModel()
    b.beginModel(len(v), len(f))
    b.addSubModel(np.ascontiguousarray(v, dtype=np.float64), np.ascontiguousarray(f, dtype=np.int32))
    b.endModel()
    return b


def _thin(v):
    e = np.sort(v.max(0) - v.min(0))
    return e[1] <= 2.2 and e[2] >= 2.0 * e[1]


class Parts:
    def __init__(self, meshes):
        self.n = len(meshes)
        self.lo = np.array([v.min(0) for v, f in meshes])
        self.hi = np.array([v.max(0) for v, f in meshes])
        self.full = [bvh(v, f) for v, f in meshes]
        # rev. 0.18a: a thin pin (the pulleys' 1 mm pins, pressed 0.02 mm into their bores) is shrunk by 0.1: the
        # page's meshes (12 facets, quantized, a pin at a slant) made it stick 0.05 in its own bore along its axis
        self.small = [bvh(*shrunk(v, f, 0.1 if _thin(v) else EPS)) for v, f in meshes]
        self.obj = [fcl.CollisionObject(b, fcl.Transform()) for b in self.full]

    @staticmethod
    def tf(t, R=None):
        return fcl.Transform(np.array(t, float)) if R is None else fcl.Transform(np.array(R, float), np.array(t, float))

    def collide(self, i, j, t=(0, 0, 0), R=None):
        """does part i, shrunk, turned by R and moved by t, go into part j?"""
        a = fcl.CollisionObject(self.small[i], self.tf(t, R))
        return fcl.collide(a, self.obj[j], fcl.CollisionRequest(), fcl.CollisionResult()) > 0

    def distance(self, i, j, t=(0, 0, 0), R=None):
        a = fcl.CollisionObject(self.small[i], self.tf(t, R))
        r = fcl.DistanceResult()
        return fcl.distance(a, self.obj[j], fcl.DistanceRequest(), r)


def directions(v):
    """candidate straight paths for a part: the world axes and the principal axes of its vertices (a pin leaves along
    its own axis, a plate across itself), each both ways"""
    D = [np.eye(3)[k] * s for k in range(3) for s in (1, -1)]
    c = v - v.mean(0)
    w, V = np.linalg.eigh(c.T @ c)
    for k in range(3):
        a = V[:, k] / np.linalg.norm(V[:, k])
        # (rev. 0.18a: a thin pin's own axis always -- a pin 3 degrees off Y rubbed its bore going straight along Y)
        if max(abs(a)) < (0.99999 if _thin(v) else 0.996):            # not a world axis (more than about 5 degrees off)
            D += [a, -a]
    return D


def basis(d):
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(d, a); u /= np.linalg.norm(u)
    return u, np.cross(d, u)


class Sweeper:
    """straight-line sweeps of one part through the others: conservative advancement, each obstacle queried only when
    the part may have come within reach of it (its last distance is used up); while the part slides along an obstacle
    (closer than STEP) it advances by STEP, and an obstacle is reached when the shrunk part goes into it."""
    STEP = 0.25

    def __init__(self, G, verts, ignore=()):
        self.G = G
        self.C = np.stack([np.stack([np.where([(k >> b) & 1 for b in range(3)], G.hi[i], G.lo[i]) for k in range(8)])
                           for i in range(G.n)])  # (n, 8, 3) box corners
        self.V = verts
        self.ignore = set(map(tuple, ignore)) | set((j, i) for i, j in ignore)

    def candidates(self, i, d, present, verts=None):
        u, w = basis(d)
        cx = self.C @ np.stack([u, w, d], 1)           # (n, 8, 3) corners in the (u, w, d) frame
        lo, hi = cx.min(1), cx.max(1)
        pv = (self.V[i] if verts is None else verts) @ np.stack([u, w, d], 1)
        plo, phi = pv.min(0), pv.max(0)
        ok = (lo[:, 0] < phi[0]) & (hi[:, 0] > plo[0]) & (lo[:, 1] < phi[1]) & (hi[:, 1] > plo[1]) & (hi[:, 2] > plo[2])
        ok[i] = False
        c = [j for j in np.nonzero(ok)[0] if present[j] and (i, j) not in self.ignore]
        return c, hi[:, 2] - plo[2]                    # past obstacle j once moved by more than hi_j - lo_i along d

    def sweep(self, i, d, present, t0=0.0, first=True, pose=None):
        """move part i along d from t0: the obstacles it goes into (the first one only when first) as [(t, j)];
        pose (R, s): the part first turned by R and moved by s (x -> R x + s)"""
        G = self.G
        d = np.asarray(d, float)
        R, s0 = (None, np.zeros(3)) if pose is None else (np.asarray(pose[0], float), np.asarray(pose[1], float))
        verts = None if pose is None else self.V[i] @ R.T + s0
        cand, past = self.candidates(i, d, present, verts)
        safe = {j: t0 for j in cand}
        hits = []
        t = t0
        while safe:
            near = min(safe.values())
            t = max(t, near)
            step = None
            for j in [j for j, s in safe.items() if s <= t + 1e-9]:
                if t > past[j]:
                    del safe[j]
                    continue
                dist = G.distance(i, j, s0 + t * d, R)
                if dist <= 0 and G.collide(i, j, s0 + t * d, R):
                    hits.append((t, int(j)))
                    if first:
                        return hits
                    del safe[j]
                    continue
                dist = max(dist, 0.0)
                safe[j] = t + (dist if dist >= self.STEP else self.STEP)
        return hits


def rot(a, th):
    a = np.asarray(a, float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def turn(S, i, c, a, th, present, first=True):
    """turn part i about the axis (point c, direction a) from 0 to th (radians): the obstacles it goes into on the way
    (the first one only when first); returns (hit or None | set of hits, pose of the end)"""
    G, V = S.G, S.V[i]
    c = np.asarray(c, float)
    an = np.asarray(a, float) / np.linalg.norm(a)
    rel = V - c
    rmax = np.sqrt(np.max(np.sum(rel ** 2, 1) - (rel @ an) ** 2)) + 1e-9
    n = max(1, int(np.ceil(abs(th) * rmax / S.STEP)))
    lo = np.minimum(V.min(0), c - rmax) - 1
    hi = np.maximum(V.max(0), c + rmax) + 1
    lo2 = np.minimum(lo, (c + an * ((V - c) @ an).min()) - rmax)
    hi2 = np.maximum(hi, (c + an * ((V - c) @ an).max()) + rmax)
    cand = [j for j in range(G.n) if present[j] and j != i and (i, j) not in S.ignore
            and np.all(G.lo[j] < hi2) and np.all(G.hi[j] > lo2)]
    hits = set()
    for k in range(1, n + 1):
        R = rot(an, th * k / n)
        t = c - R @ c
        for j in cand:
            if j in hits:
                continue
            if G.collide(i, j, t, R):
                if first:
                    return j, None
                hits.add(j)
    R = rot(an, th)
    return (hits if not first else None), (R, c - R @ c)
