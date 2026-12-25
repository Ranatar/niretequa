"""Small solid-geometry helpers on top of manifold3d (mm, right-handed: X along the line, Y back, Z up)."""
import math
import numpy as np
from manifold3d import Manifold, CrossSection

SEG = 48


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cbox(cx, cy, cz, sx, sy, sz):
    return box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, cz - sz / 2, cz + sz / 2)


def _rot_to(v):
    """3x4 affine that maps +Z onto unit vector v."""
    v = np.asarray(v, float); v = v / np.linalg.norm(v)
    z = np.array([0, 0, 1.0])
    c = float(np.dot(z, v))
    if c > 1 - 1e-12:
        R = np.eye(3)
    elif c < -1 + 1e-12:
        R = np.diag([1, -1, -1.0])
    else:
        a = np.cross(z, v); s = np.linalg.norm(a); a = a / s
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        R = np.eye(3) + s * K + (1 - c) * K @ K
    return R


def affine(R, t):
    M = np.zeros((3, 4)); M[:, :3] = R; M[:, 3] = t
    return M


def cyl(p0, p1, r, seg=SEG, r1=None):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    h = float(np.linalg.norm(p1 - p0))
    m = Manifold.cylinder(h, r, r if r1 is None else r1, seg)
    return m.transform(affine(_rot_to(p1 - p0), p0))


def zcyl(x, y, z0, z1, r, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate((x, y, z0))


def tube(x, y, z0, z1, r_out, r_in, seg=SEG):
    return zcyl(x, y, z0, z1, r_out, seg) - zcyl(x, y, z0 - 1, z1 + 1, r_in, seg)


def extrude_xy(polys, z0, z1):
    """polys: list of rings (lists of (x,y)); even-odd via CrossSection fill rule positive with orientation fix."""
    cs = CrossSection(polys, fillrule=__import__('manifold3d').FillRule.EvenOdd)
    return cs.extrude(z1 - z0).translate((0, 0, z0))


def shapely_to_cs(geom):
    from manifold3d import FillRule
    rings = []
    gs = [geom] if geom.geom_type == 'Polygon' else list(geom.geoms)
    for p in gs:
        if p.is_empty:
            continue
        rings.append(list(p.exterior.coords)[:-1])
        for h in p.interiors:
            rings.append(list(h.coords)[:-1])
    return CrossSection(rings, fillrule=FillRule.EvenOdd)


def rotz(m, deg, cx=0.0, cy=0.0):
    return m.translate((-cx, -cy, 0)).rotate((0, 0, deg)).translate((cx, cy, 0))


def rotx(m, deg, cy=0.0, cz=0.0):
    return m.translate((0, -cy, -cz)).rotate((deg, 0, 0)).translate((0, cy, cz))


def roty(m, deg, cx=0.0, cz=0.0):
    return m.translate((-cx, 0, -cz)).rotate((0, deg, 0)).translate((cx, 0, cz))


def sector_xy(cx, cy, r0, r1, a0, a1, z0, z1, n=None):
    """Annular sector in XY, angles in degrees measured from +Y toward +X (clockwise seen from above)."""
    n = n or max(8, int(abs(a1 - a0) / 2) + 2)
    pts = []
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n); pts.append((cx + r1 * math.sin(a), cy + r1 * math.cos(a)))
    for i in range(n, -1, -1):
        a = math.radians(a0 + (a1 - a0) * i / n); pts.append((cx + r0 * math.sin(a), cy + r0 * math.cos(a)))
    if r0 <= 0:
        pts = pts[:n + 1] + [(cx, cy)]
    # make counter-clockwise
    area = sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))
    if area < 0:
        pts = pts[::-1]
    return CrossSection([pts]).extrude(z1 - z0).translate((0, 0, z0))


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    if not parts:
        return Manifold()
    return Manifold.batch_boolean(parts, __import__('manifold3d').OpType.Add)


def _tooth_polar(z, m, add=1.0, ded=1.25, n=10, alpha=20.0, thick=0.45):
    """the outline of one tooth (centred on angle 0) and the root after it, as (r, angle); z may be fractional (the
    virtual number of teeth of a bevel gear)"""
    rp = m * z / 2; ra = rp + add * m; rf = max(0.5, rp - ded * m)
    al = math.radians(alpha)
    rb = rp * math.cos(al)
    inv = lambda a: math.tan(a) - a
    half = thick * math.pi / z + inv(al)          # half the tooth's angle at the base circle (from the tooth's axis)
    r0 = max(rb, rf)
    rs = [r0 + (ra - r0) * k / n for k in range(n + 1)]
    ang = lambda r: half - inv(math.acos(min(1.0, rb / r)))
    seq = []
    if rf < r0:
        seq.append((rf, -ang(r0)))
    seq += [(r, -ang(r)) for r in rs] + [(r, ang(r)) for r in reversed(rs)]
    if rf < r0:
        seq.append((rf, ang(r0)))
    a_end, a_next = ang(r0), 2 * math.pi / z - ang(r0)
    seq += [(rf, a_end + (a_next - a_end) * j / 3) for j in (1, 2)]
    return seq


def gear_profile(z, m, cx=0, cy=0, add=1.0, ded=1.25, pts_per_tooth=10, phase=0.0, alpha=20.0, thick=0.45):
    """Involute spur gear outline, pressure angle alpha (rev. 0.16j: a true involute; before, the flanks were straight
    lines through three radii, and the printed wheels would not have run with the bought steel pinions). The tooth is
    'thick' of the circular pitch thick at the pitch circle (0.45: backlash 0.1 of the pitch between two such wheels
    on their centre distance, as before); below the base circle the flank goes radially down to the root circle."""
    one = _tooth_polar(z, m, add, ded, max(4, pts_per_tooth), alpha, thick)
    out = []
    for k in range(z):
        a0 = 2 * math.pi * k / z + phase
        out += [(cx + r * math.cos(a0 + a), cy + r * math.sin(a0 + a)) for r, a in one]
    return CrossSection([out])


def bevel_gear(z, m, apex, axis, toward, pitch_angle, face, back=3.0, hub_r=0.0, hub_len=0.0, phase=0.0, alpha=20.0, thick=0.45):
    """rev. 0.16j: a straight bevel gear. apex -- the point where the two shafts cross (the pitch cones' apex), axis --
    from the apex toward the gear's body, toward -- the direction (across the axis) where it meets its mate: a tooth is
    centred there when phase = 0 (the mate takes phase = pi / z_mate to put a gap there). The teeth are the involute
    profile of the big end, drawn on the plane across the axis and scaled toward the apex (Tredgold's approximation is
    not needed at these sizes); behind the big end -- a back disc to the root circle and a hub."""
    from manifold3d import Manifold
    apex = np.asarray(apex, float); a = np.asarray(axis, float); a /= np.linalg.norm(a)
    u = np.asarray(toward, float); u = u - a * (u @ a); u /= np.linalg.norm(u)
    v = np.cross(u, a)                                   # x -> u, y -> v, z -> -a: right-handed
    R = m * z / 2
    d = math.radians(pitch_angle)
    L = R / math.sin(d)                                  # cone distance at the big end
    dz_big = R / math.tan(d)                             # axial distance of the big end from the apex
    s = (L - face) / L
    hz = face * math.cos(d)                              # axial length of the teeth
    # Tredgold: the big end's teeth are those of the virtual spur gear on the back cone (zv = z / cos d teeth, radius
    # R / cos d), unrolled onto it. Every flank is a cone through the apex, so the outline is carried along the lines
    # from the apex onto the plane of the big end's pitch circle (a central projection), extruded toward the apex with
    # the scale that keeps it on those lines, and cut by the back and front cones (a body of revolution)
    zv = z / math.cos(d)
    Rv = R / math.cos(d)
    pts = []
    for k in range(z):
        a0 = 2 * math.pi * k / z + phase
        for r, av in _tooth_polar(zv, m, alpha=alpha, thick=thick):
            h = r - Rv
            rho = (R + h * math.cos(d)) * dz_big / (dz_big - h * math.sin(d))     # the back cone: out and toward the apex
            a_ = a0 + av * zv / z
            pts.append((rho * math.cos(a_), rho * math.sin(a_)))
    e = 1.5 * m * math.sin(d) + 0.5                       # the roots stand out past the big end's plane
    k0 = (dz_big + e) / dz_big
    s_end = max(0.05, (L - face) / L - 0.2)
    span = e + dz_big * (1 - s_end)
    cone = CrossSection([pts]).scale((k0, k0)).extrude(span, 0, 0.0, (s_end / k0, s_end / k0)).translate((0, 0, -e))
    rmax = R / s_end + 3 * m
    sd, cd = math.sin(d), math.cos(d)
    def zl(rr, LL):                                      # local z of the cone r sin d + t cos d = LL at radius rr
        return dz_big - (LL - rr * sd) / cd
    shell = CrossSection([_ccw([(0.0, zl(0, L)), (rmax, zl(rmax, L)), (rmax, zl(rmax, L - face)), (0.0, zl(0, L - face))])]).revolve(96)
    teeth = cone ^ shell
    rf = max(0.5, R - 1.25 * m)
    body = teeth + Manifold.cylinder(back, rf, rf, 64).translate((0, 0, -back))
    if hub_r > 0 and hub_len > 0:
        body = body + Manifold.cylinder(hub_len, hub_r, hub_r, 48).translate((0, 0, -back - hub_len))
    # local z = 0 is the big end; local +z goes toward the apex: world = apex + a * (dz_big - z) + u * x + v * y
    M = np.array([[u[0], v[0], -a[0], apex[0] + a[0] * dz_big],
                  [u[1], v[1], -a[1], apex[1] + a[1] * dz_big],
                  [u[2], v[2], -a[2], apex[2] + a[2] * dz_big]], float)
    return body.transform(M)


def _ccw(pts):
    area = sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))
    return pts if area > 0 else pts[::-1]


def ratchet_profile(n, r_root, r_tip, cx=0, cy=0):
    out = []
    for k in range(n):
        a0 = 2 * math.pi * k / n; a1 = 2 * math.pi * (k + 1) / n
        out.append((cx + r_root * math.cos(a0), cy + r_root * math.sin(a0)))
        out.append((cx + r_tip * math.cos(a1 - 1e-3), cy + r_tip * math.sin(a1 - 1e-3)))
    return CrossSection([_ccw(out)])


def to_arrays(m):
    mesh = m.to_mesh()
    return np.asarray(mesh.vert_properties)[:, :3].astype(np.float64), np.asarray(mesh.tri_verts).astype(np.int64)


def from_arrays(V, F):
    """rev. 0.14: a Manifold from vertex and triangle arrays (a mesh read from a file, e.g. the device's relief)."""
    import manifold3d
    m = manifold3d.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32))
    out = Manifold(m)
    if out.status() != manifold3d.Error.NoError:
        raise ValueError(f'from_arrays: {out.status()}')
    return out


# ---------------------------------------------------------------- rev. 0.18f: one-mesh tubes, clean meshes and their check
def sweep_tube(pts, r, seg=10, eps=1e-3):
    """rev. 0.18f: a round tube along a polyline as one closed mesh, no booleans (a union of short cylinders left micro
    edges where two almost coaxial ones meet). Every straight piece is an exact prism of the section cyl() gives; at a
    corner the pieces meet on the plane that halves the angle, so the tube does not get thinner in a bend."""
    P_ = [np.asarray(pts[0], float)]
    for p in pts[1:]:
        p = np.asarray(p, float)
        if np.linalg.norm(p - P_[-1]) >= eps:
            P_.append(p)
    if len(P_) < 2:
        return Manifold()
    P_ = np.array(P_)
    T = np.diff(P_, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]
    n = len(P_)
    a = 2 * np.pi * np.arange(seg) / seg
    ring = (np.c_[np.cos(a), np.sin(a), np.zeros(seg)] * r) @ _rot_to(T[0]).T        # the phase of cyl()
    V = [P_[0] + ring]
    for i in range(1, n):
        if i < n - 1:
            nb = T[i - 1] + T[i]
            at = ring - np.outer(ring @ nb / (T[i - 1] @ nb), T[i - 1])     # onto the halving plane along the piece
            V.append(P_[i] + at)
            ring = at - np.outer(at @ T[i], T[i])                          # the section of the next piece
        else:
            V.append(P_[i] + ring)
    V = np.vstack(V + [P_[:1], P_[-1:]])
    F, c0, c1, e = [], n * seg, n * seg + 1, (n - 1) * seg
    for k in range(seg):
        k1 = (k + 1) % seg
        F += [[c0, k1, k], [c1, e + k, e + k1]]
        for i in range(n - 1):
            p, q = i * seg + k, i * seg + k1
            F += [[p, q, q + seg], [p, q + seg, p + seg]]
    return from_arrays(V, F)


EDGE_MIN = 1e-4       # mm: a shorter edge is two points that should be one
NEEDLE_H = 1e-6       # mm: a triangle lower than this has no plane


NEEDLE_SAFE = 3e-5   # mm: what clean() aims at -- a file's float32 moves a vertex this much


def faults(V, F, h_min=NEEDLE_H):
    """rev. 0.18f: what is wrong with a mesh, as {} or {'zero': edges shorter than EDGE_MIN, 'needle': triangles with no
    height, 'nonmanifold': edges not shared by two triangles once the short edges are closed, 'touch': vertices that lie
    in one point (the surface touches itself)}"""
    V = np.asarray(V, float); F = np.asarray(F, np.int64)
    if not len(F):
        return {}
    P_ = V[F]
    L = np.linalg.norm(np.roll(P_, -1, 1) - P_, axis=2)
    A = np.linalg.norm(np.cross(P_[:, 1] - P_[:, 0], P_[:, 2] - P_[:, 0]), axis=1)
    h = A / np.maximum(L.max(1), 1e-12)
    short = L < EDGE_MIN
    G = _weld(V, F, EDGE_MIN)[1]
    e = np.sort(np.concatenate([G[:, [0, 1]], G[:, [1, 2]], G[:, [2, 0]]]), 1)
    _, c = np.unique(e, axis=0, return_counts=True)
    used = np.unique(F)
    out = dict(zero=int(short.sum() + 1) // 2, needle=int(((h < h_min) & ~short.any(1)).sum()), nonmanifold=int((c != 2).sum()),
               touch=int(len(used) - len(np.unique(np.round(V[used], 4) + 0.0, axis=0))))
    return {k: v for k, v in out.items() if v}


def _weld(V, F, tol):
    """the edges shorter than tol closed to a point, the triangles this leaves without area dropped"""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    while True:
        e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
        e = e[(np.linalg.norm(V[e[:, 0]] - V[e[:, 1]], axis=1) < tol) & (e[:, 0] != e[:, 1])]
        if not len(e):
            return V, F
        _, lab = connected_components(coo_matrix((np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(len(V), len(V))), directed=False)
        _, first = np.unique(lab, return_index=True)
        F = first[lab][F]
        F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]


def _no_needles(V, F, h_min=NEEDLE_SAFE):
    """a triangle whose middle vertex lies on its longest side: the side is turned over with the triangle beyond it (the
    two are remade on the middle vertex), so nothing opens"""
    F = F.copy()
    for _ in range(4):
        P_ = V[F]
        L = np.linalg.norm(np.roll(P_, -1, 1) - P_, axis=2)
        A = np.linalg.norm(np.cross(P_[:, 1] - P_[:, 0], P_[:, 2] - P_[:, 0]), axis=1)
        nd = np.nonzero(A / np.maximum(L.max(1), 1e-12) < h_min)[0]
        if not len(nd):
            break
        at = {(int(t[k]), int(t[(k + 1) % 3])): i for i, t in enumerate(F) for k in range(3)}
        done = set()
        for i in nd:
            k = int(L[i].argmax())
            a, c, b = (int(F[i][(k + j) % 3]) for j in range(3))        # the long side a-c, b between its ends
            j = at.get((c, a))
            if j is None or i in done or j in done:
                continue
            d = next(int(x) for x in F[j] if x not in (a, c))
            F[i], F[j] = (a, d, b), (d, c, b)
            done |= {i, j}
    return F


def clean(m):
    """rev. 0.18f: the same solid without micro edges and needles (what booleans of almost coinciding faces leave); a
    mesh that has none is returned as it is"""
    if m.is_empty() or not faults(*to_arrays(m), NEEDLE_SAFE):
        return m
    good = None
    for tol in (EDGE_MIN, 0.0, 3 * EDGE_MIN, 10 * EDGE_MIN):
        V, F = _weld(*to_arrays(m.simplify(tol) if tol else m), 1.5 * EDGE_MIN)
        F = _no_needles(V, F)
        u, i = np.unique(F, return_inverse=True)
        try:
            out = from_arrays(V[u], i.reshape(-1, 3))
        except ValueError:                       # the closed edge would fold the surface: try the next one
            continue
        if abs(out.volume() - m.volume()) > 0.05 + 1e-5 * abs(m.volume()):
            continue
        if not faults(*to_arrays(out), NEEDLE_SAFE):
            return out
        if good is None and not faults(*to_arrays(out)):
            good = out
    return m if good is None else good
