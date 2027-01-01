"""rev. 0.17a: lays the Bowden housings (sheaths.py SPEC) through the space the machine leaves free over its motions
(sheathocc.py) and writes data/sheaths.json.

Each housing: a straight lead out of its stop along the wire's line, then the cheapest way on a 2 mm grid between
the leads (A*, astar3.c) through cells at least CLEAR mm from anything any state of the machine takes, the cheaper
the nearer a fixed part (the housings run along the frame, not across open space), then pulled straight where the
free space lets it and rounded at every corner with R_BEND (or the most the corner's legs allow). The ones laid
before are in the way of the next.

  python3 -I tools/model/sheathroute.py OCC.npz [names...]"""
import ctypes, json, os, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
from scipy import ndimage
import sheaths as SH
import sheathocc as OC

CLEAR = 3.0          # mm from a cell's centre to the nearest taken cell's centre (the housing's radius + margin)
LEAD = 6.0
RELAX_CLEAR = 2.2
LEADS = (22.0, 16.0, 12.0, 8.0)
LEAD_TRY = [0]       # which lead length a try begins with (a corner right after a long lead may find no room)
R_MIN = 4.0          # the least radius a housing's bend may have (the bent tubes at the stops apart)
FAILED = []          # the corners of the last route that could not be rounded so
NEAR = 8.0           # "along the frame": within this of a fixed part
SO = os.path.join(paths.ROOT, 'gen', 'astar3.so')


def lib():
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'astar3.c')
    if not os.path.exists(SO) or os.path.getmtime(SO) < os.path.getmtime(src):
        os.makedirs(os.path.dirname(SO), exist_ok=True)
        subprocess.check_call(['gcc', '-O3', '-shared', '-fPIC', '-o', SO, src, '-lm'])
    L = ctypes.CDLL(SO)
    L.astar.restype = ctypes.c_int
    return L


def idx(p):
    return tuple(np.floor((np.asarray(p) - OC.ORIG) / OC.H).astype(int))


def ctr(i):
    return OC.ORIG + (np.asarray(i) + 0.5) * OC.H


class Grid:
    def __init__(self, mask, extra=None, ride=()):
        bits = OC.BIT['other'] | sum(OC.BIT[g] for g in OC.GROUPS if g not in ride)
        rest = sum(OC.REST[g] for g in ride)
        self.occ = ((mask & bits) != 0) | ((mask & rest) != 0)
        self.laid = extra if extra is not None else np.zeros(OC.DIMS, bool)     # (with the cells an exact check blocked)
        self.d_own = ndimage.distance_transform_edt(~self.occ) * OC.H         # (without the housings laid before: the leads)
        self.occ |= self.laid
        self.d_laid = ndimage.distance_transform_edt(~self.laid) * OC.H
        self.stat = (mask & OC.STATIC) != 0
        self.ds = ndimage.distance_transform_edt(~self.stat) * OC.H
        self.update()

    def update(self):
        self.d = ndimage.distance_transform_edt(~self.occ) * OC.H
        self.ok = self.d >= CLEAR


def tube_cells(pts, r=SH.R_OUT + 0.6):
    out = np.zeros(OC.DIMS, bool)
    for p, q in zip(pts[:-1], pts[1:]):
        p, q = np.asarray(p, float), np.asarray(q, float)
        n = max(2, int(np.linalg.norm(q - p) / (OC.H * 0.5)) + 1)
        for t in np.linspace(0, 1, n):
            c = p + (q - p) * t
            i0 = np.maximum(np.array(idx(c - r - OC.H)), 0); i1 = np.minimum(np.array(idx(c + r + OC.H)) + 1, OC.DIMS)
            I, J, K = np.meshgrid(*[np.arange(i0[k], i1[k]) for k in range(3)], indexing='ij')
            C = OC.ORIG + (np.stack([I, J, K], -1) + 0.5) * OC.H
            sel = np.linalg.norm(C - c, axis=-1) <= r
            out[I[sel], J[sel], K[sel]] = True
    return out


def dist_at(G, c, own=False):
    i = idx(c)
    if not all(0 <= i[a] < OC.DIMS[a] for a in range(3)):
        return -1.0
    return float((G.d_own if own else G.d)[i])


def free_run(G, q, e, need=2.6, upto=60.0, own=False):
    for t in np.arange(0.0, upto, 0.5):
        if dist_at(G, q + e * t, own) < need:
            return t
    return upto


def noodle(p, d, e, R, s0=1.0, s1=2.0):
    """a bent tube out of the stop: s0 along d, a quarter (or less) turn of radius R to e, s1 along e"""
    d = d / np.linalg.norm(d); e = e / np.linalg.norm(e)
    th = np.arccos(np.clip(d @ e, -1, 1))
    a = p + d * s0
    n = e - d * (d @ e); n = n / np.linalg.norm(n)
    c = a + n * R
    pts = [p, a]
    for i in range(1, 9):
        g = th * i / 8
        pts.append(c - n * R * np.cos(g) + d * R * np.sin(g))
    b = pts[-1]
    pts.append(b + e * s1)
    return pts


def exact_ok(pts, near):
    if not near:
        return True
    m = SH.tube(pts, SH.R_OUT + 0.15)
    bm = m.bounding_box()
    for q in near:
        b = q.mesh.bounding_box()
        if b[0] < bm[3] and b[3] > bm[0] and b[1] < bm[4] and b[4] > bm[1] and b[2] < bm[5] and b[5] > bm[2]:
            if (m ^ q.mesh).volume() > 0.005:
                return False
    return True


def end_way(G, p, d, near=(), carve_r=3.0, prefer=None):
    """the fixed start of a housing at its stop: a straight lead if there is room for one, else the best noodle (a
    bent tube in the stop); each tried against the parts round the stop at rest (exactly) and the space the machine
    takes over its motions (the grid); -> (points, the direction it leaves in, noodle radius or None)"""
    cands = []
    run = free_run(G, p + d * (carve_r + 2.0), d, need=2.0, upto=30.0, own=True) + 2.0      # (the housings laid before: exactly, in near)
    if prefer is not None:
        run = 0.0
    for Ls in LEADS[LEAD_TRY[0] % len(LEADS):] + LEADS[:LEAD_TRY[0] % len(LEADS)]:
        L_ = min(Ls, carve_r + run - 2.0)
        if L_ >= 8.0:
            pts = [p, p + d * L_]
            if exact_ok(pts, near):
                cands.append((run + 10.0, pts, d, None))
                break
    u = np.cross(d, [1.0, 0, 0]) if abs(d[0]) < 0.9 else np.cross(d, [0, 1.0, 0])
    u /= np.linalg.norm(u); v = np.cross(d, u)
    for R, back, s0 in ((4.0, 0.0, 1.0), (3.0, 0.0, 1.0), (3.0, 2.5, 1.0), (3.0, 4.0, 1.0), (3.0, -1.5, 1.0), (3.0, -3.0, 1.0),
                        (2.5, 0.0, 0.3)):   # (back: the bend begins inside the stop)
        for k in range(8):
            g = np.radians(45.0 * k)
            e = np.cos(g) * u + np.sin(g) * v
            for tilt in (90.0, 60.0, 120.0, 135.0):
                e2 = np.cos(np.radians(tilt)) * d + np.sin(np.radians(tilt)) * e
                if prefer is not None and e2 @ prefer < 0.6:
                    continue
                base = noodle(p - d * back, d, e2, R, s0=s0)
                if any(dist_at(G, q) < SH.R_OUT + 0.35 for q in base if np.linalg.norm(q - p) > carve_r and (q - p) @ d > -0.1):
                    continue
                r2 = free_run(G, base[-1], e2, upto=40.0)
                ext = max(0.0, min(r2 - 3.0, 12.0))
                pts = base[:-1] + [base[-1] + e2 * ext]
                if not exact_ok(pts, near):
                    pts = base
                    if not exact_ok(pts, near):
                        continue
                cands.append((r2 - (0 if tilt == 90.0 else 2.0 if tilt == 60.0 else 4.0) - (4.0 - R) - abs(back), pts, e2, R))
    if not cands:
        return [p, p + d * LEAD], d, None
    cands.sort(key=lambda c: -c[0])
    sc, pts, e2, R = cands[0]
    return pts, e2, R


def free_line(G, p, q):
    p, q = np.asarray(p, float), np.asarray(q, float)
    n = max(2, int(np.linalg.norm(q - p) / 0.5) + 1)
    C = p + (q - p) * np.linspace(0, 1, n)[:, None]
    return bool(np.all(ok_many(G, C, [])))


def nearest_ok(G, p, d, reach=14.0):
    """the first free cell on the line from p along d (or the nearest free one round p)"""
    inside = lambda i: all(0 <= i[a] < OC.DIMS[a] for a in range(3))
    for t in np.arange(0.0, reach, 0.5):
        c = p + d * t
        i = idx(c)
        if inside(i) and G.ok[i]:
            return i, c
    i0 = np.array(idx(p))
    best = None
    for r in range(1, 8):
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                for dk in range(-r, r + 1):
                    i = tuple(i0 + (di, dj, dk))
                    if inside(i) and G.ok[i]:
                        dd = np.linalg.norm(ctr(i) - p)
                        if best is None or dd < best[0]:
                            best = (dd, i)
        if best:
            return best[1], ctr(best[1])
    raise RuntimeError(f'no free cell near {p}')


def min_radius(pts):
    P_ = np.asarray(pts, float)
    r = np.inf
    for a, b, c in zip(P_[:-2], P_[1:-1], P_[2:]):
        ab, bc, ca = np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(a - c)
        ar = np.linalg.norm(np.cross(b - a, c - a)) / 2
        if ar > 1e-9:
            r = min(r, ab * bc * ca / (4 * ar))
    return r


def ok_many(G, Q, carve):
    Q = np.asarray(Q, float)
    I = np.floor((Q - OC.ORIG) / OC.H).astype(int)
    ins = np.all((I >= 0) & (I < np.array(OC.DIMS)), 1)
    I = np.clip(I, 0, np.array(OC.DIMS) - 1)
    ok = G.ok[I[:, 0], I[:, 1], I[:, 2]] & ins
    if carve:
        A = np.array([a for a, r in carve]); R = np.array([r for a, r in carve])
        dd = np.linalg.norm(Q[:, None, :] - A[None], axis=2)
        ok |= np.any(dd <= R[None], 1) & ins
    return ok


def fillet_free(G, pts):
    """round every inner corner of the polyline (its first and last legs are the leads: they may be used up to their
    whole length) with the largest radius up to R_BEND that keeps the arc in free space"""
    P_ = []
    for p in pts:
        p = np.asarray(p, float)
        if not P_ or np.linalg.norm(p - P_[-1]) > 1e-3:
            P_.append(p)
    n = len(P_)
    # tangent lengths available on each leg: a lead (first/last) whole, an inner leg shared by its two corners
    out = [P_[0]]
    used = [0.0] * n
    for k in range(1, n - 1):
        a, b, c = P_[k - 1], P_[k], P_[k + 1]
        u = b - a; v = c - b
        lu, lv = np.linalg.norm(u), np.linalg.norm(v)
        if lu < 1e-6 or lv < 1e-6:
            out.append(b); continue
        u, v = u / lu, v / lv
        th = np.arccos(np.clip(u @ v, -1, 1))
        if th < 1e-3:
            out.append(b); continue
        tmax_in = (lu - used[k - 1] - 0.3) if k == 1 else (0.5 * lu if k - 1 > 0 else lu)
        tmax_in = min(tmax_in, lu - used[k - 1])
        tmax_out = (lv - 0.3) if k == n - 2 else 0.5 * lv
        chosen = None
        for R in np.arange(SH.R_BEND, R_MIN - 0.01, -0.5):
            t = R * np.tan(th / 2)
            if t > tmax_in or t > tmax_out:
                continue
            p0, p1 = b - u * t, b + v * t
            nn = v - u; nn = nn / np.linalg.norm(nn)
            cc = b + nn * (R / np.cos(th / 2))
            q0, q1 = p0 - cc, p1 - cc
            m = max(4, int(np.degrees(th) / 7) + 1)
            arc = [cc + np.sin((1 - i / m) * th) / np.sin(th) * q0 + np.sin(i / m * th) / np.sin(th) * q1 for i in range(m + 1)]
            if all(ok_many(G, np.array(arc), [])):
                chosen = (t, arc); break
        if chosen is None:
            out.append(b); used[k] = 0.0
            if th > np.radians(4.0):
                FAILED.append(b)
            continue
        t, arc = chosen
        used[k] = t
        out += arc
    out.append(P_[-1])
    return [tuple(p) for p in out]


def route(G, L, pa, da, pb, db, near=((), ()), prefer=(None, None)):
    FAILED.clear()
    wa, ea, na = end_way(G, pa, da, near[0], prefer=prefer[0])
    wb, eb, nb = end_way(G, pb, db, near[1], prefer=prefer[1])
    qa, qb = wa[-1], wb[-1]
    carve = [(np.asarray(c), CLEAR + 1.0) for c in list(wa) + list(wb)]
    carve += [(qa + ea * t, CLEAR + 1.0) for t in np.arange(0, 14, 1.0)] + [(qb + eb * t, CLEAR + 1.0) for t in np.arange(0, 14, 1.0)]
    for c, r in carve:                      # the cells by the stops are free for this housing
        i = idx(c)
        if all(0 <= i[k] < OC.DIMS[k] for k in range(3)):
            pass
    ok0 = G.ok.copy()
    for c, r in carve:
        i0 = np.maximum(np.array(idx(c - r)), 0); i1 = np.minimum(np.array(idx(c + r)) + 1, OC.DIMS)
        G.ok[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = True
    G.ok &= G.d_laid >= CLEAR                   # the housings laid before stay out of bounds, by the stops too
    try:
        ia, ca = nearest_ok(G, qa + ea * 2.0, ea)
        ib, cb = nearest_ok(G, qb + eb * 2.0, eb)
        cost = np.where(G.ok, np.where(G.ds <= NEAR, 1.0, 1.6), -1.0).astype(np.float32)
        nx, ny, nz = OC.DIMS
        lin = lambda i: int((int(i[0]) * ny + int(i[1])) * nz + int(i[2]))
        out = np.zeros(400000, np.int32)
        m = L.astar(cost.ctypes.data_as(ctypes.c_void_p), nx, ny, nz, lin(ia), lin(ib), out.ctypes.data_as(ctypes.c_void_p), len(out))
        if m < 0:
            raise RuntimeError('no way')
        cells = out[:m][::-1]
        path = [ctr(((c // nz) // ny, (c // nz) % ny, c % nz)) for c in cells]
        pts = [qa] + path[1:-1] + [qb]
        keep = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not free_line(G, pts[i], pts[j]):
                j -= 1
            keep.append(pts[j]); i = j
        G.ok = (G.d_own >= RELAX_CLEAR) | G.ok    # the arcs may come nearer than the search did, and by the housings laid
                                                  # before (the check is exact later)
        band = fillet_free(G, [wa[-2], wa[-1]] + keep + [wb[-1], wb[-2]])[1:-1]
    finally:
        G.ok = ok0
    sm = [tuple(p) for p in wa[:-1]] + band + [tuple(p) for p in wb[:-1][::-1]]
    rmin = min_radius(band)
    Lh = float(np.sum(np.linalg.norm(np.diff(np.asarray(sm), axis=0), axis=1)))
    return sm, rmin, Lh, keep, (na, nb)


def host_cells(ps, allowed, ends, reach=12.0):
    """the cells of the housing's hosts near its ends (the stops, the blocks it passes through): not in its way"""
    out = np.zeros(OC.DIMS, bool)
    for p in ps:
        if not any(h in p.name for h in allowed):
            continue
        tmp = np.zeros(OC.DIMS, bool)
        OC.raster(p.mesh, tmp)
        for e in ends:
            lo = np.maximum(np.array(idx(np.asarray(e) - reach)), 0); hi = np.minimum(np.array(idx(np.asarray(e) + reach)) + 1, OC.DIMS)
            out[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] |= tmp[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
    return out


def exact_hits(pts, ps, allowed, laid_meshes):
    P_ = np.asarray(pts, float); T_ = np.diff(P_, axis=0); T_ = T_[np.linalg.norm(T_, axis=1) > 1e-6]; T_ /= np.linalg.norm(T_, axis=1)[:, None]
    back = np.nonzero((T_[:-1] * T_[1:]).sum(1) < SH.KINK)[0]
    if len(back):                          # rev. 0.27: a corner left sharp, or the route turns right back on itself: no tube goes so
        q = P_[back[0] + 1]
        return [('a kink', tuple(q - 1.0) + tuple(q + 1.0))]
    m = SH.tube(pts)
    bm = m.bounding_box()
    out = []
    for p in list(ps) + [type('L', (), dict(name='sheath ' + n, mesh=mm))() for n, mm in laid_meshes]:
        if any(h in p.name for h in allowed):
            continue
        b = p.mesh.bounding_box()
        if not (b[0] < bm[3] and b[3] > bm[0] and b[1] < bm[4] and b[4] > bm[1] and b[2] < bm[5] and b[5] > bm[2]):
            continue
        i = m ^ p.mesh
        if i.volume() > 0.02:
            out.append((p.name, i.bounding_box()))
    return out


def main():
    occf = sys.argv[1]
    only = sys.argv[2:]
    import parts as PT
    Z = np.load(occf, allow_pickle=True)
    mask = Z['mask']
    GR = dict((str(k), str(v)) for k, v in Z['groups'])
    L = lib()
    ps = PT.build(PT.State())
    by = {p.name: p for p in ps}
    D = SH.load()
    ps = [p for p in ps if not p.name.startswith(('sheath ', 'wire cord in '))]
    laid = np.zeros(OC.DIMS, bool)
    laid_meshes = []
    for name, a, b, note in SH.SPEC:
        if name in D and name not in only and (only or D[name].get('hand')):         # (hand: laid by hand, kept unless named)
            laid |= tube_cells(D[name]['pts'])
            laid_meshes.append((name, SH.tube(D[name]['pts'])))
    first = ['N', 'read C', 'read H', 'read R', 'read W', 'read B', 'reset', 'O', 'shift']     # the tight ones first
    for name, a, b, note in sorted(SH.SPEC, key=lambda e: first.index(e[0]) if e[0] in first else len(first)):
        if name not in only and (only or D.get(name, {}).get('hand')):
            continue
        t = time.time()
        ends = []
        ride = set()
        for e in (a, b):
            p, d, c = SH.end_of(e, by)
            e_ = SH._special(e)
            host = e_[1] if e_[0] == 'wire' else e_[3]
            if host and GR.get(host) and GR[host] != 'carriage':      # (the carriage goes far: keep out of its whole way)
                ride.add(GR[host])
            ends.append((p, d, c))
        (pa, da, ca), (pb, db, cb) = ends
        allowed = set(SH.hosts(name))
        block = np.zeros(OC.DIMS, bool)
        res = None
        own = host_cells(ps, allowed, [pa, pb])
        near = []
        laid_parts = [type('L', (), dict(name='sheath ' + n, mesh=mm))() for n, mm in laid_meshes]
        for e in (pa, pb):
            nr = []
            for q in list(ps) + laid_parts:
                if any(h in q.name for h in allowed):
                    continue
                bq = q.mesh.bounding_box()
                if all(bq[k] < e[k] + 35 and bq[k + 3] > e[k] - 35 for k in range(3)):
                    nr.append(q)
            near.append(nr)
        best = None
        for attempt in range(8):
            LEAD_TRY[0] = attempt // 2
            G = Grid(mask & ~(own * 255).astype(np.uint8), laid | block, tuple(ride))
            try:
                res = route(G, L, pa, da, pb, db, near, SH.prefer(name))
            except RuntimeError as e:
                print(f'  {name}: {e}', flush=True)
                break
            hits = exact_hits(res[0], ps, allowed, laid_meshes)
            sharp = list(FAILED)
            score = (len(hits), len(sharp))
            if best is None or score < best[0]:
                best = (score, res)
            if not hits and not sharp:
                break
            for c in sharp:                     # a corner too tight to round: keep the next try off it
                lo = np.maximum(np.array(idx(np.asarray(c) - 2.5)), 0); hi = np.minimum(np.array(idx(np.asarray(c) + 2.5)) + 1, OC.DIMS)
                block[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] = True
            for hn, hb in hits:
                lo = np.maximum(np.array(idx(np.asarray(hb[:3]) - 1.5)), 0); hi = np.minimum(np.array(idx(np.asarray(hb[3:]) + 1.5)) + 1, OC.DIMS)
                block[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]] = True
            print(f'  {name} try {attempt + 1}: {[h[0] for h in hits]}', flush=True)
        if best is not None and best[0][1] and not best[0][0]:
            # a corner too tight left by a stop: the destination lies behind it -- try the stops' bent tubes turned
            # each way in turn
            base_pref = SH.prefer(name)
            for which in (0, 1):
                for ax in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)):
                    pr = list(base_pref); pr[which] = np.asarray(ax, float)
                    G = Grid(mask & ~(own * 255).astype(np.uint8), laid | block, tuple(ride))
                    try:
                        r2 = route(G, L, pa, da, pb, db, near, tuple(pr))
                    except RuntimeError:
                        continue
                    h2 = exact_hits(r2[0], ps, allowed, laid_meshes)
                    sc = (len(h2), len(FAILED))
                    if sc < best[0]:
                        best = (sc, r2)
                    if sc == (0, 0):
                        break
                if best[0] == (0, 0):
                    break
        if best is None:
            print(f'{name}: no way', flush=True)
            continue
        sm, rmin, Lh, keep, nd = best[1]
        hits = exact_hits(sm, ps, allowed, laid_meshes)
        D[name] = dict(pts=[[round(float(v), 3) for v in p] for p in sm], len=round(Lh, 1), rmin=round(float(rmin), 1),
                       noodles=[n for n in nd],
                       a=dict(p=[float(v) for v in pa], d=[float(v) for v in da], c=None if ca is None else [float(v) for v in ca]),
                       b=dict(p=[float(v) for v in pb], d=[float(v) for v in db], c=None if cb is None else [float(v) for v in cb]))
        laid |= tube_cells(sm)
        laid_meshes.append((name, SH.tube(sm)))
        print(f'{name}: {"LEFT " + str([h[0] for h in hits]) + " " if hits else ""}{"SHARP " + str(best[0][1]) + " " if best[0][1] else ""}{Lh:.0f} mm, {len(keep)} corners, least radius {rmin:.1f}, noodles {nd}, rides {sorted(ride)}  ({time.time() - t:.0f}s)', flush=True)
        with open(SH.FILE, 'w') as f:
            json.dump(D, f, indent=0)


if __name__ == '__main__':
    main()
