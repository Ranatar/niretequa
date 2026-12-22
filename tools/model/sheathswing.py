"""rev. 0.18: the reading head's housings while the head is swung out for a change of the font ring.

The five housings of the reading cords (W, B, C, H, R) begin in stops on the reading arm: the arm goes up 15 mm and
turns 90 deg about its pin for a change of the ring (reader.swing_tf), and the housings' upper ends go with it. Until
0.18 the model drew that by fading the stop's displacement along the housing: the drawn housing then went straight
through the post's cap, the arm's dowel and the post, and its end stood askew in its stop (the ring's change was
'not free'). Here each housing's free part is laid as a flexible rod would lie: an elastic band from its stop (the
first TURN_HOLD mm go straight out of the stop, as the ferrule holds it) to its route at rest further on, smoothed,
kept CLEAR mm off every part of the machine in that pose and off the other four housings. Each pose of the swing is
laid in turn, starting from the last one (the housings are moved by the arm, not put there).

What comes out: per housing and pose, the points of the free part (data/sheaths.json, key 'swing'), the least
distance to the parts and to the other housings, the least bend radius, and the length the free part needs over its
length at rest -- the housing is cut that much longer (it lies in a gentle bow at rest).
Usage: python3 -I sheathswing.py   (some 15 minutes)"""
import os, sys, json, math, time
import numpy as np
import cv2
from scipy import ndimage
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
from tpm_progress import Console

progress = Console('оболочки / отвод головки')
NAMES = ('read W', 'read B', 'read C', 'read H', 'read R')
H = 0.5                                   # cell, mm
ORIG = np.array([20.0, -95.0, 180.0])
DIMS = (220, 200, 352)                    # x 20..130, y -95..5, z 180..356
CLEAR = 1.25 + 0.4                        # housing radius + margin to the parts
CLEAR_H = 2.5 + 0.3                       # between two housings' axes
HOLD = 4.0                                # straight out of the stop
FREE = 170.0                              # the free part: this much of the route from the stop (the rest stays put)
STEP = 1.0
FS = [round(0.05 * k, 2) for k in range(1, 21)]


def raster(mesh, occ):
    b = mesh.bounding_box()
    i0 = max(0, int(np.floor((b[0] - ORIG[0]) / H)) - 1); i1 = min(DIMS[0], int(np.ceil((b[3] - ORIG[0]) / H)) + 1)
    j0 = max(0, int(np.floor((b[1] - ORIG[1]) / H)) - 1); j1 = min(DIMS[1], int(np.ceil((b[4] - ORIG[1]) / H)) + 1)
    k0 = max(0, int(np.floor((b[2] - ORIG[2]) / H))); k1 = min(DIMS[2], int(np.floor((b[5] - ORIG[2]) / H)) + 1)
    if i1 <= i0 or j1 <= j0 or k1 <= k0:
        return
    sc = 16
    for k in range(k0, k1):
        zc = ORIG[2] + (k + 0.5) * H
        if not (b[2] < zc < b[5]):
            continue
        polys = mesh.slice(zc).to_polygons()
        pts = [np.round(((np.asarray(p) - ORIG[:2]) / H - 0.5 - (i0, j0)) * sc).astype(np.int32) for p in polys if len(p) >= 3]
        if not pts:
            continue
        img = np.zeros((j1 - j0, i1 - i0), np.uint8)
        # even-odd: a bore or the hollow post stays open (fillPoly of all the rings at once)
        cv2.fillPoly(img, pts, 1, lineType=cv2.LINE_8, shift=4)
        cv2.polylines(img, pts, True, 1, lineType=cv2.LINE_8, shift=4)
        occ[i0:i1, j0:j1, k] |= img.T.astype(bool)


def field(parts_):
    occ = np.zeros(DIMS, bool)
    lo, hi = ORIG, ORIG + np.array(DIMS) * H
    for p in parts_:
        b = np.array(p.mesh.bounding_box())
        if (b[:3] > hi).any() or (b[3:] < lo).any():
            continue
        raster(p.mesh, occ)
    d = (ndimage.distance_transform_edt(~occ) * H).astype(np.float32)
    return d, tuple(np.gradient(d, H))


def sample(d, P):
    """distance (trilinear on the cells' centres) and its gradient (central differences, nearest cell) at the points P;
    d is (dist, (gx, gy, gz))"""
    dist, gr = d
    g = (P - ORIG) / H - 0.5
    g = np.clip(g, 0, np.array(DIMS) - 1.001)
    i = np.floor(g).astype(int); t = g - i
    out = np.zeros(len(P))
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                w = (t[:, 0] if dx else 1 - t[:, 0]) * (t[:, 1] if dy else 1 - t[:, 1]) * (t[:, 2] if dz else 1 - t[:, 2])
                out += w * dist[i[:, 0] + dx, i[:, 1] + dy, i[:, 2] + dz]
    n = np.clip(np.round(g).astype(int), 0, np.array(DIMS) - 1)
    grad = np.stack([gr[k][n[:, 0], n[:, 1], n[:, 2]] for k in range(3)], 1)
    return out, grad


def resample(P, step=STEP, n=None):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    if n is None:
        n = max(2, int(round(s[-1] / step)) + 1)
    u = np.linspace(0, s[-1], n)
    return np.stack([np.interp(u, s, P[:, k]) for k in range(3)], 1)


def length(P):
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum())


def bend_min(P, span=4):
    r = []
    for i in range(span, len(P) - span):
        a, b, c = P[i - span], P[i], P[i + span]
        ab, bc, ca = np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(a - c)
        area = np.linalg.norm(np.cross(b - a, c - a)) / 2
        if area > 1e-9:
            r.append(ab * bc * ca / (4 * area))
    return min(r) if r else 1e9


def relax(bands, d, fixed_head, iters=600):
    """bands: {name: (n, 3) points}; fixed_head: {name: k} -- the first k points are held (the stop's straight lead);
    the last point and the one before are held (the route at rest goes on from there)"""
    names = list(bands)
    for it in range(iters):
        for nm in names:
            P = bands[nm]; k = fixed_head[nm]
            # bending: move each point toward the mean of its neighbours (and of the second neighbours, stiffer)
            Q = P.copy()
            Q[1:-1] += 0.2 * (P[:-2] + P[2:] - 2 * P[1:-1])
            Q[2:-2] -= 0.06 * (P[:-4] - 4 * P[1:-3] + 6 * P[2:-2] - 4 * P[3:-1] + P[4:])
            # the parts
            dist, grad = sample(d, Q)
            gn = np.linalg.norm(grad, axis=1, keepdims=True) + 1e-9
            push = np.clip(CLEAR - dist, 0, None)[:, None] * grad / gn
            Q += 0.8 * push
            Q[:k] = P[:k]; Q[-2:] = P[-2:]
            bands[nm] = Q
        # the other housings
        for a_ in range(len(names)):
            for b_ in range(a_ + 1, len(names)):
                A, B = bands[names[a_]], bands[names[b_]]
                D = np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2)
                ii, jj = np.nonzero(D < CLEAR_H)
                if len(ii):
                    v = A[ii] - B[jj]; L = np.linalg.norm(v, axis=1, keepdims=True) + 1e-9
                    m = 0.5 * (CLEAR_H - L) * v / L
                    ka, kb = fixed_head[names[a_]], fixed_head[names[b_]]
                    oka = (ii >= ka) & (ii < len(A) - 2); okb = (jj >= kb) & (jj < len(B) - 2)
                    np.add.at(A, ii[oka], 0.5 * m[oka]); np.add.at(B, jj[okb], -0.5 * m[okb])
        if it % 25 == 24:
            for nm in names:
                k = fixed_head[nm]; P = bands[nm]
                tail = resample(P[k - 1:], n=len(P) - k + 1)
                bands[nm] = np.vstack([P[:k - 1], tail])
    return bands


def stops(ps, rest):
    """each housing's stop: the exit point and the way out, moved with the stop part (Kabsch of its vertices)"""
    out = {}
    for nm in NAMES:
        ch = nm.split()[1]
        V = np.asarray(ps[f'read sheath stop {ch}'].mesh.to_mesh().vert_properties)[:, :3]
        V0 = rest[ch]
        ca, cb = V0.mean(0), V.mean(0)
        U, S, Vt = np.linalg.svd((V0 - ca).T @ (V - cb))
        dd = np.sign(np.linalg.det(Vt.T @ U.T))
        R = Vt.T @ np.diag([1, 1, dd]) @ U.T
        out[nm] = (R, cb - R @ ca)
    return out


def main():
    import parts as PT
    import sheaths as SH
    t0 = time.time()
    D = SH.load()
    ps0 = {p.name: p for p in PT.build(PT.State())}
    rest = {nm.split()[1]: np.asarray(ps0[f'read sheath stop {nm.split()[1]}'].mesh.to_mesh().vert_properties)[:, :3] for nm in NAMES}
    routes, heads, L0 = {}, {}, {}
    for nm in NAMES:
        P = resample(np.asarray(D[nm]['pts'], float))
        s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
        kf = int(np.searchsorted(s, min(FREE, 0.6 * s[-1])))
        routes[nm] = P[:kf + 1]
        heads[nm] = int(round(HOLD / STEP)) + 1
        L0[nm] = length(routes[nm])
    bands = {nm: routes[nm].copy() for nm in NAMES}
    res = {nm: dict(free=round(L0[nm], 1), poses={}) for nm in NAMES}
    worst = dict(parts=1e9, housings=1e9, bend=1e9, extra=0.0)
    for f in FS:
        progress.count('Положения', FS.index(f) + 1, len(FS), f'f {f:.2f}')
        st = PT.State(head_swing=f)
        ps = {p.name: p for p in PT.build(st)}
        obst = [p for n, p in ps.items() if not n.startswith(('sheath read', 'read sheath stop')) and p.kind != 'ref']
        d = field(obst)
        T = stops(ps, rest)
        for nm in NAMES:
            R, t = T[nm]
            P0 = routes[nm]
            k = heads[nm]
            lead = P0[:k] @ R.T + t            # the stop's straight lead, turned with it
            B = bands[nm]
            # the band as it was in the last pose, its head moved onto the new lead; the rest in between faded
            dh = lead[-1] - B[k - 1]
            w = np.clip(1.0 - np.arange(len(B) - k) / max(1, (len(B) - k) * 0.7), 0, 1)[:, None]
            bands[nm] = np.vstack([lead, B[k:] + w * dh])
        bands = relax(bands, d, heads, iters=900)
        for nm in NAMES:
            P = bands[nm]
            dist, _ = sample(d, P[heads[nm]:])
            others = [bands[o] for o in NAMES if o != nm]
            dh = min(np.linalg.norm(P[heads[nm]:, None, :] - Q[None, :, :], axis=2).min() for Q in others)
            r_ = bend_min(P)
            ex = length(P) - L0[nm]
            res[nm]['poses'][f'{f:.2f}'] = dict(pts=np.round(P[::2], 2).tolist() + ([np.round(P[-1], 2).tolist()] if (len(P) - 1) % 2 else []),
                                                parts=round(float(dist.min()) - 1.25, 2), housings=round(float(dh) - 2.5, 2),
                                                bend=round(r_, 1), extra=round(ex, 1))
            worst['parts'] = min(worst['parts'], float(dist.min()) - 1.25)
            worst['housings'] = min(worst['housings'], float(dh) - 2.5)
            worst['bend'] = min(worst['bend'], r_)
            worst['extra'] = max(worst['extra'], ex)
            res[nm]['extra'] = round(max(res[nm].get('extra', 0.0), ex), 1)
        print(f'f {f:.2f}: ' + ', '.join(f"{nm[5:]} {res[nm]['poses'][f'{f:.2f}']['parts']:+.2f}/{res[nm]['poses'][f'{f:.2f}']['housings']:+.2f}/"
                                          f"R{res[nm]['poses'][f'{f:.2f}']['bend']:.0f}/{res[nm]['poses'][f'{f:.2f}']['extra']:+.1f}" for nm in NAMES), flush=True)
    for nm in NAMES:
        D[nm]['swing'] = res[nm]
    json.dump(D, open(SH.FILE, 'w', encoding='utf-8'), ensure_ascii=False, indent=0)
    print('worst', {k: round(v, 2) for k, v in worst.items()}, f'{time.time() - t0:.0f} s')


if __name__ == '__main__':
    main()
