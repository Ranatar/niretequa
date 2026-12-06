"""Audit of the contact shapes behind stage 1 (rev. 0.14): which bodies are held by line or point contacts at a sharp
edge of a part (edge on face, edge on edge, corner on face) and would fall without them.
Usage: python3 -I tools/physics/edge_audit.py [attitude...]  -> gen/physics/edge_audit.json"""
import sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import numpy as np
from scipy.optimize import linprog
import units as U
import stage1 as S1
import contactgeo as CG

FACE_MM = 0.5          # a patch with both extents above this is a face contact
SHARP_DEG = 30.0       # a crease sharper than this at the patch is an edge of the part
NEAR_MM = 0.4


def clusters(X, N, cos_tol=0.94):
    used = np.zeros(len(X), bool); out = []
    for k in range(len(X)):
        if used[k]:
            continue
        g = (~used) & (N @ N[k] > cos_tol); used |= g
        out.append((X[g], N[g].mean(0) / np.linalg.norm(N[g].mean(0))))
    return out


def extents(Xg, n):
    if len(Xg) < 2:
        return 0.0, 0.0
    e1 = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
    P = np.c_[Xg @ e1, Xg @ e2]; P -= P.mean(0)
    s = np.linalg.svd(P, compute_uv=False) if len(P) > 1 else np.zeros(2)
    _, _, Vt = np.linalg.svd(P, full_matrices=False)
    q = P @ Vt.T
    r = np.ptp(q, 0)
    return float(r[0]), float(r[1]) if len(r) > 1 else 0.0


def crease(S, i, x, T=None):
    """Largest angle between the normals of part i's faces within NEAR_MM of the point x (mm)."""
    m = CG.tm_at(S, i, T)
    c = m.triangles_center
    d = np.linalg.norm(c - x, axis=1)
    _, dd, tri = __import__('trimesh').proximity.closest_point(m, x[None])
    near = np.nonzero(d < max(NEAR_MM, 1.5 * np.sqrt(m.area_faces.max())))[0]
    # faces actually touching the point: their plane passes within NEAR_MM and the point projects into a small ball
    sel = []
    for f in near:
        tri_v = m.triangles[f]
        cp, df, _ = __import__('trimesh').proximity.closest_point(__import__('trimesh').Trimesh(tri_v, [[0, 1, 2]], process=False), x[None])
        if df[0] < NEAR_MM:
            sel.append(f)
    if len(sel) < 2:
        return 0.0
    Nf = m.face_normals[sel]
    G = np.clip(Nf @ Nf.T, -1, 1)
    return float(np.degrees(np.arccos(G.min())))


def shape(S, c):
    X = c['X'] / U.MM; N = c['N']
    best = ('point', 0.0, 0.0)
    for Xg, n in clusters(X, N):
        a, b = extents(Xg, n)
        kind = 'face' if b >= FACE_MM else ('line' if a >= FACE_MM else 'point')
        rank = {'point': 0, 'line': 1, 'face': 2}
        if rank[kind] > rank[best[0]] or (kind == best[0] and a > best[1]):
            best = (kind, a, b)
    if best[0] == 'face':
        return dict(kind='face', ext=[round(best[1], 2), round(best[2], 2)])
    xm = X.mean(0)
    ci, ck = crease(S, c['i'], xm), crease(S, c['k'], xm)
    return dict(kind=best[0], ext=[round(best[1], 2), round(best[2], 2)], crease_i=round(ci), crease_k=round(ck),
                edge=bool(max(ci, ck) > SHARP_DEG))


def hold(D, b, wg, skip=()):
    cols, lb = [], []
    for ci, c in enumerate(D['cont']):
        if ci in skip:
            continue
        for x, n, s in zip(c['X'], c['N'], c['side']):
            for bb, sg in ((c['bp'][s], 1), (c['bq'][s], -1)):
                if bb != b:
                    continue
                mu = c['mu']
                e1 = np.cross(n, [1, 0, 0] if abs(n[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
                for d in (n + mu * e1, n - mu * e1, n + mu * e2, n - mu * e2):
                    cols.append(sg * np.r_[np.cross(x, d), d]); lb.append(0.0)
    for ba, bb, rws in D['joints']:
        if b in (ba, bb):
            for wo, wv in rws:
                cols.append(np.r_[wo, wv]); lb.append(None)
    rhs = -wg[6 * b:6 * b + 6]
    W = max(D['m'][b] * U.G, 1e-6)
    sc = np.r_[np.full(3, 1 / 0.05), np.ones(3)]
    nC = len(cols)
    A = np.array(cols).T if nC else np.zeros((6, 0))
    r = linprog(np.r_[np.zeros(nC), sc, sc], A_eq=np.hstack([A, np.eye(6), -np.eye(6)]), b_eq=rhs,
                bounds=[(l, None) for l in lb] + [(0, None)] * 12, method='highs')
    if r.status != 0:
        return False
    sl = r.x[nC:nC + 6] - r.x[nC + 6:]
    return bool(np.linalg.norm(sl[3:]) <= 0.02 * W + 1e-5 and np.linalg.norm(sl[:3]) <= 0.02 * W * 0.05 + 1e-6)


def main():
    atts = sys.argv[1:] or ['рабочее']
    D = S1.setup('design')
    springs = json.load(open(os.path.join(U.DATA, 'springs.json')))['springs']
    wsp, _, _ = S1.spring_loads(D, springs)
    S = D['S']
    shp = [shape(S, c) for c in D['cont']]
    cnt = {}
    for s in shp:
        k = s['kind'] + ('/edge' if s.get('edge') else '')
        cnt[k] = cnt.get(k, 0) + 1
    print('contact pairs by shape', cnt, flush=True)
    by = {}
    for ci, c in enumerate(D['cont']):
        for b in {c['bp'][0], c['bq'][0]}:
            if b:
                by.setdefault(b, []).append(ci)
    out = dict(counts=cnt, attitudes={})
    for name, g in S1.ATTITUDES:
        if name not in atts:
            continue
        wg = S1.gravity_wrench(D['m'], D['c'], D['nb'], g, D['flex']) + wsp
        rows = []
        for b, cis in sorted(by.items()):
            if not hold(D, b, wg):
                continue
            weak = [ci for ci in cis if shp[ci]['kind'] != 'face']
            if not weak:
                continue
            crit = [ci for ci in weak if not hold(D, b, wg, skip={ci})]
            all_weak = not hold(D, b, wg, skip=set(weak))
            if crit or all_weak:
                rows.append(dict(body=b, parts=S1.body_names(D, b)[:4], mass_g=round(D['m'][b] * 1e3, 2),
                                 critical=[dict(a=D['cont'][ci]['a'], b=D['cont'][ci]['b'], **shp[ci]) for ci in crit],
                                 needs_some_nonface=all_weak,
                                 nonface=[dict(a=D['cont'][ci]['a'], b=D['cont'][ci]['b'], **shp[ci]) for ci in weak]))
        out['attitudes'][name] = rows
        print(name, 'bodies resting on line/point contacts', len(rows),
              'of them on a sharp edge', sum(1 for r in rows if any(x.get('edge') for x in r['critical'] or r['nonface'])), flush=True)
    json.dump(out, open(os.path.join(U.GEN, 'edge_audit.json'), 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
