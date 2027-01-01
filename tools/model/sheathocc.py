"""rev. 0.17a: the space the machine takes over its motions, as a voxel grid -- for laying the Bowden housings
(sheathroute.py). Every part is sliced at the cells' mid-heights and its sections filled; a part whose mesh is the
same in two states is filled once. The union over a sample of states (the sweeps' sets, the carriage along the line,
the keys, the shuttle's slide) is the space the housings keep out of.

  python3 -I tools/model/sheathocc.py OUT.npz [--fast]"""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import numpy as np
import cv2

H = 2.0
ORIG = np.array([-270.0, -406.0, -6.0])
DIMS = (272, 290, 190)
SKIP = ('sheath ', 'wire cord in ')               # rev. 0.27: the cords inside the housings go with them


def raster(mesh, occ, scale=16):
    b = mesh.bounding_box()
    i0 = max(0, int(np.floor((b[0] - ORIG[0]) / H)) - 1); i1 = min(DIMS[0], int(np.ceil((b[3] - ORIG[0]) / H)) + 1)
    j0 = max(0, int(np.floor((b[1] - ORIG[1]) / H)) - 1); j1 = min(DIMS[1], int(np.ceil((b[4] - ORIG[1]) / H)) + 1)
    k0 = max(0, int(np.floor((b[2] - ORIG[2]) / H - 0.5))); k1 = min(DIMS[2], int(np.ceil((b[5] - ORIG[2]) / H - 0.5)) + 1)
    if i1 <= i0 or j1 <= j0:
        return
    k0 = max(0, int(np.floor((b[2] - ORIG[2]) / H)))
    k1 = min(DIMS[2], int(np.floor((b[5] - ORIG[2]) / H)) + 1)
    for k in range(k0, k1):
        zc = ORIG[2] + (k + 0.5) * H
        # three planes in each cell: a plate thinner than a cell (a roof 1.6 mm thick) is not lost between two
        img = np.zeros((j1 - j0, i1 - i0), np.uint8)
        for z in (zc - 0.45 * H, zc, zc + 0.45 * H):
            if not (b[2] < z < b[5]):
                continue
            polys = mesh.slice(z).to_polygons()
            pts = [np.round(((np.asarray(p) - ORIG[:2]) / H - 0.5 - (i0, j0)) * scale).astype(np.int32) for p in polys if len(p) >= 3]
            if not pts:
                continue
            one = np.zeros_like(img)
            cv2.fillPoly(one, pts, 1, lineType=cv2.LINE_8, shift=4)
            # a thin part between cell centres still blocks: its outline drawn too
            cv2.polylines(one, pts, True, 1, lineType=cv2.LINE_8, shift=4)
            img |= one
        occ[i0:i1, j0:j1, k] |= img.T.astype(bool)


def states(fast):
    import parts as PT, params as P, scenarios as SC
    sys.path.insert(0, os.path.join(paths.ROOT, 'tools', 'inspect')); sys.path.insert(0, os.path.join(paths.ROOT, 'tools', 'physics'))
    import sweep, quickcheck
    out = sweep.machine_states() + sweep.feel_states()[::(3 if fast else 1)] + quickcheck.states(fast=True)[::(4 if fast else 1)]
    import reader as RD                                                # every cell read (scenarios.py 'read'), the sector H's values
    for m in range(P.NPOS):
        for r_ in range(P.NROWS):
            v = RD.cell_code(m, r_)
            if v is None:
                continue
            feel, fr = RD.read_state(v, 1.0)
            out.append((f'read {m}/{r_}', PT.State(pos=float(m), row=float(r_), detent=1.0, feel=feel, frames=fr,
                                                  mem={'B': float(v[1]), 'C': float(v[2]), 'H': float(v[3])})))
    for kh in (0, 2, 4, 6, 8, 10):
        out.append((f'H {kh}', PT.State(frames={'H': float(kh)}, mem={'H': float(kh)})))
        out.append((f'above H {kh}', PT.State(slide_u=float(P.MARK_REF_U + 4), frames={'O': 16.0}, mem={'H': float(kh), 'B': 4.0})))
    for f in (0.3, 0.5, 0.75, 1.0):                                   # (scenarios.py: the bails and the frames on their way too)
        out.append((f'below {f}', PT.State(slide_u=float(P.MARK_REF_U + 9) * f, frames={'O': 16.0 * f, 'N': 16.0 * f}, mem={'H': 10.0, 'C': 9.0})))
        out.append((f'above {f}', PT.State(slide_u=float(P.MARK_REF_U + 4) * f, frames={'O': 16.0 * f}, mem={'H': 6.0, 'B': 4.0})))
    out += [(lab, st) for st, lab in SC.escape_states()]               # the escapement's own states (backspace, U, M, release)
    for k in PT.key_list():                                            # every key, both tiers (a cap comes down 4+ mm)
        for tier in (0, 1):
            out.append((f"key {k['id']} {tier}", PT.State(pressed={k['n']: 1.0}, frames=SC.key_frames(k, tier), tier=tier, lock=1.0)))
    for f in (0.25, 0.5, 0.75, 1.0):                                   # rev. 0.27: the shafts of the shift key and of the spaces, the trip, the resets on their way
        out += [(f'shift {f}', PT.State(tier=1, pressed={-5: f})), (f'space 4u {f}', PT.State(pressed={-1: f}, lock_read=f, lock_hammer=f)),
                (f'space 6u {f}', PT.State(pressed={44: f}, lock_read=f, lock_hammer=f)), (f'R {f}', PT.State(frames={'R': 4.0 * f})),
                (f'R {f} full', PT.State(frames={'R': 4.0 + 12.0 * f})), (f'space bail {f}', PT.State(frames={'space': 16.0 * f}))]
    for ls in (0.0, 2.0):
        out.append((f'ls {ls}', PT.State(ret_lever=1.0, line_space=ls)))
    lo, hi = sorted((P.CAR_X_START, P.CAR_X_END))
    for car in np.linspace(lo, hi, int((hi - lo) / 4.0) + 2):           # the carriage along the whole line, densely
        out.append((f'car {car:.0f}', PT.State(car=float(car))))
        out.append((f'car {car:.0f} ret', PT.State(car=float(car), ret_lever=1.0)))
    return out


def change_extra(mask):
    """rev. 0.17a: the change of the font ring (ringswap.py): the head swung out, and lower by the arm's lift (a housing
    under it is pulled up with it), and the ring's way out at the carriage's start, middle and end"""
    import parts as PT, params as P, ringswap as RS, geo
    for f in (0.25, 0.4, 0.55, 0.7, 0.85, 1.0):
        for p in PT.build(PT.State(head_swing=f)):
            if p.name.startswith(RS.HEAD):
                for dz in (0.0, -8.0, -15.0):
                    tmp = np.zeros(DIMS, bool)
                    raster(p.mesh.translate((0, 0, dz)), tmp)
                    mask[tmp] |= BIT['other']
    for car in (P.CAR_X_START, 0.5 * (P.CAR_X_START + P.CAR_X_END), P.CAR_X_END):
        ps = PT.build(PT.State(car=float(car), head_swing=1.0))
        U = geo.union([p.mesh for p in ps if RS.is_unit(p.name)])
        for t in RS.ring_path()[::3]:
            tmp = np.zeros(DIMS, bool)
            raster(U.translate(t), tmp)
            mask[tmp] |= BIT['other']


# the groups that ride with an end of a housing (the U-frame with the reading head, the carriage, the shift carrier):
# a housing with an end on one of them does not have to keep out of where that group goes -- it goes along
GROUPS = ('uframe', 'carriage', 'hcar')
BIT = dict(other=1, uframe=2, carriage=4, hcar=8)
REST = dict(uframe=16, carriage=32, hcar=64)
STATIC = 128


def _centre(p):
    V = np.asarray(p.mesh.to_mesh().vert_properties)[:, :3]
    return V.mean(0), len(V)


def groups():
    """part name -> group, by moving the group's carrier alone (a part that follows it by exactly its shift)"""
    import parts as PT
    out = {}
    base = {p.name: _centre(p) for p in PT.build(PT.State())}
    # (and that stays put on it in the group's other motions: the shuttle slides with the U-frame but turns and lifts
    # on it; the return lever and the line space work on the carriage)
    for g, st, dv, still in (('uframe', PT.State(slide_u=9), (-PT.State(slide_u=9).slide(), 0, 0), (PT.State(pos=0, row=7), PT.State(pos=10, row=-1), PT.State(head_swing=1.0))),
                             ('carriage', PT.State(car=40.0), (40.0 - PT.State().car, 0, 0), (PT.State(ret_lever=1.0, line_space=2.0),))):
        moved = set()
        for s2 in still:
            for p in PT.build(s2):
                if p.name in base:
                    c, n = _centre(p)
                    if n != base[p.name][1] or np.abs(c - base[p.name][0]).max() > 0.02:
                        moved.add(p.name)
        for p in PT.build(st):
            if p.name in base and p.name not in out and p.name not in moved:
                c, n = _centre(p)
                c0, n0 = base[p.name]
                if n == n0 and np.abs(c - c0 - dv).max() < 0.02 and np.abs(dv).max() > 0:
                    out[p.name] = g
    if abs(PT.State(car=40.0).car - PT.State().car) < 1e-6:
        pass
    for n in ('H carrier', 'H finger', 'H cable end N', 'shift drive spring', 'H carrier spring'):
        out[n] = 'hcar'
    return out


def build(fast=False, progress=True):
    import parts as PT
    G = groups()
    mask = np.zeros(DIMS, np.uint8)
    seen = set()
    stat = None
    t = time.time()
    sts = states(fast)
    for n, (lab, st) in enumerate(sts):
        ps = PT.build(st)
        keys = set()
        for p in ps:
            if p.name.startswith(SKIP) or p.name.startswith('case'):
                continue
            b = tuple(np.round(p.mesh.bounding_box(), 2))
            key = (p.name, b, round(p.mesh.volume(), 1))
            keys.add(key)
            if key in seen:
                continue
            seen.add(key)
            tmp = np.zeros(DIMS, bool)
            raster(p.mesh, tmp)
            mask[tmp] |= BIT[G.get(p.name, 'other')]
        stat = keys if stat is None else stat & keys
        if progress:
            print(f'{n + 1}/{len(sts)} {lab}  {time.time() - t:.0f}s', flush=True)
    for p in PT.build(PT.State()):
        if p.name.startswith(SKIP):
            continue
        tmp = np.zeros(DIMS, bool)
        raster(p.mesh, tmp)
        if p.name.startswith('case'):
            mask[tmp] |= BIT['other'] | STATIC
            continue
        g = G.get(p.name)
        if g:
            mask[tmp] |= REST[g]
        b = tuple(np.round(p.mesh.bounding_box(), 2))
        if (p.name, b, round(p.mesh.volume(), 1)) in stat:
            mask[tmp] |= STATIC
    change_extra(mask)
    return mask, G


if __name__ == '__main__':
    out = sys.argv[1]
    mask, G = build('--fast' in sys.argv)
    np.savez_compressed(out, mask=mask, orig=ORIG, h=H, groups=np.array(sorted(G.items()), dtype=object))
    print('saved', out, (mask > 0).sum(), sum(1 for v in G.values() if v == 'uframe'), sum(1 for v in G.values() if v == 'carriage'))
