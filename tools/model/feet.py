"""rev. 0.16b: how the parts standing on the base plate are fastened to it.

Since 0.14 the registry said of every part on the plywood: "M3 from below into an insert". The model had neither the
holes nor anything to take an insert: of 28 printed parts on the plate only three had room for one (a boss 7.2 mm
across and 6 high of solid material); posts 6 mm wide, plates 3 and 4 mm thick, the motor's cheeks just stood on their
edges. Now each of them is screwed for real:
* where the part has the room inside (a boss of 7.2 x 6 mm fits in its foot), the insert goes into the part itself;
* elsewhere a foot pad 9 x 9 x 6 mm is added to the part beside its footprint, joined to it, with the insert in it;
* two fastening points per part (one cannot keep it from turning), as far apart as the room allows; a part that has
  room for one only says so (it is held otherwise too, its note names how);
* the insert: brass M3 x 4 (outer 4.5 mm), a bore 4.0 x 5 mm from below; the screw: M3 x 8 countersunk from under the
  plywood (a hole 3.4 mm and a countersink 6.5 mm: the plate stays flat on the table);
* a pad must lie on the plywood (not over its windows, not under a frame profile), off every other part at rest and
  off the moving parts with a margin of 6 mm round their place at rest (the model's checks then run it against every
  motion).
Usage: python3 -I tools/model/feet.py      -> data/feet.json (the choice, read by parts.py at every build)"""
import os, sys, json, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(ROOT, 'data', 'feet.json')

FOOT_H = 6.0            # pad height
PAD = 4.5               # pad half-size
BORE_R, BORE_D = 2.0, 5.0
BOSS_R = 3.6            # room the insert needs round it
HOLE_R, CSK_R, CSK_D = 1.7, 3.25, 1.6
MARGIN_MOVING = 6.0
SKIP = ('tier carriage',)
# rev. 0.16b: chosen by hand where neither an insert nor a pad finds room (rev. 0.27: the cycle trip post stands elsewhere, on pads)
# rev. 0.16c: the left comb post's pads the other way round, as the right one's (the inner pad in front, the outer one
# behind): its outer front pad took the place of the angle bracket in the frame's inside corner
MANUAL = {'comb post -1': [dict(kind='pad', x=-196.1, y=-370.0, box=[-200.6, -191.6, -374.5, -365.5]),
                           dict(kind='pad', x=-209.9, y=-364.0, box=[-214.4, -205.4, -368.5, -359.5])],       # they slide on the plate with the shift key: not fastened
          # rev. 0.17a: the slides' block -- off the pulleys and the ways of the housings (they leave the block forward)
          'read slide stops': [dict(kind='pad', x=132.0, y=-332.75, box=[127.5, 136.5, -339.5, -330.5]),     # rev. 0.18a: off the line of B's pulley pin
                               dict(kind='pad', x=143.55, y=-346.5, box=[139.1, 148.0, -351.0, -342.0])]}     # (between the two housings; behind the block the bail N bar B comes down)

# rev. 0.27: round the shafts of the shift key and of the spaces, and the new places of the trip's and the latch's posts
_pads = lambda *pts: [dict(kind='pad', x=x, y=y, box=[x - 4.5, x + 4.5, y - 4.5, y + 4.5]) for x, y in pts]
MANUAL.update({
    'W latch wire post': _pads((156.1, -25.0), (167.4, -39.0)),
    'read rocker bracket': [dict(kind='inner', x=67.1, y=-40.4)] + _pads((57.6, -39.5)),
    'cycle trip post': _pads((129.7, -219.5), (124.0, -209.5)),
    'key return bar post +1': _pads((103.4, -218.5), (113.4, -216.0)),
    'key return bar post -1': _pads((-103.4, -218.5), (-113.4, -216.0)),
    'idle shaft post 0': _pads((-97.5, -209.0), (-82.5, -209.0)),
    'idle shaft post 1': _pads((-7.5, -209.0), (7.5, -209.0)),
    'idle shaft post 2': _pads((93.3, -209.0), (106.7, -206.3)),
    'idle wire block': _pads((62.5, -196.5), (85.5, -196.5)),
    'cycle stop latch post': _pads((94.9, -20.5), (105.0, -20.5)),
    'lock bail guide +1': [{'kind': 'pad', 'x': 111.88, 'y': -190.1, 'box': [107.38, 116.38, -194.6, -185.6]}] + [dict(kind='pad', x=123.4, y=-194.0, box=[116.5, 127.9, -198.5, -189.5])],
    'lock bail guide -1': [{'kind': 'pad', 'x': -111.88, 'y': -190.1, 'box': [-116.38, -107.38, -194.6, -185.6]}] + _pads((-110.4, -206.0)),
})


_DONE = {}                # part -> (its mesh as built, the mesh with its feet, the note): one each (rev. 0.27: they piled up by id)


def _done(p):
    import rcache as RC
    d = _DONE.get(p.name)
    return d[1:] if d and (d[0] is p.mesh or RC.mesh_key(d[0]) == RC.mesh_key(p.mesh)) else None


def load():
    return json.load(open(DATA, encoding='utf-8')) if os.path.exists(DATA) else {}


def base_bbox():
    """rev. 0.18e: the box of the whole base (under the frame: nothing stands beyond it)"""
    import params as P, supports as SUP
    return np.array([-P.FRAME_X, P.FRAME_Y0, SUP.PLATE_Z[0], P.FRAME_X, P.FRAME_Y1, SUP.PLATE_Z[1]])


def on_plate(p, base=None):
    import supports as SUP
    if p.kind != 'print' or p.group == 'case' or p.mov != 'fixed' or p.name.startswith(SKIP) or SUP.is_base(p.name):
        return False
    b = np.array(p.mesh.bounding_box()); bp = base_bbox()
    return abs(b[2]) < 0.05 and b[0] >= bp[0] - 0.1 and b[3] <= bp[3] + 0.1 and b[1] >= bp[1] - 0.1 and b[4] <= bp[4] + 0.1


def apply(parts):
    """the pads, the bores and the plywood's holes, from data/feet.json"""
    F = {} if os.environ.get('TPM_NO_FEET') == '1' else load()
    if not F:
        return parts
    from geo import box, zcyl, cyl
    import supports as SUP
    by = {p.name: p for p in parts}
    tiles = {k: by.get(SUP.tile_name(k)) for k in SUP.tile_rects()}
    holes = []
    for name, pts in F['parts'].items():
        p = by.get(name)
        if p is None or getattr(p, '_feet', False):          # parts kept between states come here again
            continue
        p._feet = True
        got = _done(p)
        if got:                             # the builders hand back copies over the same meshes: do the cuts once
            p.mesh, note = got
            p.note = note
            holes += [(q['x'], q['y'], q['kind'] in ('inner2', 'self')) for q in pts]
            pr = p.printable
            if pr is not None and hasattr(pr, 'rebuild'):
                from parts import with_rebuild
                p.printable = with_rebuild(lambda pr=pr, m=p.mesh: pr.rebuild(m), pr.rebuild)
            continue
        m0 = p.mesh
        m = p.mesh
        for q in pts:
            x, y = q['x'], q['y']
            if q['kind'] == 'pad':
                b = q['box']
                m = m + box(b[0], b[1], b[2], b[3], 0.0, FOOT_H)
                if name == 'read slide stops':           # rev. 0.18a: the pulley pin's bore goes through the pad
                    import reader as R_
                    m = m - R_.b_pin_bore() - R_.rod_holes()
            small = q['kind'] in ('inner2', 'self')
            if q['kind'] == 'self':
                m = m - zcyl(x, y, -1.0, 7.0, 0.9, 16)
            else:
                m = m - zcyl(x, y, -1.0, 4.5 if small else BORE_D, 1.5 if small else BORE_R, 24)
            holes.append((x, y, small))
        if m is not p.mesh:
            p.mesh = m
            pr = p.printable
            if pr is not None and hasattr(pr, 'rebuild'):
                from parts import with_rebuild
                p.printable = with_rebuild(lambda pr=pr, m=m: pr.rebuild(m), pr.rebuild)
            n = len(pts)
            if any(q['kind'] == 'self' for q in pts):
                add = (f'к основанию — {n} самореза 2,2×8 для пластика снизу сквозь основание прямо в деталь (засверловка 1,8 мм; '
                       'для вставки места нет; ред. 0.16b)')
            elif any(q['kind'] == 'inner2' for q in pts):
                add = 'к основанию — винт М2×8 потайной снизу сквозь основание во вставку М2×4 (для М3 места нет; ред. 0.16b)'
            else:
                add = (f'к основанию — {n} винт{"а" if n in (2, 3, 4) else ""} М3×8 потайных снизу сквозь основание во вставки М3×4' +
                       (' в лапках' if any(q['kind'] == 'pad' for q in pts) else '') + ' (ред. 0.16b)')
            p.note = (p.note + '; ' if p.note else '') + add
            _DONE[name] = (m0, m, p.note)
    # rev. 0.18e: each hole in the tile it falls in
    for k, base in tiles.items():
        if base is None or getattr(base, '_feet', False):
            continue
        mine = [h for h in holes if SUP.tile_of(h[0], h[1]) == k]
        base._feet = True
        if not mine:
            continue
        got = _done(base)
        if got:
            base.mesh, base.note = got
            continue
        m0 = base.mesh
        z0 = np.array(base.mesh.bounding_box())[2]
        cut = None
        for x, y, small in mine:
            hr, cr, cd = (1.2, 2.2, 1.0) if small else (HOLE_R, CSK_R, CSK_D)
            h = zcyl(x, y, z0 - 1, 1.0, hr, 16) + cyl((x, y, z0 - 0.01), (x, y, z0 + cd), cr, 24, r1=hr)
            cut = h if cut is None else cut + h
        base.mesh = base.mesh - cut
        base.note = base.note + f'; {len(mine)} отв. с зенковкой под винты деталей на ней'
        _DONE[base.name] = (m0, base.mesh, base.note)
    return parts


def plan(only=None):
    """only: the names of the parts to plan (rev. 0.18): the others keep their choice in data/feet.json, and their
    pads count as taken"""
    os.environ['TPM_NO_FEET'] = '1'                 # plan on the parts as they are without feet
    sys.path.insert(0, HERE)
    import parts as PT
    from geo import box, zcyl
    import params as P
    import supports as SUP
    st = PT.State()
    ps = PT.build(st)
    by = {p.name: p for p in ps}
    base = None
    fixed = [p for p in ps if p.mov == 'fixed' and not SUP.is_base(p.name) and p.kind not in ('ref', 'inlay')]
    moving = [p for p in ps if p.mov != 'fixed' and p.kind not in ('ref', 'inlay')]
    bbs = {p.name: np.array(p.mesh.bounding_box()) for p in ps}
    windows = list(SUP.windows()) + SUP.seam_keepout()       # rev. 0.18e: and no pad on a seam of the tiles
    bp = base_bbox()

    def free(bx, me):
        x0, x1, y0, y1 = bx
        if x0 < bp[0] + 1 or x1 > bp[3] - 1 or y0 < bp[1] + 1 or y1 > bp[4] - 1:
            return False
        for a, b, c, d in windows + chosen:                 # the plate's windows, the pads already given to others
            if x0 < b + 1 and x1 > a - 1 and y0 < d + 1 and y1 > c - 1:
                return False
        pad = box(x0 - 0.5, x1 + 0.5, y0 - 0.5, y1 + 0.5, 0.05, FOOT_H + 0.5)
        for q in fixed:
            if q.name == me:
                continue
            b = bbs[q.name]
            if b[0] < x1 + 0.5 and b[3] > x0 - 0.5 and b[1] < y1 + 0.5 and b[4] > y0 - 0.5 and b[2] < FOOT_H + 0.5:
                if (q.mesh ^ pad).volume() > 1e-3:
                    return False
        for q, env, mode in envs:
            if env[0] < x1 + 1 and env[3] > x0 - 1 and env[1] < y1 + 1 and env[4] > y0 - 1 and env[2] < FOOT_H + 1:
                if mode == 'box':
                    return False
                dy = 5.0 if mode == 'tier' else 0.0
                e = 3.0 if mode == 'near' else 1.0
                dz = 17.0 if mode == 'shape' else 0.0          # the frames go down 16 mm
                probe = box(x0 - e, x1 + e, y0 - e - dy, y1 + e + dy, 0.05, FOOT_H + e + dz)
                if (q.mesh ^ probe).volume() > 1e-3:
                    return False
        return True

    # where the moving parts go: a turning part -- the disc it sweeps round its axis; the shift's carriages and what
    # they carry -- their own shape, 5 mm either way in Y; the frames and their springs (they rise) -- their shape;
    # anything else -- its place at rest with MARGIN_MOVING round it
    rot = PT.drive_axes()
    envs = []
    for q in moving:
        b = bbs[q.name]
        low = 17.0 if q.mov.startswith(('bail', 'spring')) else 0.0      # the frames go down 16 mm
        if b[2] - low > FOOT_H + MARGIN_MOVING:
            continue
        ax = rot.get(q.name, (('x', PT.CYC) if q.mov == 'cycle' else None))
        if ax is None and q.mov in ('gov', 'train'):
            ax = ('x', ((b[1] + b[4]) / 2, (b[2] + b[5]) / 2))
        if ax is not None:
            V = np.asarray(q.mesh.to_mesh().vert_properties)[:, :3]
            c = ax[1]
            if ax[0] == 'x':
                r = float(np.sqrt((V[:, 1] - c[0]) ** 2 + (V[:, 2] - c[1]) ** 2).max())
                env = np.array([b[0], c[0] - r, c[1] - r, b[3], c[0] + r, c[1] + r])
            else:
                r = float(np.sqrt((V[:, 0] - c[0]) ** 2 + (V[:, 2] - c[1]) ** 2).max())
                env = np.array([c[0] - r, b[1], c[1] - r, c[0] + r, b[4], c[1] + r])
            envs.append((q, env, 'box'))
        elif q.mov == 'tier':
            envs.append((q, b + np.array([0, -5, 0, 0, 5, 0]), 'tier'))
        elif q.mov.startswith(('bail', 'spring')):
            envs.append((q, b - np.array([0, 0, low, 0, 0, 0]), 'shape'))
        else:                                   # small motions (levers, latches): their shape with 3 mm round it
            M = MARGIN_MOVING
            envs.append((q, b + np.array([-M, -M, -M, M, M, M]), 'near'))

    out = {}
    report = []
    chosen = []
    if only:
        out = dict(load().get('parts', {}))
        for n_, pts_ in out.items():
            chosen += [tuple(q['box']) for q in pts_ if q['kind'] == 'pad']
    for p in ps:
        if not on_plate(p, base) or (only and p.name not in only):
            continue
        m = p.mesh
        b = bbs[p.name]
        pts = []
        # inside the part
        inner = []
        for x in np.arange(b[0] + BOSS_R, b[3] - BOSS_R + 1e-6, 1.0):
            for y in np.arange(b[1] + BOSS_R, b[4] - BOSS_R + 1e-6, 1.0):
                c = zcyl(x, y, 0.0, FOOT_H, BOSS_R, 16)
                if abs((m ^ c).volume() - c.volume()) < 0.02 * c.volume():
                    inner.append((float(x), float(y)))
        # pads round it: along each side, at its ends and middle
        cand = []
        sl = m ^ box(b[0] - 1, b[3] + 1, b[1] - 1, b[4] + 1, 0.0, 0.6)          # the foot of the part
        fb = np.array(sl.bounding_box())
        for side in ('-x', '+x', '-y', '+y'):
            if side in ('-x', '+x'):
                L0, L1 = fb[1], fb[4]
                xs = [fb[0] - PAD + 0.6] if side == '-x' else [fb[3] + PAD - 0.6]
                along = [L0 - PAD + 1.5, L0 + PAD, (L0 + L1) / 2, L1 - PAD, L1 + PAD - 1.5]
                cand += [(xs[0], y, side) for y in along]
            else:
                L0, L1 = fb[0], fb[3]
                ys = [fb[1] - PAD + 0.6] if side == '-y' else [fb[4] + PAD - 0.6]
                along = [L0 - PAD + 1.5, L0 + PAD, (L0 + L1) / 2, L1 - PAD, L1 + PAD - 1.5]
                cand += [(x, ys[0], side) for x in along]
        pads = []
        for x, y, side in cand:
            bx = (x - PAD, x + PAD, y - PAD, y + PAD)
            # the pad's outer part must be free; its inner 0.6 mm overlaps the part
            probe = (bx[0] + (0.7 if side == '+x' else 0), bx[1] - (0.7 if side == '-x' else 0),
                     bx[2] + (0.7 if side == '+y' else 0), bx[3] - (0.7 if side == '-y' else 0))
            if not free(probe, p.name):
                continue
            u = m + box(bx[0], bx[1], bx[2], bx[3], 0.0, FOOT_H)
            if len(u.decompose()) != 1:
                continue
            pads.append((float(x), float(y), [round(v, 2) for v in bx]))
        # the two farthest apart: inner points first, then pads
        allp = [dict(kind='inner', x=x, y=y) for x, y in inner] + [dict(kind='pad', x=x, y=y, box=bx) for x, y, bx in pads]
        best, bd = None, -1.0
        for i in range(len(allp)):
            for j in range(i + 1, len(allp)):
                a_, b_ = allp[i], allp[j]
                d = math.hypot(a_['x'] - b_['x'], a_['y'] - b_['y'])
                if d < 2 * PAD + 1:
                    continue
                score = d + 30.0 * ((a_['kind'] == 'inner') + (b_['kind'] == 'inner'))
                if score > bd:
                    bd, best = score, [a_, b_]
        if best is None and allp:
            best = [next((q for q in allp if q['kind'] == 'inner'), allp[0])]
        if not best:
            # no room for M3 anywhere: an M2 insert (outer 3.2 mm) in the part itself, if a boss of 5.2 mm fits
            for x in np.arange(b[0] + 2.6, b[3] - 2.6 + 1e-6, 0.5):
                for y in np.arange(b[1] + 2.6, b[4] - 2.6 + 1e-6, 0.5):
                    c = zcyl(x, y, 0.0, 5.0, 2.6, 16)
                    if not best and abs((m ^ c).volume() - c.volume()) < 0.02 * c.volume():
                        best = [dict(kind='inner2', x=float(x), y=float(y))]
        if p.name in MANUAL:
            best = [dict(q) for q in MANUAL[p.name]]
        if not best:
            report.append(f'{p.name}: места нет')
            continue
        for q in best:
            q['x'], q['y'] = round(q['x'], 2), round(q['y'], 2)
            if q['kind'] == 'pad':
                chosen.append(tuple(q['box']))
        out[p.name] = best
        report.append(f'{p.name}: ' + ', '.join(f"{q['kind']} ({q['x']:.1f}, {q['y']:.1f})" for q in best))
    json.dump(dict(note='tools/model/feet.py: крепление деталей к основанию (ред. 0.16b)', parts=out),
              open(DATA, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('\n'.join(report))
    print(f'{DATA}: {len(out)} parts, {sum(len(v) for v in out.values())} screws')
    # the check: with the feet, nothing on the plate may meet anything else at rest
    os.environ['TPM_NO_FEET'] = '0'
    _DONE.clear()
    import checks
    ps2 = PT.build(st)
    ps2 = [q for q in ps2 if q.kind not in ('ref',)]
    near = [q for q in ps2 if np.array(q.mesh.bounding_box())[2] < FOOT_H + 1]
    bad = [x for x in checks.interferences(near) if x[0] in out or x[1] in out]
    print('interferences at rest with the feet:', bad)


if __name__ == '__main__':
    plan(sys.argv[1:] or None)        # rev. 0.18: names given -- only those parts
