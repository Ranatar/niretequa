"""rev. 0.14 (physics checks, stage 1): supports and retainers the model lacked.

* base plate: 4 mm under the frame, screwed into the profiles' bottom slots (M5 + T-nuts). Everything that
  stood on z = 0 without anything under it (the cycle bearing blocks, the selector posts, the lock bail guides, the
  ball race, the rocker bracket) now stands on it and is screwed through it from below (M3 into inserts). Windows let
  the side plates of the frames R, O and N go 0.5 mm under z = 0 at full travel.
  rev. 0.18e: printed (PETG) in ten tiles 'base plate 1..10' (was plywood 500 x 525): every tile fits the bed and lies
  under at least one profile, which holds it by two M5 or more (profile_m5); the tiles keep each other in the plane by
  dovetails printed with them (0.2 mm play), set where no screw hole is near (tabs); seams clear of every hole, of the
  windows and of the shift's carriages (they slide on the plate). Numbers are debossed by build.py (labels).
* comb bridge: the key comb and the space comb lay on the levers; a square bar (Д16Т 6x6) across the front on two
  posts standing on the base plate carries them by four tabs.
* lever pivot rod: it ended 2 mm short of its brackets; it now passes through them and two E-clips (DIN 6799, 3.2)
  hold it outside the brackets.
* cycle trip lever: a post on the base plate with a pin along Y through the lever's block (the frames R, O press the
  lever's bar at x 112 / 117, the link at x 124 rises: the lever turns about the pin at x 120.5).
* cycle stop latch: a post with an arm and a pivot pin.
* zero stop M: its pin stood in front of the top plate (y 101, the plate begins at y 110); a bridge over the
  margin strip and stops (z 103.6) carries it, the pin goes up into it.
* pusher guide: two hangers from the selector comb.
* Y rod eye (rev. 0.14, edge audit): an eye on a post from the base plate under the front of the escapement rod Y.
* E-clips on the stop carrier rod (its outer end stops on the sector bracket) and the read lock axle."""
import math
import numpy as np
import params as P
from geo import box, cyl

PLATE_Z = (-4.0, 0.0)
BAIL_WINDOWS = [(109.0, 120.5), (147.5, 154.5)]       # |x| of the side plates of frames R, O (109..120) and N (148..154)


def windows():
    """rev. 0.16b: the openings in the plywood. At full travel (16 mm down) only the bosses of the frames' side plates
    round their bars (the wall 1.5 mm under the bar) go 0.5 mm under the plate's top -- a pocket under each boss, over
    the shift's 4.5 mm, is enough. (Until 0.16b: four slots 7..11.5 x 161 mm under the whole side plates.)
    -> [(x0, x1, y0, y1)]"""
    import parts as PT
    out = []
    for i, name in enumerate(P.BAIL_ORDER):
        if name not in ('R', 'O', 'N'):
            continue
        x = PT.LANES[name]
        for zone in (P.ZONE_A, P.ZONE_B):
            yy = PT.bar_y(zone, i)
            for s in (-1, 1):
                a, b = sorted((s * (x - 2.5), s * (x + 2.5)))
                out.append((a, b, yy - 4.5 + min(0.0, P.TIER_SHIFT), yy + 4.5 + max(0.0, P.TIER_SHIFT)))
    return out
# ------------------------------------------------------------------ rev. 0.18e: the printed base in tiles
# rev. 0.25: the base goes on under the case's walls, to 1 mm of their outer faces (it ended with the frame: 11 mm short of the side walls,
# 2 of the front one, 1 of the back one); a tenth tile closes the hood behind, screwed to the back profile like the others
BASE_X, BASE_Y = 264.0, (-400.0, 134.0)
SPUR = (-45.0, 45.0, 111.0, 164.0)
SPUR_K = 10
TILE_X = (-BASE_X, -88.0, 88.0, BASE_X)          # the seams: 14 mm or more off every screw, inside the windows' |x| 108
TILE_Y = (BASE_Y[0], -200.0, -60.0, BASE_Y[1])        # -200: between the carriages' way (to -226.5) and the lock bail guides;
#                                                         -60: the back face of the cross profile (it lies on the middle row)
SEAM = 0.2              # the gap at a seam (0.1 each side)
TAB = dict(neck=10.0, head=16.0, depth=8.0, play=0.2, keep=3.5, end=20.0)
HOLE_KEEP = 3.5         # a screw hole's radius with its countersink and a wall (for the tabs and the labels)
FRAME_PROFILES = ('frame front', 'frame back', 'frame side -1', 'frame side +1', 'frame cross pivot')
_TILES = {}


def tile_name(k):
    return f'base plate {k}'


def is_base(n):
    return n == 'base plate' or n.startswith('base plate ')


def tile_rects():
    """{k: (x0, x1, y0, y1)} the tiles' rectangles (the seams on their lines), k = 1..9 from the back left, row by row"""
    out = {}
    k = 1
    for r in (2, 1, 0):
        for c in range(3):
            out[k] = (TILE_X[c], TILE_X[c + 1], TILE_Y[r], TILE_Y[r + 1])
            k += 1
    out[SPUR_K] = SPUR
    return out


def tile_of(x, y):
    for k, (x0, x1, y0, y1) in reversed(tile_rects().items()):          # (the spur lies in a notch of the tile 2)
        if x0 - 1e-6 <= x <= x1 + 1e-6 and y0 - 1e-6 <= y <= y1 + 1e-6:
            return k
    return None


def profile_boxes():
    """the frame profiles' footprints (x0, x1, y0, y1) and their slot axis (0: along x, 1: along y)"""
    X, Y0, Y1, E = P.FRAME_X, P.FRAME_Y0, P.FRAME_Y1, 20.0
    return {'frame front': ((-X, X, Y0, Y0 + E), 0), 'frame back': ((-X, X, Y1 - E, Y1), 0),
            'frame side -1': ((-X, -X + E, Y0 + E, Y1 - E), 1), 'frame side +1': ((X - E, X, Y0 + E, Y1 - E), 1),
            'frame cross pivot': ((-X + E, X - E, P.LEVER_PIVOT_Y - E / 2, P.LEVER_PIVOT_Y + E / 2), 0)}


def profile_m5():
    """[(tile, profile, x, y)] the base's M5 into the profiles' bottom slots: as many along each profile as before (two
    under 300 mm, else three, 30 mm in from its ends), each in the tile under it; a tile that gets one only and lies
    under that one profile gets two instead, 50 mm either side of its middle"""
    out = []
    for prof, ((x0, x1, y0, y1), ax) in profile_boxes().items():
        lo, hi = (x0, x1) if ax == 0 else (y0, y1)
        n = 2 if hi - lo < 300 else 3
        c = (y0 + y1) / 2 if ax == 0 else (x0 + x1) / 2
        for k in range(n):
            t = lo + 30 + (hi - lo - 60) * k / (n - 1)
            x, y = (t, c) if ax == 0 else (c, t)
            out.append([tile_of(x, y), prof, round(x, 2), round(y, 2)])
    # rev. 0.25: the back profile's middle screw stood where the spur is now: two in the spur, two in the tile 2
    c = sum(profile_boxes()['frame back'][0][2:]) / 2
    out = [e for e in out if e[0] != SPUR_K] + [[SPUR_K, 'frame back', -25.0, c], [SPUR_K, 'frame back', 25.0, c], [2, 'frame back', -70.0, c], [2, 'frame back', 70.0, c]]
    R = tile_rects()
    for k in R:
        mine = [e for e in out if e[0] == k]
        profs = {e[1] for e in mine}
        if len(mine) == 1:
            others = [pr for pr, (b, ax) in profile_boxes().items() if pr not in profs and
                      b[0] < R[k][1] and b[1] > R[k][0] and b[2] < R[k][3] and b[3] > R[k][2]]
            if not others:
                e = mine[0]; out.remove(e)
                (x0, x1, y0, y1), ax = profile_boxes()[e[1]]
                if ax == 0:
                    m = (max(x0, R[k][0]) + min(x1, R[k][1])) / 2
                    out += [[k, e[1], round(m - 50, 2), e[3]], [k, e[1], round(m + 50, 2), e[3]]]
                else:
                    m = (max(y0, R[k][2]) + min(y1, R[k][3])) / 2
                    out += [[k, e[1], e[2], round(m - 50, 2)], [k, e[1], e[2], round(m + 50, 2)]]
    return sorted(out)


def screw_points():
    """every screw hole of the base: the feet (data/feet.json), the profiles' M5 and whatever else the fasteners' plan
    sends up through it (data/fasteners.json)"""
    import json, os
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(os.path.dirname(here))
    pts = [(e[2], e[3]) for e in profile_m5()]
    try:
        F = json.load(open(os.path.join(root, 'data', 'feet.json'), encoding='utf-8'))
        pts += [(q['x'], q['y']) for v in F.get('parts', {}).values() for q in v]
    except FileNotFoundError:
        pass
    try:
        F = json.load(open(os.path.join(root, 'data', 'fasteners.json'), encoding='utf-8'))
        pts += [(e['p'][0], e['p'][1]) for e in F.get('fasteners', [])
                if abs(e['p'][2] - PLATE_Z[0]) < 0.05 and abs(e['d'][2]) > 0.99]
    except FileNotFoundError:
        pass
    return sorted(set((round(x, 2), round(y, 2)) for x, y in pts))


def seams():
    """[(ka, kb, axis, at, s0, s1)]: the seam between tiles ka and kb (ka on the lower side) on the line axis = at
    (0: x = at, 1: y = at), from s0 to s1 along it"""
    R = tile_rects()
    out = []
    for a, ra in R.items():
        for b, rb in R.items():
            if abs(ra[1] - rb[0]) < 1e-6 and min(ra[3], rb[3]) - max(ra[2], rb[2]) > 1:
                out.append((a, b, 0, ra[1], max(ra[2], rb[2]), min(ra[3], rb[3])))
            if abs(ra[3] - rb[2]) < 1e-6 and min(ra[1], rb[1]) - max(ra[0], rb[0]) > 1:
                out.append((a, b, 1, ra[3], max(ra[0], rb[0]), min(ra[1], rb[1])))
    return out


def seam_keepout(w=5.0):
    """boxes (x0, x1, y0, y1) w either side of every seam: no foot pad there (feet.py)"""
    out = []
    for a, b, ax, at, s0, s1 in seams():
        out.append((at - w, at + w, s0, s1) if ax == 0 else (s0, s1, at - w, at + w))
    return out


def _tab_poly(ax, at, s, sgn):
    """the dovetail at s along the seam, grown from the tile on the side -sgn into the one on +sgn (shapely)"""
    from shapely.geometry import Polygon
    n, h, d = TAB['neck'] / 2, TAB['head'] / 2, TAB['depth']
    pts = [(s - n, -SEAM), (s + n, -SEAM), (s + h, d), (s - h, d)]
    if ax == 0:
        return Polygon([(at + sgn * v, u) for u, v in pts])
    return Polygon([(u, at + sgn * v) for u, v in pts])


def tabs():
    """[(owner, other, polygon)]: two dovetails on every seam, near a third and two thirds of it, where the tab with
    TAB['keep'] round it meets no screw hole and no window; the tab grows into the tile with more room"""
    if 'tabs' in _TILES:
        return _TILES['tabs']
    from shapely.geometry import Point, box as sbox
    from shapely.ops import unary_union
    keep = unary_union([Point(x, y).buffer(HOLE_KEEP, 16) for x, y in screw_points()] +
                       [sbox(a, c, b, d) for a, b, c, d in windows()])
    out = []
    for ka, kb, ax, at, s0, s1 in seams():
        got = []
        for want in (s0 + (s1 - s0) / 3, s0 + 2 * (s1 - s0) / 3):
            best = None
            for ds in np.arange(0.0, (s1 - s0) / 6, 1.0):
                for s in (want + ds, want - ds):
                    if not (s0 + TAB['end'] <= s <= s1 - TAB['end']) or any(abs(s - g[1]) < TAB['head'] + 6 for g in got):
                        continue
                    for sgn, own, oth in ((1, ka, kb), (-1, kb, ka)):
                        tp = _tab_poly(ax, at, s, sgn)
                        if not tp.buffer(TAB['keep']).intersects(keep):
                            best = (own, s, oth, tp)
                            break
                    if best:
                        break
                if best:
                    break
            if best:
                got.append(best)
        assert len(got) == 2, f'seam {ka}|{kb}: room for {len(got)} dovetails'
        out += [(own, oth, tp) for own, s, oth, tp in got]
    _TILES['tabs'] = out
    return out


def tile_shape(k):
    """the tile k's outline (shapely): its rectangle 0.1 mm back from the seams, with its dovetails, less the sockets of
    its neighbours' (0.2 mm play), less the windows"""
    from shapely.geometry import box as sbox
    from shapely.ops import unary_union
    x0, x1, y0, y1 = tile_rects()[k]
    g = 0.5 * SEAM
    if k == SPUR_K:
        return sbox(x0 + g, y0 + g, x1 - g, y1)
    r = sbox(x0 + (g if x0 > TILE_X[0] else 0), y0 + (g if y0 > TILE_Y[0] else 0),
             x1 - (g if x1 < TILE_X[-1] else 0), y1 - (g if y1 < TILE_Y[-1] else 0))
    T = tabs()
    r = unary_union([r] + [tp for own, oth, tp in T if own == k])
    socks = [tp.buffer(TAB['play'], join_style=2) for own, oth, tp in T if oth == k]
    win = [sbox(a, c, b, d) for a, b, c, d in windows()]
    if k == 2:
        win.append(sbox(SPUR[0] - g, SPUR[2] - g, SPUR[1] + g, SPUR[3]))
    return r.difference(unary_union(socks + win)).buffer(0)


LABEL_H = dict(top=4.0, bottom=3.5, own=8.0)
LABEL_DEPTH = dict(top=0.4, bottom=0.6)
LABEL_MISS = []         # (tile, text, face) that found no room


def tile_labels(k, num_of):
    """rev. 0.18e: what is debossed on the tile k: under it, by each screw hole, the number (NNDD) of the part that
    screw holds ('М5' by the profiles' screws) and the tile's own number; on top, the number of each part standing on
    it beside the part's first screw, off the profiles. num_of: {part name: 'NNDD'}. -> partnum's marks, in the machine"""
    import json, os
    import relief
    import partnum
    from shapely import affinity
    from shapely.geometry import Point, box as sbox
    from shapely.ops import unary_union
    here = os.path.dirname(os.path.abspath(__file__))
    F = json.load(open(os.path.join(os.path.dirname(os.path.dirname(here)), 'data', 'fasteners.json'), encoding='utf-8'))
    me = tile_name(k)
    holes = []
    for e in F['fasteners']:
        if abs(e['p'][2] - PLATE_Z[0]) > 0.05 or abs(e['d'][2]) < 0.99 or tile_of(e['p'][0], e['p'][1]) != k:
            continue
        if e['a'] == me and e['type'] in ('csk', 'self'):
            holes.append((e['p'][0], e['p'][1], e['b']))
        elif e['a'] == me or me in e.get('through', []):
            holes.append((e['p'][0], e['p'][1], None))
    shape = tile_shape(k)
    room = shape.buffer(-1.5)
    for own, oth, tp in tabs():
        if own == k:
            room = room.difference(tp.buffer(1.0))
    keep = unary_union([Point(x, y).buffer(HOLE_KEEP + 0.5, 16) for x, y in screw_points()])
    room = room.difference(keep)
    profs = unary_union([sbox(b[0], b[2], b[1], b[3]) for b, ax in profile_boxes().values()])

    def put(text, h, x, y, taken, area, mirror):
        g = relief.seg_text(text, h)
        if g is None:
            return None
        b = g.bounds
        g = affinity.translate(g, -(b[0] + b[2]) / 2, -(b[1] + b[3]) / 2)
        if mirror:
            g = affinity.scale(g, -1, 1, origin=(0, 0))
        w, hh = b[2] - b[0], b[3] - b[1]
        r0 = HOLE_KEEP + 1.2
        for extra in (0.0, 3.0, 6.0, 10.0):
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                cx = x + dx * (r0 + extra + w / 2) if dx else x
                cy = y + dy * (r0 + extra + hh / 2) if dy else y
                gg = affinity.translate(g, cx, cy)
                env = gg.envelope.buffer(0.6)
                if area.contains(env) and not env.intersects(taken):
                    w_ = 'bottom' if mirror else 'top'
                    marks.append(partnum.flat_mark(text, h, cx, cy, PLATE_Z[0 if mirror else 1], LABEL_DEPTH[w_], mirror))
                    return gg
        return None
    marks = []
    tb = Point(0, 0).buffer(0.01)
    tt = Point(0, 0).buffer(0.01)
    seen = set()
    for x, y, part in holes:
        txt = num_of.get(part, '') if part else 'М5'
        if txt:
            g = put(txt, LABEL_H['bottom'], x, y, tb, room, True)
            if g is not None:
                tb = tb.union(g.envelope.buffer(0.8))
            else:
                LABEL_MISS.append((k, txt, 'bottom'))
        if part and part not in seen and num_of.get(part):
            g = put(num_of[part], LABEL_H['top'], x, y, tt, room.difference(profs), False)
            if g is not None:
                seen.add(part); tt = tt.union(g.envelope.buffer(0.8))
            elif all(h[2] != part or (h[0], h[1]) == (x, y) for h in holes[holes.index((x, y, part)) + 1:]):
                LABEL_MISS.append((k, num_of[part], 'top'))
    own = num_of.get(me)
    if own:
        c = shape.representative_point()
        cx, cy = shape.centroid.x, shape.centroid.y
        for r in range(0, 80, 4):
            done = False
            for a in range(0, 360, 30):
                import math as _m
                g = relief.seg_text(own, LABEL_H['own'])
                b = g.bounds
                g = affinity.scale(affinity.translate(g, -(b[0] + b[2]) / 2, -(b[1] + b[3]) / 2), -1, 1, origin=(0, 0))
                g = affinity.translate(g, cx + r * _m.cos(_m.radians(a)), cy + r * _m.sin(_m.radians(a)))
                env = g.envelope.buffer(1.0)
                if room.contains(env) and not env.intersects(tb):
                    marks.append(partnum.flat_mark(own, LABEL_H['own'], cx + r * _m.cos(_m.radians(a)), cy + r * _m.sin(_m.radians(a)),
                                                   PLATE_Z[0], LABEL_DEPTH['bottom'], True))
                    done = True
                    break
            if done:
                break
        else:
            LABEL_MISS.append((k, own, 'own'))
    return marks


def tile_parts(Part):
    import geo
    out = []
    for k, (x0, x1, y0, y1) in tile_rects().items():
        g = tile_shape(k)
        dims = (g.bounds[2] - g.bounds[0], g.bounds[3] - g.bounds[1])
        m = geo.shapely_to_cs(g).extrude(PLATE_Z[1] - PLATE_Z[0]).translate((0, 0, PLATE_Z[0]))
        out.append(Part(tile_name(k), 'frame', 'print', m, (196, 170, 130), f'base_tile_{k}', 'PETG',
                        note=f'основание, часть {k} из 10 ({dims[0]:.0f}×{dims[1]:.0f} мм, 4 мм): печатается верхней гранью на столе; '
                             'к профилям рамы — винтами М5 снизу в Т-гайки нижнего паза, с соседними частями — '
                             'ласточкиными хвостами (зазор 0,2 мм); детали на ней привёрнуты снизу потайными М3 во вставки; '
                             'края заходят под стенки корпуса (ред. 0.25)'))
    return out


BRIDGE = dict(x=(-207.0, 206.0), y=(-373.0, -367.0), z=(56.0, 62.0))
POSTS = ((-206.0, -200.0), (199.0, 205.0))
KEY_TABS = ((-138.0, -134.5), (134.5, 138.0))
SPACE_TABS = ((-102.0, -97.0), (97.0, 102.0))
TAB_Z = (60.3, 62.0)


def parts(st, Part, COL):
    out = []
    out += tile_parts(Part)
    out.append(Part('comb bridge', 'keys', 'cut', box(BRIDGE['x'][0], BRIDGE['x'][1], *BRIDGE['y'], *BRIDGE['z']), COL['steel'],
                    'bar6x6x413', 'Д16Т', note='брус гребёнок: квадрат 6×6 мм, на двух стойках; гребёнки клавиш и пробела на лапках, на винтах М3 (ред. 0.14)'))
    for k, (x0, x1) in enumerate(POSTS):
        out.append(Part(f'comb post {-1 if k == 0 else 1:+d}', 'keys', 'print', box(x0, x1, *BRIDGE['y'], 0.0, BRIDGE['z'][0]),
                        (110, 112, 120), 'comb_post', 'PETG', note='стойка бруса гребёнок на основании (ред. 0.14)'))
    for k, (x0, x1) in enumerate(KEY_TABS):
        out.append(Part(f'key comb tab {-1 if k == 0 else 1:+d}', 'keys', 'print', box(x0, x1, BRIDGE['y'][1], -308.0, *TAB_Z),
                        (110, 112, 120), 'comb_tab_key', 'PETG', note='лапка гребёнки клавиш от бруса (ред. 0.14)'))
    # rev. 0.16b: the key comb is printed in two pieces split at x = 0; a middle tab under the split carries both, one
    # M2 into each piece (it stops 1 mm short of the collars of the stems at x -11.9 and 7.1 in the front row)
    out.append(Part('key comb tab 0', 'keys', 'print', box(-9.4, 4.6, BRIDGE['y'][1], -310.0, *TAB_Z),
                    (110, 112, 120), 'comb_tab_key_mid', 'PETG', note='средняя лапка гребёнки клавиш под стыком её половин, по винту М2 в каждую (ред. 0.16b)'))
    for k, (x0, x1) in enumerate(SPACE_TABS):
        out.append(Part(f'space comb tab {-1 if k == 0 else 1:+d}', 'keys', 'print', box(x0, x1, BRIDGE['y'][1], -335.0, *TAB_Z),
                        (110, 112, 120), 'comb_tab_space', 'PETG', note='лапка гребёнки пробела от бруса (ред. 0.14)'))
    zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    for s in (-1, 1):
        x0, x1 = sorted((s * 154.0, s * 154.6))
        clip = cyl((x0, P.LEVER_PIVOT_Y, zc), (x1, P.LEVER_PIVOT_Y, zc), 3.6, 24) - cyl((x0 - 1, P.LEVER_PIVOT_Y, zc), (x1 + 1, P.LEVER_PIVOT_Y, zc), 2.0, 16)
        out.append(Part(f'lever pivot clip {s:+d}', 'levers', 'buy', clip, COL['steel'], 'eclip3_2', 'сталь',
                        note='стопорное кольцо DIN 6799 3,2 на оси рычагов (ред. 0.14)'))
    # cycle trip lever
    out.append(Part('cycle trip post', 'levers', 'print', box(123.0, 127.0, -251.5, -245.2, 0.0, 21.0) +
                    box(119.3, 127.0, -246.0, -244.8, 14.5, 21.0), (110, 112, 120), 'trip_post', 'PETG',
                    note='стойка качалки спуска цикла с осью (ред. 0.14)'))
    out.append(Part('cycle trip pin', 'levers', 'buy', cyl((120.5, -251.8, 18.0), (120.5, -244.9, 18.0), 1.0, 12), COL['steel'],
                    'pin2x8', 'сталь', 'ось качалки спуска (ред. 0.14)'))
    # cycle stop latch: post, arm, pin (the latch turns on it)
    out.append(Part('cycle stop latch post', 'drive', 'print', box(185.0, 190.0, -20.0, -15.0, 0.0, 44.4) +
                    box(181.6, 190.0, -15.0, -12.0, 36.0, 42.0), (110, 112, 120), 'latch_post', 'PETG',
                    note='стойка защёлки цикла на основании (ред. 0.14)'))
    out.append(Part('cycle stop latch pin', 'drive', 'buy', cyl((172.3, -13.5, 39.0), (186.0, -13.5, 39.0), 1.0, 12), COL['steel'],
                    'pin2x14', 'сталь', 'ось защёлки цикла (ред. 0.14; ред. 0.16e: на 2 мм длиннее — на ней пружина)'))
    import parts as PT
    out.append(PT.spring('cycle stop latch spring', 'drive', (172.6, -13.5, 39.0), (175.4, -13.5, 39.0), 1.6, 'spring_t_3_2',
                         'пружина кручения 3,2×0,35 мм на оси защёлки цикла слева от неё, ножки на защёлке и стойке, 0,3 Н (ред. 0.16e)',
                         'fixed', wire=0.35))
    # the memory sector and the zero stop M were "hung from the top plate", which ended at y 104: the plate goes on
    out.append(Part('zero stop M bridge', 'esc', 'print', box(-10.0, 0.0, 98.0, 114.0, 103.6, 105.6) + box(-10.0, 0.0, 111.0, 114.0, 102.0, 103.6) -
                    cyl((-5.4, 101.0, 103.0), (-5.4, 101.0, 106.0), 1.5, 24), (110, 112, 120), 'zero_m_bridge', 'PETG',
                    note='мостик упора нуля M над линейкой полей: на верхней плите кронштейна спуска (ред. 0.14)'))
    # pusher guide hangers (from the selector comb)
    for s in (-1, 1):
        x0, x1 = sorted((s * 106.0, s * 110.9))
        out.append(Part(f'pusher guide hanger {s:+d}', 'select', 'print', box(x0, x1, 24.3, 28.0, 69.0, 84.0) + box(x0, x1, 25.0, 28.0, 84.0, 87.0),
                        (110, 112, 120), 'pusher_hanger', 'PETG', note='подвес направляющей толкателей к гребёнке выбора (ред. 0.14)'))
    # E-clips: stop carrier rod (its free end), read lock axle (top)
    for k, (y0, y1) in enumerate(((-302.9, -302.3),)):      # inside; outside, the sector bracket stops the rod's end (0.2 mm)
        out.append(Part(f'stop carrier rod clip {k}', 'sectors', 'buy', cyl((169.5, y0, 99.0), (169.5, y1, 99.0), 3.0, 20) -
                        cyl((169.5, y0 - 1, 99.0), (169.5, y1 + 1, 99.0), 1.2, 12), COL['steel'], 'eclip2_3', 'сталь',
                        'стопорное кольцо на прутке каретки щупа (ред. 0.14)'))
    out.append(y_rod_eye(Part, COL))
    import parts as PT_
    g_ = PT_.READ_LOCK                                   # rev. 0.16e: on the lever's axle wherever it is (it moved 4 mm with the pin)
    ax_, ay_ = g_['x_in'] + g_['travel'] + g_['L'] + 1.2, g_['y'] + 1.0 - PT_.LOCK_LEVER_R
    out.append(Part('read lock axle clip', 'drive', 'buy', zcyl_(ax_, ay_, 12.2, 12.7, 2.5) - zcyl_(ax_, ay_, 11.0, 14.0, 0.8),
                    COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо на оси запора чтения (ред. 0.14)'))
    return out


Y_EYE = dict(y=(-302.0, -298.0), slot_x=(-176.4, -173.6), slot_z=(57.0, 59.2))


def y_rod_eye(Part, COL):
    """rev. 0.14: the escapement rod Y had no support at its front end (the flat only leans on the W follower's roller);
    an eye on a post from the base plate carries the round rod 25 mm behind the flat (clearance 0.2 mm up/down, 0.4 aside)."""
    y0, y1 = Y_EYE['y']
    eye = box(-180.0, -172.2, y0, y1, 55.5, 60.5) - box(*Y_EYE['slot_x'], y0 - 1, y1 + 1, *Y_EYE['slot_z'])
    post = box(-184.0, -180.0, y0, y1, 0.0, 60.5) + box(-188.0, -176.0, y0 - 4.0, y1 + 4.0, 0.0, 3.0)
    return Part('Y rod eye', 'sectors', 'print', eye + post, (110, 112, 120), 'y_rod_eye', 'PETG',
                note='ушко тяги Y на стойке с основания (ред. 0.14)')


def zcyl_(x, y, z0, z1, r):
    return cyl((x, y, z0), (x, y, z1), r, 20)
