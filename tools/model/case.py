"""rev. 0.12: the case of TPM-2 -- a Noldorin shell around the mechanism.

The shell is a low body on the frame: four walls, a keyboard deck stepped down in front, two towers flanking the
keys, a top deck around the print unit (the court over the shuttle and the pit of the carriage stay open: the typist
sees the shuttle and the sheet as before) and two pillars over the carriage posts. Ornament (all geometric, after
the Noldorin devices: eight- and sixteen-rayed stars, round-headed niches, lozenge chains):
  * walls: a silver plinth band and cornice, an arcade of niches with a star in each (one niche takes the carriage
    release key); rev. 0.19: in the middle of each side wall one wide niche with a tree, Laurelin on the right (the
    winding crank's axle is in its Sun), Telperion on the left (trees.py);
  * fascia behind the keys: the inscription in tengwar, set as the machine itself types it (Alcarin, the page's
    transcriber, the machine's own advances), enlarged 1.55 times;
  * the left tower: a raised plaque for the owner's device (Mirë Nolmeo, v12; a decal, a texture on the page); the
    right one: its deck pierced into a star over the spring barrel;
  * the pillars: fluted, with silver bases, capitals and sixteen-rayed star finials.
Every part is in group 'case' and fixed; ornament on a panel is a separate part of kind 'inlay' (silver: printed with
the panel by one filament change at the panel's face, everything above the face is silver; the pillars' bases,
capitals and finials likewise, two changes in the upright print).
Clearances are not designed by hand only: the model's checks run the case against every motion (scenarios.py)."""
import os, json, math
import numpy as np
from shapely.geometry import LineString, Polygon, Point, MultiPolygon, box as sbox
from shapely.ops import unary_union
from shapely import affinity
from manifold3d import Manifold
import params as P
import geo

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))

BODY = (34, 52, 104)          # lapis
SILVER = (206, 212, 222)
PILLAR = (40, 60, 116)

# ------------------------------------------------------------------ main dimensions (mm, machine frame)
T = 4.0                        # wall thickness
XO = 265.0                     # outer face of the side walls (the frame is +-250; the winding gears reach 260)
XI = XO - T
YF = -401.0                    # outer face of the front wall (the frame front is at -395; the release key at -402)
YFI = YF + T
YB0 = 131.0                    # inner face of the back wall (frame back at 130)
YB = YB0 + T
ZK = 78.0                      # top of the keyboard deck (key caps 82..96 at rest)
ZT = 140.0                     # top of the body (the motor's pinion reaches 135)
TD = 3.0                       # deck thickness
YT = -365.0                    # front face of the towers
XT = 139.0                     # inner faces of the towers (key caps reach +-135.5)
YFA = -236.0                   # front face of the fascia (top row of caps ends at -241.5)
COURT = (192.0, -170.0, -10.0)  # open over the print unit: x +-192, y -170..-10
PIT = (216.0, -10.0, 114.0)     # open over the carriage: x +-216, y -10..114
BAY = 46.0                     # half-width of the back bay over the escapement (reaches y 151)
BAY_Y = 165.0                  # rev. 0.17a: 6.5 mm deeper (was 158.5): the housings of the dog's two wires turn behind its stop
PIL = dict(x=240.0, y=98.0, half=18.0, z0=ZT, z1=282.0, hole=12.0)
H_IN = 0.8                     # height of the silver relief over a face
SILM_R = 10.6
SILM = [(19.6 * math.cos(math.radians(a)), 70.0 + 19.6 * math.sin(math.radians(a))) for a in (90.0, 210.0, 330.0)]      # u, v on the bay's back
NICHE_D = 1.2                  # depth of the niches

# ------------------------------------------------------------------ 2D ornament (shapely, local u, v)


def star(cx, cy, R, r_in, n=8, r_short=None, rot=90.0):
    """n long rays of length R (and n short ones of r_short between them, if given); valleys at r_in."""
    pts = []
    k = 2 if r_short is None else 4
    for i in range(n * k):
        a = math.radians(rot + 360.0 * i / (n * k))
        if r_short is None:
            r = R if i % 2 == 0 else r_in
        else:
            r = R if i % 4 == 0 else (r_short if i % 4 == 2 else r_in)
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return Polygon(pts)


def feanor(cx, cy, R):
    """Sixteen-rayed star with a small round heart: eight long rays, eight short."""
    return unary_union([star(cx, cy, R, 0.2 * R, 8, 0.58 * R), Point(cx, cy).buffer(0.16 * R, 24)])


def silmaril(cx, cy, r, R, w=0.9, rot=90.0):
    """A cut jewel and its light: an octagon, its table and the edges between the facets as silver lines w wide (two passes of the
    nozzle), the facets the ground's blue; sixteen rays, the long ones to R from its corners. (A solid disc among rays was taken for
    a sun, and facets in relief show only in a slanting light.)"""
    p = lambda q, k: (cx + q * math.cos(math.radians(rot + 45.0 * k)), cy + q * math.sin(math.radians(rot + 45.0 * k)))
    rim = [p(r, k + 0.5) for k in range(8)]; table = [p(0.5 * r, k + 0.5) for k in range(8)]; tip = [p(0.72 * r, k) for k in range(8)]
    line = lambda g: g.buffer(w / 2, cap_style=2, join_style=2)
    out = [line(LineString(q)) for k in range(8) for q in ((table[k - 1], tip[k]), (tip[k], table[k]), (rim[k - 1], tip[k]), (tip[k], rim[k]))]
    stone = unary_union(out + [line(Polygon(q).exterior) for q in (rim, table)]).intersection(Polygon(rim).buffer(w / 2, join_style=2))
    rays = []
    for k in range(16):
        far = k % 2 == 1; q0 = (r if far else r * math.cos(math.pi / 8)) + w / 2 + 1.3; q1 = R if far else q0 + 0.55 * (R - r - 1.3); h = 0.8 if far else 0.64
        (ax, ay), t = p(q0, k / 2), p(q1, k / 2); e = p(q0 + 1.0, k / 2); nx, ny = ay - e[1], e[0] - ax
        rays.append(Polygon([(ax + h * nx, ay + h * ny), t, (ax - h * nx, ay - h * ny)]))
    return unary_union([stone, *rays])


def niche(cx, v0, w, h):
    """Round-headed niche: width w, from v0 up to v0 + h (the head is a half circle)."""
    r = w / 2
    return unary_union([sbox(cx - r, v0, cx + r, v0 + h - r), Point(cx, v0 + h - r).buffer(r, 48)])


def lozenges(u0, u1, v, h, pitch=None):
    """A chain of lozenges of height h along v, joined by a thin rule, with dots between them."""
    pitch = pitch or 1.6 * h
    n = max(1, int((u1 - u0) // pitch))
    du = (u1 - u0 - n * pitch) / 2 + pitch / 2
    out = [sbox(u0, v - 0.35, u1, v + 0.35)]
    for i in range(n):
        c = u0 + du + i * pitch
        out.append(Polygon([(c - 0.42 * pitch, v), (c, v + h / 2), (c + 0.42 * pitch, v), (c, v - h / 2)]))
        if i < n - 1:
            out.append(Point(c + pitch / 2, v).buffer(0.13 * h, 16))
    return unary_union(out)


def frame_rule(g, w=1.0):
    """A thin line along the outline of g."""
    return g.buffer(w / 2).difference(g.buffer(-w / 2))


# ------------------------------------------------------------------ planes: (origin, U, V, N) right-handed
FACES = {
    'front': (np.array([0.0, YF, 0.0]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), np.array([0, -1.0, 0])),
    'back': (np.array([0.0, YB, 0.0]), np.array([-1.0, 0, 0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0])),
    'right': (np.array([XO, 0.0, 0.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), np.array([1.0, 0, 0])),
    'left': (np.array([-XO, 0.0, 0.0]), np.array([0, -1.0, 0]), np.array([0, 0, 1.0]), np.array([-1.0, 0, 0])),
}


def polys_only(g):
    """The polygonal part of a shapely result (intersections may bring lines and points along)."""
    if g is None or g.is_empty:
        return None
    if g.geom_type == 'Polygon':
        return g if g.area > 1e-6 else None
    if g.geom_type in ('MultiPolygon', 'GeometryCollection'):
        ps = []
        for x in g.geoms:
            x = polys_only(x)
            if x is not None:
                ps.extend([x] if x.geom_type == 'Polygon' else list(x.geoms))
        return MultiPolygon(ps) if ps else None
    return None


def on_plane(g, face, n0, n1):
    """Extrude the 2D shape g (u, v of the face) between n0 and n1 along the face's outward normal."""
    g = polys_only(g)
    if g is None:
        return None
    O, U, V, N = face
    m = geo.shapely_to_cs(g).extrude(n1 - n0)
    M = np.column_stack([U, V, N, O + n0 * N])
    return m.transform(M)


def plane(o, u, v):
    u = np.asarray(u, float); v = np.asarray(v, float)
    return (np.asarray(o, float), u, v, np.cross(u, v))


# ------------------------------------------------------------------ the inscription


def inscription_geom(k=1.55):
    """The inscription as the machine types it, in mm (u along the line, v up, baseline at 0), centred on u = 0."""
    import sys
    sys.path.insert(0, os.path.dirname(HERE))
    from fontTools.ttLib import TTFont
    from items import build_items, ADV
    from glyphgeom import glyph_geom
    import fontsets
    f = TTFont(os.path.join(ROOT, fontsets.BY_ID['alcarin']['file']))
    codes = json.load(open(os.path.join(ROOT, 'data', 'codes.json')))
    items, mark_ax = build_items(codes, f)
    import glyphvar
    gs = glyphvar.VarGlyphSet(f.getGlyphSet(), codes.get('synth'))      # rev. 0.14: marks moved into lambe
    J = json.load(open(os.path.join(ROOT, 'data', 'inscription.json')))
    U = P.U; S = P.EM / f['head'].unitsPerEm
    car = 0.0; mem = dict(b=0, c=0)
    glyphs = []
    for kk in J['items']:
        if kk == ' ':
            car -= 6 * U; mem = dict(b=0, c=0)
            continue
        it = items[kk]
        if it['kind'] in ADV:
            glyphs.append((it['glyph'], it['a'] * U - it['ax'] * S - car))
            if it['kind'] == 'C':
                glyphs.append((it['mark'], it['a'] * U - mark_ax[it['mark']] * S - car))
            mem = dict(b=it['b'], c=it['c']); car -= it['w'] * U
        else:
            sl = (mem['c'] if it.get('below') else mem['b']) + P.MARK_REF_U
            glyphs.append((it['glyph'], -sl * U + P.MARK_REF_U * U - it['ax'] * S - car))
    out = []
    for name, x in glyphs:
        g = glyph_geom(gs, name)
        if g is None or g.is_empty:
            continue
        out.append(affinity.translate(affinity.scale(g, S, S, origin=(0, 0)), x, 0))
    g = unary_union(out).buffer(0)
    b = g.bounds
    g = affinity.translate(g, -(b[0] + b[2]) / 2, 0)
    return affinity.scale(g, k, k, origin=(0, 0)), J


# ------------------------------------------------------------------ the device plaque


def device_regions():
    D = json.load(open(os.path.join(ROOT, 'data', 'device', 'device_regions.json')))
    return D


# ------------------------------------------------------------------ parts

_CACHE = {}


def parts():
    if 'parts' not in _CACHE:
        _CACHE['parts'] = _build()
    return list(_CACHE['parts'])


def _build():
    from parts import Part
    import parts as PT_
    import trees as trees_
    out = []

    def add(name, mesh, bom, color=BODY, kind='print', note='', printable=None, mat=None):
        if mesh is None or mesh.is_empty():
            return
        mat = mat or ('PETG серебристый' if color == SILVER else ('PETG' if kind == 'print' else ''))
        out.append(Part(name, 'case', kind, mesh, color, bom, mat, note, printable=printable))

    # ---------------------------------------------------------------- walls: panels with niches, plinth, cornice
    def wall(face, name, u0, u1, prof, niches, holes=(), medallions=(), cuts=(), bom='case_wall', trees=()):
        """prof: list of (u0, u1, v_top) spans; niches: list of (u_centre, v0, w, h); holes: 2D shapes cut through;
        cuts: u positions where the wall is split into printed pieces; trees: (the tree, its niche), placed."""
        O, U, V, N = face
        outline = unary_union([sbox(a, 0.0, b, top) for a, b, top in prof])
        through = unary_union(list(holes)) if holes else None
        sunk = unary_union([niche(*n) for n in niches] + [n for _, n in trees]) if niches else None
        # silver: plinth band, cornice band (following the top), stars in the niches, medallions
        bands = [sbox(u0, 0.0, u1, 9.0)]
        for a, b, top in prof:
            bands.append(sbox(a, top - 9.0, b, top))
        bands = unary_union(bands).intersection(outline)
        orn = [bands]
        for (cu, v0, w, h) in niches:
            orn.append(star(cu, v0 + h - w / 2, 0.36 * w, 0.12 * w, 8))
            orn.append(frame_rule(niche(cu, v0, w, h).buffer(2.2), 1.0))
        for t_, n_ in trees:
            orn += [t_, frame_rule(n_.buffer(2.2), 1.0)]
        for m_ in medallions:
            orn.append(m_)
        orn = unary_union(orn).intersection(outline)
        if through is not None:
            orn = orn.difference(through.buffer(1.0))
        edges = [u0] + list(cuts) + [u1]
        for i in range(len(edges) - 1):
            cell = sbox(edges[i], -1.0, edges[i + 1], 1000.0)
            pan = polys_only(outline.intersection(cell))
            if pan is None:
                continue
            body = on_plane(pan, face, -T, 0.0)
            if sunk is not None and polys_only(sunk.intersection(cell)) is not None:
                body = body - on_plane(sunk.intersection(cell), face, -NICHE_D, 0.1)
            if through is not None and polys_only(through.intersection(cell)) is not None:
                body = body - on_plane(through.intersection(cell), face, -T - 1, 1)
            nm = f'case {name} {i + 1}'
            inl = on_plane(orn.intersection(cell), face, 0.0, H_IN)
            # niche stars stand on the niche floor and rise to the same silver level
            if sunk is not None:
                st = unary_union([star(cu, v0 + h - w / 2, 0.36 * w, 0.12 * w, 8) for (cu, v0, w, h) in niches] + [t for t, _ in trees]).intersection(cell)
                if through is not None:
                    st = st.difference(through.buffer(1.0))
                stem = on_plane(st, face, -NICHE_D, 0.0)
                if stem is not None:
                    inl = stem if inl is None else inl + stem
            pr = _face_up(face, body, inl, [nm + ' inlay'] if inl is not None else [])
            add(nm, body, bom, printable=pr, note='стенка корпуса; орнамент — серебром, сменой прутка на высоте лица')
            if inl is not None:
                add(nm + ' inlay', inl, None, SILVER, 'inlay')

    # front wall: x -265..265, top at ZK; niches with the carriage release key in the first one
    key_hole = sbox(-226.0, 29.0, -204.0, 57.0)
    fr_n = [(-215.0 + 43.0 * i, 15.0, 28.0, 48.0) for i in range(11)]
    wall(FACES['front'], 'front wall', -XO, XO, [(-XO, XO, ZK)], fr_n, holes=[key_hole], cuts=[-107.5, 107.5],
         bom='case_front')
    # side walls: front part low (to ZK), the rest to ZT; the right wall takes the barrel arbor and the crank's shaft
    for side in ('right', 'left'):
        face = FACES[side]
        sg = 1.0 if side == 'right' else -1.0           # u = y on the right, u = -y on the left
        prof = [(min(sg * YFI, sg * YT), max(sg * YFI, sg * YT), ZK), (min(sg * YT, sg * YB0), max(sg * YT, sg * YB0), ZT)]
        nis = [(sg * (-315.0 + 50.0 * i), 16.0, 30.0, 108.0) for i in range(9) if i not in (3, 4, 5)]
        tree, tn, lum = trees_.scaled('laurelin' if side == 'right' else 'telperion', 108.0)
        assert abs(PT_.WINDG['z'] - 16.0 - lum) < 0.1, 'the crank is not in the Sun of the tree'
        tr = [tuple(affinity.translate(g, sg * PT_.WINDG['y'], 16.0) for g in (tree, tn))]
        holes = []
        if side == 'right':
            holes = [Point(PT_.WINDG['y'], PT_.WINDG['z']).buffer(4.6, 48)]          # rev. 0.19: the crank's axle only (were two holes)
        med = [feanor(sg * (YFI + YT) / 2, 40.0, 12.0)]
        cuts = sorted([sg * -240.0, sg * -40.0])
        wall(face, f'{side} wall', min(sg * YFI, sg * YB0), max(sg * YFI, sg * YB0), prof, nis, holes, med, cuts,
             bom='case_side', trees=tr)
    # back wall: with the opening of the bay over the escapement
    bk_n = [(c, 16.0, 30.0, 108.0) for c in (-230.0, -180.0, -130.0, -80.0, 80.0, 130.0, 180.0, 230.0)]
    wall(FACES['back'], 'back wall', -XO, XO, [(-XO, -BAY, ZT), (BAY, XO, ZT)], bk_n, cuts=[-155.0, -BAY, BAY, 155.0], bom='case_back')
    # the bay: two cheeks, a back with the three Silmarils, a roof (rev. 0.24: there was a sixteen-rayed star, as on the towers; the
    # Trees are on the side walls, the jewels that keep their light between them)
    bf = plane((0.0, BAY_Y, 0.0), (-1, 0, 0), (0, 0, 1))
    bb = sbox(-BAY, 0.0, BAY, ZT)
    body = on_plane(bb, bf, -T, 0.0)
    inl = on_plane(unary_union([sbox(-BAY, 0, BAY, 9.0), sbox(-BAY, ZT - 9.0, BAY, ZT), *[silmaril(*q, SILM_R, 17.0) for q in SILM],
                                frame_rule(Point(0, 70).buffer(38.0, 64), 1.4)]), bf, 0.0, H_IN)
    add('case bay back', body, 'case_bay', printable=_face_up(bf, body, inl, ['case bay back inlay']),
        note='ниша над спуском: спуск выходит за раму назад до 151 мм')
    add('case bay back inlay', inl, None, SILVER, 'inlay')
    # rev. 0.16b: the two cheeks and the roof are one piece (were three), printed roof down, the cheeks standing on it
    hood = geo.box(-BAY, BAY, YB0, BAY_Y, ZT - TD, ZT)
    for sx in (-1, 1):
        hood = hood + geo.box(sx * BAY - (T if sx > 0 else 0), sx * BAY + (0 if sx > 0 else T), YB, BAY_Y - T, 0.0, ZT - TD + 0.01)
    add('case bay hood', hood, 'case_bay_hood', printable=_lay_flip(hood),
        note='щёки и крыша ниши одной деталью (ред. 0.16b: были три), печатается крышей вниз')

    # ---------------------------------------------------------------- standoffs to the frame (M5 into the T-slots)
    # rev. 0.16b: an angle on the frame's top face (was a block between the wall and the frame's outer face: in front
    # and behind the gap is 1.8 and 0.8 mm, and neither a screw's head nor a key reached it). The flange lies on the
    # profile and takes an M5 into the top slot (T-nut); the wall bears on the upright leg and is held to it by an M3
    # from inside into a short insert M3x3 in the wall (4 mm: 1 mm of skin is left on the face)
    so = []
    LEG, FL, ZF = 4.0, 3.0, 20.0
    for y in (-360.0, -80.0, 20.0):
        for sx in (-1, 1):
            x0, x1 = sorted((sx * 232.0, sx * XI))
            u0, u1 = sorted((sx * (XI - LEG), sx * XI))
            so.append((f'case standoff side {sx:+d} {y:.0f}', geo.box(x0, x1, y - 10, y + 10, ZF, ZF + FL) + geo.box(u0, u1, y - 10, y + 10, ZF, ZF + 16.0)))
    for x in (-185.0, 0.0, 185.0):
        so.append((f'case standoff front {x:.0f}', geo.box(x - 10, x + 10, YFI, -377.0, ZF, ZF + FL) + geo.box(x - 10, x + 10, YFI, YFI + LEG, ZF, ZF + 16.0)))
    for x in (-200.0, -100.0, 100.0, 200.0):
        so.append((f'case standoff back {x:.0f}', geo.box(x - 10, x + 10, 112.0, YB0, ZF, ZF + FL) + geo.box(x - 10, x + 10, YB0 - LEG, YB0, ZF, ZF + 16.0)))
    for nm, m in so:
        add(nm, m, 'case_standoff', (70, 80, 110), printable=_lay(m, 'z'),
            note='уголок стенки на раме: полка на верхней грани профиля, винт М5 в паз с Т-гайкой; стенка — на винте М3 изнутри во вставку М3×3 (ред. 0.16b)')

    # ---------------------------------------------------------------- keyboard deck: the well and the front strip
    import parts as PT
    caps = [p for p in PT.keyboard(PT.State()) if p.name.startswith(('cap ', 'stem '))]     # the space bars' stems are wider
    holes = unary_union([sbox(*np.array(p.mesh.bounding_box())[[0, 1]], *np.array(p.mesh.bounding_box())[[3, 4]]).buffer(1.6, join_style=2)
                         for p in caps])
    well = sbox(-XT, YT, XT, YFA + T)
    strip = sbox(-XI, YFI, XI, YT)
    kd = unary_union([well, strip]).difference(holes)
    top = plane((0, 0, ZK), (1, 0, 0), (0, 1, 0))
    orn = unary_union([lozenges(-XI + 12, XI - 12, (YFI + YT) / 2, 11.0, 19.0),
                       frame_rule(well.buffer(-4.0), 1.0).difference(holes.buffer(1.0))])
    xs = _free_cut(holes, -4.0, 4.0, YT, YFA)
    for i, (a, b) in enumerate(((-XI - 1, 0.0), (0.0, XI + 1))):          # rev. 0.16b: two pieces of 261 x 32 mm (were three)
        cell = sbox(a, -1000, b, YT)
        _deck_piece(add, f'case keyboard strip {i + 1}', kd.intersection(cell), orn.intersection(cell), top, 'case_kbd_strip')
    # ---------------------------------------------------------------- fascia with the inscription
    ins, J = inscription_geom(1.55)
    b = ins.bounds
    vz = (ZK + ZT - TD) / 2 - (b[1] + b[3]) / 2
    ins = affinity.translate(ins, 0.0, vz)
    fface = plane((0, YFA, 0), (1, 0, 0), (0, 0, 1))
    pan = sbox(-XT, ZK, XT, ZT - TD)
    bi = ins.bounds
    forn = unary_union([ins, sbox(-XT, bi[3] + 5.0, XT, bi[3] + 6.2), sbox(-XT, bi[1] - 6.2, XT, bi[1] - 5.0),
                       star(bi[0] - 11.0, (bi[1] + bi[3]) / 2, 6.5, 2.0, 8), star(bi[2] + 11.0, (bi[1] + bi[3]) / 2, 6.5, 2.0, 8)])
    cut = _gap_cut(ins, 0.0)
    FAS = []
    for i, (a, b_) in enumerate(((-XT - 1, cut), (cut, XT + 1))):
        cell = sbox(a, -10, b_, 1000)
        FAS.append((on_plane(pan.intersection(cell), fface, -T, 0.0), on_plane(forn.intersection(cell), fface, 0.0, H_IN)))
    _CACHE['inscription'] = dict(text=J['text'], translation=J['translation'], width=round(bi[2] - bi[0], 1),
                                 height=round(bi[3] - bi[1], 1), scale=1.55)

    # rev. 0.17: the deck and the fascia above its back edge are one print (an L of 139 x 133 x 62 mm, printed deck up,
    # the fascia standing): the fascia is held on the top band by its angles, and the deck hangs on it -- before, the
    # deck lay loose between the strip, the fascia and the towers, and no screw found room under its 3 mm (the deck is
    # in sight from above, and under it the caps go down through their holes). In front the deck lies on four rests on
    # the comb bridge (case_deck_rest below).
    assert abs(xs - cut) < 1e-6, (xs, cut)
    for i, (a, b) in enumerate(((-XT - 1, xs), (xs, XT + 1))):
        cell = sbox(a, YT, b, 1000)
        nm = f'case keyboard deck {i + 1}'
        g = polys_only(kd.intersection(cell))
        body = on_plane(g, top, -TD, 0.0) + FAS[i][0]
        inl = on_plane(orn.intersection(cell).intersection(g), top, 0.0, H_IN)
        both_inl = FAS[i][1] if inl is None else inl + FAS[i][1]
        add(nm, body, 'case_kbd_deck', printable=_face_up(top, body, both_inl, ([nm + ' inlay'] if inl is not None else []) + [nm + ' fascia inlay']),
            note='дека клавиатуры и лицо за клавишами одной деталью (ред. 0.17); на лице надпись «' + J['text'] + '»')
        if inl is not None:
            add(nm + ' inlay', inl, None, SILVER, 'inlay')
        add(nm + ' fascia inlay', FAS[i][1], None, SILVER, 'inlay')
    # rev. 0.17: rests under the deck's front band, on the comb bridge (steel bar 6 x 6 at y -373..-367, z 56..62):
    # each a block with jaws on both faces of the bar and a steel pin 3 x 8 pressed into it and into a hole drilled in
    # the bar's top; the block's top carries the deck's front band and the strip's back edge
    for x in (-120.0, -55.0, 55.0, 120.0):
        blk = geo.box(x - 5, x + 5, -375.0, -362.0, 54.0, 75.0) - geo.box(x - 6, x + 6, -373.0, -367.0, 53.0, 62.0)
        add(f'case deck rest {x:+.0f}', blk, 'case_deck_rest', printable=_lay(blk, 'z'),
            note='опора передней кромки деки на брусе гребёнки: щёки с обеих сторон бруса, штифт 3×8 в его верх (ред. 0.17)')
        add(f'case deck rest {x:+.0f} pin', geo.cyl((x, -370.0, 58.0), (x, -370.0, 66.0), 1.5, 16), 'pin3x8', (170, 170, 175), kind='buy', mat='сталь',
            note='штифт 3×8 ГОСТ 3128: в натяг в опору и в отверстие Ø3 в бруске гребёнки (ред. 0.17)')

    # ---------------------------------------------------------------- towers: fronts with great stars, inner walls
    for sx in (-1, 1):
        x0, x1 = sorted((sx * XT, sx * XI))
        fface = plane((0, YT, 0), (1, 0, 0), (0, 0, 1))
        pan = sbox(x0, ZK, x1, ZT - TD)
        body = on_plane(pan, fface, -T, 0.0)
        cx = (x0 + x1) / 2
        inl = on_plane(unary_union([feanor(cx, (ZK + ZT - TD) / 2, 23.0), frame_rule(Point(cx, (ZK + ZT - TD) / 2).buffer(27.0, 64), 1.4),
                                    sbox(x0, ZT - TD - 5.0, x1, ZT - TD)]), fface, 0.0, H_IN)
        add(f'case tower front {sx:+d}', body, 'case_tower_front', printable=_face_up(fface, body, inl, [f'case tower front {sx:+d} inlay']))
        add(f'case tower front {sx:+d} inlay', inl, None, SILVER, 'inlay')
        wi = geo.box(min(sx * XT, sx * (XT + 3.0)), max(sx * XT, sx * (XT + 3.0)), YT + T, YFA + T, ZK, ZT - TD)
        add(f'case tower wall {sx:+d}', wi, 'case_tower_wall', printable=_lay(wi, 'x'))

    # ---------------------------------------------------------------- top deck
    tdeck = sbox(-XI, YT, XI, YB0)
    tdeck = tdeck.difference(sbox(-XT, YT - 1, XT, YFA))          # over the well; the deck covers the fascia's top
    tdeck = tdeck.difference(sbox(-COURT[0], COURT[1], COURT[0], COURT[2]))
    tdeck = tdeck.difference(sbox(-PIT[0], PIT[1], PIT[0], PIT[2]))
    post = lambda sx: sbox(sx * PIL['x'] - PIL['hole'], PIL['y'] - PIL['hole'], sx * PIL['x'] + PIL['hole'], PIL['y'] + PIL['hole'])
    tdeck = tdeck.difference(unary_union([post(-1), post(1)]))
    grille_c = (201.0, (YT + YFA) / 2)
    dev_c = (-201.0, grille_c[1])
    # rev. 0.12a: the star over the barrel is the tower's own deck, pierced between the rays (one printed piece)
    gx, gy = grille_c
    st = unary_union([feanor(gx, gy, 47.0), Point(gx, gy).buffer(50.0, 96).difference(Point(gx, gy).buffer(46.0, 96)),
                      sbox(gx - 47.0, gy - 1.2, gx + 47.0, gy + 1.2), sbox(gx - 1.2, gy - 47.0, gx + 1.2, gy + 47.0)])
    tdeck = tdeck.difference(Point(gx, gy).buffer(50.0, 96).difference(st))
    fl = Point(gx, gy).buffer(55.0, 96).difference(Point(gx, gy).buffer(46.0, 96))
    topf = plane((0, 0, ZT), (1, 0, 0), (0, 1, 0))
    orn = unary_union([lozenges(-COURT[0] + 10, COURT[0] - 10, COURT[1] - 8.0, 9.0, 16.0), st, fl,
                       frame_rule(Polygon([(dev_c[0], dev_c[1] + 59), (dev_c[0] + 59, dev_c[1]), (dev_c[0], dev_c[1] - 59),
                                           (dev_c[0] - 59, dev_c[1])]), 1.2)]).intersection(tdeck)
    cells = {'tower -1': sbox(-XI - 1, YT - 1, -XT, YFA), 'tower +1': sbox(XT, YT - 1, XI + 1, YFA),
             'band -1': sbox(-COURT[0], YFA, 0.0, COURT[1]), 'band +1': sbox(0.0, YFA, COURT[0], COURT[1]),
             # rev. 0.16b: the side strips in one piece each (226 x 69 mm lies on the bed diagonally; were two)
             'side -1': sbox(-XI - 1, YFA, -COURT[0], COURT[2]), 'side +1': sbox(COURT[0], YFA, XI + 1, COURT[2]),
             'pit -1': sbox(-XI - 1, PIT[1], -PIT[0], PIT[2]), 'pit +1': sbox(PIT[0], PIT[1], XI + 1, PIT[2]),
             # rev. 0.16b: the back strip in two pieces (261 x 17 mm, diagonally; were three)
             'back -1': sbox(-XI - 1, PIT[2], 0.0, YB0), 'back +1': sbox(0.0, PIT[2], XI + 1, YB0)}
    # rev. 0.14: the device is a relief (data/device/mire_nolmeo_v12_relief.stl, 112 mm, the author's v12) -- a separate
    # printed insert in a lozenge opening of the left tower's deck, on a ledge under the deck: its field stands 1.1 mm
    # over the deck, the stones up to 5.2 mm. The page paints it with the decal (data/device/*.svg, projected from above);
    # a flat insert of the same size for the decal (data/device/mire_nolmeo_plain_insert.stl) is the fallback.
    # (rev. 0.12a: a raised lozenge of the deck with a decal on it.)
    D = device_regions()
    sc = 56.0 / D['half_diagonal']
    lz = affinity.translate(affinity.scale(Polygon([(0, 270), (270, 0), (0, -270), (-270, 0)]), sc, sc, origin=(0, 0)), *dev_c)
    _CACHE['decal'] = (D, sc, dev_c)
    hole = lozenge_at(dev_c, DEV_HALF + DEV_CLEAR)
    ledge = geo.shapely_to_cs(lozenge_at(dev_c, DEV_HALF + 4.0).difference(lozenge_at(dev_c, DEV_HALF - 4.0))).extrude(DEV_LEDGE) \
        .translate((0, 0, ZT - TD - DEV_LEDGE))
    walls_ = [q.mesh for q in out if q.name.startswith(('case tower wall', 'case left wall', 'case tower front'))]
    if walls_:
        ledge = ledge - geo.union(walls_)               # the lozenge's corner comes near the tower's wall
    for nm, cell in cells.items():
        g = tdeck.intersection(cell)
        if nm == 'tower -1':
            g = g.difference(hole)
        _deck_piece(add, f'case top {nm}', g, orn.intersection(cell).difference(hole), topf, 'case_top', z0=ZT - TD,
                    extra=[ledge] if nm == 'tower -1' else [], extra_names=['case top tower -1 ledge'] if nm == 'tower -1' else [])
        if nm == 'tower -1':
            add('case top tower -1 ledge', ledge, None, BODY, 'inlay')
    add('case device relief', device_relief(dev_c, ZT - TD), 'device_relief', (28, 34, 70),
        note='герб Mírë Nolmeo рельефом (ред. 0.14): вставка в гнездо деки левой башни на уступе; роспись или многоцветная печать; '
             'запасной вариант — плоская вставка с наклейкой (data/device/mire_nolmeo_plain_insert.stl)')
    # stiffening lips under the free edges (court, pit). rev. 0.16b: 7 mm wide (were 3): each is held to its deck by M3
    # screws from below, through the lip into the deck (a screw for plastics, 2.4 mm of thread under 0.6 of skin)
    LW = 7.0
    lips = [geo.box(-COURT[0] - LW, COURT[0] + LW, COURT[1] - LW, COURT[1], ZT - TD - 6.0, ZT - TD)]
    for sx in (-1, 1):
        lips.append(geo.box(min(sx * COURT[0], sx * (COURT[0] + LW)), max(sx * COURT[0], sx * (COURT[0] + LW)), COURT[1], COURT[2],
                            ZT - TD - 6.0, ZT - TD))
        lips.append(geo.box(min(sx * PIT[0], sx * (PIT[0] + LW)), max(sx * PIT[0], sx * (PIT[0] + LW)), PIT[1], PIT[2] + LW,
                            ZT - TD - 6.0, ZT - TD))
    lips.append(geo.box(-PIT[0], PIT[0], PIT[2], PIT[2] + LW, ZT - TD - 6.0, ZT - TD))
    pieces = []
    for m in lips:                                # the long ones in two halves (the bed is 220 mm)
        b_ = np.array(m.bounding_box())
        if b_[3] - b_[0] > 215.0:
            pieces += [m ^ geo.box(-400, 0, -1000, 1000, -10, 400), m ^ geo.box(0, 400, -1000, 1000, -10, 400)]
        else:
            pieces.append(m)
    for i, m in enumerate(pieces):
        add(f'case lip {i + 1}', m, 'case_lip', printable=_lay(m, 'auto'), note='ребро под свободным краем деки')

    # ---------------------------------------------------------------- pillars over the carriage's posts
    for sx in (-1, 1):
        cx, cy, hf = sx * PIL['x'], PIL['y'], PIL['half']
        shaft = geo.box(cx - hf, cx + hf, cy - hf, cy + hf, PIL['z0'] + 9.6, PIL['z1'] + 0.4)
        shaft = shaft - geo.box(cx - PIL['hole'], cx + PIL['hole'], cy - PIL['hole'], cy + PIL['hole'], 0, PIL['z1'] + 1)
        ix = cx - sx * hf                                     # the inner face (toward the carriage): the rod goes in here
        shaft = shaft - geo.cyl((ix - 8, cy, P.CAR_RAIL_HI[1]), (ix + 8, cy, P.CAR_RAIL_HI[1]), 5.5, 32)
        # rev. 0.18e: the upper rod's screw (M4 with a washer from outside through the post into the rod's end) goes in
        # after the pillar: a hole 13 mm through the pillar's outer wall on the rod's axis
        ox = cx + sx * hf
        shaft = shaft - geo.cyl((ox - 8, cy, P.CAR_RAIL_HI[1]), (ox + 8, cy, P.CAR_RAIL_HI[1]), 6.6, 32)
        for du in (-9.0, 0.0, 9.0):                           # flutes on the front and back faces
            for y0_, y1_ in ((cy - hf - 0.1, cy - hf + 1.2), (cy + hf - 1.2, cy + hf + 0.1)):
                shaft = shaft - geo.box(cx + du - 2.0, cx + du + 2.0, y0_, y1_, PIL['z0'] + 22.0, PIL['z1'] - 12.0)
        base_ = geo.box(cx - hf - 3, cx + hf + 3, cy - hf - 3, cy + hf + 3, PIL['z0'], PIL['z0'] + 10.0) - \
            geo.box(cx - PIL['hole'], cx + PIL['hole'], cy - PIL['hole'], cy + PIL['hole'], 0, 400)
        cap = geo.box(cx - hf - 4, cx + hf + 4, cy - hf - 4, cy + hf + 4, PIL['z1'], PIL['z1'] + 8.0) + \
            geo.box(cx - hf - 1.5, cx + hf + 1.5, cy - hf - 1.5, cy + hf + 1.5, PIL['z1'] + 8.0, PIL['z1'] + 12.0)
        fin_c = PIL['z1'] + 12.0 + 24.0
        fin = on_plane(unary_union([feanor(0.0, 0.0, 24.0), sbox(-5.0, -24.4, 5.0, -17.0)]),
                       plane((cx, cy, fin_c), (1, 0, 0), (0, 0, 1)), -3.0, 3.0)
        whole = shaft + base_ + cap + fin
        pl_ = _lay(whole, 'z')
        # rev. 0.16c: rebuilt from the bored shaft and the bored silver pieces (the inserts and screws in the base)
        pl_.inlays = [f'case pillar base {sx:+d}', f'case pillar capital {sx:+d}', f'case finial {sx:+d}']
        pl_.rebuild = (lambda pieces: (lambda nb, inls=None: _lay(nb + geo.union(inls or pieces), 'z')()))([base_, cap, fin])
        add(f'case pillar {sx:+d}', shaft, 'case_pillar', PILLAR, printable=pl_,
            note='пилястра над стойкой каретки с базой, капителью и навершием-звездой: одна деталь, печатается стоя, '
                 'серебро — сменой прутка на высоте 10 мм (база) и 132 мм (капитель); в наружной стенке — отверстие 13 мм '
                 'к винту верхнего прутка каретки (ред. 0.18e)')
        add(f'case pillar base {sx:+d}', base_, None, SILVER, 'inlay')
        add(f'case pillar capital {sx:+d}', cap, None, SILVER, 'inlay')
        add(f'case finial {sx:+d}', fin, None, SILVER, 'inlay')
    return out


# ------------------------------------------------------------------ helpers for the printed pieces


def _face_up(face, body, inlay, names=()):
    """Printable: the panel with its silver relief, the decorated face up. names: the parts the relief is in the model
    (rev. 0.16c: build.py gives rebuild() their meshes with the holes of the fasteners in them)"""
    O, U, V, N = face
    R = np.column_stack([U, V, N]).T                       # world -> (u, v, n)
    M = np.column_stack([R, -R @ O])

    def f():
        m = body if inlay is None else body + inlay
        return m.transform(M)

    def rebuild(nb, inls=None):                          # rev. 0.15: after bores.py
        il = geo.union(inls) if inls else inlay
        return (nb if il is None else nb + il).transform(M)
    f.rebuild = rebuild
    f.inlays = list(names)
    return f


def _lay_flip(m):
    """rev. 0.16b: printable upside down (its top on the bed)"""
    f = lambda: m.rotate((180, 0, 0))
    f.rebuild = lambda nm: nm.rotate((180, 0, 0))
    return f


def _lay(m, axis):
    """Printable: the part as it is ('z'), or turned so that its smallest extent ('auto') or the given axis is up."""
    def f():
        b = np.array(m.bounding_box()); d = b[3:] - b[:3]
        ax = {'x': 0, 'y': 1, 'z': 2}.get(axis, int(np.argmin(d)))
        if ax == 0:
            return m.rotate((0, 90, 0))
        if ax == 1:
            return m.rotate((90, 0, 0))
        return m
    f.rebuild = lambda nm: _lay(nm, axis)()                                         # rev. 0.15: after bores.py
    return f


DEV_HALF = 56.0        # rev. 0.14: the relief's half-diagonal, mm
DEV_CLEAR = 0.2        # gap around it in the deck's opening
DEV_LEDGE = 1.2        # the ledge under the deck that carries it
DEV_SINK = 0.1         # the shells on the base are sunk this much (in the file the rays hover 0.06 mm over the field,
                       # the central crystal 0.02 mm over its stone) so the insert prints as one body


def lozenge_at(c, h):
    return Polygon([(c[0], c[1] + h), (c[0] + h, c[1]), (c[0], c[1] - h), (c[0] - h, c[1])])


def _relief_file(web=False):
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'device')
    return os.path.join(d, 'mire_nolmeo_v12_relief_web.stl' if web else 'mire_nolmeo_v12_relief.stl')


def device_relief(c, z_bottom, web=False):
    """rev. 0.14: the relief insert in model coordinates, its base's bottom at z_bottom (the ledge's top). The file is
    the base and 46 shells on it; they are sunk DEV_SINK into it and joined (one printed body). web: the page's lighter
    copy (20k triangles), placed the same way."""
    key = ('relief', web, c, z_bottom)
    if key in _CACHE:
        return _CACHE[key]
    import trimesh
    m = trimesh.load(_relief_file(web))
    z0 = float(m.bounds[0][2])
    if web:
        V = m.vertices - [0, 0, z0]
        out = (V + [c[0], c[1], z_bottom], np.asarray(m.faces))
    else:
        shells = sorted(m.split(only_watertight=False), key=lambda b: -b.volume)
        parts = [geo.from_arrays(shells[0].vertices, shells[0].faces)]
        for b in shells[1:]:
            parts.append(geo.from_arrays(b.vertices - [0, 0, DEV_SINK], b.faces))
        out = geo.union(parts)
        # a shell that still stands apart (the central crystal over the socket of its stone) gets a hidden stem down
        # to the base's field, under its own footprint
        comps = sorted(out.decompose(), key=lambda q: -q.volume())
        if len(comps) > 1:
            ztop = float(shells[0].bounds[1][2])
            stems = []
            for q in comps[1:]:
                bb = q.bounding_box(); cx, cy = (bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2
                r = 0.3 * min(bb[3] - bb[0], bb[4] - bb[1])
                stems.append(geo.cyl((cx, cy, ztop - 0.2), (cx, cy, bb[2] + 0.3), r, 24))
            out = geo.union([out] + stems)
        out = out.translate((c[0], c[1], z_bottom - z0))
    _CACHE[key] = out
    return out


def _deck_piece(add, name, g, orn, face, bom, z0=None, extra=(), extra_names=()):
    g = polys_only(g)
    if g is None:
        return
    O, U, V, N = face
    body = on_plane(g, face, -TD, 0.0)
    inl = on_plane(orn.intersection(g), face, 0.0, H_IN) if orn is not None else None
    pr = inl
    for e in extra:
        pr = e if pr is None else pr + e
    add(name, body, bom, printable=_face_up(face, body, pr, ([name + ' inlay'] if inl is not None else []) + list(extra_names)))
    if inl is not None:
        add(name + ' inlay', inl, None, SILVER, 'inlay')


def _free_cut(holes, a, b, y0, y1):
    """An x in [a, b] where a cut along y does not cross the key holes (else the middle)."""
    for x in np.linspace(0.0, b, 41).tolist() + np.linspace(0.0, a, 41).tolist():
        if not holes.intersects(sbox(x - 0.6, y0, x + 0.6, y1)):
            return float(x)
    best = None
    for x in np.arange(-30.0, 30.0, 0.5):
        if not holes.intersects(sbox(x - 0.6, y0, x + 0.6, y1)):
            if best is None or abs(x) < abs(best):
                best = x
    return float(best if best is not None else 0.0)


def _gap_cut(g, near):
    """An u near `near` where a vertical cut misses the inscription."""
    for d in np.arange(0.0, 60.0, 0.5):
        for x in (near + d, near - d):
            if not g.intersects(sbox(x - 0.8, -1000, x + 0.8, 1000)):
                return float(x)
    return float(near)


def decal_meshes():
    """The device as thin coloured films on the plaque: for the document's pictures only (not parts; the page uses a
    texture, the machine a decal)."""
    parts()
    D, sc, c = _CACHE['decal']
    out = []
    for r in D['regions']:
        if r['color'] == '#141414':
            continue
        g = unary_union([Polygon(p[0], p[1:]).buffer(0) for p in r['polys']])
        g = affinity.translate(affinity.scale(g, sc, sc, origin=(0, 0)), *c)
        m = geo.shapely_to_cs(g).extrude(0.05).translate((0, 0, ZT + 2.4))
        out.append((m, tuple(int(r['color'][i:i + 2], 16) for i in (1, 3, 5))))
    return out


def relief_painted():
    """rev. 0.14: the relief insert painted as the decal (each face takes the colour of the decal's region over it, the
    last one drawn winning, as in the SVG): for the document's pictures; the page does the same with a texture."""
    import shapely
    parts()
    D, sc, c = _CACHE['decal']
    V, F = device_relief(c, ZT - TD, web=True)
    import trimesh
    V, F = trimesh.remesh.subdivide_to_size(V, F, max_edge=1.0)   # the light copy's field is a few huge triangles
    C = V[F].mean(1)
    col = np.zeros(len(F), np.int64) - 1
    cols = []
    for k, r in enumerate(D['regions']):
        g = unary_union([Polygon(p[0], p[1:]).buffer(0) for p in r['polys']])
        g = affinity.translate(affinity.scale(g, sc, sc, origin=(0, 0)), *c)
        col[shapely.contains_xy(g, C[:, 0], C[:, 1])] = k
        cols.append(tuple(int(r['color'][i:i + 2], 16) for i in (1, 3, 5)))
    out = []
    for k in np.unique(col):
        sel = F[col == k]
        out.append((V, sel, cols[k] if k >= 0 else (20, 20, 20)))
    return out


def info():
    parts()
    return dict(_CACHE.get('inscription', {}))
