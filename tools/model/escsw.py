"""rev. 0.17: the escapement's switches (until 0.17 the model gave them as states, not parts).

What switches what, and when (params.CYCLE, parts.ESC_CAMS):
* U's finger: a radial slider in U's arm, pressed toward the teeth by a wire spring; at rest a fixed-angle guard under
  the arm holds its pin 3 mm out (the guard spans every place the finger can stand, 174..268 deg). The guard rides on
  two rods from the bracket's middle plate, pushed up by springs; cam escG pulls it down 4.3 mm (155..190 deg) and the
  finger goes in; when the cam lets go (350..358) the guard comes up and its chamfer puts the pin back out.
* M's coupling wedge: a vertical slider in M's slot, moved by a small lever on M (its axle tangential, in two cheeks
  on M): the lever's outer end in a pocket of the wedge's head, its inner end over the bottom flange of a sleeve that
  turns freely on the wheel's hub over M. Round the hub everything over M is the same at every angle of M, so the
  sleeve is lifted from behind by a fork (60..120 deg, M never comes there): 1 mm of the sleeve lifts the inner end,
  the outer end and the wedge go down 3.6 mm, 3 mm into the upper tier. The lever's wire spring holds the wedge up.
  The fork slides on a rod hung from the top plate, a spring over it presses it down; wires A (cam escG, with the
  guard) and Ab (back-a-letter) lift it from ferrules in the top plate.
* M's holding pawl: it stays on M; its sector is lifted instead. The sector (fixed in angle) hangs on a square stem
  through the top plate, a spring presses it down onto the plate (the stem's head); wires R (cam escR, 95..150 deg: M
  starts every letter from zero) and Rb (back-a-letter) lift it 1.6 mm off the pawl, and M's spring (a cord on its hub
  to an extension spring on a post on the middle plate, 1.1..1.5 N*mm) takes M back onto its zero stop.
* the holding dog D: a second wire in its tail (cam escD, 200..325 deg), beside the carriage release's; each wire's
  end sits in a slot 3 mm longer than itself, so either draws the dog out and the other stays.
* the back-a-letter key: a small rocker beside the key lever's tail pin: the pin rising along the rocker's ramp turns
  it (the first 10 % of the key's travel), then slides up its straight face, which holds the rocker there; the rocker
  pulls wires Ab and Rb. The link to B takes up 4 mm of lost motion first, so B's pawl meets the wheel only at 12 %,
  when the wedge is in and the sector up.
Every wire ends in a nipple under a lug of its part (two wires on one part: each lifts it alone, the other nipple
rides along slack) and in a steel ferrule pressed into a plate -- the sheaths between are routed by the frame
(main.tex, «Тросы»)."""
import math
import numpy as np
import geo
from geo import box, cyl, zcyl

# U's finger guard (design frame of escape.py: angles CCW from +X about the wheel)
GUARD = dict(a0=167.0, a1=268.0, r0=25.6, r1=29.2, rch=26.0, ch=2.0, top=78.6, bot=74.2, travel=4.3,
             rods=((26.7, 171.0), (30.6, 171.0)), wire=(28.0, 176.0), lug=(167.0, 175.0, 32.2))
FPIN = dict(x=27.0, z0=74.5, r=0.75)            # the finger's pin: 27 mm out in the finger's frame (30 at rest)
# M's wedge: blade (the old wedge's profile) 3 mm into the upper tier when in, 0.6 mm over the teeth when out; a head
# over M with a radial pocket for the lever's end
WEDGE = dict(bot=73.0, head=(84.1, 86.1), head_r=(17.5, 22.0), head_t=1.2, pocket_z=(84.4, 85.8), pocket_r=21.6, pocket_t=0.8)
# the wedge's lever (M's frame: radial along `a` deg): axle at r 10.58, z 85.96, tangential; the inner end r 7.2..8.5
# over the sleeve's flange, the outer end r 21 in the wedge's pocket; drawn level, it turns +-ROT deg
MLEV = dict(a=0.5, w=1.4, t=1.2, r0=7.2, r1=21.0, piv=(10.58, 85.96), inner=(7.85, 85.7), outer=(20.4, 86.9), rot=10.55,
            boss=1.1, pin=0.5, cheek=(9.6, 11.6, 0.85, 2.0, 87.0), pad=(8.0, 12.0, -12.0, 12.0))
# the sleeve on the wheel's hub (over M, under the pinion), its two flanges; the fork under the top flange
SLEEVE = dict(r_in=6.1, r_body=7.0, z0=84.0, bot_fl=(8.8, 84.6), top_fl=(9.0, 87.4, 88.4), lift=0.92, gap=0.2)
FORK = dict(a0=60.0, a1=120.0, r0=7.2, r1=10.0, z=(86.0, 87.2), rod=(0.0, 25.0, 1.5), boss=(3.0, 89.2), rod_z=80.3,
            lug=(2.5, 9.6, 22.5, 25.5), wires=((4.2, 24.0), (7.9, 24.0)))
# the holding pawl's sector: 1.2 mm of the pawl's 2.2 in its notches; lifted 1.6 mm; its stem through the top plate
SECTOR = dict(r0=28.3, r1=31.0, z=(79.7, 80.9), lift=1.6, stem=(29.6, 47.0, 1.4), head=(2.2, 1.0), boss=83.5,
              lug=(31.0, 37.2, 38.5, 55.5), wires=((35.5, 42.0), (35.5, 52.0)))
# M's return: a cord in a groove of M's hub (r 9.4) to an extension spring hooked on a post on the middle plate
MCORD = dict(r=9.4, z=82.6, groove=(9.0, 82.25, 82.95), post=(-31.0, 22.0), wrap0=20.0, spring0=14.0, cord_r=0.25)
PLATE_TOP = (98.0, 102.0)                        # the bracket's top plate
PLATE_MID = (50.0, 54.0)                         # the bracket's middle plate
NIP = dict(r=1.0, h=2.0, ledge=0.6)               # a wire's nipple and the ledge under it
FER = dict(r=1.6, h=6.0)                          # ferrule (sheath stop) under a plate
# the back-a-letter key's switch (machine frame): a rocker about Y beside the key lever's tail pin (escape.TAIL_PIN)
F_SW = 0.10                                       # the switches are done at this fraction of the key's travel
LOST = 4.0                                        # mm of lost motion in the back link: B's pawl meets the wheel at ~12 %
BSW = dict(xa=133.8, za=44.5, y=(25.0, 27.6), face=(131.0, 135.4), top=60.0, bot=26.0, wires=(('Ab', 1.2), ('Rb', 1.6)),
           block=(138.0, 141.5), wall=33.3)


def frac(v):
    return min(1.0, max(0.0, v))


def guard_d(st):
    return GUARD['travel'] * (1.0 if st.u_in else 0.0)


def back_sw(st):
    """0..1: the back-a-letter key's switch (wires Ab, Rb) over the first F_SW of the key's travel"""
    return frac(st.pressed.get(47, 0.0) / F_SW)


def fork_parts(st):
    """the fork's lift by (the cam's wire A, the key's wire Ab), 0..1"""
    return (1.0 if (st.u_in or st.m_couple) else 0.0), back_sw(st)


def sector_parts(st):
    return frac(st.m_reset), back_sw(st)


def fork_d(st):
    return (SLEEVE['lift'] + SLEEVE['gap']) * max(fork_parts(st))


def sleeve_d(st):
    return max(0.0, fork_d(st) - SLEEVE['gap'])


def sector_d(st):
    return SECTOR['lift'] * max(sector_parts(st))


def lever_turn(st):
    """the wedge lever's turn (deg, about its axle; + lifts the inner end): -ROT out, +ROT in"""
    return lever_turn_t(sleeve_d(st) / SLEEVE['lift'])


_L2 = []


def lever2d():
    """the wedge lever's outline in its own (r - r_axle, z - z_axle) plane, drawn level; round ends"""
    if not _L2:
        from shapely.geometry import Polygon as _Pg, Point as _Pt
        pi, po, pe = MLEV['inner'], MLEV['piv'], MLEV['outer']
        k = (pe[1] - pi[1]) / (pe[0] - pi[0])
        zc = lambda r: pi[1] + k * (r - pi[0]) - po[1]
        h = MLEV['t'] / 2
        pts = [(MLEV['r0'] - po[0], zc(MLEV['r0']) - h), (MLEV['r1'] - po[0], zc(MLEV['r1']) - h),
               (MLEV['r1'] - po[0], zc(MLEV['r1']) + h), (MLEV['r0'] - po[0], zc(MLEV['r0']) + h)]
        g = _Pg(pts).buffer(-h * 0.98, join_style=1).buffer(h * 0.98, 24)
        _L2.append(g.union(_Pt(0, 0).buffer(MLEV['boss'], 24)).difference(_Pt(0, 0).buffer(MLEV['pin'] + 0.02, 16)))
    return _L2[0]


_LT = {}


def lever_turn_t(t):
    """the turn (deg, + lifts the inner end) at which the lever's inner end lies on the sleeve's flange lifted by t"""
    k = round(t, 5)
    if k not in _LT:
        from shapely import affinity as _af
        from shapely.geometry import box as _bx
        g0 = lever2d(); po = MLEV['piv']
        zf = SLEEVE['bot_fl'][1] + SLEEVE['lift'] * t - po[1]
        win = _bx(SLEEVE['r_body'] + 0.05 - po[0], -20, SLEEVE['bot_fl'][0] - po[0], 20)
        def low(a):
            g = _af.rotate(g0, -a, origin=(0, 0)).intersection(win)
            return g.bounds[1] if not g.is_empty else 99.0
        lo, hi = -30.0, 30.0                    # low() rises with a
        for _ in range(60):
            m = (lo + hi) / 2
            if low(m) < zf:
                lo = m
            else:
                hi = m
        _LT[k] = (lo + hi) / 2
    return _LT[k]


def lever_end_z(deg):
    po, pe = MLEV['piv'], MLEV['outer']
    x, z = pe[0] - po[0], pe[1] - po[1]
    a = math.radians(deg)
    return po[1] - x * math.sin(a) + z * math.cos(a)


def wedge_dz(st):
    """the wedge's lift over its 'in' position (its pocket follows the lever's outer end)"""
    return wedge_dz_t(sleeve_d(st) / SLEEVE['lift'])


def wedge_dz_t(t):
    return lever_end_z(lever_turn_t(t)) - lever_end_z(lever_turn_t(1.0))


_TI = []


def lever_turn_in():
    if not _TI:
        class _S:
            u_in = True; m_couple = False; m_reset = 0.0; pressed = {}
        _TI.append(lever_turn(_S()))
    return _TI[0]


def wedge_in(st):
    return frac(1.0 - wedge_dz(st) / max(1e-9, wedge_dz_out()))


_WO = []


def wedge_dz_out():
    if not _WO:
        class _S:
            u_in = False; m_couple = False; m_reset = 0.0; pressed = {}
        _WO.append(wedge_dz(_S()))
    return _WO[0]


def revsec(x, y, pts, a0, a1):
    """a ring sector: the profile pts (r, z) turned about the wheel's axis, from a0 to a1 deg (CCW from +X)"""
    zs = [p[1] for p in pts]
    m = geo.CrossSection([geo._ccw(pts)]).revolve(180).translate((x, y, 0))
    import escape as E
    return m ^ E.sec(0.0, 80.0, a0, a1, min(zs) - 1.0, max(zs) + 1.0)


def pocket(c, z_bot, travel):
    """a wire's nipple pocket from the part's bottom face z_bot up: the exit hole, the ledge, room for the travel"""
    return zcyl(c[0], c[1], z_bot - 1.0, z_bot + NIP['ledge'] + 0.01, 0.6, 12) + \
        zcyl(c[0], c[1], z_bot + NIP['ledge'], z_bot + NIP['ledge'] + NIP['h'] + travel + 0.3, NIP['r'] + 0.1, 16)


def escapement_parts(st, add, out, cached, COL, spr_, x, y, th_u, rout):
    """the switches at the wheel (design frame; add() mirrors them into the machine)"""
    import escape as E
    P2 = E.P2
    # ---- U's finger: its pin and spring
    fp = zcyl(x + FPIN['x'], y, FPIN['z0'], E.Z_UA[1] - E.UF_CAP, FPIN['r'], 16)
    add('escapement stop finger pin', 'buy', geo.rotz(fp.translate((rout, 0, 0)), th_u, x, y), COL['steel'], 'pin1_5x5_5', 'сталь',
        'штифт Ø1,5 в ползуне пальца U, вниз под рычаг: по нему щиток выводит палец (ред. 0.17)', 'followW')
    xo = x + FPIN['x'] + FPIN['r'] + rout + 0.35               # the spring's leg on the pin's outer side
    leg = cyl((x + 33.4, y, E.Z_UA[0] - 0.05), (xo, y, FPIN['z0'] + 1.5), 0.3, 8)
    add('escapement stop finger spring', 'buy', geo.rotz(leg, th_u, x, y), COL['steel'], 'wire_spring_0_6', 'сталь',
        'проволочная пружина 0,6 мм: заделана в конец рычага U, ножкой давит штифт пальца к колесу, 0,15 Н (ред. 0.17)', 'followW')
    # ---- the guard
    g = GUARD; d = guard_d(st)
    def guard():
        pts = [(g['r0'], g['bot']), (g['r1'], g['bot']), (g['r1'], g['top'] - g['ch']), (g['rch'], g['top']), (g['r0'], g['top'])]
        m = revsec(x, y, pts, g['a0'], g['a1']) + E.sec(g['r1'] - 0.5, g['lug'][2], g['lug'][0], g['lug'][1], g['bot'], g['top'] - g['ch'])
        for r_, a in g['rods']:
            c = P2(r_, a)
            m = m - zcyl(c[0], c[1], g['bot'] - 1, g['top'] + 1, 1.05, 16) - zcyl(c[0], c[1], g['top'] - 1.4, g['top'] + 1, 1.85, 20)
        return m - pocket(P2(*g['wire']), g['bot'], 0.0)
    add('finger guard', 'print', cached('escSWg', guard).translate((0, 0, -d)), COL['esc'], 'esc_finger_guard', 'PETG',
        'щиток пальца U: дуга 167–268° под рычагом U; держит штифт пальца выведенным, опускается на 4,3 мм перед спуском; '
        'стержни — у его начала, за пределами хода пальца и рычага B (ред. 0.17)', 'escG')
    for i, (r_, a) in enumerate(g['rods']):
        c = P2(r_, a)
        rod = zcyl(c[0], c[1], PLATE_MID[0], g['top'] - 1.4, 1.0, 16) + zcyl(c[0], c[1], g['top'] - 1.4, g['top'] - 0.6, 1.75, 20)
        add(f'finger guard rod {i + 1}', 'buy', rod, COL['steel'], 'rod2x28_head', 'сталь',
            'стержень щитка Ø2 с головкой Ø3,5: вставляется сверху сквозь отверстие верхней плиты, запрессован в среднюю плиту, щиток скользит по нему, головка — его верхний упор (ред. 0.17)')
        spr_(out, f'finger guard spring {i + 1}', 'esc', (c[0], c[1], PLATE_MID[1] + 0.05), (c[0], c[1], g['bot'] - d - 0.05), 1.7,
             'spring_c_3_4x20', 'пружина сжатия 3,4×0,3 мм на стержне щитка: от средней плиты под щиток, 0,3 Н (ред. 0.17)', 'escG',
             'escapement bracket', 'finger guard', st)
    wire_end(add, COL, 'G', P2(*g['wire']), g['bot'] - d, 'escG', 'щиток пальца U (кулачок escG)')


def wire_end(add, COL, key, c, z_bot, mov, what, nm=None):
    """a nipple on its ledge in the part's pocket (it moves with the part as long as its own wire pulls) and the
    ferrule under the middle plate"""
    nm = nm or key
    z0 = z_bot + NIP['ledge']
    add(f'{nm} wire end', 'buy', zcyl(c[0], c[1], z0, z0 + NIP['h'], NIP['r'], 16) + zcyl(c[0], c[1], PLATE_MID[1] + 0.5, z0, 0.35, 8),
        COL['steel'], 'cable_end', 'сталь', f'наконечник троса {nm} с концом троса: {what} (ред. 0.17)', mov)
    add(f'{nm} sheath stop', 'buy', zcyl(c[0], c[1], PLATE_MID[0] - FER['h'], PLATE_MID[1], FER['r'], 20) -
        zcyl(c[0], c[1], PLATE_MID[0] - FER['h'] - 1, PLATE_MID[0] + 3, 0.55, 12), COL['steel'], 'sheath_ferrule', 'сталь',
        f'упор оболочки троса {nm}: втулка, запрессованная снизу сквозь среднюю плиту кронштейна спуска (ред. 0.17)')



def wire_up(add, COL, key, c, z_bot, mov, what, nm=None):
    """rev. 0.17: a wire pulling a part up: its nipple under the part's lug (bottom face z_bot), the wire up through the
    lug to a ferrule pressed down into the top plate (the sheath comes from above)"""
    nm = nm or key
    add(f'{nm} wire end', 'buy', zcyl(c[0], c[1], z_bot - NIP['h'], z_bot, NIP['r'], 16) + zcyl(c[0], c[1], z_bot - 0.1, PLATE_TOP[0] - 0.5, 0.35, 8),
        COL['steel'], 'cable_end', 'сталь', f'наконечник троса {nm} под ушком: {what} (ред. 0.17)', mov)
    add(f'{nm} sheath stop', 'buy', zcyl(c[0], c[1], PLATE_TOP[0] - 0.5, PLATE_TOP[0] - 0.5 + FER['h'], FER['r'], 20) -
        zcyl(c[0], c[1], PLATE_TOP[0] - 1.5, PLATE_TOP[0] + FER['h'], 0.55, 12), COL['steel'], 'sheath_ferrule', 'сталь',
        f'упор оболочки троса {nm}: втулка, запрессованная сверху в верхнюю плиту кронштейна спуска (ред. 0.17)')


def mcord_geom(m_ang):
    """M's return cord: the post's hook H, the tangent point's angle on the hub, the wrap (deg), the spring's end S"""
    import escape as E
    x, y = E.ESC
    r = MCORD['r'] - 0.15
    H = np.array([x + MCORD['post'][0], y + MCORD['post'][1]])
    d = H - np.array([x, y])
    th = math.degrees(math.atan2(d[1], d[0]) + math.acos(r / np.linalg.norm(d)))
    T = np.array([x + r * math.cos(math.radians(th)), y + r * math.sin(math.radians(th))])
    turn = m_ang - E.TH_M
    u = (T - H) / np.linalg.norm(T - H)
    S = H + u * (MCORD['spring0'] + r * math.radians(turn))
    return H, th, MCORD['wrap0'] + turn, S, T, r


M_NECK = 0.9


def mcord_post():
    """the post of M's return spring on the bracket's middle plate. rev. 0.18g: one print with the bracket (it stood on
    3 x 3 mm with nothing to hold it), its foot wider"""
    from geo import box, cyl, Manifold
    H = mcord_geom(0.0)[0]
    z = MCORD['z']
    foot = Manifold.batch_hull([box(H[0] - 3.0, H[0] + 3.0, H[1] - 3.0, H[1] + 3.0, PLATE_MID[1] - 0.5, PLATE_MID[1] + 0.2),
                                box(H[0] - 1.5, H[0] + 1.5, H[1] - 1.5, H[1] + 1.5, PLATE_MID[1] + 2.5, PLATE_MID[1] + 3.0)])
    # rev. 0.24: a neck round the post for the spring's loop, which turns on it with M
    return box(H[0] - 1.5, H[0] + 1.5, H[1] - 1.5, H[1] + 1.5, PLATE_MID[1] - 0.5, z + 1.6) + foot - \
        (box(H[0] - 2, H[0] + 2, H[1] - 2, H[1] + 2, z - 0.4, z + 0.4) - cyl((H[0], H[1], z - 1), (H[0], H[1], z + 1), M_NECK, 16))


def mcord_parts(st, m_ang, x, y):
    import escape as E
    H, th, wrap, S, T, r = mcord_geom(m_ang)
    z = MCORD['z']; cr = MCORD['cord_r']
    out = []
    cord = cyl((S[0], S[1], z), (T[0], T[1], z), cr, 8) + E.sec(r - cr, r + cr, th, th + wrap, z - cr, z + cr)
    out.append(('part', 'M return cord', 'buy', cord, (60, 60, 70), 'cord_0_5', 'полиэфир',
                'шнур возврата M 0,5 мм: в канавке ступицы M (закреплён в ней узлом), от неё к пружине (ред. 0.17)', 'escM'))
    import springhooks as HK
    uh = np.array([*(S - H) / np.linalg.norm(S - H), 0.0]); v_ = (-uh[1], uh[0], 0.0)
    out.append(('hooked', 'memory lever M return spring', 'esc', HK.round_pin((H[0], H[1], z), uh, M_NECK, 0.15), (S[0], S[1], z), 2.4, 0.15,
                (HK.pin(M_NECK, v_, 0.15, 2.4, 1.2), HK.cord(v_, 0.15, 2.4)), 'spring_e_2_4x0_2',
                'пружина растяжения 2,4×0,15 мм: петля на шейке стойки средней плиты, петля на шнуре ступицы M; 0,12 Н в нуле '
                '(1,1–1,5 Н·мм)', 'escM', 'escapement bracket', 'M return cord', st))
    return out


# ------------------------------------------------------------------ the back-a-letter key's switch (machine frame)
BSW_TH = 6.0                                       # deg: the switch rocker's turn


def bsw_theta():
    return math.radians(BSW_TH)


def bsw_carve():
    """what the key's tail pin (r 1.2) sweeps in the rocker's frame (switched pose): over the first F_SW of the key's
    travel the rocker turns with the pin (fast at first, easing into the dwell), then stands while the pin goes on up
    along the straight face the sweep leaves. Taken out of the rocker's block, it leaves the face the pin drives"""
    import escape as E
    from shapely.geometry import Point as _Pt
    from shapely.ops import unary_union as _uu
    xp = E.ROCK['xpin']['back']; xa, za = BSW['xa'], BSW['za']; th = bsw_theta()
    disks = []
    for i in range(61):
        f = i / 60.0
        z = E.tail_pin_centre('back', f)[1]
        a = th * (1.0 - math.sin(0.5 * math.pi * min(1.0, f / F_SW)))
        d = np.array([xp - xa, z - za]); c, s_ = math.cos(a), math.sin(a)
        q = (xa + d[0] * c + d[1] * s_, za - d[0] * s_ + d[1] * c)
        disks.append(_Pt(*q).buffer(1.25, 24))
        if f < F_SW:
            for j in range(1, 6):                          # finer over the switching
                f2 = f + j / 60.0 / 6.0
                z = E.tail_pin_centre('back', f2)[1]
                a = th * (1.0 - math.sin(0.5 * math.pi * min(1.0, f2 / F_SW)))
                d = np.array([xp - xa, z - za]); c, s_ = math.cos(a), math.sin(a)
                disks.append(_Pt(xa + d[0] * c + d[1] * s_, za - d[0] * s_ + d[1] * c).buffer(1.25, 24))
    return _uu(disks).convex_hull if False else _uu(disks)


def bsw_parts(st, Part, COL):
    import escape as E
    th = bsw_theta()
    xa, za = BSW['xa'], BSW['za']; y0, y1 = BSW['y']; f0, f1 = BSW['face']
    z1 = E.tail_pin_centre('back', F_SW)[1]
    arms = [(nm, t / math.sin(th)) for nm, t in BSW['wires']]
    out = []
    from shapely.geometry import Polygon as _Pg
    pg = _Pg([(f0, BSW['bot']), (f1, BSW['bot']), (f1, BSW['top']), (f0, BSW['top'])]).difference(bsw_carve())
    if pg.geom_type != 'Polygon':
        pg = max(pg.geoms, key=lambda g: g.area)
    rk = geo.shapely_to_cs(pg).extrude(y1 - y0).translate((0, 0, -y1)).rotate((90, 0, 0))      # (x, z2d, -y) -> (x, y, z)
    rk = rk - cyl((xa, y0 - 1, za), (xa, y1 + 1, za), 1.05, 12)
    for nm, r in arms:
        rk = rk - cyl((f0 - 1, (y0 + y1) / 2, za - r), (f1 + 1, (y0 + y1) / 2, za - r), 0.6, 12)
    a = -math.degrees(th) * (1.0 - math.sin(0.5 * math.pi * back_sw(st)))   # rest: turned back by th (its top to the pin's side)
    import escape as E_
    out.append(Part('back switch rocker', 'esc', 'print', E_.roty(rk, a, xa, za), COL['esc'], 'back_switch_rocker', 'PETG',
                    note='качалка включателей «назад на литеру»: палец хвоста клавиши поднимается по её скосу (первые 10 % хода) и '
                         'дальше скользит по прямой грани, которая держит её повёрнутой; нижние плечи тянут тросы Ab и Rb (ред. 0.17)',
                    mov='bsw'))
    out.append(Part('back switch axle', 'esc', 'buy', cyl((xa, y0, za), (xa, BSW['wall'] + 3.0, za), 1.0, 12), COL['steel'], 'rod2x12',
                    'сталь', 'ось качалки включателей «назад на литеру»: запрессована в стенку качалок (ред. 0.17)'))
    b0, b1 = BSW['block']; yc = (y0 + y1) / 2
    zs = [za - r for _, r in arms]
    blk = box(b0, b1, y0, BSW['wall'], min(zs) - 2.5, max(zs) + 2.5)
    for nm, r in arms:
        zw = za - r
        blk = blk - cyl((b0 - 1, yc, zw), (b1 + 1, yc, zw), 0.6, 12)
        q = np.array([f0, zw]); d = q - np.array([xa, za]); aa = math.radians(a)
        qx = xa + d[0] * math.cos(aa) + d[1] * math.sin(aa); qz = za - d[0] * math.sin(aa) + d[1] * math.cos(aa)
        qx -= 0.25                                         # the nipple clear of the arm's face (tilted at rest)
        end = cyl((qx - NIP['h'], yc, qz), (qx, yc, qz), NIP['r'], 16) + cyl((qx, yc, qz), (b0 - 0.5, yc, zw), 0.35, 8)
        out.append(Part(f'{nm} wire anchor', 'esc', 'buy', end, COL['steel'], 'cable_end', 'сталь',
                        note=f'наконечник троса {nm} за нижним плечом качалки включателей (ред. 0.17)', mov='bsw'))
        fe = cyl((b0 - 0.5, yc, zw), (b0 - 0.5 + FER['h'], yc, zw), FER['r'], 20) - cyl((b0 - 1.5, yc, zw), (b0 + FER['h'], yc, zw), 0.55, 12)
        out.append(Part(f'{nm} key sheath stop', 'esc', 'buy', fe, COL['steel'], 'sheath_ferrule', 'сталь',
                        note=f'упор оболочки троса {nm} в колодке у качалки включателей (ред. 0.17)'))
    out.append(Part('back switch block', 'esc', 'print', blk, (110, 112, 120), 'back_switch_block', 'PETG',
                    note='колодка упоров оболочек Ab и Rb на стенке качалок (ред. 0.17)'))
    return out

# ------------------------------------------------------------------ the cams on the cycle shaft and their followers
# Three cams side by side on the cycle shaft (x 12, 22, 32), each with a rocker on one axle along X behind them
# (y 14, z 35.75): the roller arm (11 mm) on the cam, the output arm down; the wires run back (+Y) from the output
# arm's end through ferrules in a block on the rockers' bracket. A wire is pulled when its end goes forward (-Y): the
# cam lifts the roller, the output arm swings forward. The switch's springs pull the wire back and keep the roller on
# its cam.
CAMS = [dict(kind='escG', x=12.0, wires=(('G', 4.6), ('A', round(SLEEVE['lift'] + SLEEVE['gap'], 2)))),
        dict(kind='escD', x=23.0, wires=(('D', 3.4),)),
        dict(kind='escR', x=34.0, wires=(('R', SECTOR['lift']),))]
CAM_LIFT = 4.5
FOL = dict(arm=11.0, cheeks=(7.0, 42.0), block=(26.0, 29.0), wire_y0=14.0)


def follower_angle(kind, a):
    """the rocker's turn (deg, + = roller up) at cycle angle a: the roller's centre on the cam's pitch curve
    r = 9 + 2 + lift (the cam turned by a), as parts.read_rocker_angle"""
    import parts as PT
    yC, zC = PT.CYC
    py, pz = fol_pivot()
    zr0 = zC + 9.0 + 2.0 + CAM_LIFT * 0.5
    a0 = math.asin((zr0 - pz) / FOL['arm'])
    def f(d):
        t = a0 + math.radians(d)
        cy, cz = py - FOL['arm'] * math.cos(t), pz + FOL['arm'] * math.sin(t)
        ag = math.degrees(math.atan2(cz - zC, cy - yC))
        rp = 9.0 + 2.0 + CAM_LIFT * PT.cam_lift(kind, (a + 90.0 - ag) % 360.0)
        return math.hypot(cy - yC, cz - zC) - rp
    lo, hi = -25.0, 25.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if f(lo) * f(mid) <= 0:
            hi = mid
        else:
            lo = mid
    d0 = 0.5 * (lo + hi)
    # rev. 0.18: the polar pitch curve is exact only where the lift does not change within the roller's reach; by a flank
    # the roller (2 mm) went 0.1 mm into the cam (escG, escD at 255..262 deg). The roller is put tangent to the cam itself
    from shapely.geometry import Point
    cam = _cam_shape(kind, a)
    def g(d):
        t = a0 + math.radians(d)
        return cam.distance(Point(py - FOL['arm'] * math.cos(t), pz + FOL['arm'] * math.sin(t))) - 2.0
    if g(d0) >= 0.0:
        return d0
    lo, hi = d0, d0 + 6.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if g(mid) < 0.005:
            lo = mid
        else:
            hi = mid
    return hi


_CAMSHAPE = {}


def _cam_shape(kind, a):
    """the cam's section (y, z) turned by the cycle angle a, as parts.cam_mesh draws it"""
    import parts as PT
    from shapely.geometry import Polygon
    from shapely import affinity
    if kind not in _CAMSHAPE:                    # the mesh's own section (unturned), its centre moved to the origin
        import numpy as np
        m = PT.cam_mesh(kind, 0.0, lift=CAM_LIFT).transform(np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0]], float))
        yC0, zC0 = PT.CYC
        polys = [Polygon(np.asarray(q) - (yC0, zC0)) for q in m.slice(0.0).to_polygons()]
        _CAMSHAPE[kind] = max(polys, key=lambda q: q.area)
    yC, zC = PT.CYC
    return affinity.translate(affinity.rotate(_CAMSHAPE[kind], a, origin=(0, 0)), yC, zC)


def fol_pivot():
    import parts as PT
    yC, zC = PT.CYC
    return yC + FOL['arm'], zC + 9.0 + 2.0 + CAM_LIFT * 0.5


def wire_arm(travel):
    """the output arm's length for a wire travel from rest to the cam's full lift"""
    a1, a0 = math.radians(follower_angle_full()), math.radians(follower_angle_rest())
    return travel / (math.sin(a1) - math.sin(a0))


def follower_angle_rest():
    return follower_angle('escG', 0.0)


_FULL = []


def follower_angle_full():
    if not _FULL:
        import parts as PT
        _FULL.append(max(follower_angle('escG', a) for a in (200.0, 250.0, 300.0)))
    return _FULL[0]


def cycle_kind_angle(kind, st):
    """the rocker's turn in state st: from its cam at st.cycle, or from the state's flags where the state is set
    without a cycle angle (the model's escapement checks)"""
    if st.cycle:
        return follower_angle(kind, st.cycle)
    flag = {'escG': 1.0 if st.u_in else 0.0, 'escD': st.dog_out, 'escR': st.m_reset}[kind]
    a0 = follower_angle_rest()
    return a0 + (follower_angle_full() - a0) * flag


def cam_parts(st, Part, COL):
    import parts as PT
    from geo import rotx
    yC, zC = PT.CYC
    py, pz = fol_pivot()
    out = []
    zlo = 8.0
    for c in CAMS:
        x = c['x']
        cm = rotx(PT.cam_mesh(c['kind'], x, lift=CAM_LIFT), st.cycle, yC, zC)
        out.append(Part(f'cam {c["kind"]}', 'drive', 'print', cm, (200, 120, 60), f'cam_{c["kind"]}', 'PETG', mov='cycle',
                        note='кулачок включателя спуска на цикловом валу (ред. 0.17)'))
        x0 = x + 3.5
        zr0 = zC + 9.0 + 2.0 + CAM_LIFT * 0.5
        a0 = math.asin((zr0 - pz) / FOL['arm'])
        ry, rz = py - FOL['arm'] * math.cos(a0), pz + FOL['arm'] * math.sin(a0)
        Ls = [wire_arm(t) for _, t in c['wires']]
        L = max(Ls) + 2.0
        rk = cyl((x0, py, pz), (x0 + 3.0, py, pz), 3.0, 16) + cyl((x0, py, pz), (x0 + 3.0, ry, rz), 1.5, 12) + \
            box(x0, x0 + 3.0, py - 1.5, py + 1.5, pz - L, pz) + cyl((x - 2.5, ry, rz), (x0 + 3.0, ry, rz), 0.8, 12) + \
            cyl((x - 2.5, ry, rz), (x + 2.5, ry, rz), 2.0, 16)
        rk = rk - cyl((x0 - 1, py, pz), (x0 + 4, py, pz), 1.05, 12)
        for L_ in Ls:
            rk = rk - cyl((x0 - 1, py, pz - L_), (x0 + 4, py, pz - L_), 0.6, 12)
        phi = cycle_kind_angle(c['kind'], st)
        out.append(Part(f'{c["kind"]} follower', 'drive', 'print', rotx(rk, -phi, py, pz), (200, 120, 60), 'esc_follower', 'PETG',
                        note=f'коромысло кулачка {c["kind"]}: ролик 11 мм на кулачке, нижнее плечо тянет трос(ы) '
                             + ', '.join(n for n, _ in c['wires']) + ' (ред. 0.17)', mov=f'fol{c["kind"]}'))
        for (nm, t), L_ in zip(c['wires'], Ls):
            th = math.radians(-phi)                               # the hole's centre on the arm, turned with it
            hy = py + L_ * math.sin(th); hz = pz - L_ * math.cos(th)
            xw = x0 + 1.5
            end = cyl((xw, hy - 1.0, hz), (xw, hy + 1.0, hz), 0.6, 12).translate((0, 0, 0)) + \
                cyl((xw, hy + 1.0, hz), (xw, FOL['block'][0] - 0.3, pz - L_), 0.35, 8)
            out.append(Part(f'{nm} wire anchor', 'drive', 'buy', end, COL['steel'], 'cable_end', 'сталь',
                            note=f'наконечник троса {nm} в плече коромысла кулачка (ред. 0.17)', mov=f'fol{c["kind"]}'))
            fe = cyl((xw, FOL['block'][0] - 0.5, pz - L_), (xw, FOL['block'][1] + 4.0, pz - L_), FER['r'], 20) - \
                cyl((xw, FOL['block'][0] - 1.0, pz - L_), (xw, FOL['block'][1] + 5.0, pz - L_), 0.55, 12)
            out.append(Part(f'{nm} cam sheath stop', 'drive', 'buy', fe, COL['steel'], 'sheath_ferrule', 'сталь',
                            note=f'упор оболочки троса {nm} у кулачка: втулка в колодке стойки коромысел (ред. 0.17)'))
    # the bracket: two cheeks on the base plate with the axle, a block for the ferrules behind the rockers
    c0, c1 = FOL['cheeks']
    br = box(c0 - 3.0, c0, py - 4.0, FOL['block'][1], 0.0, pz + 4.0) + box(c1, c1 + 3.0, py - 4.0, FOL['block'][1], 0.0, pz + 4.0)
    zs = [pz - wire_arm(t) for c in CAMS for _, t in c['wires']]
    br = br + box(c0 - 3.0, c1 + 3.0, FOL['block'][0], FOL['block'][1], 0.0, max(zs) + 4.0)
    br = br - cyl((c0 - 4.0, py, pz), (c1 + 4.0, py, pz), 1.05, 12)
    out.append(Part('esc follower bracket', 'drive', 'print', br, (110, 112, 120), 'esc_follower_bracket', 'PETG',
                    note='стойка коромысел кулачков спуска на основании: щёки с осью и колодка упоров оболочек (ред. 0.17)'))
    # rev. 0.26: tubes on the axle between the cheeks and the rockers: they slid along it, off their cams
    xs_ = [c0] + [v for c in CAMS for v in (c['x'] + 2.0, c['x'] + 6.5)] + [c1]          # (the arm's root bulges 1.5 mm out of the hub)
    for i_, (a_, b_) in enumerate(zip(xs_[::2], xs_[1::2])):
        if b_ - a_ > 0.6:
            out.append(Part(f'esc follower spacer {i_}', 'drive', 'buy', cyl((a_ + 0.1, py, pz), (b_ - 0.1, py, pz), 2.0, 16) - cyl((a_ - 1, py, pz), (b_ + 1, py, pz), 1.05, 12),
                            COL['steel'], f'tube4x2_1x{b_ - a_ - 0.2:.1f}'.replace('.', '_'), 'сталь', 'дистанционная трубка на оси коромысел спуска (ред. 0.26)'))
    out.append(Part('esc follower axle', 'drive', 'buy', cyl((c0 - 2.5, py, pz), (c1 + 2.5, py, pz), 1.0, 12), COL['steel'], 'rod2x40',
                    'сталь', 'ось коромысел кулачков спуска (ред. 0.17)'))
    return out
