"""rev. 0.10: the code is read from the shuttle.

Every shuttle position carries a code comb on the inner face of the ring. For each of its eight cells (rows) the comb
has three tabs -- W, B and C -- whose faces stand at r = READ_R0 + READ_C0 + READ_K v from the shuttle axis
(v = w - 4, b, c). The reading head hangs from a post on the U-frame into the ring, in front of the shaft; once the
shuttle is fixed, its three feelers go out along the strike ray until each meets its tab. Every feeler pulls the inner
wire of a Bowden cable: W pulls the W frame down (the escapement stop and sector W follow it as before; a latch holds
the frame till the feed), B and C pull two short slides under the followers of sectors B and C. The B and C gauge
frames are gone; the code plates keep only R (reset and cycle trip), O and N, and the spaces their W.
A font is then the eleven type blocks and the eleven combs; nothing under the keys depends on it."""
import math
import numpy as np
import params as P
import data as D
import geo
import typeblocks as TB
from geo import box, cyl, zcyl, rotz, union
from manifold3d import Manifold

# ---------------------------------------------------------------------------------------------- geometry
Z_READ = P.BLOCK_TOP - (P.HOME_ROW + 0.5) * P.RH      # centre of the printed row at the line (= ZP - 0.04)
CH = P.READ_CH
FEELER = (1.6, 1.6)            # steel strip, width (x) and height (z); rev. 0.15: 1.6 high (was 2.0), four in the head
FEELER_L = 22.0
HEAD_Y = (13.0, 34.5)          # head block, radii along the strike ray (inside the tab tips at 36.5)
HEAD_X = 3.4
HEAD_Z = (Z_READ - 6.0, Z_READ + 6.5)
STEM_XY = (21.0, P.AXIS_Y + 22.0)                     # vertical stem inside the ring, right of the strike ray (rev. 0.16f: 21, was 12 -- the feelers' springs)
STEM_R = 3.5
ARM_Z = (325.0, 331.0)                                # over the ring top at the highest lift (321.7)
POST_X = (72.0, 78.0)
POST_Y = (STEM_XY[1] - 3.5, STEM_XY[1] + 3.5)


def code_v(item):
    """(vW, vB, vC, vH) of the item in a cell, or None for an empty cell. rev. 0.15: vH -- the steps by which the sheet
    goes down for a tehta over this letter (heights.py). rev. 0.16: a dead mark's cell has its four tabs too, W, B and C
    at zero (the memory only takes the larger, so a dead mark's cycle reads and changes nothing there) and H at zero --
    or, for a nasal bar, at k_bar: the bar's own cycle puts k_bar into sector H for the tehta that follows. So k_bar
    is on the shuttle, not on a screw, and the font set carries all its numbers."""
    if item is None:
        return None
    it = D.ITEMS[item]
    TB.heights()
    if it['kind'] not in D.ADV:
        return (0, 0, 0, D.K_BAR if TB.is_bar(item) else 0)
    return (it['w'] - P.W_OFFSET, it['b'], it['c'], it.get('h', 0))


def face_r(v):
    return P.READ_R0 + P.READ_C0 + P.READ_K * v


def cells(m):
    """[(row index 0..7, (vW, vB, vC, vH))] for position m (rev. 0.16: every filled cell, dead marks too, carries tabs)."""
    rows = D.shuttle_layout()
    out = []
    for r in range(P.NROWS):
        v = code_v(rows[r][m])
        if v is not None:
            out.append((r, v))
    return out


def row_zc(r):
    return P.BLOCK_TOP - (r + 0.5) * P.RH


PIN_Z = (P.BLOCK_TOP + 0.6, P.BLOCK_BOT - 1.0)   # comb pins: in the solid band over the top window and under the bottom
PIN_ROWS = (0, 1)              # (index into PIN_Z)
PIN_R = 1.0


def comb_print_frame(m):
    """Comb of position m in the print frame (its cells on the +Y ray), lift 0."""
    r_in = P.RING_R0 - P.COMB_T
    half_sp = math.degrees(P.COMB_W / 2 / P.RING_R0)
    z0, z1 = P.BLOCK_BOT - 2.3, P.BLOCK_TOP + 1.8
    spine = geo.sector_xy(0, P.AXIS_Y, r_in, P.RING_R0 - 0.05, -half_sp, half_sp, z0, z1)
    tabs = []
    for r, v in cells(m):
        for ch, vv in zip(CH, v):
            rf = face_r(vv)
            ha = math.degrees(P.TAB_W / 2 / rf)
            zc = row_zc(r) + P.READ_DZ[ch]
            tabs.append(geo.sector_xy(0, P.AXIS_Y, rf, r_in + 0.3, -ha, ha, zc - P.TAB_H / 2, zc + P.TAB_H / 2, n=8))
    # pin bosses (the pins go radially into the ring band between two windows)
    for k in PIN_ROWS:
        zp = PIN_Z[k]
        tabs.append(geo.sector_xy(0, P.AXIS_Y, r_in - 1.2, r_in + 0.3, -half_sp, half_sp, zp - 1.1, zp + 1.1))
    m_ = spine + union(tabs) if tabs else spine
    for k in PIN_ROWS:
        zp = PIN_Z[k]
        m_ = m_ - cyl((0, P.AXIS_Y + r_in - 1.5, zp), (0, P.AXIS_Y + P.RING_R0 + 0.1, zp), PIN_R + 0.03, 12)
    return m_


def comb_home(m):
    return rotz(comb_print_frame(m), TB.home_angle(m), 0, P.AXIS_Y)


def pin_home(m, k):
    zp = PIN_Z[k]
    r_in = P.RING_R0 - P.COMB_T
    p = cyl((0, P.AXIS_Y + r_in - 1.2, zp), (0, P.AXIS_Y + P.RING_R0 + 3.0, zp), PIN_R, 12)
    return rotz(p, TB.home_angle(m), 0, P.AXIS_Y)


def ring_pin_holes():
    return union([pin_home(m, k) for m in range(P.NPOS) for k in PIN_ROWS])


def comb_print_bed(m):
    """Laid on its edge: the tabs' radial faces lie in the bed plane (in-plane accuracy of the printer)."""
    c = comb_print_frame(m).rotate((0, 90, 0))
    b = c.bounding_box()
    return c.translate((-b[0], -b[1], -b[2]))


def comb_notches(m):
    """The notches that tell the comb of position m from the other ten (no number fits on a comb): m + 1 of them, as the
    keyboard's columns are counted from the left, in fives from the upper pin down, across the edge that is printed
    uppermost. A mark of partnum.py in the coordinates of comb_print_bed; between the pin bosses that edge is the bare
    spine, 1.5 mm from the tabs."""
    a = P.COMB_W / 2 / P.RING_R0
    u = np.array([-math.sin(a), math.cos(a), 0.0]); n = np.array([-math.cos(a), -math.sin(a), 0.0]); z = np.array([0.0, 0.0, 1.0])
    import partnum
    text, w, d = '|' * (m + 1), 1.0, 0.8
    half = (partnum.outline([text], 2.6, w).bounds[2])
    o = np.array([0.0, P.AXIS_Y, 0.0]) + u * (P.RING_R0 - 0.05 - P.COMB_T / 2) + z * (PIN_Z[0] - 1.1 - 2.0 - half)
    b = comb_print_frame(m).rotate((0, 90, 0)).bounding_box()
    R = np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0]])              # rotate((0, 90, 0)), as comb_print_bed
    return dict(t=[text], h=2.6, s=w, d=d, A=np.c_[R @ np.c_[-z, -u, n], R @ o - np.array(b[:3])])


# ---------------------------------------------------------------------------------------------- the head
# rev. 0.16f (springs): each feeler is pushed out by two compression springs, one either side of it, on guide rods
# along the strike ray, pressing a cross-piece (yoke) on the feeler's tail: the push is on the feeler's line and it
# does not cant in its slots. Room: at the highest lift the shuttle's hub (R 12 round the shaft) and the guide rod's
# boss (R 26..38 behind, as the shuttle turns) come up to z 234.8, into the head's band; the springs lie at x +-15.5,
# outside the hub, from 14 mm behind the axis (inside the boss's reach) to the yokes. The head is a roof (with a
# hole for the shaft, which rises through it) carrying the front block with the slots, the back stops and the front
# hangers of the rods; the stem moves out to x 21 (the right springs run where it stood). Their force: P.read_f
# (READ_F_SPRING on the average over the stroke, READ_F_RATIO times more at rest than at its end).
SPR_X = 15.5                   # guide rods and springs, either side of the feeler
YOKE_X = 16.7
SPR_RODS_R = 0.5
STOP_Y = P.AXIS_Y - 14.0       # the back stops' front face
SPR_SPEC = {'W': (0.18, 104), 'B': (0.16, 95), 'C': (0.17, 107), 'H': (0.17, 102)}   # wire, active coils (mean dia. 1.9); solid <= 23.2 mm
# (rev. 0.16g: lighter W, B, C -- params.READ_F_SPRING; the rate goes as d^4 / n, the lengths and so READ_F_RATIO stay)


def yoke_y(t):
    """the yoke's back face, t mm out"""
    return P.AXIS_Y + P.READ_R0 - FEELER_L + t


def back_stop_y():
    return STOP_Y


def front_hanger_y():
    return yoke_y(P.READ_TRAVEL) + 2.0 + 0.3


def feeler_mesh(ch, t):
    """Feeler ch with its tip t mm beyond rest (rest tip at READ_R0 on the strike ray)."""
    zc = Z_READ + P.READ_DZ[ch]
    y1 = P.AXIS_Y + P.READ_R0 + t
    w, h = FEELER
    m = box(-w / 2, w / 2, y1 - FEELER_L, y1, zc - h / 2, zc + h / 2)
    # tail lug: the retract bar hooks it, the wire of the channel is clamped in it
    m = m + box(-2.2, w / 2, y1 - FEELER_L, y1 - FEELER_L + 2.0, zc - h / 2, zc + h / 2 + 0.7)   # rev. 0.15: +0.7 (W's lug met the roof)
    # rev. 0.16f: the yoke for the springs, on the guide rods
    yk = box(-YOKE_X, YOKE_X, y1 - FEELER_L, y1 - FEELER_L + 2.0, zc - h / 2, zc + h / 2)
    for sx in (-1, 1):
        yk = yk - cyl((sx * SPR_X, y1 - FEELER_L - 1, zc), (sx * SPR_X, y1 - FEELER_L + 3, zc), SPR_RODS_R + 0.1, 12)
    import readcords as RC                               # rev. 0.17a: the hole for the cord (a stopper knot in front)
    yk = yk - cyl((RC.XK[ch], y1 - FEELER_L - 1, zc), (RC.XK[ch], y1 - FEELER_L + 3, zc), 0.35, 10)
    return m + yk


def head_mesh():
    y0, y1 = P.AXIS_Y + HEAD_Y[0], P.AXIS_Y + HEAD_Y[1]
    yf = front_hanger_y()
    z0, z1 = HEAD_Z[0], HEAD_Z[1] + 1.4                     # rev. 0.16f: the roof 1.4 mm higher (over the yokes)
    zr = z1 - 1.6                                           # the roof's underside
    hb = box(-HEAD_X, HEAD_X, yf, y1, z0, z1)                                   # front block
    hb = hb + box(-YOKE_X, YOKE_X, STOP_Y - 2.5, yf + 1.0, zr, z1)              # roof
    hb = hb + box(0.0, STEM_XY[0] + 2.0, STEM_XY[1] - 3.0, STEM_XY[1] + 3.0, zr, z1)   # bridge to the stem
    for sx in (-1, 1):
        lo, hi = sorted((sx * (SPR_X - 1.2), sx * YOKE_X))
        hb = hb + box(lo, hi, yf, yf + 1.0, z0, z1)                              # front hanger of the rods
        # (the back stops are pieces of their own, screwed under the roof: the feelers, yokes and all, go in from behind)
    hb = hb - zcyl(0.0, P.AXIS_Y, zr - 1, z1 + 1, 5.0, 32)                     # the shaft rises through the roof
    # slots for the feelers (0.1 mm clearance), the rods' holes, the retract bar's lane and its slot in the roof
    w, h = FEELER
    for ch in CH:
        zc = Z_READ + P.READ_DZ[ch]
        hb = hb - box(-w / 2 - 0.1, w / 2 + 0.1, y0 - 1, y1 + 1, zc - h / 2 - 0.1, zc + h / 2 + 0.1)
        for sx in (-1, 1):
            hb = hb - cyl((sx * SPR_X, STOP_Y - 3.0, zc), (sx * SPR_X, yf + 1.5, zc), SPR_RODS_R - 0.02, 12)
    hb = hb - box(-HEAD_X + 1.1, -1.1, y0 - 1.0, y0 + 18.5, z0 + 1.0, z1 + 1.0)   # retract bar lane (through the roof; 0.1 mm each side)
    import readcords as RC                                  # rev. 0.17a: the cords' holes and the R pulley's ear
    return hb - RC.roof_cuts() + RC.ear_mesh()


def back_stop_mesh(sx):
    """rev. 0.16f: the back stop of the rods on side sx, under the roof (screwed up into it); with it in the head the
    feelers would be captive between their slots and it (the yokes are wider than the slots)."""
    z0, zr = HEAD_Z[0], HEAD_Z[1] + 1.4 - 1.6
    lo, hi = sorted((sx * (SPR_X - 1.2), sx * YOKE_X))
    m = box(lo, hi, STOP_Y - 2.5, STOP_Y, z0, zr)
    for ch in CH:
        zc = Z_READ + P.READ_DZ[ch]
        m = m - cyl((sx * SPR_X, STOP_Y - 3.0, zc), (sx * SPR_X, STOP_Y + 0.5, zc), SPR_RODS_R - 0.02, 12)
    return m


def spring_rod(ch, sx):
    zc = Z_READ + P.READ_DZ[ch]
    return cyl((sx * SPR_X, back_stop_y() - 2.5, zc), (sx * SPR_X, front_hanger_y() + 1.0, zc), SPR_RODS_R, 12)


def retract_bar_mesh(t):
    """The bar that pulls all three feelers back by their tail lugs. At home it holds the lugs; while the feelers read,
    the cam lets it go out by the full stroke, so no feeler is held by it (t = bar travel)."""
    yl = P.AXIS_Y + P.READ_R0 - FEELER_L + 2.0          # front face of the lugs at rest
    # rev. 0.16f: its top rides in the slot through the head's roof (the head's middle is open now: the yokes run there)
    import readcords as RC                              # rev. 0.17a: 1 mm higher, its cord over the roof
    return box(-HEAD_X + 1.2, -1.2, yl, yl + 1.5, HEAD_Z[0] + 1.3, RC.bar_top()).translate((0, t, 0))


# rev. 0.16: the arm sits on the post's cap on a pin (along Z, at the post's axis) and a dowel, and a knurled nut holds
# it down. For a change of the font ring the nut comes off, the arm goes up 15 mm (off the dowel; the head's lowest
# feeler clears the ring's top and the shaft's) and turns 90 deg about the pin toward the typist; the head leaves the
# ring. Back: turn, down onto the dowel, the nut. The wires take the turn in a loop of slack inside the post.
PIVOT = ((POST_X[0] + POST_X[1]) / 2, STEM_XY[1])       # the arm's pin
ARM_DOWEL = (POST_X[0] - 4.5, STEM_XY[1])
# rev. 0.18h: the pin ended 4 mm under the lifted arm: there was nothing to turn it about, and nothing to leave it on
# (both hands are wanted for the ring); the nut, 4 mm high, stood between the walls of the cords' frame (0.17a), out of
# the fingers' reach. Now the pin is longer (the arm, SWING_OVER up, is still 4.5 mm deep on it), a rest stands on an
# ear of the post's cap beside the arm: turned, the arm comes down 1.5 mm onto it, a notch in its underside over the
# rest's tip, and stays there by itself; the nut is a hexagon spacer M4 x 30, its top 12 mm over the frame
SWING_UP, SWING_DEG = 15.0, 90.0
SWING_OVER = 16.5
CAP_Z = (ARM_Z[0] - 4.0, ARM_Z[0])
ARM_PIN_Z = (316.0, 346.0)
ARM_NUT_H, ARM_NUT_R = 30.0, 3.5 / math.cos(math.pi / 6)
ARM_REST = (PIVOT[0] + 6.9, PIVOT[1] - 2.6)               # the rest pin; under the turned arm, beside the arm at work
ARM_REST_NOTCH = 1.0
ARM_REST_Z = (313.0, ARM_Z[0] + SWING_UP + ARM_REST_NOTCH)


def swing_at(f):
    """how far up (mm) and round (deg) the arm is at f of the change pose"""
    up = SWING_OVER * min(1.0, 4.0 * f) - (SWING_OVER - SWING_UP) * max(0.0, (f - 0.95) / 0.05)
    return up, SWING_DEG * min(1.0, max(0.0, (f - 0.25) / 0.70))


def swing_tf(m, f):
    """The arm, stem and head at f of the change pose (0 at work; up first, then the turn, then down on the rest)."""
    up, a = swing_at(f)
    m = m.translate((0, 0, up))
    return rotz(m, a, *PIVOT) if a else m


def stem_mesh():
    x, y = STEM_XY
    s = geo.tube(x, y, HEAD_Z[1] - 3.0, ARM_Z[1], STEM_R, STEM_R - 1.0)
    arm = box(x - 3.0, PIVOT[0], y - 3.0, y + 3.0, *ARM_Z) + zcyl(*PIVOT, *ARM_Z, 5.0, 24)
    import readcords as RC                                # rev. 0.17a: wider at the cords' stops
    arm = arm + RC.arm_add() - RC.arm_cuts()
    arm = arm - zcyl(*PIVOT, ARM_Z[0] - 1, ARM_Z[1] + 1, 2.05, 16) - zcyl(*ARM_DOWEL, ARM_Z[0] - 1, ARM_Z[0] + 4.0, 1.55, 12)
    # rev. 0.18h: the notch that sits on the rest's tip when the arm is turned (ARM_REST turned back by SWING_DEG = 90)
    rx, ry = ARM_REST[0] - PIVOT[0], ARM_REST[1] - PIVOT[1]
    nx, ny = PIVOT[0] + ry, PIVOT[1] - rx
    arm = arm - box(nx - 1.6, nx + 1.6, ny - 3.0, ny + 1.6, ARM_Z[0] - 1.0, ARM_Z[0] + ARM_REST_NOTCH)
    return s + arm


def post_mesh():
    z0 = P.UF_Z + P.UF_T
    p = box(*POST_X, *POST_Y, z0, CAP_Z[0])
    p = p - box(POST_X[0] + 1.5, POST_X[1] - 1.5, POST_Y[0] + 1.5, POST_Y[1] - 1.5, z0 + 8.0, ARM_PIN_Z[0] - 3.0)   # hollow; solid round the arm's pin (rev. 0.18h)
    p = p - box(POST_X[0] - 1.0, POST_X[0] + 2.0, POST_Y[0] + 1.5, POST_Y[1] - 1.5, z0 + 8.0, z0 + 20.0)       # their window at the foot
    # rev. 0.16: the cap: the arm's pin and dowel; the wires leave the post through a window under it, with slack
    cap = box(ARM_DOWEL[0] - 3.0, POST_X[1], POST_Y[0], POST_Y[1], *CAP_Z)
    cap = cap - zcyl(*ARM_DOWEL, CAP_Z[0] - 1, CAP_Z[1] + 1, 1.48, 12)
    # rev. 0.18h: the ear of the rest, a wedge down to the post's side (printed standing, without supports); the wires'
    # window under the cap is gone (the housings go down outside since 0.17a)
    x1, ya, yb = ARM_REST[0] + 3.0, ARM_REST[1] - 3.0, ARM_REST[1] + 3.0
    zl = ARM_REST_Z[0] - 1.0
    ear = box(POST_X[1] - 1.0, x1, ya, yb, zl, CAP_Z[1]) + \
        Manifold.hull_points([(x, y, z) for y in (ya, yb) for x, z in ((POST_X[1] - 1.0, zl), (x1, zl), (POST_X[1] - 1.0, zl - (x1 - POST_X[1])))])
    cap = cap + ear
    foot = box(POST_X[0] - 8.0, POST_X[1] + 8.0, POST_Y[0] - 6.0, POST_Y[1] + 6.0, z0, z0 + 4.0)
    return p + cap + foot - zcyl(*PIVOT, ARM_PIN_Z[0], CAP_Z[1] + 1, 1.98, 16) - zcyl(*ARM_REST, ARM_REST_Z[0], CAP_Z[1] + 1, 1.48, 12)


def travels(st):
    """Feeler travels (mm from rest) in a state; st.feel holds them (0 at rest)."""
    return {ch: st.feel.get(ch, 0.0) for ch in CH}


def reader_parts(st, Part, COL):
    """The combs ride the shuttle; the head, stem, arm and post ride the U-frame."""
    parts = []
    th = st.th(); dx = -st.slide(); lz = st.lift()
    TS = lambda m: rotz(m, th, 0, P.AXIS_Y).translate((dx, 0, lz))
    TU = lambda m: m.translate((dx, 0, 0))
    sw = getattr(st, 'head_swing', 0.0)
    TH = (lambda m: TU(swing_tf(m, sw))) if sw else TU          # rev. 0.16: the head swung out for a change of the ring
    for m in range(P.NPOS):
        parts.append(Part(f'code comb {m}', 'shuttle', 'print', TS(_cached(f'comb{m}', lambda m=m: comb_home(m))), (200, 120, 160),
                          f'code_comb_{m:02d}', 'PETG', note='кодовая гребёнка позиции: 8 клеток по четыре зубца W, B, C, H; печатается на ребре',
                          mov='shuttle', printable=lambda m=m: comb_print_bed(m)))
        for k in PIN_ROWS:
            parts.append(Part(f'comb pin {m} {k}', 'shuttle', 'buy', TS(_cached(f'cpin{m}{k}', lambda m=m, k=k: pin_home(m, k))), COL['steel'],
                              'pin2x5', 'сталь', 'штифт 2×5,8 мм (гребёнка на кольце)', mov='shuttle'))
    parts.append(Part('reading head', 'reader', 'print', TH(_cached('head', head_mesh)), (120, 140, 190), 'read_head', 'PETG',
                      note='головка чтения: четыре паза щупов, пружины, тяга отвода; в крыше — отверстия тросов и ушко ролика тяги (ред. 0.17a)', mov='uframe'))
    for sx in (-1, 1):       # rev. 0.16f
        parts.append(Part(f'reading head back stop {sx:+d}', 'reader', 'print', TH(_cached(f'bstop{sx}', lambda sx=sx: back_stop_mesh(sx))),
                          (120, 140, 190), 'read_head_stop', 'PETG',
                          note='задний упор прутков пружин щупов под крышей головки; ставится после щупов (ред. 0.16f)', mov='uframe'))
    t = travels(st)
    for ch in CH:
        parts.append(Part(f'feeler {ch}', 'reader', 'buy', TH(feeler_mesh(ch, t[ch])), COL['steel'], 'feeler_strip', 'сталь',
                          'щуп: полоса 1,6×2×22 мм, лапка под тягу отвода; на носу эластомерный наконечник 0,5 мм (ред. 0.14, ступень 2б: отскок от зубца ≤ 0,3 мм); '
                          'на хвосте поперечина 13,6×2 мм с двумя отверстиями под прутки пружин (ред. 0.16f) и отверстием для шнура троса (ред. 0.17a)', mov=f'feel{ch}'))
    import parts as PT                                   # rev. 0.16f: two springs per feeler on their rods
    for ch in CH:
        zc = Z_READ + P.READ_DZ[ch]
        d_, n_ = SPR_SPEC[ch]
        for sx in (-1, 1):
            sd = '-1' if sx < 0 else '+1'
            parts.append(Part(f'feeler guide rod {ch} {sd}', 'reader', 'buy', TH(spring_rod(ch, sx)), COL['steel'], 'rod1x46', 'сталь',
                              'направляющий пруток Ø1 пружины щупа: в задней упорке и поперечине головки (ред. 0.16f)', mov='uframe'))
            p0 = PT.T_pt(TH, (sx * SPR_X, back_stop_y() + 0.05, zc))
            p1 = PT.T_pt(TH, (sx * SPR_X, yoke_y(t[ch]) - 0.05, zc))
            parts.append(PT.spring(f'feeler spring {ch} {sd}', 'reader', p0, p1, 0.95 + d_ / 2, f'spring_c_2_1x{d_:.2f}_{n_}',
                                   f'пружина сжатия Ø{1.9 + d_:.1f}×{d_:.2f} мм, {n_} витков, на прутке сбоку щупа {ch}: от задней упорки на поперечину щупа; '
                                   f'вдвоём {P.read_f(ch, 0.0):.2f} Н в покое, {P.read_f(ch, P.READ_TRAVEL):.2f} Н в конце хода (ред. 0.16f)',
                                   f'feel{ch}', a='reading head', b=f'feeler {ch}', st=st, wire=d_))
    bar_t = P.READ_TRAVEL if max(t.values()) > 0 else 0.0
    import readcords as RC
    parts += RC.parts(st, Part, COL, TH, t, bar_t)          # rev. 0.17a: the cords on their pulleys
    parts.append(Part('reading retract bar', 'reader', 'buy', TH(retract_bar_mesh(bar_t)), COL['steel'], 'strip_retract', 'сталь',
                      'тяга отвода щупов (полоса 1,5 мм)', mov='feelbar'))
    parts.append(Part('reading stem and arm', 'reader', 'print', TH(_cached('stem', stem_mesh)), (120, 140, 190), 'read_stem', 'PETG',
                      note='стойка головки внутри кольца и кронштейн над челноком на оси стойки: поднять на 15 мм и повернуть — головка выходит из кольца (ред. 0.16); на кронштейне — рамка роликов тросов и упоры их оболочек (ред. 0.17a)', mov='uframe'))
    parts.append(Part('reading arm pin', 'reader', 'buy', TU(zcyl(*PIVOT, *ARM_PIN_Z, 2.0, 16)), COL['steel'], 'pin4x30_M4', 'сталь',
                      'ось кронштейна головки Ø4, запрессована в крышку стойки; сверху резьба М4 (ред. 0.16)', mov='uframe'))
    parts.append(Part('reading arm dowel', 'reader', 'buy', TU(zcyl(*ARM_DOWEL, CAP_Z[0], ARM_Z[0] + 3.5, 1.5, 12)), COL['steel'], 'pin3x8', 'сталь',
                      'фиксирующий штифт кронштейна: рабочее положение головки (ред. 0.16)', mov='uframe'))
    parts.append(Part('reading arm rest', 'reader', 'buy', TU(zcyl(*ARM_REST, *ARM_REST_Z, 1.5, 12)), COL['steel'], 'pin3x28', 'сталь',
                      'опора поднятой и повёрнутой головки: на её конец кронштейн ложится пазом (смена шрифта, ред. 0.18h)', mov='uframe'))
    nut = zcyl(*PIVOT, ARM_Z[1], ARM_Z[1] + ARM_NUT_H, ARM_NUT_R, 6) - zcyl(*PIVOT, ARM_Z[1] - 1, ARM_Z[1] + ARM_NUT_H + 1, 2.0, 16)
    parts.append(Part('reading arm nut', 'reader', 'buy', TH(nut), COL['steel'], 'spacerM4x30_FF', 'алюминий',
                      'гайка кронштейна: шестигранная стойка М4×30 с внутренней резьбой, SW 7; верх на 12 мм выше рамки тросов — берут пальцами (ред. 0.18h; была гайка с накаткой 4 мм)', mov='uframe'))
    parts.append(Part('reading post', 'reader', 'print', TU(_cached('post', post_mesh)), (120, 140, 190), 'read_post', 'PETG',
                      note='стойка на плите узла, справа от точки печати; внутри — оболочки тросов', mov='uframe'))
    return parts


_cache = {}


def _cached(name, fn):
    if name not in _cache:
        _cache[name] = fn()
    return _cache[name]


# ---------------------------------------------------------------------------------------------- audit
def audit(progress=None):
    """For every advancing item: put its cell on the strike ray, send each feeler out along the ray and find where it
    first meets the comb (ray cast against the comb mesh); the travel must equal READ_C0 + READ_K v, and every other
    comb and tab must stay clear of the feeler path."""
    import trimesh
    rows = D.shuttle_layout()
    res = []
    for m in range(P.NPOS):
        th = (m - (P.NPOS - 1) / 2) * P.STEP_DEG
        combs = [rotz(comb_home(mm), th, 0, P.AXIS_Y) for mm in range(P.NPOS)]
        V, F = geo.to_arrays(union(combs))
        tm = trimesh.Trimesh(V, F, process=False)
        for r in range(P.NROWS):
            item = rows[r][m]
            v = code_v(item)
            if v is None:
                continue
            lz = (r - P.HOME_ROW) * P.RH
            out = dict(item=item, label=D.ITEMS[item]['label'], pos=m, row=r + 1, v=list(v), t=[], ok=True)
            for ch, vv in zip(CH, v):
                z = Z_READ + P.READ_DZ[ch] - lz
                hits = []
                for xo in (-FEELER[0] / 2 + 0.05, 0.0, FEELER[0] / 2 - 0.05):
                    for zo in (-FEELER[1] / 2 + 0.05, 0.0, FEELER[1] / 2 - 0.05):
                        loc, _, _ = tm.ray.intersects_location([[xo, P.AXIS_Y + P.READ_R0, z + zo]], [[0, 1, 0]])
                        hits.append(min(loc[:, 1]) - (P.AXIS_Y + P.READ_R0) if len(loc) else np.inf)
                t_read = min(hits)
                want = P.READ_C0 + P.READ_K * vv
                # the whole tip face must land on the tab (no corner of the feeler on another face)
                ok = abs(t_read - want) < 0.02 and max(hits) - min(hits) < 0.05
                out['t'].append(round(float(t_read), 3))
                out['ok'] = out['ok'] and ok
            res.append(out)
            if progress and not out['ok']:
                progress.note(f"  Чтение · {out['label']} · позиция {m}, ряд {r + 1} · код {out['v']}, ход щупов {out['t']} мм")
        if progress:
            progress.count("Позиции проверки чтения", m + 1, P.NPOS,
                           f"литер проверено {len(res)}", every=1)
    return res


def mass_inertia():
    """Mass (g) and moment of inertia about the shuttle axis (kg mm2) of all combs (PETG, solid)."""
    import trimesh
    rho = 1.27e-3
    M = I = 0.0
    for m in range(P.NPOS):
        V, F = geo.to_arrays(comb_home(m))
        tm = trimesh.Trimesh(V, F, process=False)
        tm.density = rho
        M += tm.mass
        c = tm.center_mass
        I += tm.moment_inertia[2, 2] + tm.mass * (c[0] ** 2 + (c[1] - P.AXIS_Y) ** 2)   # about the shuttle axis
    return M, I * 1e-3          # g, kg mm2 (g mm2 -> kg mm2)


# ---------------------------------------------------------------------------------------------- receivers
# B and C: short slides under the followers of sectors B and C (they replace the beams of the old B and C frames);
# W: the wire pulls the escapement rod Y forward, beside the W follower (which the spaces still drive through frame W).
SLIDE_X = {'B': 141.0, 'C': 146.0}
SLIDE_Y = (-341.0, -329.0)
SLIDE_Z = (13.0, 42.0)          # at rest (top = top of the old beams)
# rev. 0.21: the slide has a window for the roller: the body under it (low enough for a held value, SLIDE_MAX_V), a stem behind
# it and a lip over the roller's -X half (links.HALF); the rear rod goes through the stem and carries the return spring
SLIDE_MAX_V = 9.0
SLIDE_BODY_TOP = SLIDE_Z[1] - SLIDE_MAX_V - 0.7
SLIDE_BODY_Y0 = -340.6
SLIDE_STEM_Y = (-344.5, -340.1)
SLIDE_STEM_Z0 = 24.0
SLIDE_LIP_Z = (SLIDE_Z[1] + 4.0, SLIDE_Z[1] + 7.0)      # its underside on the roller's top (roller 4 mm)
SLIDE_LIP_Y1 = -331.6
SLIDE_RODS_Y = (-342.4, -331.2)
SLIDE_ROD_Z0 = 1.0             # the rods are pressed into the block under the slides (until 0.21 they stood on it)
STOP_Z = (0.0, 3.0)             # Bowden stops under the slides (C at its 9 units ends 1 mm over it)


# rev. 0.17a: the wire cannot come down out of the block into the base plate (there is nothing under it): it goes over
# a pulley beside the slide, in a pocket of the block, and on along -Y in the block to its housing. A cord (as in the
# head: Dyneema 0.5 on a 3 mm pulley) from a lug on the slide's outer face, the inner of the housing on from the stop
RCV = dict(B=dict(xc=137.6, s=-1), C=dict(xc=149.4, s=1))
RCV_Y = -335.0                 # the cord's line down (the lug's middle)
RCV_PZ = 3.0                   # the pulley's centre (z)
RCV_STOP_Y = (-342.0, -339.0)  # the stop (ferrule) in the block, along Y


RCV_B_FACE = 127.5             # rev. 0.18a: the -X face of the block's pad (data/feet.json)


def rod_holes():
    """rev. 0.21: press holes for the slides' rods (feet.py cuts them again after it adds the pad)"""
    return union([zcyl(x, y, SLIDE_ROD_Z0 - 0.1, 7.0, 0.98, 12) for x in SLIDE_X.values() for y in SLIDE_RODS_Y])


def b_pin_bore():
    """rev. 0.18a: the free part of B's pin bore, through the pad (feet.py cuts it again after it adds the pad)"""
    xc = RCV['B']['xc']
    cx, cy, cz = rcv_pulley_c('B')
    return cyl((RCV_B_FACE - 1.0, cy, cz), (xc - 1.35, cy, cz), 0.55, 10)


def rcv_pulley_c(name):
    return (RCV[name]['xc'], RCV_Y - 1.5, RCV_PZ)


def slide_sheath_end(name):
    return (RCV[name]['xc'], RCV_STOP_Y[0], RCV_PZ - 1.5), (0.0, -1.0, 0.0)


def slide_mesh(name):
    import links as LK_
    x = SLIDE_X[name]
    m = box(x - 2.0, x + 2.0, SLIDE_BODY_Y0, SLIDE_Y[1], SLIDE_Z[0], SLIDE_BODY_TOP) + \
        box(x - 2.0, x + 2.0, SLIDE_STEM_Y[0], SLIDE_BODY_Y0 + 0.01, SLIDE_STEM_Z0, SLIDE_BODY_TOP) + \
        box(x - 2.0, x + 2.0, *SLIDE_STEM_Y, SLIDE_STEM_Z0, SLIDE_LIP_Z[1]) + \
        box(x - 2.0, x - LK_.HALF, SLIDE_STEM_Y[0], SLIDE_LIP_Y1, *SLIDE_LIP_Z)
    xc, sg = RCV[name]['xc'], RCV[name]['s']
    lo, hi = sorted((x + sg * 2.0, xc - sg * 0.9))
    m = m + box(lo, hi, RCV_Y - 1.5, RCV_Y + 1.5, SLIDE_Z[0] + 4.0, SLIDE_Z[0] + 7.0)          # rev. 0.17a: the cord's lug
    m = m - zcyl(xc, RCV_Y, SLIDE_Z[0] + 3.0, SLIDE_Z[0] + 8.0, 0.4, 8)
    for y in SLIDE_RODS_Y:
        m = m - zcyl(x, y, SLIDE_Z[0] - 1, SLIDE_LIP_Z[1] + 1, 1.05, 12)     # on the guide rods (rev. 0.21: through)
    return m


def receivers(st, Part, COL, LK=None):
    from parts import spring as PT_spring
    parts = []
    for name in ('B', 'C'):
        s = st.frames.get(name, 0.0)
        x = SLIDE_X[name]
        parts.append(Part(f'read slide {name}', 'reader', 'print', slide_mesh(name).translate((0, 0, -s)), (120, 140, 190),
                          f'read_slide_{name}', 'PETG', note=f'ползунок {name}: губой над роликом повторителя сектора {name} тянет его вниз (ред. 0.21), сам тянется тросом',
                          mov=f'slide{name}'))
        rods = union([zcyl(x, y, SLIDE_ROD_Z0, zt, 1.0, 12) for y, zt in zip(SLIDE_RODS_Y, (SLIDE_LIP_Z[0] - 2.0, SLIDE_BODY_TOP - 0.3))])
        parts.append(Part(f'read slide {name} guides', 'reader', 'buy', rods, COL['steel'], 'rods2_bc', 'сталь',
                          'направляющие ползунка 2 мм: передняя 31 мм в теле, задняя 43 мм в стойке (ред. 0.21)'))
        parts.append(PT_spring(f'read slide return spring {name}', 'reader', (x, SLIDE_RODS_Y[0], 6.0), (x, SLIDE_RODS_Y[0], SLIDE_STEM_Z0 - s), 1.5,
                               'spring_c_3x20', f'пружина сжатия 3×0,15 мм на задней направляющей ползунка {name}: от колодки под стойку, 0,04–0,12 Н (ред. 0.21)',
                               f'slide{name}', a='read slide stops', b=f'read slide {name}', st=st, wire=0.15))
    # rev. 0.16b: one block under both slides (were two of 5 mm side by side: the outer one had no room for a screw
    # to the base plate)
    x0, x1 = min(SLIDE_X.values()) - 2.5, max(SLIDE_X.values()) + 2.5
    stop = box(x0, x1, SLIDE_Y[0] - 1.0, SLIDE_Y[1] + 1.0, *STOP_Z) + box(139.1, 148.0, -342.1, SLIDE_BODY_Y0 - 0.2, 0.0, 6.0)
    import readcords as RC, parts as PT
    for name in ('B', 'C'):                          # rev. 0.17a: the pulleys and the cords' stops
        xc, sg = RCV[name]['xc'], RCV[name]['s']
        cx, cy, cz = rcv_pulley_c(name)
        lo, hi = sorted((xc - sg * 2.0, xc + sg * 1.35))
        stop = stop + box(lo, hi, SLIDE_Y[0] - 1.0, RCV_Y + 2.6, STOP_Z[0], 3.9)       # rev. 0.21: 3.9 (was 5.0: C's slide at 9 units went 1 mm into it)
        stop = stop - box(xc - 0.9, xc + 0.9, cy - 2.5, cy + 2.5, 0.5, 6.0)                       # the pulley's pocket
        stop = stop - box(xc - 0.4, xc + 0.4, RCV_STOP_Y[1] - 0.5, cy, 1.5 - 0.5, 1.5 + 0.5)           # the cord's channel
        stop = stop - cyl((xc, RCV_STOP_Y[0] - 1, 1.5), (xc, RCV_STOP_Y[1], 1.5), 1.23, 12)
        p0, p1 = sorted((xc - sg * 1.9, xc + sg * 1.3))
        if sg < 0:
            # rev. 0.18a: B's pocket has the block on both sides: its pin went into blind holes at both ends and could
            # not be put in. The bore goes on through the pad to the block's -X face (free fit there), the pin from it
            p0 = RCV_B_FACE + 0.2
            stop = stop - b_pin_bore()
        if sg > 0:
            # rev. 0.18a: C's pin went into blind holes at both ends too (0.05 mm of the wall closed the +X one): the
            # bore goes through the +X wall, the pin flush with its face
            p1 = xc + 1.35 - 0.05
            stop = stop - cyl((p0, cy, cz), (xc + 2.5, cy, cz), 0.48, 10)
        pin = cyl((p0, cy, cz), (p1, cy, cz), 0.5, 10)
        stop = stop - cyl((max(p0, xc - 1.35), cy, cz), (p1, cy, cz), 0.48, 10)
        s_ = st.frames.get(name, 0.0)
        top = (xc, RCV_Y, SLIDE_Z[0] + 4.0 - s_)
        arc = [(xc, cy + 1.5 * math.cos(math.radians(a)), cz - 1.5 * math.sin(math.radians(a))) for a in range(0, 91, 10)]
        parts.append(Part(f'read slide pulley {name}', 'reader', 'buy', RC.sheave_mesh(dict(c=np.array([cx, cy, cz]), ax=np.array([1.0, 0, 0]))),
                          COL['steel'], 'sheave_3x8', 'сталь', 'ролик троса у ползунка: шкив с канавкой Ø3 (ред. 0.17a)'))
        parts.append(Part(f'read slide pulley pin {name}', 'reader', 'buy', pin, COL['steel'], 'pin1x12' if sg < 0 else 'pin1x6', 'сталь',
                          'ось ролика Ø1×11,8: вставляется снаружи сквозь лапку колодки, в натяг в стенки кармана (ред. 0.18a)' if sg < 0 else 'ось ролика Ø1 (ред. 0.17a)'))
        parts.append(Part(f'read slide cord {name}', 'reader', 'buy', RC.tube(arc + [(xc, RCV_STOP_Y[1] + 0.5, 1.5)]), (235, 235, 225),
                          'cord_dyneema_0_5', 'СВМПЭ', f'трос канала {name} у ползунка: шнур Dyneema 0,5 мм через ролик в упор оболочки (ред. 0.17a)'))
        nm = f'read slide cord {name} tail'
        if st == PT.State():
            PT.SPRING_ENDS[nm] = (f'read slide pulley {name}', f'read slide {name}', [xc, RCV_Y, cz], list(top))
        parts.append(Part(nm, 'reader', 'buy', RC.tube([(xc, RCV_Y, cz), top]), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                          f'трос канала {name}: от ушка ползунка вниз к ролику', mov=f'slide{name}'))
        parts.append(Part(f'read slide sheath stop {name}', 'reader', 'buy', cyl((xc, RCV_STOP_Y[0], 1.5), (xc, RCV_STOP_Y[1], 1.5), 1.25, 12) -
                          cyl((xc, RCV_STOP_Y[0] - 1, 1.5), (xc, RCV_STOP_Y[1] + 1, 1.5), 0.45, 8), COL['buy'], 'bowden_end', 'латунь',
                          'упор оболочки троса в колодке (ред. 0.17a)'))
    stop = stop - rod_holes()
    parts.append(Part('read slide stops', 'reader', 'print', stop, (110, 112, 120), 'read_slide_stop', 'PETG',
                      note='колодка под обоими ползунками: ролики и упоры оболочек тросов (ред. 0.17a), основания направляющих (ред. 0.16b: одна вместо двух)'))
    return parts


def cell_code(pos, row):
    """(vW, vB, vC) of the item at shuttle position pos, row index row (0..7), or None."""
    if not (0 <= row < P.NROWS and 0 <= pos < P.NPOS):
        return None
    return code_v(D.shuttle_layout()[int(row)][int(pos)])


def read_state(v, f_free):
    """Feeler travels and receiver travels when the cam lets the feelers out by f_free (0..1 of the full stroke) over
    a cell with code v: each feeler stops on its tab; the receivers move once the lost motion C0 is taken up."""
    feel, frames = {}, {}
    for ch, vv in zip(CH, v):
        t = min(f_free * P.READ_TRAVEL, P.READ_C0 + P.READ_K * vv)
        feel[ch] = t
        frames['Wr' if ch == 'W' else ch] = max(0.0, t - P.READ_C0)
    return feel, frames
