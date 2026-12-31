"""rev. 0.17a: the reading head's cords on pulleys (until 0.17a the model drew the cables' ends on the post's foot
only, and the document said the wires went up the stem: there was no way for them from the feelers' lugs).

A feeler is pulled back by its wire, so the wire leaves the feeler against its stroke (-Y, toward the shaft). Steel
wire of 0.3..0.5 mm wants a pulley of 6 mm or more; behind the yokes the guide rods and their springs lie in every
feeler's plane and the hub of the shuttle (R 13) comes up into the head's band at the highest lift. So from the feelers
to the arm the channels are cords of UHMWPE (Dyneema SK78, 0.5 mm: about 300 N to rupture, 3.5 % stretch at rupture,
no fatigue over 3 mm pulleys, no creep to speak of under the springs' 0.5 N), on pulleys of 3 mm groove (693ZZ-like
sheaves on 1 mm pins), and the same cord goes on as the inner of the Bowden cables from the sheath stops on the arm
(sheaths.py):

* each feeler's cord is tied to its yoke, in the feeler's plane, at x_k (between the feeler and its spring rod, outside
  the hub's reach), runs back behind the yokes to its pulley A on a hanger under the roof, which turns it up through the
  roof; the retract bar's cord (R) is tied to the bar's top over the roof and turns up on its pulley A on an ear of the
  roof;
* the five cords rise (the ring's inside over the head is empty; W, B and R lean toward +X and the stem's lane: further
  left the return lever's arm passes at 1.5 and 2 lines) to the pulleys C on a frame standing on the arm, which turn them along +X at three heights in two lanes (larger x lower: no cord crosses
  another);
* pulleys D on the same frame, over the post's cap, turn them down through the arm into the sheath stops (the arm is
  wider there), in two rows beside the post: the housings go down along its faces, outside the font ring's reach.
The frame, the hangers, the stops and the whole route ride the head: its lift and turn for a change of the font ring
take them along; the housings below the stops give."""
import math
import numpy as np
import params as P
import geo
from geo import box, cyl, zcyl

R_SH = 1.5            # pulley: the cord's radius about the pin (3 mm groove)
R_FL = 2.1            # its flanges
W_SH = 0.9            # its width
R_PIN = 0.5
R_CORD = 0.25
XK = {'W': -13.6, 'B': -10.6, 'R': -1.75, 'H': 10.6, 'C': 13.6}
# rev. 0.18: the cords of the -X half (R, B, W) rise to the lane by the stem (y -31.6): the return lever's arm, at 1.5 and
# 2 lines and full stroke, sweeps the ring's inside left of x 3 at y < -43, z 300..335 (they were in the lane at -45.6)
XC = {'W': -3.0, 'B': 1.0, 'R': 5.0}      # (larger x lower in each lane; the order in x the same at both ends: no crossing)
Y_KA = -51.2          # the pulleys A: the corner (the riser's y at its foot)
LANE_Y = (-45.6, -31.6)        # beside the post (it is y -42.1..-35.1): the housings go down along its faces
LANE = {'C': (0, 0), 'H': (0, 1), 'R': (1, 0), 'B': (1, 1), 'W': (1, 2)}      # (lane, level)
LEVEL_Z = (336.6, 341.3, 346.0)
X_D = {'C': 64.0, 'H': 68.0, 'R': 65.0, 'B': 69.0, 'W': 73.0}   # over the post's cap, outside the ring's reach
HANG_X = 12.1         # the hangers' walls (between the pulleys at 10.6 and 13.6)
FRAME = dict(x0=-17.0, x1=74.6, xt=62.0, z0=331.0, base=332.4, top=(347.4, 348.6), yA=(-48.4, -47.2), yB=(-30.0, -28.8))
STOP = dict(r=1.25, ri=0.45, z0=325.05, z1=330.6)     # flush with the arm's underside: the ring's screws come up to 323.7
ARM_PAD = (62.4, 74.6, -47.4, -29.8)
BAR_UP = 1.0          # the retract bar 1 mm higher over the roof (its cord passes over the roof)


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def sheave(K, u, v, r=R_SH):
    """a pulley at the corner K where the cord comes in along u and leaves along v: dict(c, ax, t_in, t_out, arc)"""
    K = np.asarray(K, float); u = _unit(u); v = _unit(v)
    a = math.acos(max(-1.0, min(1.0, float(u @ v))))
    n = _unit(v - u)
    c = K + n * r / math.cos(a / 2)
    d = r * math.tan(a / 2)
    t_in, t_out = K - u * d, K + v * d
    ax = _unit(np.cross(u, v))
    p0 = t_in - c
    arc = []
    for i in range(9):
        g = a * i / 8.0
        arc.append(c + p0 * math.cos(g) + np.cross(ax, p0) * math.sin(g) + ax * (ax @ p0) * (1 - math.cos(g)))
    return dict(c=c, ax=ax, t_in=t_in, t_out=t_out, arc=arc, K=K)


def _cyl_ax(c, ax, h, r, seg=20):
    return cyl(tuple(c - ax * h / 2), tuple(c + ax * h / 2), r, seg)


def sheave_mesh(s):
    c, ax = s['c'], s['ax']
    m = _cyl_ax(c, ax, W_SH, R_FL, 24)
    groove = _cyl_ax(c, ax, 0.6, R_FL + 1, 24) - _cyl_ax(c, ax, 0.7, R_SH - R_CORD - 0.05, 24)
    return m - groove - _cyl_ax(c, ax, W_SH + 1, R_PIN + 0.05, 12)


def pin_mesh(s, toward):
    """the pulley's pin: from its far face to the face of the hanger at the point `toward` (along the axle)"""
    c, ax = s['c'], s['ax']
    t = float((np.asarray(toward, float) - c) @ ax)
    sg = 1.0 if t > 0 else -1.0
    return cyl(tuple(c - ax * sg * (W_SH / 2 + 0.5)), tuple(c + ax * t), R_PIN, 12)


def clip_mesh(s, toward):
    """rev. 0.26: a DIN 6799 ring on the pin's end past the pulley (it could slide off); on the other side the wall has a boss up to it"""
    c, ax = s['c'], s['ax']
    sg = 1.0 if float((np.asarray(toward, float) - c) @ ax) > 0 else -1.0
    a, b = c - ax * sg * (W_SH / 2 + 0.1), c - ax * sg * (W_SH / 2 + 0.35)
    return cyl(tuple(a), tuple(b), 1.1, 16) - cyl(tuple(a + ax * sg), tuple(b - ax * sg), 0.4, 12)


def _boss(s, x=None, y=None):
    """a boss round a pulley's pin from the wall's face (the plane x or y) to 0.1 mm off the pulley"""
    c, ax = s['c'], s['ax']
    t = (x - c[0]) / ax[0] if x is not None else (y - c[1]) / ax[1]
    sg = 1.0 if t > 0 else -1.0
    return cyl(tuple(c + ax * sg * (W_SH / 2 + 0.1)), tuple(c + ax * (t + sg * 0.2)), 0.95, 16)


def tube(pts, r=R_CORD):
    import geo
    return geo.sweep_tube(pts, r, 8)          # rev. 0.18f: one mesh, was a union of short cylinders


def bar_top():
    import reader as R
    return R.HEAD_Z[1] + 1.4 + 0.5 + BAR_UP


def roof():
    import reader as R
    z1 = R.HEAD_Z[1] + 1.4
    return z1 - 1.6, z1


def corners(ch):
    """the corners A, C, D of channel ch (the head at work, nothing travelled)"""
    import reader as R
    lane, lev = LANE[ch]
    if ch == 'R':
        za = roof()[1] + 0.45 + R_CORD + 0.25         # over the roof: the cord 0.45 mm clear (its pulley 0.3)
    else:
        za = R.Z_READ + P.READ_DZ[ch]
    KA = np.array([XK[ch], Y_KA, za])
    KC = np.array([XC.get(ch, XK[ch]), LANE_Y[lane], LEVEL_Z[lev]])
    KD = np.array([X_D[ch], LANE_Y[lane], LEVEL_Z[lev]])
    return KA, KC, KD


def route(ch, t=0.0):
    """the pulleys and the cord's path of channel ch; t: the feeler's (or the bar's) travel"""
    import reader as R
    KA, KC, KD = corners(ch)
    A = sheave(KA, (0, -1, 0), KC - KA)
    C = sheave(KC, KC - KA, (1, 0, 0))
    D = sheave(KD, (1, 0, 0), (0, 0, -1))
    if ch == 'R':
        yl = P.AXIS_Y + P.READ_R0 - R.FEELER_L + 2.0
        p0 = np.array([KA[0], yl + t, KA[2]])
    else:
        p0 = np.array([KA[0], R.yoke_y(t), KA[2]])
    end = np.array([KD[0], KD[1], STOP['z0'] + 0.6])
    return dict(A=A, C=C, D=D, path=[p0] + A['arc'] + C['arc'] + D['arc'] + [end], p0=p0)


def hanger_mesh(sx):
    """rev. 0.17a: the hanger of the pulleys A on side sx, under the roof (screwed up into it like the back stops): a
    wall between the two pulleys and their pins in it"""
    zr = roof()[0]
    chs = [c for c in ('W', 'B', 'H', 'C') if np.sign(XK[c]) == sx]
    rs = [route(c) for c in chs]
    ys = [r['A']['c'][1] for r in rs]
    zs = [r['A']['c'][2] for r in rs]
    y0, y1 = min(ys) - 1.4, max(ys) + 1.4
    w = box(sx * HANG_X - 0.25, sx * HANG_X + 0.25, y0, y1, min(zs) - 1.4, zr)
    lo, hi = sorted((sx * (HANG_X - 1.0), sx * (HANG_X + 0.55)))
    w = w + box(lo, hi, y0, y1, zr - 1.2, zr)
    for c_, r in zip(chs, rs):
        w = w + _boss(r['A'], x=sx * (HANG_X - 0.25 if abs(XK[c_]) < HANG_X else HANG_X + 0.25))
    for r in rs:
        s = r['A']
        w = w - _cyl_ax(s['c'], s['ax'], 6.0, R_PIN - 0.02, 12)
    return w


def hanger_pins(sx):
    """two steel pins 1 x 3 through the hanger's flange into the roof: they hold it (as the guide rods hold the back
    stops)"""
    zr, z1 = roof()
    chs = [c for c in ('W', 'B', 'H', 'C') if np.sign(XK[c]) == sx]
    ys = [route(c)['A']['c'][1] for c in chs]
    y0, y1 = min(ys) - 1.4, max(ys) + 1.4
    lo, hi = sorted((sx * (HANG_X - 1.0), sx * (HANG_X + 0.55)))
    x = (lo + hi) / 2
    return [zcyl(x, y, zr - 1.2, z1 - 0.2, 0.5, 10) for y in (y0 + 0.8, y1 - 0.8)]


def roof_cuts():
    """what the head (roof) loses for the cords: the risers' holes, room for W's pulley under it, the R pulley's ear is
    added by ear_mesh"""
    zr, z1 = roof()
    m = None
    for ch in ('W', 'B', 'H', 'C'):
        r = route(ch)
        a, b = r['A']['t_out'], r['C']['t_in']
        f0 = (zr - 0.5 - a[2]) / (b[2] - a[2]); f1 = (z1 + 0.5 - a[2]) / (b[2] - a[2])
        p, q = a + (b - a) * f0, a + (b - a) * f1
        h = box(min(p[0], q[0]) - 0.65, max(p[0], q[0]) + 0.65, min(p[1], q[1]) - 0.65, max(p[1], q[1]) + 0.65, zr - 0.5, z1 + 0.5)
        s = r['A']
        lo = s['c'] - np.array([W_SH / 2 + 0.6, R_FL + 0.6, R_FL + 0.6])
        hi = s['c'] + np.array([W_SH / 2 + 0.6, R_FL + 0.6, R_FL + 0.6])
        if hi[2] > zr:
            h = h + box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
        m = h if m is None else m + h
    return m


def ear_mesh():
    """the R pulley's ear on the roof (printed with the head)"""
    s = route('R')['A']
    z1 = roof()[1]
    c = s['c']
    e = box(c[0] + W_SH / 2 + 0.5, c[0] + W_SH / 2 + 1.7, c[1] - 1.4, c[1] + 1.4, z1 - 0.01, c[2] + 1.4)
    e = e + _boss(s, x=c[0] + W_SH / 2 + 0.5)
    return e - _cyl_ax(c, s['ax'], 8.0, R_PIN - 0.02, 12)


def frame_mesh():
    """the frame of the pulleys C and D on the arm: two cheeks (one per lane, the pins in them), a top and a base on the
    arm; over the ring's inside it stands out from the arm (the cords' loads, 0.5 N each, are nothing to it)"""
    F = FRAME
    import reader as R
    xa = R.STEM_XY[0] - 3.0
    m = box(F['x0'], F['x1'], *F['yA'], F['base'] - 0.6, F['top'][1])
    m = m + box(F['x0'], F['x1'], *F['yB'], F['base'] - 0.6, F['top'][1])
    m = m + box(F['x0'], F['xt'], F['yA'][0], F['yB'][1], *F['top'])        # (short of the arm's nut: it comes off by hand)
    m = m + box(xa, F['x1'], F['yA'][0], F['yB'][1], F['z0'], F['base'])
    for ch in XK:
        r = route(ch)
        for k in ('C', 'D'):
            s = r[k]
            m = m + _boss(s, y=F['yA'][1] if LANE[ch][0] == 0 else F['yB'][0])
            m = m - _cyl_ax(s['c'], s['ax'], 30.0, R_PIN - 0.02, 12)
        m = m - zcyl(X_D[ch], LANE_Y[LANE[ch][0]], F['z0'] - 1, F['base'] + 1, 0.55, 12)
    m = m - zcyl(*R.PIVOT, F['z0'] - 1, F['top'][1] + 1, 5.6, 24)      # (the arm's nut)
    return m


def arm_add():
    """the arm wider by the stops"""
    import reader as R
    return box(*ARM_PAD, *R.ARM_Z)


def arm_cuts():
    import reader as R
    m = None
    for ch in XK:
        y = LANE_Y[LANE[ch][0]]
        h = zcyl(X_D[ch], y, STOP['z0'] - 1, STOP['z1'], STOP['r'] - 0.02, 16) + zcyl(X_D[ch], y, STOP['z1'] - 0.1, R.ARM_Z[1] + 1, 0.55, 12)
        m = h if m is None else m + h
    return m


def stop_mesh(ch):
    y = LANE_Y[LANE[ch][0]]
    return zcyl(X_D[ch], y, STOP['z0'], STOP['z1'], STOP['r'], 16) - zcyl(X_D[ch], y, STOP['z0'] - 1, STOP['z1'] + 1, STOP['ri'], 10)


def parts(st, Part, COL, TH, t, bar_t):
    """the cords, pulleys, pins, hangers, frame and stops (TH: the head's transform in this state)"""
    import reader as R
    out = []
    for sx in (-1, 1):
        sd = '-1' if sx < 0 else '+1'
        out.append(Part(f'reading cord hanger {sd}', 'reader', 'print', TH(R._cached(f'chang{sx}', lambda sx=sx: hanger_mesh(sx))),
                        (120, 140, 190), 'read_cord_hanger', 'PETG',
                        note='подвеска роликов тросов под крышей головки, за поперечинами щупов; ставится после щупов (ред. 0.17a)', mov='uframe'))
    for sx in (-1, 1):
        sd = '-1' if sx < 0 else '+1'
        for k_, pin in enumerate(hanger_pins(sx)):
            out.append(Part(f'reading cord hanger pin {sd} {k_}', 'reader', 'buy', TH(pin), COL['steel'], 'pin1x3', 'сталь',
                            'штифт 1×2,6: подвеска роликов в крыше головки (ред. 0.18)', mov='uframe'))
    out.append(Part('reading cord frame', 'reader', 'print', TH(R._cached('cframe', frame_mesh)), (120, 140, 190), 'read_cord_frame', 'PETG',
                    note='рамка роликов тросов на кронштейне головки: две щёки по полосам, верх и основание на кронштейне (ред. 0.17a)', mov='uframe'))
    for ch in ('W', 'B', 'C', 'H', 'R'):
        tt = bar_t if ch == 'R' else t[ch]
        r = route(ch, tt)
        mv = 'feelbar' if ch == 'R' else f'feel{ch}'
        import parts as PT
        tail = [r['p0'], r['A']['t_in']]
        out.append(Part(f'read cord {ch}', 'reader', 'buy', TH(tube(r['path'][1:])), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                        f'трос канала {ch}: шнур Dyneema 0,5 мм, от {"тяги отвода" if ch == "R" else "поперечины щупа"} через три ролика к упору оболочки на кронштейне и дальше в ней (ред. 0.17a)', mov='uframe'))
        nm = f'read cord {ch} tail'
        if st == PT.State():
            PT.SPRING_ENDS[nm] = (f'read pulley A {ch}', 'reading retract bar' if ch == 'R' else f'feeler {ch}',
                                  [float(v) for v in PT.T_pt(TH, tail[1])], [float(v) for v in PT.T_pt(TH, tail[0])])
        out.append(Part(nm, 'reader', 'buy', TH(tube(tail)), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                        f'трос канала {ch}: конец у {"тяги" if ch == "R" else "щупа"} (тот же шнур)', mov=mv))
        r0 = route(ch)
        for k in ('A', 'C', 'D'):
            s = r0[k]
            if k == 'A':
                if ch == 'R':
                    far = s['c'][0] + (W_SH / 2 + 1.7)
                else:
                    sx = np.sign(XK[ch])
                    far = sx * (HANG_X + 0.25) if abs(XK[ch]) < HANG_X else sx * (HANG_X - 0.25)
                toward = s['c'] + s['ax'] * ((far - s['c'][0]) / s['ax'][0])
            else:
                yf = FRAME['yA'][0] + 0.2 if LANE[ch][0] == 0 else FRAME['yB'][1] - 0.2
                toward = s['c'] + s['ax'] * ((yf - s['c'][1]) / s['ax'][1])
            out.append(Part(f'read pulley {k} {ch}', 'reader', 'buy', TH(sheave_mesh(s)), COL['steel'], 'sheave_3x8', 'сталь',
                            'ролик троса: шкив с канавкой Ø3 на подшипнике 1×3 (ред. 0.17a)', mov='uframe'))
            out.append(Part(f'read pulley pin {k} {ch}', 'reader', 'buy', TH(pin_mesh(s, toward)), COL['steel'], 'pin1x6', 'сталь',
                            'ось ролика Ø1 (ред. 0.17a)', mov='uframe'))
            out.append(Part(f'read pulley clip {k} {ch}', 'reader', 'buy', TH(clip_mesh(s, toward)), COL['steel'], 'eclip0_8', 'сталь',
                            'стопорное кольцо DIN 6799 на оси ролика (ред. 0.26)', mov='uframe'))
        out.append(Part(f'read sheath stop {ch}', 'reader', 'buy', TH(stop_mesh(ch)), COL['buy'], 'bowden_end', 'латунь',
                        'упор оболочки троса Ø2,5 в кронштейне головки: шнур идёт дальше в оболочке (ред. 0.17a)', mov='uframe'))
    return out
