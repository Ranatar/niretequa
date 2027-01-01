"""rev. 0.27: the key starts the cycle, the cycle stops itself after one turn and holds the keyboard meanwhile.

Until 0.27 the parts were there and none of them met: the latch stood 7 mm from the stop arm at rest, its link did not reach it, and
the lock comb was pushed by nothing (tools/model/driven.py). All of it now sits together on the free length of the cycle shaft.

* the trip rocker: a bar under the beams of R and O; from 13.9 mm of the key's travel either beam presses it down, its upper arm draws
  the link forward (2.3 mm at the full stroke).
* the latch: a bellcrank in front of the shaft; its tooth stands in front of the stop arm. The link's hook draws the pin on its upper
  arm, the tooth rises off the arm at 15.5 mm and the shaft goes.
* one turn only: a nose on the arm's hub lifts the link's end some 45 deg later and the hook lets the pin go; the latch falls back and
  waits for the arm, whatever the key does. The hook drops behind the pin again only when the key has come up.
* the lock: a face cam on the same hub pushes the lock link's finger 1.55 mm to +X (the comb under the levers), a spring brings it back.

Angles of the cycle in deg; the shaft turns so that the arm, up at rest, goes toward -Y."""
import math
from functools import lru_cache
import numpy as np
import params as P
from geo import box, cyl, rotx, Manifold

YC, ZC = 3.0, 22.5                                  # the cycle shaft (parts.CYC)
XA = (93.5, 97.5)                                   # the stop arm and the latch's tooth
XN = (88.7, 91.3)                                   # the nose, over it the link's end
XC = 98.6                                           # the face cam's back
CAM = dict(r0=7.0, r1=13.0, t=2.6, rise=(9.0, 34.0), fall=(337.0, 350.0))
FING = dict(y1=-6.5, z=(21.25, 23.75), w=2.5)       # the lock link's finger: its end, its height, its thickness
ARM = dict(r=14.0, w=3.0)                           # the stop arm: length, half width
PIV = (-11.5, 35.8)                                 # the latch's pivot
TOOTH = dict(z=34.2, top=37.4)                      # the tooth: 2.3 mm over the arm
PIN = (-11.5, 42.5)                                 # the hook's pin on the latch
NOSE = dict(r=17.7, rn=2.0, a=-60.0)                # the nose's centre, radius, angle from the arm (behind it)
LINK_Z = (43.5, 45.4)                               # the link's end over the pin
PAD = (-6.0, 7.0, 40.1)                             # its pad over the nose: y, y, underside
HOOK = 2.0                                          # the hook's depth behind the pin
PLAY = 0.10                                         # between the hook and the pin at rest
ROCK = dict(piv=(-229.5, 12.0), out=19.0, x=(120.6, 122.6), bar=(-249.0, -246.0), bar_x0=109.0, s0=13.9)
LX = (122.8, 124.6)                                 # the link along the machine
LINK_LOW = (26.0, 28.5)
TSPR = dict(x=123.7, z=20.6, y0=-214.0, y1=-204.6, r=1.6)      # the link's return spring: from the post to the link's tab


def cam_h(phi):
    """the face cam's rise (0..1) at the cam's own angle"""
    a = phi % 360.0; c = CAM
    s = lambda t: t - math.sin(2 * math.pi * t) / (2 * math.pi)
    if a <= c['rise'][0] or a >= c['fall'][1]:
        return 0.0
    if a < c['rise'][1]:
        return s((a - c['rise'][0]) / (c['rise'][1] - c['rise'][0]))
    if a <= c['fall'][0]:
        return 1.0
    return 1.0 - s((a - c['fall'][0]) / (c['fall'][1] - c['fall'][0]))


@lru_cache(maxsize=None)
def lock(a):
    """the lock comb's shift (0..1): the highest point of the cam under the finger, which is 2.5 mm wide"""
    h = math.degrees(math.asin((FING['z'][1] - FING['z'][0]) / 2 / (YC - FING['y1'])))
    return max(cam_h(a + d) for d in np.linspace(-h, h, 41))


def drop(st):
    """how far the beams of R and O have pressed the trip bar down"""
    return max(0.0, max(st.frames.get('R', 0.0), st.frames.get('O', 0.0)) - ROCK['s0'])


def rocker_turn(d):
    """deg; the bar's front edge under the flat beam"""
    if d <= 0:
        return 0.0
    y, z = ROCK['bar'][0] - ROCK['piv'][0], bar_top() - ROCK['piv'][1]
    lo, hi = 0.0, 20.0
    for _ in range(40):
        m = 0.5 * (lo + hi); a = math.radians(m)
        h = max(z * math.cos(a) + yy * math.sin(a) for yy in (y, ROCK['bar'][1] - ROCK['piv'][0]))
        if h > z - d:
            lo = m
        else:
            hi = m
    return hi


def bar_top():
    import parts as PT
    return PT.BEAM_Z[0] - ROCK['s0']


FULL = P.TP - ROCK['s0']


def pull(d):
    """the link's travel forward"""
    return ROCK['out'] * math.sin(math.radians(rocker_turn(d)))


def _nose_lift(a, d):
    """how far the nose holds the link's end up at the cycle angle a, the link drawn d forward"""
    t = math.radians(a + NOSE['a'])
    y, z = YC - NOSE['r'] * math.sin(t), ZC + NOSE['r'] * math.cos(t)
    y0, y1 = PAD[0] - d, PAD[1] - d
    if y0 <= y <= y1:
        top = z + NOSE['rn']
    else:
        e = y0 - y if y < y0 else y - y1
        if e >= NOSE['rn']:
            return 0.0
        top = z + math.sqrt(NOSE['rn'] ** 2 - e * e)
    return max(0.0, top - PAD[2] + 0.02)


@lru_cache(maxsize=1)
def gone():
    """the angle at which the hook has let the pin go"""
    d = pull(FULL)
    for a in np.arange(0.0, 90.0, 0.25):
        if _nose_lift(a, d) >= HOOK + 0.02:
            return float(a)
    raise RuntimeError('the nose does not lift the hook off')


def pose(st):
    """-> rocker (deg), link's travel, link's end up (mm), latch (deg, + = the tooth up)"""
    a = st.cycle % 360.0
    d = drop(st)
    if 0.0 < a < gone():                     # the key is down here (the comb holds it), whether or not the state says so
        d = max(d, FULL)
    r = rocker_turn(d); p = pull(d); up = _nose_lift(a, p) if a else 0.0
    hooked = a < gone() if a else True
    lat = 0.0
    if hooked and p > PLAY:
        h = PIN[1] - PIV[1]
        lat = math.degrees(math.asin(min(1.0, (p - PLAY) / h)))
    if not hooked and p > PLAY + 0.2:
        up = max(up, HOOK)                   # it rests on the pin until the key comes up
    return r, p, up, lat


def _link_tf(m, p, up):
    y0, z0 = ROCK['piv'][0], ROCK['piv'][1] + ROCK['out']
    m = m if up <= 0 else rotx(m, math.degrees(math.asin(up / (PIN[0] - y0))), y0, z0)
    return m.translate((0, -p, ROCK['out'] * 0.0))


def _face_cam():
    import geo
    n = 288; c = CAM; V = []; F = []
    for i in range(n):
        th = 2 * math.pi * i / n; h = cam_h(360.0 * i / n) * _shift()
        for r, x in ((c['r0'], XC), (c['r1'], XC), (c['r1'], XC + c['t'] + h), (c['r0'], XC + c['t'] + h)):
            V.append((x, YC - r * math.cos(th), ZC + r * math.sin(th)))
    for i in range(n):
        j = (i + 1) % n
        for k in range(4):
            q = (k + 1) % 4; a, b, e, f = 4 * i + k, 4 * i + q, 4 * j + q, 4 * j + k
            F += [(a, b, e), (a, e, f)]
    F = np.array(F)
    try:
        m = geo.from_arrays(np.array(V, float), F)
    except ValueError:
        m = geo.from_arrays(np.array(V, float), F[:, ::-1])
    return m if m.volume() > 0 else geo.from_arrays(np.array(V, float), F[:, ::-1])


def _shift():
    import parts as PT
    return PT.LOCK_SHIFT


def hub():
    """the hub on the cycle shaft with the stop arm, the nose and the face cam, at rest"""
    m = cyl((XN[0], YC, ZC), (XC + CAM['t'], YC, ZC), 7.2, 48)
    m = m + box(XA[0], XA[1], YC - ARM['w'], YC + ARM['w'], ZC, ZC + ARM['r'])
    t = math.radians(NOSE['a']); c = (YC - NOSE['r'] * math.sin(t), ZC + NOSE['r'] * math.cos(t))
    m = m + Manifold.batch_hull([cyl((XN[0], YC, ZC), (XN[1], YC, ZC), 5.0, 32), cyl((XN[0], *c), (XN[1], *c), NOSE['rn'], 48)])
    m = m + _face_cam()
    m = m - cyl((XN[0] - 1, YC, ZC), (XC + 6.0, YC, ZC), 4.0, 32)
    return m - cyl(((XN[1] + XA[0]) / 2, YC - 8.0, ZC), ((XN[1] + XA[0]) / 2, YC + 8.0, ZC), 0.99, 16)


def link_mesh():
    y0, z0 = ROCK['piv'][0], ROCK['piv'][1] + ROCK['out']
    x0, x1 = LX; a, b = LINK_LOW; yj = (-42.0, -39.5)
    m = cyl((x0, y0, z0), (x1, y0, z0), 2.4, 24) + box(x0, x1, y0, y0 + 3.0, a, z0 + 1.2) + box(x0, x1, y0, yj[1], a, b)
    xs0, xs1 = 89.0, 91.0
    m = m + box(xs0, x1, *yj, a, b) + box(xs0, xs1, yj[0], -28.0, a, b) + box(xs0, xs1, -30.5, -28.0, a, LINK_Z[1]) + box(xs0, xs1, -30.5, PAD[1], *LINK_Z)
    m = m + box(xs0, xs1, PAD[0], PAD[1], PAD[2], LINK_Z[1])
    m = m + box(x0, x1, TSPR['y1'], TSPR['y1'] + 1.5, TSPR['z'] - 2.0, a + 0.1)             # the tab for the return spring
    yh = PIN[0] + 1.0 + PLAY
    m = m + box(xs0, xs1, yh, yh + 2.0, LINK_Z[0] - HOOK, LINK_Z[1])
    return m - cyl((x0 - 1, y0, z0), (x1 + 1, y0, z0), 1.05, 16)


def latch_mesh():
    x0, x1 = XA[0] + 0.1, XA[1] - 0.1
    m = Manifold.batch_hull([cyl((x0, *PIV), (x1, *PIV), 2.6, 32), cyl((x0, *PIN), (x1, *PIN), 2.2, 32)])
    m = m + box(x0, x1, PIV[0], YC - ARM['w'] - 0.02, TOOTH['z'], TOOTH['top']) + box(x0, x1, -19.0, PIV[0], 34.4, 37.0)
    return m - cyl((x0 - 1, *PIV), (x1 + 1, *PIV), 1.05, 16) - cyl((x0 - 1, *PIN), (x1 + 1, *PIN), 0.98, 16)


def rocker_mesh():
    x0, x1 = ROCK['x']; yp, zp = ROCK['piv']; b0, b1 = ROCK['bar']; zt = bar_top()
    m = box(ROCK['bar_x0'], x1, b0, b1, zt - 2.4, zt)
    m = m + Manifold.batch_hull([cyl((x0, yp, zp), (x1, yp, zp), 2.8, 24), box(x0, x1, b0, b1, zt - 5.0, zt - 0.01)])
    m = m + Manifold.batch_hull([cyl((x0, yp, zp), (x1, yp, zp), 2.8, 24), cyl((x0, yp, zp + ROCK['out']), (x1, yp, zp + ROCK['out']), 1.9, 24)])
    return m - cyl((x0 - 1, yp, zp), (x1 + 1, yp, zp), 1.05, 16) - cyl((x0 - 1, yp, zp + ROCK['out']), (x1 + 1, yp, zp + ROCK['out']), 0.98, 16)


def parts(st, Part, COL):
    import parts as PT
    out = []; grey = (110, 112, 120)
    a = st.cycle; rk, p, up, lat = pose(st)
    yp, zp = ROCK['piv']
    # ------------------------------------------------------------------------------------- the trip
    out.append(Part('cycle trip lever', 'levers', 'print', rotx(rocker_mesh(), rk, yp, zp), COL['pin'], 'trip_lever', 'PETG',
                    note='спуск цикла: балки рамок R и O жмут планку с 13,9 мм хода клавиши, верхнее плечо тянет тягу (ред. 0.27)', mov='trip'))
    x0, x1 = ROCK['x']
    zo = zp + ROCK['out']
    out.append(Part('cycle trip lever pin', 'levers', 'buy', rotx(cyl((x0, yp, zo), (LX[1] + 0.2, yp, zo), 1.0, 16), rk, yp, zp), COL['steel'], 'pin2x4', 'сталь',
                    'палец верхнего плеча спуска 2×4,2 мм, запрессован в плечо, на нём тяга (ред. 0.27)', mov='trip'))
    import shiftdrive as SD
    ys, zs = SD.TS['y'], SD.TS['z']
    px = (122.8, 125.2)
    post = box(*px, -226.2, -214.0, 0.0, 16.0) + box(*px, yp - 3.0, -226.0, 5.0, 16.0) + box(x0, px[1], yp + 2.95, yp + 5.6, 17.5, 23.0) + \
        box(*px, yp + 2.95, yp + 5.6, 15.0, 23.0)
    post = post + box(px[0], px[1], TSPR['y0'] - 3.0, TSPR['y0'], 15.0, TSPR['z'] + 2.2)
    post = post - cyl((px[0] - 1, ys, zs), (px[1] + 1, ys, zs), SD.TS['r'] + 0.08, 24) - cyl((px[0] - 1, yp, zp), (px[1] + 1, yp, zp), 0.98, 16)
    out.append(Part('cycle trip post', 'levers', 'print', post, grey, 'trip_post', 'PETG',
                    note='стойка качалки спуска: ось качалки, упор её верхнего плеча, третья опора вала регистра (ред. 0.27)'))
    out.append(Part('cycle trip pin', 'levers', 'buy', cyl((x0 - 0.9, yp, zp), (px[1], yp, zp), 1.0, 16) + cyl((x0 - 0.9, yp, zp), (x0 - 0.1, yp, zp), 1.8, 20), COL['steel'],
                    'rivet2x6', 'сталь', 'ось качалки спуска: штифт 2×5,3 с головкой, запрессован в стойку (ред. 0.27)'))
    out.append(Part('cycle trip link', 'levers', 'cut', _link_tf(link_mesh(), p, up).translate((0, 0, ROCK['out'] * (math.cos(math.radians(rk)) - 1.0))), COL['steel'], 'strip2x2_5', 'сталь',
                    'тяга спуска цикла: крючок на её конце ведёт палец защёлки, выступ ступицы вала снимает его (ред. 0.27)', mov='triplink'))
    dz = ROCK['out'] * (math.cos(math.radians(rk)) - 1.0)
    out.append(PT.spring('cycle trip spring', 'levers', (TSPR['x'], TSPR['y0'], TSPR['z']), (TSPR['x'], TSPR['y1'] - p, TSPR['z'] + dz), TSPR['r'], 'spring_c_3_2x0_25x12',
                         'пружина сжатия 3,2×0,25 мм, 12 витков, 13 мм в свободном виде: возвращает тягу и качалку спуска, 0,3 Н (ред. 0.27)', 'triplink',
                         a='cycle trip post', b='cycle trip link', st=st, wire=0.25))
    # ------------------------------------------------------------------------------------- the stop
    h = rotx(PT.cached('trip_hub', hub), a, YC, ZC)
    out.append(Part('cycle stop arm', 'drive', 'print', h, (200, 120, 60), 'stop_arm', 'PETG', mov='cycle',
                    note='ступица на цикловом валу: рычаг останова, выступ, снимающий крючок тяги, и торцевой кулачок запорной гребёнки (ред. 0.27)'))
    xm = (XN[1] + XA[0]) / 2
    out.append(Part('cycle stop arm pin', 'drive', 'buy', rotx(cyl((xm, YC - 7.0, ZC), (xm, YC + 7.0, ZC), 1.0, 16), a, YC, ZC), COL['steel'],
                    'pin2x14', 'сталь', 'штифт 2×14 сквозь ступицу рычага останова и цикловой вал (ред. 0.18g)', mov='cycle'))
    out.append(Part('cycle stop latch', 'drive', 'cut', rotx(latch_mesh(), lat, *PIV), COL['steel'], 'stop_latch', 'сталь',
                    note='защёлка цикла: лист 4 мм; зуб стоит перед рычагом останова, упорная грань с накладкой из полиуретана (ред. 0.27)', mov='latch'))
    out.append(Part('cycle stop latch hook pin', 'drive', 'buy', rotx(cyl((XN[0], *PIN), (XA[1] - 0.1, *PIN), 1.0, 24), lat, *PIV), COL['steel'], 'pin2x9', 'сталь',
                    'палец защёлки под крючок тяги 2×8,7 мм, запрессован (ред. 0.27)', mov='latch'))
    xp = (99.4, 103.0)                                                   # the post stands in front of the face cam (y < -10.6)
    y0p = -23.5
    post = box(xp[0], xp[1], y0p, -17.0, 0.0, 34.0)
    arm = Manifold.batch_hull([box(XA[1] + 2.2, xp[1], y0p, -17.0, 30.0, 40.5), cyl((XA[1] + 2.2, *PIV), (xp[1], *PIV), 2.8, 24)])
    post = post + arm + box(XA[0], xp[1], -21.0, -16.4, 37.05, 40.5)      # over the latch's tail: its rest stop
    post = post - cyl((XA[1], *PIV), (xp[1] + 1, *PIV), 0.98, 16)
    out.append(Part('cycle stop latch post', 'drive', 'print', post, grey, 'latch_post', 'PETG', note='стойка защёлки цикла на основании: ось и упор её хвоста (ред. 0.27)'))
    out.append(Part('cycle stop latch pin', 'drive', 'buy', cyl((XA[0] - 0.8, *PIV), (xp[1], *PIV), 1.0, 16) + cyl((XA[0] - 0.8, *PIV), (XA[0], *PIV), 1.8, 20), COL['steel'],
                    'rivet2x10', 'сталь', 'ось защёлки цикла: штифт 2×10,3 с головкой, запрессован в стойку (ред. 0.27)'))
    out.append(PT.spring('cycle stop latch spring', 'drive', (XA[1] + 0.1, *PIV), (XA[1] + 2.0, *PIV), 1.6, 'spring_t_3_2',
                         'пружина кручения 3,2×0,35 мм на оси защёлки цикла, ножки на защёлке и стойке, 3 Н·мм (ред. 0.27)', 'latch', wire=0.35))
    return out


def lock_link(x_run, y_run, zl):
    """the end of the lock link: from its run along X to the cam's face"""
    xf = XC + CAM['t'] + 0.03
    return box(xf, x_run, y_run[0], y_run[1], *zl) + box(xf, xf + FING['w'], y_run[0], FING['y1'], *FING['z'])


if __name__ == '__main__':
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: F401
    print('hook off at', gone(), 'deg; full pull', round(pull(FULL), 2))
    for s in (13.9, 14.5, 15.0, 15.5, 16.0):
        d = s - ROCK['s0']; h = PIN[1] - PIV[1]; lat = math.degrees(math.asin(max(0, pull(d) - PLAY) / h))
        print(s, 'rocker', round(rocker_turn(d), 2), 'pull', round(pull(d), 2), 'latch', round(lat, 1), 'tooth up', round(math.sin(math.radians(lat)) * (YC - ARM['w'] - PIV[0]), 2))
    print([(a, round(lock(float(a)), 2)) for a in (0, 5, 10, 20, 27, 340, 345, 350, 357, 360)])
