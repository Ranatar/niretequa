"""rev. 0.27: two shafts under the levers that the service keys turn (until 0.27 the model moved what they move by formula alone).

* the shift: the lever of the shift key presses a crank on a shaft under the levers' return bar; two arms on the shaft, one per
  side, draw the tier carriages 4.5 mm back by pins in slots. A torsion spring on the shaft brings them forward again.
* the spaces: either space lever presses its crank on a second shaft; two arms on it pull the wires to the read lock and to the
  hammer lock (the idle cycle). Until 0.27 the document led both wires from the follower of frame W -- which the 4u space does not
  move at all (w - 4 = 0)."""
import math
import numpy as np
import params as P
from geo import box, cyl, rotx, zcyl, union

# the shift's shaft: axis (y, z), radius; the arms' pins; the crank
TS = dict(y=P.KRS_Y, z=11.0, r=2.0, x=132.0, arm=10.5, xa=(125.6, 128.4), xl=(128.6, 131.2), pin=1.0, crank=20.0, tip=2.5, lx=-127.0)
PHI_T = math.degrees(math.asin(P.TIER_SHIFT / 2 / TS['arm']))
TS_LUG = (-207.0, -198.0)          # the lug under the shift key's lever (y)
# the spaces' shaft
IS = dict(y=-209.0, z=18.0, r=2.0, x=110.0, crank=16.0, tip=2.0, lx=106.88, lug=(-194.4, -188.0), sup=(-90.0, 0.0, 100.0))
IS_WIRE = dict(read=dict(x=70.0, pull=5.0), hammer=dict(x=78.0, pull=6.2))
IS_BLK = (-198.5, -194.5)          # the wires' stops (y)


def _lever_pt(y0, z0, frac, yk):
    """a point of a lever's underside at rest (y0, z0), the key at yk pressed by frac (parts.lever_move)"""
    import parts as PT
    k = dict(y=yk); a = math.radians(PT.lever_angle(k, frac)); zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2; yp = P.LEVER_PIVOT_Y
    dy, dz = y0 - yp, z0 - zc
    return yp + math.cos(a) * dy - math.sin(a) * dz, zc + math.sin(a) * dy + math.cos(a) * dz


def _press_angle(ax, crank, tip, e0, lug, zl, yk, frac):
    """the shaft's turn (deg) at which the crank's round tip touches the lever's lug from below"""
    p0 = np.array(_lever_pt(lug[0], zl, frac, yk)); p1 = np.array(_lever_pt(lug[1], zl, frac, yk))
    u = (p1 - p0) / np.linalg.norm(p1 - p0); n = np.array([-u[1], u[0]])            # up
    def gap(t):
        a = math.radians(e0 - t); c = np.array([ax[0] + crank * math.cos(a), ax[1] + crank * math.sin(a)])
        s = float(np.clip((c - p0) @ u, 0, np.linalg.norm(p1 - p0)))
        q = p0 + s * u - c
        return math.copysign(float(np.hypot(*q)), float(q @ n)) - tip       # (past the lug's end the tip stands on its edge)
    if gap(0.0) >= 0.0:
        return 0.0
    lo, hi = 0.0, 60.0
    for _ in range(50):
        m = 0.5 * (lo + hi)
        if gap(m) < 0.0:
            lo = m
        else:
            hi = m
    return hi


def _fit(ax, crank, tip, lug, yk, total):
    """the crank's rest angle and the lug's bottom: touching at rest (0.05 off), `total` deg at the end of the stroke"""
    lo, hi = -10.0, 40.0
    for _ in range(40):
        e0 = 0.5 * (lo + hi)
        zl = ax[1] + crank * math.sin(math.radians(e0)) + tip + 0.05
        if _press_angle(ax, crank, tip, e0, lug, zl, yk, 1.0) > total:
            lo = e0
        else:
            hi = e0
    return e0, zl


_F = {}


def tier_fit():
    if 't' not in _F:
        import parts as PT
        yk = next(k for k in PT.key_list() if k['id'] == 'shift')['y']
        # the crank's length gives the whole turn: 2 PHI_T
        lo, hi = 10.0, 30.0
        for _ in range(40):
            c = 0.5 * (lo + hi); e0 = PHI_T; zl = TS['z'] + c * math.sin(math.radians(e0)) + TS['tip'] + 0.05
            y1 = TS['y'] + c
            if _press_angle((TS['y'], TS['z']), c, TS['tip'], e0, (y1 - 2.6, y1 + 4.0), zl, yk, 1.0) > 2 * PHI_T:
                lo = c
            else:
                hi = c
        _F['t'] = dict(crank=c, e0=e0, zl=zl, lug=(y1 - 2.6, y1 + 4.0), yk=yk)
    return _F['t']


def tier_turn(st):
    """the shift shaft's turn from its middle (deg, + = carriages back)"""
    return math.degrees(math.asin((st.tier - 0.5) * P.TIER_SHIFT / TS['arm']))


def idle_fit():
    if 'i' not in _F:
        c = IS['crank']; e0 = 12.0; zl = IS['z'] + c * math.sin(math.radians(e0)) + IS['tip'] + 0.05
        _F['i'] = dict(e0=e0, zl=zl, full=_press_angle((IS['y'], IS['z']), c, IS['tip'], e0, IS['lug'], zl, P.SPACE_Y, 1.0))
    return _F['i']


def idle_turn(st):
    """the spaces' shaft (deg from rest): the pressed space, or the locks' own state"""
    f = idle_fit(); t = f['full'] * max(st.lock_read, st.lock_hammer)
    for n in (-1, 44):
        v = st.pressed.get(n, 0.0)
        if v:
            t = max(t, _press_angle((IS['y'], IS['z']), IS['crank'], IS['tip'], f['e0'], IS['lug'], f['zl'], P.SPACE_Y, v))
    return t


def lever_lug(k):
    """what the levers of the shift key and of the spaces get underneath"""
    x, t = k['lx'], P.LEVER_T / 2
    if k['id'] == 'shift':
        f = tier_fit(); return box(x - t, x + t, *f['lug'], f['zl'], P.LEVER_Z0 + 0.5)
    if k['kind'] == 'space':
        return box(x - t, x + t, *IS['lug'], idle_fit()['zl'], P.LEVER_Z0 + 0.5)
    return None


def carriage_lug(sx):
    """on a tier carriage's rear strip: up, back over the shaft, a slot for the arm's pin"""
    x0, x1 = sorted((sx * TS['xl'][0], sx * TS['xl'][1])); zp = TS['z'] + TS['arm']; y0 = TS['y'] - P.TIER_SHIFT / 2
    m = box(x0, x1, -236.0, -231.0, 0.0, zp + 3.0) + box(x0, x1, -236.0, y0 + 3.2, zp - 3.4, zp + 3.0)
    dz = TS['arm'] * (1 - math.cos(math.radians(PHI_T)))
    return m - union([cyl((x0 - 1, y0, z), (x1 + 1, y0, z), TS['pin'] + 0.05, 24) for z in np.linspace(zp - dz, zp, 6)]) - \
        box(x0 - 1, x1 + 1, y0 - TS['pin'] - 0.05, y0 + TS['pin'] + 0.05, zp - dz, zp)


def _pin_x(x0, x1, y, z, ax, t):
    return rotx(cyl((x0, y, z), (x1, y, z), 1.0, 16), t, *ax)


def parts(st, Part, COL):
    import parts as PT
    out = []
    grey = (110, 112, 120)
    # ---------------------------------------------------------------- the shift
    y, z, r = TS['y'], TS['z'], TS['r']; ax = (y, z); phi = tier_turn(st); f = tier_fit()
    out.append(Part('tier shaft', 'bails', 'buy', rotx(cyl((-TS['x'], y, z), (TS['x'] - 2.4, y, z), r, 24), -phi, *ax), COL['steel'], 'rod4x262', 'сталь',
                    'вал регистра 4 мм, 262 мм, под планкой возвратных пружин: рычаг регистра поворачивает его, плечи везут салазки (ред. 0.27)', mov='tshaft'))
    for sx in (-1, 1):
        x0, x1 = sorted((sx * TS['xa'][0], sx * TS['xa'][1]))
        m = cyl((x0, y, z), (x1, y, z), 4.2, 32) + box(x0, x1, y - 2.0, y + 2.0, z, z + TS['arm']) + cyl((x0, y, z + TS['arm']), (x1, y, z + TS['arm']), 2.3, 24)
        if sx < 0:
            e = math.radians(f['e0'] - PHI_T); q = (y + f['crank'] * math.cos(e), z + f['crank'] * math.sin(e))
            from geo import Manifold
            m = m + Manifold.batch_hull([cyl((x0, y, z), (x1, y, z), 3.2, 24), cyl((x0, *q), (x1, *q), TS['tip'], 48)])
        m = m - cyl((x0 - 1, y, z), (x1 + 1, y, z), r, 24) - cyl((x0 - 1, y, z + TS['arm']), (x1 + 1, y, z + TS['arm']), 0.98, 16) - \
            cyl(((x0 + x1) / 2, y - 6.0, z), ((x0 + x1) / 2, y + 6.0, z), 0.74, 12)
        nm = 'tier crank' if sx < 0 else 'tier arm'
        out.append(Part(nm, 'bails', 'print', rotx(m, -phi, *ax), COL['pin'], 'tier_crank' if sx < 0 else 'tier_arm', 'PETG',
                        note=('кривошип регистра: рычаг клавиши жмёт его вниз, плечо с пальцем ведёт левые салазки (ред. 0.27)' if sx < 0 else
                              'плечо вала регистра: палец ведёт правые салазки (ред. 0.27)'), mov='tshaft'))
        xo = TS['xl'][1] - 0.1
        p0, p1 = sorted((sx * TS['xa'][0], sx * xo))
        out.append(Part(f'{nm} pin', 'bails', 'buy', rotx(cyl((p0, y, z + TS['arm']), (p1, y, z + TS['arm']), TS['pin'], 24), -phi, *ax), COL['steel'], 'pin2x6', 'сталь',
                        'палец плеча вала регистра 2×5,5 мм, запрессован в плечо, ходит в пазу ушка салазок (ред. 0.27)', mov='tshaft'))
        xm = (x0 + x1) / 2
        out.append(Part(f'{nm} key', 'bails', 'buy', rotx(cyl((xm, y - 4.1, z), (xm, y + 4.1, z), 0.75, 12), -phi, *ax), COL['steel'], 'pin1_5x8', 'сталь',
                        'штифт 1,5×8 мм сквозь ступицу и вал регистра (ред. 0.27)', mov='tshaft'))
        xc = sorted((sx * 110.1, sx * 110.7))
        out.append(Part(f'tier shaft clip {sx:+d}', 'bails', 'buy', cyl((xc[0], y, z), (xc[1], y, z), 3.6, 24) - cyl((xc[0] - 1, y, z), (xc[1] + 1, y, z), r, 24),
                        COL['steel'], 'eclip3_2', 'сталь', 'стопорное кольцо DIN 6799 3,2 на валу регистра изнутри стойки (ред. 0.27)', mov='tshaft'))
    out.append(PT.spring('tier spring', 'bails', (-125.2, y, z), (-118.6, y, z), 4.0, 'spring_t_8x0_8',
                         'пружина кручения 8×0,8 мм на валу регистра: ножка на кривошипе, ножка на стойке; возвращает салазки, 30 Н·мм (ред. 0.27)', 'tshaft', wire=0.8))
    # ---------------------------------------------------------------- the spaces
    y, z, r = IS['y'], IS['z'], IS['r']; ax = (y, z); t = idle_turn(st); f = idle_fit()
    out.append(Part('idle shaft', 'levers', 'buy', rotx(cyl((-IS['x'], y, z), (IS['x'], y, z), r, 24), -t, *ax), COL['steel'], 'rod4x220', 'сталь',
                    'вал холостого цикла 4 мм, 220 мм: его поворачивает любой из пробелов (ред. 0.27)', mov='ishaft'))
    e = math.radians(f['e0'])
    from geo import Manifold
    for sx in (-1, 1):
        x0, x1 = sx * IS['lx'] - 1.5, sx * IS['lx'] + 1.5
        q = (y + IS['crank'] * math.cos(e), z + IS['crank'] * math.sin(e))
        m = cyl((x0, y, z), (x1, y, z), 4.2, 32) + Manifold.batch_hull([cyl((x0, y, z), (x1, y, z), 3.0, 24), cyl((x0, *q), (x1, *q), IS['tip'], 48)])
        m = m - cyl((x0 - 1, y, z), (x1 + 1, y, z), r, 24) - zcyl(sx * IS['lx'], y, z - 6.0, z + 6.0, 0.74, 12)
        out.append(Part(f'idle crank {sx:+d}', 'levers', 'print', rotx(m, -t, *ax), COL['pin'], 'idle_crank', 'PETG',
                        note='кривошип вала холостого цикла под рычагом пробела (ред. 0.27)', mov='ishaft'))
        out.append(Part(f'idle crank key {sx:+d}', 'levers', 'buy', rotx(zcyl(sx * IS['lx'], y, z - 4.1, z + 4.1, 0.75, 12), -t, *ax), COL['steel'], 'pin1_5x8', 'сталь',
                        'штифт 1,5×8 мм сквозь ступицу и вал холостого цикла (ред. 0.27)', mov='ishaft'))
        xs = IS['sup'][-1 if sx > 0 else 0]; xc = sorted((xs + sx * 3.1, xs + sx * 3.7))
        out.append(Part(f'idle shaft clip {sx:+d}', 'levers', 'buy', cyl((xc[0], y, z), (xc[1], y, z), 3.6, 24) - cyl((xc[0] - 1, y, z), (xc[1] + 1, y, z), r, 24),
                        COL['steel'], 'eclip3_2', 'сталь', 'стопорное кольцо DIN 6799 3,2 на валу холостого цикла снаружи стойки (ред. 0.27)', mov='ishaft'))
    for i, xs in enumerate(IS['sup']):
        m = box(xs - 3.0, xs + 3.0, y - 4.0, y + 4.0, 0.0, z + 4.0) - cyl((xs - 4, y, z), (xs + 4, y, z), r + 0.05, 24)
        out.append(Part(f'idle shaft post {i}', 'levers', 'print', m, grey, 'idle_post', 'PETG', note='стойка вала холостого цикла на основании (ред. 0.27)'))
    full = f['full']
    xa = [IS_WIRE[k]['x'] for k in ('read', 'hammer')]
    xh = (min(xa) - 2.0, max(xa) + 2.0)
    m = cyl((xh[0], y, z), (xh[1], y, z), 4.2, 32)
    a0 = full / 2                                                    # an arm hangs `a0` back at rest, `a0` forward at the end
    ends = {}
    for nm, w in IS_WIRE.items():
        L = w['pull'] / (2 * math.sin(math.radians(full / 2)))
        c = (y + L * math.sin(math.radians(a0)), z - L * math.cos(math.radians(a0)))
        m = m + Manifold.batch_hull([cyl((w['x'] - 1.5, y, z), (w['x'] + 1.5, y, z), 2.6, 24), cyl((w['x'] - 1.5, *c), (w['x'] + 1.5, *c), 1.7, 24)])
        ends[nm] = (w['x'], c[0], c[1])
    m = m - cyl((xh[0] - 1, y, z), (xh[1] + 1, y, z), r, 24) - zcyl(sum(xa) / 2, y, z - 6.0, z + 6.0, 0.74, 12)
    for nm, (x, cy, cz) in ends.items():
        m = m - cyl((x - 2, cy, cz), (x + 2, cy, cz), 0.62, 16) - box(x - 0.4, x + 0.4, cy, cy + 3.0, cz - 0.5, cz + 0.5)
    out.append(Part('idle wire arms', 'levers', 'print', rotx(m, -t, *ax), COL['pin'], 'idle_arms', 'PETG',
                    note='плечи вала холостого цикла: тянут тросы запоров чтения и удара (ред. 0.27)', mov='ishaft'))
    out.append(Part('idle wire arms key', 'levers', 'buy', rotx(zcyl(sum(xa) / 2, y, z - 4.1, z + 4.1, 0.75, 12), -t, *ax), COL['steel'], 'pin1_5x8', 'сталь',
                    'штифт 1,5×8 мм сквозь ступицу плеч и вал холостого цикла (ред. 0.27)', mov='ishaft'))
    y0, y1 = IS_BLK
    zz = [c[2] for c in ends.values()]
    blk = box(xh[0] - 1.0, xh[1] + 1.0, y0, y1, 0.0, max(zz) + 3.0)
    for nm, (x, cy, cz) in ends.items():
        zw = cz + 0.1
        blk = blk - cyl((x, y0 - 1, zw), (x, y1 + 1, zw), 1.58, 20)
        p = PT.turn_yz((x, cy, cz), -t, *ax)
        out.append(Part(f'{nm} lock wire anchor', 'levers', 'buy', cyl((x - 1.4, p[1], p[2]), (x + 1.4, p[1], p[2]), 0.6, 12) + cyl((x, p[1], p[2]), (x, y0 + 0.2, zw), 0.3, 8),
                        COL['steel'], 'cable_end', 'сталь', f'наконечник троса запора {"чтения" if nm == "read" else "удара"} в плече вала холостого цикла (ред. 0.27)', mov='ishaft'))
        out.append(Part(f'{nm} lock key sheath stop', 'levers', 'buy', cyl((x, y0, zw), (x, y1 + 2.0, zw), 1.6, 20) - cyl((x, y0 - 1, zw), (x, y1 + 3.0, zw), 0.55, 12),
                        COL['steel'], 'sheath_ferrule', 'сталь', f'упор оболочки троса запора {"чтения" if nm == "read" else "удара"} у вала холостого цикла (ред. 0.27)'))
    out.append(Part('idle wire block', 'levers', 'print', blk, grey, 'idle_wire_block', 'PETG', note='колодка упоров оболочек тросов запоров на основании (ред. 0.27)'))
    return out
