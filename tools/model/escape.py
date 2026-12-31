"""rev. 0.9c: the escapement with backspace, back-a-letter and the +-u lever (section "Забой и назад на литеру").

Plan view, angles CCW from +X about the wheel axis ESC; the wheel's forward turn (carriage spring, carriage -X) is
CCW. The wheel is a ratchet of 60 teeth, 10 mm thick: lower tier z 66..71, upper tier 71..76. Every tooth has a radial
face that looks CCW (at angles 6k + rot) and a slope rising CCW from the root (r 18) to the tip (r 20.5).

* holding dog D: a radial slider at 90 deg (back); its tip sits in the gap CCW of a face and touches it, so the wheel
  cannot go forward; it rides up the slopes when the wheel goes back.
* movable stop U: a drum (r 9.55, steel tape from the W link: exactly 6 deg per unit) with an arm and a finger in the
  lower tier at 186 + 6 (w - 4 + pm) deg; the finger is a radial slider, 3 mm out of the teeth at rest.
* +-u: an eccentric under the W link's bellcrank moves rod X by one unit (parts.escape_link).
The parts are built in this design frame and mirrored (x -> -x) into the machine: there the wheel goes forward CW,
as the rack below the pinion turns it when the carriage moves -X.
* back arm B: above the wheel; a pawl in the upper tier, held out of the teeth at rest by a guard; two ball studs at
  r 13 for the links. Turning CW, the pawl drops in after 0.6 deg, meets a face at 1.2 deg and turns the wheel back.
* memory arm M: above B; it carries a coupling wedge (upper tier) and a holding pawl in a fixed ratchet sector. On a
  release the wedge couples M to the wheel, so M goes forward with it by 6 w; the holding pawl keeps it there. For
  back-a-letter the wedge couples M again and the holding pawl lets go: the wheel goes back with M until M meets its
  zero stop, that is by 6 w (plus 1.2 deg of the wedge's play, so the dog falls in; the wheel comes forward onto it).
* rockers: the tails of the backspace and back-a-letter levers carry pins in slots of two rockers on one shaft
  (y 30, z 50.5); their lower arms pull two links with ball ends to B's studs. The backspace rocker meets a stop after
  1.4 teeth of B; the back-a-letter link has a spring for the rest of the stroke."""
import math
import numpy as np
from shapely.geometry import Polygon
from shapely import affinity
import params as P
import geo
from geo import box, cyl, zcyl, union, rotz
import escsw as SW

ESC = (0.0, 116.05)
TEETH = 60
PITCH = 360.0 / TEETH
R_ROOT, R_TIP = 18.0, 20.5
Z_W = (66.0, 76.0)                 # wheel
Z_LO, Z_UP = (66.0, 71.0), (71.0, 76.0)
TH_D = 90.0                        # dog
REL_LIFT = 3.0                     # rev. 0.11: the carriage release draws the dog 3 mm out (teeth 2.5 mm deep)
TH_U0 = 162.0                      # U finger at w = 0 (the rest is at 4 teeth: 186 deg)
TH_B = 0.0                         # face that B's pawl meets
B_CATCH = 5.4                      # deg of B before its pawl meets the face
B_DROP = 4.6                       # deg of B before the guard pin lets the pawl in
TH_M = 300.0                       # M at zero (memory 0)
M_PLAY = 1.2                       # play of the coupling wedge (deg)
Z_B = (62.8, 65.6)                 # B under the wheel; its pawl reaches up into the lower tier
Z_M = (81.2, 84.0)                 # M over U; its wedge reaches down into the upper tier
Z_MH = (78.7, 80.9)                # M's holding pawl and the fixed sector (at U's arm level, away from its sweep)
Z_UD = (76.5, 78.5)                # U drum over the wheel (tape)
Z_UA = (78.7, 80.9)                # U arm; its finger reaches down into the upper tier
UF_CAP = 1.0                       # rev. 0.16i: the steel cap of U's finger (lies on the ledges of the arm's groove)
R_DRUM = 9.549                     # 6 deg per mm of the W link (1 unit = 1 mm)
STUD = {'bksp': (19.0, -60.0), 'back': (10.0, -11.0)}   # (r, deg, design frame) of the ball studs at rest: back on B,
                                                        # backspace on its own arm K that pushes B
STUD_Z = {'bksp': 56.6, 'back': 56.3}
Z_K = (59.6, 62.4)                 # backspace arm K, between the plate and B
# rockers on axes along Y behind the levers' tails; a pin along Y in each tail runs in a slot of the input arm
ROCK = dict(z=50.5, xa={'bksp': 116.0, 'back': 136.0}, xpin={'bksp': 124.0, 'back': 131.0},
            yin={'bksp': (25.0, 27.0), 'back': (28.0, 30.0)}, yout=(31.0, 33.0), yball={'bksp': 28.3, 'back': 35.5},
            r_out={'bksp': 9.0, 'back': 30.0}, up={'bksp': False, 'back': True})
TAIL_PIN = dict(y=(22.0, {'bksp': 27.4, 'back': 30.4}), z=50.5)
BKSP_DEG = B_CATCH + 1.2 * PITCH    # the wheel goes back 1.2 teeth, the dog falls in after one


def sec(r0, r1, a0, a1, z0, z1):
    """Annular sector about the wheel axis, angles CCW from +X."""
    return geo.sector_xy(ESC[0], ESC[1], r0, r1, 90.0 - a1, 90.0 - a0, z0, z1)


def slope_r(da):
    """Radius of the tooth surface da deg CCW of a face (0 <= da < 6)."""
    return R_ROOT + (R_TIP - R_ROOT) * (da % PITCH) / PITCH


def wheel_profile(rot):
    """The wheel's outline (shapely) at rotation rot (deg)."""
    pts = []
    for k in range(TEETH):
        a0 = math.radians(k * PITCH + rot); a1 = math.radians((k + 1) * PITCH + rot)
        pts.append((ESC[0] + R_ROOT * math.cos(a0), ESC[1] + R_ROOT * math.sin(a0)))
        pts.append((ESC[0] + R_TIP * math.cos(a1 - 1e-3), ESC[1] + R_TIP * math.sin(a1 - 1e-3)))
    return Polygon(pts)


def P2(r, a):
    a = math.radians(a)
    return (ESC[0] + r * math.cos(a), ESC[1] + r * math.sin(a))


def tip_shape(face, play=0.0, r_out=23.5, w_cw=4.0, w_ccw=6.0, slope_gap=0.2):
    """Tip that fills the gap CCW of the face at angle `face`: its CW edge on the face (touching), its underside
    0.2 mm over the slope, shifted CCW by `play` deg; above the tooth tips it widens."""
    pts = [P2(R_ROOT + 0.35, face), P2(20.75, face), P2(20.75, face - w_cw), P2(r_out, face - w_cw), P2(r_out, face + w_ccw),
           P2(20.75, face + w_ccw)]
    n = 24
    for i in range(n + 1):
        th = face + w_ccw - w_ccw * i / n
        r = slope_r(min(th - face + play, PITCH - 1e-6)) + slope_gap if th - face + play < PITCH else 20.75
        pts.append(P2(min(max(r, R_ROOT + 0.35), 20.75), th))
    return Polygon(pts).buffer(0)


def extrude(g, z0, z1):
    return geo.shapely_to_cs(g).extrude(z1 - z0).translate((0, 0, z0))


PIN_PHASE = 0.173          # rev. 0.15: the pinion's teeth set into the rack's gaps (escape.py search: pin_phase.py)


def wheel_rot(st):
    return -math.degrees((st.car - P.CAR_X_START) / 5.053)


def b_angle(st):
    """B's CW turn (deg) from the two keys: backspace 1.4 teeth; back-a-letter to M's zero stop (6 w + play).
    rev. 0.17: the back link takes up SW.LOST mm first (the switches are done meanwhile), then pulls B; at M's zero
    stop B stops and the link's spring takes the rest of the stroke"""
    fb = st.pressed.get(46, 0.0); fk = st.pressed.get(47, 0.0)
    w = st.esc_mem
    return max(BKSP_DEG * fb, min(B_CATCH + PITCH * w + M_PLAY, back_beta(fk)))


_BB = {}


def back_beta(f):
    """B's turn from the back-a-letter key at travel f with the link's lost motion (rigid otherwise)"""
    if f <= 0:
        return 0.0
    k = round(f, 4)
    if k not in _BB:
        L = _link_len('back') + SW.LOST
        A = rocker_ball('back', rocker_phi('back', f))
        if np.linalg.norm(stud_world('back', 0.0) - A) <= L:
            _BB[k] = 0.0
        else:
            lo, hi = 0.0, 300.0
            for _ in range(60):
                m = (lo + hi) / 2
                if np.linalg.norm(stud_world('back', m) - A) > L:
                    lo = m
                else:
                    hi = m
            _BB[k] = lo
    return _BB[k]


def dog_lift(rot):
    """Radial lift of the dog so its tip clears the wheel at rotation rot (0 at a whole tooth)."""
    tip = tip_shape(TH_D)
    wp = wheel_profile(rot)
    lo, hi = 0.0, 3.0
    if tip.intersection(wp).area < 1e-5:
        return 0.0
    for _ in range(20):
        mid = (lo + hi) / 2
        if affinity.translate(tip, 0, mid).intersection(wp).area < 1e-5:
            hi = mid
        else:
            lo = mid
    return hi


def MIR(m):
    """Design frame -> machine (mirror about the plane x = ESC x = 0)."""
    return m.mirror((1, 0, 0))


DOG_TAIL = 30.0                       # rev. 0.17: the dog's tail ends 30 mm behind the wheel's axis (was 27.6)
DOG_STOP = 36.0                       # the sheaths' stop (was at 33; 1 mm before the case's bay)
DOG_WIRES = {'release': 69.0, 'cycle': 73.0}
RET_TAPE_X = -34.0                    # rev. 0.16f: the free end of U's return tape at rest (machine X)
RET_POST_X = -126.0                   # its spring's post on the frame's back member (machine X of the post's face)


def spr_(out, name, group, p0, p1, r, bom, note, mov, a, b, st, wire=0.3):
    """rev. 0.16e (springs): parts.spring in the design frame (mirrored into the machine like the rest)"""
    import parts as PT
    q0, q1 = np.array(p0, float) * (-1, 1, 1), np.array(p1, float) * (-1, 1, 1)
    out.append(PT.spring(name, group, q0, q1, r, bom, note, mov, a=a, b=b, st=st, wire=wire))


def parts(st, Part, COL, cached):
    x, y = ESC
    zr = P.CAR_RAIL_LO[1]
    out = []
    rot = wheel_rot(st)
    def add(name, kind, mesh, color, bom, mat, note='', mov='fixed', design=True):
        out.append(Part(name, 'esc', kind, MIR(mesh) if design else mesh, color, bom, mat, note=note, mov=mov))
    # ---- wheel and pinion
    def wheel():
        pin = geo.gear_profile(10, 1.0106, x, y, phase=PIN_PHASE).extrude(6).translate((0, 0, zr - 2))
        w = geo.ratchet_profile(TEETH, R_ROOT, R_TIP, x, y).extrude(Z_W[1] - Z_W[0]).translate((0, 0, Z_W[0]))
        m = pin + w + zcyl(x, y, Z_W[0], zr - 2, 6, 24)
        return m - zcyl(x, y, 20, 120, 2.05, 16)
    add('escapement wheel and pinion', 'print', rotz(cached('escw', wheel), rot, x, y), COL['esc'], 'esc_wheel', 'PETG',
        'храповое колесо 60 зубьев толщиной 10 мм (два этажа) и шестерня z = 10 одной деталью', 'esc')
    add('escapement shaft', 'buy', zcyl(x, y, 20, zr + 8, 2.0, 16), COL['steel'], 'rod4x80', 'сталь')
    # ---- bracket
    def bracket():
        pp = P2(31.0, 160.0)                       # front post, clear of B, U, M and D
        br = box(pp[0] - 3, x + 34, y - 6, y + 34, 20, 24)
        br = br + box(pp[0] - 3, pp[0] + 3, pp[1] - 3, pp[1] + 3, 20, 102)
        br = br + box(pp[0] - 3, x + 34, y - 12, y + 34, 50, 54) - zcyl(x, y, 49, 55, 4.0, 32)
        br = br + box(pp[0] - 3, x + 34, y - 6, y + 34, 98, 102)
        br = br + box(x + 6, x + 12, y + 28, y + 34, 20, 102)                              # back post
        br = br + box(x - 6, x - 2.2, y + 24, y + 30, 64, 78) + box(x + 2.2, x + 6, y + 24, y + 30, 64, 78) + \
            box(x - 6, x + 12, y + 24, y + 30, Z_W[1] - 0.35, 80)                                      # the dog's channel
        br = br + box(x - 6, x + 6, y + 24, y + 30, 64, Z_W[0] + 0.4)                      # rev. 0.26: its floor (the dog hung on its wires)
        br = br - zcyl(x, y, 19, 121, 2.1, 16)
        for r_g, a_g in SW.GUARD['rods']:                                # rev. 0.17: the guard's rods go in from above
            cg = P2(r_g, a_g)
            br = br - zcyl(cg[0], cg[1], 97, 103, 1.95, 20)
        br = br + SW.mcord_post()                                      # rev. 0.18g: the post of M's return spring
        r_, a_, hw = SW.SECTOR['stem']; c = P2(r_, a_)                 # rev. 0.17: the sector's stem slides in the top plate
        return br - box(c[0] - hw - 0.15, c[0] + hw + 0.15, c[1] - hw - 0.15, c[1] + hw + 0.15, 97, 103)
    add('escapement bracket', 'print', cached('escBR18g', bracket), (110, 112, 120), 'esc_bracket', 'PETG',
        'кронштейн спуска: передняя стойка слева, задняя стойка с направляющей собачки, плиты 50 и 98 мм; с ним одной деталью стойка пружины возврата M (ред. 0.18g)')
    # ---- holding dog
    lift = dog_lift(rot % PITCH if abs((rot % PITCH) - PITCH) > 1e-6 else 0.0)
    lift = max(lift, REL_LIFT * st.car_release, REL_LIFT * st.dog_out)   # rev. 0.11: the release wire; 0.17: the cycle's
    def dog():
        dg = extrude(tip_shape(TH_D, r_out=23.5, w_cw=1.6, w_ccw=2.0), Z_W[0] + 0.5, Z_W[1] - 0.5)
        dg = dg + box(x - 2.0, x + 2.0, y + 23.0, y + DOG_TAIL, Z_W[0] + 0.5, Z_W[1] - 0.5)
        # rev. 0.17: two wires in the tail, each in its own pocket (3.2 mm longer than its end): the carriage release's
        # (z 69) and the cycle's (z 73); either draws the dog out and the other's end stays. The dog's spring (round the
        # release wire) from the tail's back face to the sheaths' stop -- 7 mm, 4 at the release
        for zw in DOG_WIRES.values():
            dg = dg - cyl((x, y + DOG_TAIL - 6.8, zw), (x, y + DOG_TAIL - 1.6, zw), 1.1, 16) - \
                cyl((x, y + DOG_TAIL - 1.7, zw), (x, y + DOG_TAIL + 1.0, zw), 0.6, 12)
        return dg
    add('escapement dog', 'print', cached('escD2', dog).translate((0, lift, 0)), COL['esc'], 'esc_dog', 'PETG',
        'держащая собачка: ползун в направляющей за колесом, пружина 0,3 Н; в хвосте гнёзда двух тросов (ред. 0.17)', 'escdog')
    # rev. 0.11: carriage release: a Bowden wire on the dog's tail, its sheath on a tab of the back post; the key that
    # pulls it is on the front frame (parts.carriage_release). rev. 0.17: the cycle's wire beside it (cam escD)
    for nm_, key_, pull_, what_ in (('dog release wire end', 'release', st.car_release, 'троса освобождения каретки'),
                                    ('dog cycle wire end', 'cycle', st.dog_out, 'троса D от кулачка escD (выводит собачку на время подачи)')):
        zw = DOG_WIRES[key_]
        e_ = cyl((x, y + DOG_TAIL - 3.6, zw), (x, y + DOG_TAIL - 1.6, zw), 1.0, 12) + cyl((x, y + DOG_TAIL - 1.6, zw), (x, y + DOG_STOP - 0.5 - REL_LIFT, zw), 0.35, 8)
        add(nm_, 'buy', e_.translate((0, REL_LIFT * pull_, 0)), COL['steel'], 'cable_end', 'сталь',
            f'наконечник {what_} в гнезде хвоста собачки (ред. 0.17)', 'escdog')
    zr_ = DOG_WIRES['release']
    spr_(out, 'escapement dog spring', 'esc', (x, y + DOG_TAIL + lift + 0.05, zr_), (x, y + DOG_STOP - 0.05, zr_), 1.5, 'spring_c_3x7',
         'пружина сжатия 3×0,3 мм, 7 мм, на тросе освобождения между собачкой и упором оболочек, 0,3 Н (ред. 0.16e)', 'escdog',
         'escapement dog', 'dog release sheath stop', st)
    def tab():
        t_ = box(x - 3.0, x + 12.0, y + DOG_STOP, y + DOG_STOP + 2.0, 66.0, 76.0) + box(x + 6.0, x + 12.0, y + 33.0, y + DOG_STOP, 66.0, 76.0)   # in a slot of the back post, 1 mm
        for zw in DOG_WIRES.values():
            t_ = t_ - cyl((x, y + DOG_STOP - 1.0, zw), (x, y + DOG_STOP + 3.0, zw), 0.8, 12)
        return t_
    add('dog release sheath stop', 'print', cached('escDT', tab), (110, 112, 120), 'release_stop', 'PETG',
        'упор оболочек двух тросов собачки (освобождение каретки и цикл) на задней стойке кронштейна спуска (ред. 0.17)')
    # ---- U: drum (tape), arm with a slot, finger slider
    s_w = max(st.frames.get('W', 0.0), st.frames.get('Wr', 0.0))     # rev. 0.10: frame W (spaces) or the W wire
    th_u = TH_U0 + PITCH * (4 + s_w + st.pm_u)
    def ustop():
        d = zcyl(x, y, *Z_UD, R_DRUM, 64) + zcyl(x, y, Z_UD[1], Z_UA[1], 9.0, 48)
        # rev. 0.16i: the finger hung in the slot by friction (free in Z, 0.3 mm to M over it). Now a groove 3.8 mm wide
        # and 1 mm deep runs along the slot's top; a steel cap on the finger's block (put on from above once the finger
        # is in the slot from below, a pin pressed through it into the block) lies on the groove's ledges along its whole
        # length. The arm is wider by the slot (6.4 mm): the walls by the slot are 1.95 mm (were 1.25), by the groove 1.3
        arm = box(x + 4.0, x + 34.0, y - 2.5, y + 2.5, *Z_UA) + box(x + 19.0, x + 34.0, y - 3.2, y + 3.2, *Z_UA)
        arm = arm - box(x + 21.0, x + 32.5, y - 1.25, y + 1.25, Z_UA[0] - 1, Z_UA[1] + 1) - \
            box(x + 21.0, x + 32.5, y - 1.9, y + 1.9, Z_UA[1] - UF_CAP, Z_UA[1] + 1)
        return (d + arm) - zcyl(x, y, Z_UD[0] - 1, Z_UA[1] + 1, 6.1, 32)
    add('escapement stop', 'print', rotz(cached('escU', ustop), th_u, x, y), COL['esc'], 'esc_stop', 'PETG',
        'переставной упор U: барабан R 9,55 мм под ленту от тяги W (6° на единицу), рычаг с пазом под палец', 'followW')
    # rev. 0.16h (axial stops): U's drum turned on the wheel's hub with 0.5 mm under it and 0.3 over its arm: shims
    for nm_, z0_, z1_ in (('escapement shim wheel-U', Z_W[1] + 0.05, Z_UD[0] - 0.05), ('escapement shim U-M', Z_UA[1] + 0.05, Z_M[0] - 0.05)):
        add(nm_, 'buy', zcyl(x, y, z0_, z1_, 9.0, 48) - zcyl(x, y, z0_ - 1, z1_ + 1, 6.1, 32), COL['steel'], 'shim12x18x%s' % ('0_4' if 'wheel' in nm_ else '0_2'), 'сталь',
            'шайба на ступице колеса спуска (ред. 0.16h)')
    def ufinger():
        f = extrude(tip_shape(0.0, r_out=21.6, w_cw=1.2, w_ccw=2.2), Z_UP[0] + 0.3, Z_UD[0] - 0.2)
        f = f + box(x + 21.2, x + 28.8, y - 1.2, y + 1.2, Z_UA[0], Z_UA[1] - UF_CAP) + \
            box(x + 21.2, x + 22.4, y - 1.2, y + 1.2, Z_UP[0] + 0.3, Z_UA[1] - UF_CAP)
        return f - zcyl(x + 25.0, y, Z_UA[1] - UF_CAP - 1.0, Z_UA[1], 0.5, 12)
    rout = 0.0 if st.u_in else 3.0
    add('escapement stop finger', 'print', rotz(cached('escUF', ufinger).translate((rout, 0, 0)), th_u, x, y), COL['esc'],
        'esc_finger', 'PETG', 'палец U: ползун в пазу рычага; в покое выведен из зубьев на 3 мм, входит перед спуском; на рабочей грани накладка 1 мм из малоупругого полиуретана, упругость по отскоку не более 6 % (ред. 0.14; ред. 0.16g — малоупругий)', 'followW')
    cap = box(x + 21.2, x + 28.8, y - 1.85, y + 1.85, Z_UA[1] - UF_CAP, Z_UA[1]) - zcyl(x + 25.0, y, Z_UA[1] - 2, Z_UA[1] + 1, 0.5, 12)
    add('escapement stop finger cap', 'cut', rotz(cap.translate((rout, 0, 0)), th_u, x, y), COL['steel'], 'esc_finger_cap', 'сталь',
        'накладка пальца U из стали 1 мм: лежит на уступах канавки рычага, держит палец (ред. 0.16i)', 'followW')
    add('escapement stop finger cap pin', 'buy', rotz(zcyl(x + 25.0, y, Z_UA[1] - UF_CAP - 1.0, Z_UA[1] - 0.02, 0.5, 12).translate((rout, 0, 0)), th_u, x, y),
        COL['steel'], 'pin1x2', 'сталь', 'штифт Ø1×2: накладка к ползуну пальца, запрессован сверху до клина M (ред. 0.16i)', 'followW')
    SW.escapement_parts(st, add, out, cached, COL, spr_, x, y, th_u, rout)      # rev. 0.17: the switches
    # tape (machine frame): from rod X's end along the drum's bottom, wrapped CCW to its anchor; the drum turns CW
    a_anchor = 40.0 - PITCH * (s_w + st.pm_u)
    tp = box(-6.0, 0.0, y - R_DRUM - 0.1, y - R_DRUM, Z_UD[0] + 0.25, Z_UD[1] - 0.25) + \
        geo.sector_xy(x, y, R_DRUM, R_DRUM + 0.1, 90.0 - a_anchor, 180.0, Z_UD[0] + 0.25, Z_UD[1] - 0.25)
    add('escapement tape', 'buy', tp.translate((-s_w - st.pm_u, 0, 0)) ^ box(-60, 60, 0, 200, 0, 200) if False else tp, (60, 60, 70),
        'tape', 'сталь', 'лента 0,1 мм от тяги X к барабану U', 'followW', design=False)
    # rev. 0.16f (springs): U's return -- a second tape on the drum, from its top toward -X, to a long extension spring
    # whose post stands on the frame's back member (round the shaft every layer is taken: B, K, the wheel, M). The
    # drum turns CW as the W link pulls: the second tape winds on (its anchor 20 deg clockwise of the top at rest, 30 deg
    # short of the first tape's anchor, and both turn together), the spring stretches by 1 mm per unit. 0.17 N at rest, 0.004 N/mm:
    # 0.23 N at the widest -- the load on the W feeler stays 0.2 N on average (READ_F_LOAD)
    xe = RET_TAPE_X + s_w + st.pm_u                         # the second tape's free end (machine X)
    # (its free run only: the turns on the drum, 20..116 deg, are not drawn -- on the page it stretches as a straight strip)
    tp2 = box(xe, 0.0, y + R_DRUM, y + R_DRUM + 0.1, Z_UD[0] + 0.25, Z_UD[1] - 0.25) - geo.cyl((xe + 0.8, y + R_DRUM - 1, (Z_UD[0] + Z_UD[1]) / 2), (xe + 0.8, y + R_DRUM + 1, (Z_UD[0] + Z_UD[1]) / 2), 0.25, 12)      # rev. 0.24: the spring's eye
    add('escapement stop return tape', 'buy', tp2, (60, 60, 70), 'tape', 'сталь',
        'вторая лента 0,1 мм на барабане U: от его верха к пружине возврата (ред. 0.16f)', 'followW', design=False)
    zs_ = (Z_UD[0] + Z_UD[1]) / 2
    import parts as PT
    import springhooks as HK
    ye_ = y + R_DRUM + 0.05
    out.append(HK.hooked('escapement stop return spring', 'esc', HK.turn_at((RET_POST_X + 1.1, ye_, zs_), (1, 0, 0), 1.0, 0.15, 1.7), (xe + 0.8, ye_, zs_), 1.7, 0.15,
                         (HK.eye(1.0, (0, 1, 0), 0.15, 1.7), HK.eye(0.1, (0, 1, 0), 0.15, 1.7, 0.9)),
                         'spring_e_1_7x0_15', 'пружина растяжения 1,7×0,15 мм, 305 витков, с петлями: от ленты возврата упора U к ушку стойки на заднем профиле; 0,17 Н + 0,004 Н/мм',
                         'followW'))
    post = box(RET_POST_X - 6.0, RET_POST_X, y + R_DRUM - 4.5, y + R_DRUM + 4.5, 20.0, Z_UD[1] + 1.5) + \
        HK.eye_lug((RET_POST_X + 1.1, ye_, zs_), (RET_POST_X - 1.0, ye_, zs_), (0, 1, 0), 1.0, 0.15, 1.7, r=1.3)
    add('escapement stop return post', 'print', post, (110, 112, 120), 'esc_ret_post', 'PETG',
        'стойка пружины возврата упора U на заднем профиле рамы (ред. 0.16f)', design=False)
    # ---- B (under the wheel), its pawl and guard
    beta = b_angle(st)
    pv = P2(25.0, 13.0)
    def barm():
        h = zcyl(x, y, *Z_B, 9.5, 48) - zcyl(x, y, Z_B[0] - 1, Z_B[1] + 1, 2.05, 16)
        m = h + sec(2.5, 19.0, -40.0, -3.0, *Z_B) + sec(2.5, 27.5, 8.0, 18.0, *Z_B)
        r, a = STUD['back']; c = P2(r, a)
        m = m + zcyl(c[0], c[1], STUD_Z['back'], Z_B[0] + 0.5, 0.9, 12) + geo.Manifold.sphere(1.6, 24).translate((c[0], c[1], STUD_Z['back']))
        m = m + zcyl(pv[0], pv[1], Z_B[1], Z_LO[1] + 3.1, 1.0, 12)      # rev. 0.16e: 3.2 mm longer, for the pawl's spring; 0.16h: 0.4 more, for its clip
        return m - zcyl(x, y, Z_B[0] - 1, Z_B[1] + 1, 2.05, 16)
    add('back lever B', 'print', rotz(cached('escB', barm), -beta, x, y), COL['esc'], 'esc_back_lever', 'PETG',
        'рычаг B под колесом: собачка в нижнем этаже, шаровой палец R 10 мм', 'backB')
    def karm():
        h = zcyl(x, y, *Z_K, 6.0, 32)
        m = h + sec(2.5, 17.0, 30.0, 40.0, *Z_K) + sec(15.5, 22.0, -66.0, 40.0, *Z_K)
        # finger just CCW of B's back-stud neck (r 13): it pushes the neck, the back key turns B away from it
        a_n = STUD['back'][1] + math.degrees((0.9 + 0.02) / STUD['back'][0])
        rb_ = STUD['back'][0]
        m = m + sec(rb_ - 1.5, 15.6, a_n, a_n + 4.0, *Z_K)
        r, a = STUD['bksp']; c = P2(r, a)
        m = m + zcyl(c[0], c[1], STUD_Z['bksp'], Z_K[0] + 0.5, 0.9, 12) + geo.Manifold.sphere(1.6, 24).translate((c[0], c[1], STUD_Z['bksp']))
        return m - zcyl(x, y, Z_K[0] - 1, Z_K[1] + 1, 2.05, 16)
    # rev. 0.16h (axial stops): K and B turned on the shaft with 0.4 mm over and under them, and nothing but friction kept
    # them from sliding down it (stage 1); a spacer tube from the middle plate (its hole is 4 mm in radius: the tube is
    # 10 mm across) under K, and shim washers 0.3 mm between K and B and between B and the wheel
    add('escapement shaft spacer', 'buy', zcyl(x, y, 54.0, Z_K[0] - 0.05, 5.0, 32) - zcyl(x, y, 53, Z_K[0], 2.05, 16), COL['steel'],
        'tube10x4_1x5_55', 'сталь', 'дистанционная втулка на оси спуска: со средней плиты под рычаг K (ред. 0.16h)')
    for nm_, z0_, z1_, r_ in (('escapement shim K-B', Z_K[1] + 0.05, Z_B[0] - 0.05, 5.0), ('escapement shim B-wheel', Z_B[1] + 0.05, Z_W[0] - 0.05, 5.5)):
        add(nm_, 'buy', zcyl(x, y, z0_, z1_, r_, 32) - zcyl(x, y, z0_ - 1, z1_ + 1, 2.05, 16), COL['steel'], 'shim4x%dx0_3' % int(2 * r_), 'сталь',
            'шайба 0,3 мм на оси спуска (ред. 0.16h)')
    kb = BKSP_DEG * st.pressed.get(46, 0.0)
    add('backspace arm K', 'print', rotz(cached('escK', karm), -kb, x, y), COL['esc'], 'esc_bksp_arm', 'PETG',
        'рычаг забоя K на оси спуска: толкает B на 12,6°; шаровой палец R 19 мм', 'backK')
    def bpawl():
        zz = (Z_LO[0] + 0.5, Z_LO[1] - 0.5)
        t = extrude(tip_shape(TH_B + B_CATCH, play=1.4, r_out=22.5, w_cw=1.0, w_ccw=2.0), *zz)
        body = geo.Manifold.batch_hull([zcyl(pv[0], pv[1], *zz, 2.2, 16), zcyl(*P2(21.6, TH_B + B_CATCH + 0.5), *zz, 1.0, 12)])
        tail = geo.Manifold.batch_hull([zcyl(pv[0], pv[1], *zz, 2.2, 16), zcyl(*P2(27.5, 21.0), *zz, 1.2, 12)])
        boss = zcyl(pv[0], pv[1], Z_B[1] + 0.05, zz[0] + 0.1, 2.2, 16)       # rev. 0.16h: down to B -- it slid 0.9 mm down the pin
        return (t + body + tail + boss) - zcyl(pv[0], pv[1], Z_B[1], Z_LO[1], 1.05, 12)
    bp = cached('escBP', bpawl)
    if beta < B_DROP:
        bp = rotz(bp, pawl_lift_angle(), pv[0], pv[1])      # held out by the guard: the tip clears the tooth tips
    add('back pawl', 'print', rotz(bp, -beta, x, y), COL['esc'], 'esc_back_pawl', 'PETG', 'собачка B на пальце рычага, пружина 0,2 Н', 'backB')
    # rev. 0.16e (springs): the pawl's spring -- a torsion coil on B's pin over the pawl, one leg on the pawl's tail, the
    # other on the pin's flat (it turns with B)
    pvw = rotz(zcyl(pv[0], pv[1], 0, 1, 0.1, 6), -beta, x, y).bounding_box()
    pc_ = ((pvw[0] + pvw[3]) / 2, (pvw[1] + pvw[4]) / 2)
    # rev. 0.16h: an E-clip on the pin over the pawl (up, nothing held it but friction), the spring over the clip
    add('back pawl clip', 'buy', rotz(zcyl(pv[0], pv[1], Z_LO[1] - 0.45, Z_LO[1] - 0.05, 2.0, 16) - zcyl(pv[0], pv[1], Z_LO[1] - 1, Z_LO[1] + 1, 0.75, 12), -beta, x, y),
        COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 на пальце рычага B над собачкой (ред. 0.16h)', 'backB')
    spr_(out, 'back pawl spring', 'esc', (pc_[0], pc_[1], Z_LO[1] + 0.0), (pc_[0], pc_[1], Z_LO[1] + 3.0), 1.8, 'spring_t_3_6',
         'пружина кручения 3,6×0,3 мм на пальце рычага B над собачкой, 0,2 Н (ред. 0.16e)', 'backB', None, None, st)
    def guard():
        gc, gd = guard_face()
        return zcyl(gc[0], gc[1], Z_LO[0] + 0.5, Z_LO[1] - 0.5, 0.8, 16) + zcyl(gc[0], gc[1], 54.0, Z_LO[0] + 0.5, 0.8, 16)
    add('back pawl guard', 'print', cached('escG', guard), (110, 112, 120), 'esc_guard', 'PETG',
        'штифт-щиток 1,6 мм: в покое хвост собачки B лежит на нём, и она вне зубьев; стоит в средней плите')
    # ---- M (over the wheel). rev. 0.17: its switches are parts (escsw.py): the wedge on a lever, the lever's inner end
    # on a sleeve over M, the sleeve lifted by a fork from behind; the holding pawl stays, its sector is lifted instead
    fk = st.pressed.get(47, 0.0) > 0
    # (M goes back to zero once the sector is off its pawl: over the last fifth of the sector's lift)
    m_ang = TH_M + PITCH * st.esc_mem * (1.0 - SW.frac((st.m_reset - 0.8) / 0.2)) - (max(0.0, beta - B_CATCH - M_PLAY) if fk else 0.0)
    L_ = SW.MLEV; WD = SW.WEDGE; SL = SW.SLEEVE; FK = SW.FORK; SC = SW.SECTOR; MC = SW.MCORD
    def mloc(m):
        """M's frame (its arm along +X) -> the lever's radial line"""
        return rotz(m, L_['a'], x, y)
    def marm():
        h = zcyl(x, y, *Z_M, 9.5, 48) - zcyl(x, y, Z_M[0] - 1, Z_M[1] + 1, 6.1, 32)
        # rev. 0.18: the peg goes 0.5 mm through the holding pawl: its end is staked over the pawl after assembly (a
        # steel pin would need a boss on M that the sector's stem meets at w = 17)
        a = sec(8.0, 26.2, -5.0, 4.0, *Z_M) + zcyl(*P2(26.0, 2.5), Z_MH[0] - 0.5, Z_M[0], 1.0, 12)
        pd = L_['pad']
        a = a + sec(pd[0], pd[1], pd[2], pd[3], *Z_M)                       # the pad under the lever's cheeks
        c0, c1, t0, t1, ztop = L_['cheek']
        ch = box(x + c0, x + c1, y + t0, y + t1, Z_M[1] - 0.01, ztop) + box(x + c0, x + c1, y - t1, y - t0, Z_M[1] - 0.01, ztop)
        ch = ch - cyl((x + L_['piv'][0], y - 3, L_['piv'][1]), (x + L_['piv'][0], y + 3, L_['piv'][1]), L_['pin'] - 0.02, 12)
        slot = geo.shapely_to_cs(tip_shape(0.0, play=M_PLAY, r_out=22.5, w_cw=1.5, w_ccw=2.5, slope_gap=0.0).buffer(0.15)).extrude(10).translate((0, 0, Z_M[0] - 2))
        g0, gz0, gz1 = MC['groove']
        groove = zcyl(x, y, gz0, gz1, 9.6, 48) - zcyl(x, y, gz0 - 1, gz1 + 1, g0, 48)
        return (h + a - groove) + mloc(ch) - slot
    add('memory lever M', 'print', rotz(cached('escM18', marm), m_ang, x, y), COL['esc'], 'esc_memory', 'PETG',
        'рычаг памяти M: помнит ширину последней литеры (6w°); на нём щёки рычажка клина, на ступице канавка шнура возврата (ред. 0.17)', 'escM')
    lever2d = SW.lever2d
    def mlever():
        g = lever2d()
        m = geo.shapely_to_cs(g).extrude(L_['w']).translate((0, 0, -L_['w'] / 2)).rotate((90, 0, 0))
        return m
    def mwedge():
        b = extrude(tip_shape(0.0, play=M_PLAY, r_out=22.5, w_cw=1.5, w_ccw=2.5, slope_gap=0.0), WD['bot'], WD['head'][0] + 0.01)
        # the pocket: what the lever's end sweeps relative to the head over the whole stroke (in its 'in' place), +0.04
        from shapely.ops import unary_union as _uu
        from shapely import affinity as _af
        g0 = lever2d()
        sw = []
        for i in range(25):
            t = i / 24.0
            g = _af.rotate(g0, -SW.lever_turn_t(t), origin=(0, 0))      # (r, z) about the axle; + lifts the inner end
            sw.append(_af.translate(g, L_['piv'][0], L_['piv'][1] - SW.wedge_dz_t(t)))
        pk = _uu(sw).buffer(0.04, 12)
        pk = pk.intersection(Polygon([(WD['head_r'][0] - 0.5, WD['head'][0] - 1.0), (WD['pocket_r'], WD['head'][0] - 1.0),
                                      (WD['pocket_r'], WD['head'][1] + 5), (WD['head_r'][0] - 0.5, WD['head'][1] + 5)]))
        pkm = geo.shapely_to_cs(pk).extrude(2 * WD['pocket_t']).translate((0, 0, -WD['pocket_t'])).rotate((90, 0, 0)).translate((x, y, 0))
        h = box(x + WD['head_r'][0], x + WD['head_r'][1], y - WD['head_t'], y + WD['head_t'], *WD['head']) - pkm
        return b + mloc(h)
    add('memory coupling wedge', 'print', rotz(cached('escMW17', mwedge).translate((0, 0, SW.wedge_dz(st))), m_ang, x, y), COL['esc'], 'esc_wedge', 'PETG',
        'клин сцепления M с колесом (люфт 1,2°): ползун в пазу M, головка над M с гнездом под конец рычажка; входит на 3 мм (ред. 0.17)', 'mwedge')
    lv = cached('escML17', mlever).rotate((0, SW.lever_turn(st), 0)).translate((x + L_['piv'][0], y, L_['piv'][1]))
    add('M coupling lever', 'print', rotz(mloc(lv), m_ang, x, y), COL['esc'], 'esc_wedge_lever', 'PETG',
        'рычажок клина M на оси в щёках M: внутренний конец на буртике втулки, наружный в гнезде головки клина; 1 : 3,6 (ред. 0.17)', 'mlever')
    pin_ = cyl((x + L_['piv'][0], y - L_['cheek'][3], L_['piv'][1]), (x + L_['piv'][0], y + L_['cheek'][3], L_['piv'][1]), L_['pin'], 12)
    add('M coupling lever pin', 'buy', rotz(mloc(pin_), m_ang, x, y), COL['steel'], 'pin1x4', 'сталь',
        'ось рычажка клина Ø1×4, запрессована в щёки M (ред. 0.17)', 'escM')
    # the lever's spring: a wire from the outer cheek's top onto the inner arm (holds the wedge out, 0.15 N at the end)
    sp_ = cyl((x + L_['cheek'][1] - 0.3, y + 1.4, L_['cheek'][4] - 0.3), (x + 8.9, y + 0.3, L_['inner'][1] + 0.1), 0.2, 8)
    add('M coupling lever spring', 'buy', rotz(mloc(sp_), m_ang, x, y), COL['steel'], 'wire_spring_0_4', 'сталь',
        'проволочная пружина 0,4 мм: заделана в щёку M, ножкой давит внутреннее плечо рычажка вниз — клин выведен (ред. 0.17)', 'escM')
    # the sleeve and the fork
    def msleeve():
        s_ = zcyl(x, y, SL['z0'], SL['top_fl'][2], SL['r_body'], 48) + zcyl(x, y, SL['z0'], SL['bot_fl'][1], SL['bot_fl'][0], 48) + \
            zcyl(x, y, SL['top_fl'][1], SL['top_fl'][2], SL['top_fl'][0], 48)
        return s_ - zcyl(x, y, SL['z0'] - 1, SL['top_fl'][2] + 1, SL['r_in'], 48)
    add('M coupling sleeve', 'print', cached('escMSL', msleeve).translate((0, 0, SW.sleeve_d(st))), COL['esc'], 'esc_msleeve', 'PETG',
        'втулка на ступице колеса над M, вращается свободно: нижним буртиком поднимает рычажок клина, за верхний её поднимает вилка (ред. 0.17)', 'msleeve')
    fd = SW.fork_d(st)
    def mfork():
        f_ = sec(FK['r0'], FK['r1'], FK['a0'], FK['a1'], *FK['z'])
        rx, ry, rr = FK['rod']
        f_ = f_ + box(x - 1.5, x + 1.5, y + FK['r1'] - 0.5, y + ry - 2.0, *FK['z']) + zcyl(x + rx, y + ry, FK['z'][0], FK['boss'][1], FK['boss'][0], 32)
        l0, l1, l2, l3 = FK['lug']
        f_ = f_ + box(x + l0, x + l1, y + l2, y + l3, *FK['z'])
        f_ = f_ - zcyl(x + rx, y + ry, FK['z'][0] - 1, FK['boss'][1] + 1, rr + 0.1, 20)
        for wx, wy in FK['wires']:
            f_ = f_ - zcyl(x + wx, y + wy, FK['z'][0] - 1, FK['z'][1] + 1, 0.6, 12)
        return f_
    add('M coupling fork', 'print', cached('escMF', mfork).translate((0, 0, fd)), COL['esc'], 'esc_mfork', 'PETG',
        'вилка втулки M: скользит по стержню за колесом, подхватывает верхний буртик втулки (60–120°); тросы A и Ab (ред. 0.17)', 'mfork')
    rx, ry, rr = FK['rod']
    add('M coupling fork rod', 'buy', zcyl(x + rx, y + ry, FK['rod_z'], SW.PLATE_TOP[1], rr, 20), COL['steel'], 'rod3x21', 'сталь',
        'стержень вилки Ø3: вставляется сверху сквозь верхнюю плиту кронштейна, запрессован в неё (ред. 0.17)')
    spr_(out, 'M coupling fork spring', 'esc', (x + rx, y + ry, FK['boss'][1] + fd + 0.05), (x + rx, y + ry, SW.PLATE_TOP[0] - 0.05), 2.6,
         'spring_c_5_2x9', 'пружина сжатия 5,2×0,4 мм на стержне вилки: от верхней плиты на вилку, 0,4 Н (ред. 0.17)', 'mfork',
         'escapement bracket', 'M coupling fork', st)
    for (wx, wy), nm_, what in zip(FK['wires'], ('A', 'Ab'), ('кулачок escG', 'клавиша «назад на литеру»')):
        SW.wire_up(add, COL, nm_, (x + wx, y + wy), FK['z'][0] + fd, 'mfork', f'вилка втулки M ({what})')
    # the sector, lifted
    sd = SW.sector_d(st)
    def msector():
        from shapely.ops import unary_union
        z0_, z1_ = SC['z']
        s_ = sec(SC['r0'], SC['r1'], TH_M - 3.0, TH_M + 17 * PITCH + 8.0, z0_, z1_)
        notches = [Polygon([P2(28.0, TH_M + PITCH * k + 2.0), P2(29.0, TH_M + PITCH * k + 2.0), P2(28.3, TH_M + PITCH * k + 4.0),
                            P2(28.0, TH_M + PITCH * k + 4.0)]) for k in range(18)]
        s_ = s_ - extrude(unary_union(notches), z0_ - 1, z1_ + 1)
        r_, a_, hw = SC['stem']; c = P2(r_, a_)
        # a boss with the stem's square socket (the stem goes in from above through the top plate once the bracket is on)
        s_ = s_ + box(c[0] - hw - 0.8, c[0] + hw + 0.8, c[1] - hw - 0.8, c[1] + hw + 0.8, z1_ - 0.01, SC['boss'])   # over the pawl's top
        s_ = s_ - box(c[0] - hw, c[0] + hw, c[1] - hw, c[1] + hw, z1_ - 0.2, SC['boss'] + 1)
        l0, l1, la0, la1 = SC['lug']
        s_ = s_ + sec(l0 - 0.3, l1, la0, la1, z0_, z1_)     # rev. 0.22: into the sector's body: end to end it left a seam of no thickness
        for r_w, a_w in SC['wires']:
            cw = P2(r_w, a_w)
            s_ = s_ - zcyl(cw[0], cw[1], z0_ - 1, z1_ + 1, 0.6, 12)
        return s_
    add('memory ratchet sector', 'print', cached('escMS22', msector).translate((0, 0, sd)), (110, 112, 120), 'esc_msector', 'PETG',
        'храповой сектор M (шаг 6°): висит на квадратном стержне сквозь верхнюю плиту, пружиной прижат головкой к плите; тросы R и Rb '
        'поднимают его на 1,6 мм с собачки M (ред. 0.17)', 'msector')
    r_, a_, hw = SC['stem']; c = P2(r_, a_)
    stem = box(c[0] - hw, c[0] + hw, c[1] - hw, c[1] + hw, SC['z'][1] - 0.2, SW.PLATE_TOP[1] + SC['head'][1]) + \
        box(c[0] - SC['head'][0], c[0] + SC['head'][0], c[1] - SC['head'][0], c[1] + SC['head'][0], SW.PLATE_TOP[1], SW.PLATE_TOP[1] + SC['head'][1])
    add('M sector stem', 'buy', stem.translate((0, 0, sd)), COL['steel'], 'sector_stem', 'сталь',
        'стержень сектора M: квадрат 2,8 мм с головкой, вставляется сверху сквозь окно верхней плиты, запрессован в гнездо сектора (ред. 0.17)', 'msector')
    spr_(out, 'M sector spring', 'esc', (c[0], c[1], SC['boss'] + sd + 0.05), (c[0], c[1], SW.PLATE_TOP[0] - 0.05), 2.4,
         'spring_c_4_8x17', 'пружина сжатия 4,8×0,4 мм на стержне сектора: от верхней плиты на сектор, 0,3 Н (ред. 0.17)', 'msector',
         'escapement bracket', 'memory ratchet sector', st)
    for (r_w, a_w), nm_, what in zip(SC['wires'], ('R', 'Rb'), ('кулачок escR', 'клавиша «назад на литеру»')):
        SW.wire_up(add, COL, nm_, P2(r_w, a_w), SC['z'][0] + sd, 'msector', f'сектор M ({what})')
    za = TH_M - 5.0 - math.degrees(math.asin(1.5 / 16.0))
    zs = P2(16.0, za)
    add('memory zero stop', 'buy', zcyl(zs[0], zs[1], Z_M[0], 105.6, 1.5, 24), COL['steel'], 'rod3x25', 'сталь',
        'упор нуля M: стальной штифт 3 мм в мостике над линейкой полей (ред. 0.14)')
    def mpawl():
        tip = Polygon([P2(26.6, 2.0), P2(28.95, 2.0), P2(28.25, 3.9), P2(26.6, 3.9)])
        return extrude(tip, *Z_MH) + zcyl(*P2(26.0, 2.5), *Z_MH, 1.4, 12) - zcyl(*P2(26.0, 2.5), Z_MH[0] - 1, Z_MH[1] + 1, 1.05, 12)
    add('memory holding pawl', 'print', rotz(cached('escMP', mpawl), m_ang, x, y), COL['esc'], 'esc_mpawl', 'PETG',
        'собачка удержания M в храповом секторе', 'escM')
    pp_ = P2(26.0, 2.5)
    add('memory holding pawl stake', 'buy', rotz(zcyl(*pp_, Z_MH[0] - 0.5, Z_MH[0] - 0.05, 1.6, 16), m_ang, x, y),
        COL['esc'], 'stake', 'PETG', 'головка оси собачки удержания M: конец печатной оси рычага M расклёпан горячим инструментом под собачкой '
        'после её установки (ред. 0.18)', 'escM')
    lg = P2(24.3, 3.9)
    add('memory holding pawl spring', 'buy', rotz(zcyl(lg[0], lg[1], Z_MH[0] + 0.3, Z_M[0] + 0.5, 0.35, 10), m_ang, x, y), COL['steel'],
        'wire_spring_0_7', 'сталь', 'проволочная пружина 0,7 мм на рычаге M, ножка на ступице собачки удержания, 0,1 Н (ред. 0.16e)', 'escM')
    # M's return: the cord from the hub's groove to the spring, the spring to its post
    for p_ in SW.mcord_parts(st, m_ang, x, y):
        if p_[0] == 'hooked':
            import springhooks as HK
            n_, g_, q0_, q1_, D_, d_, e_, *more = p_[1:]        # in the design frame: mirrored into the machine like the rest
            m_ = lambda q: tuple(np.array(q, float) * (-1, 1, 1))
            out.append(HK.hooked(n_, g_, m_(q0_), m_(q1_), D_, d_, [(m_(v_), w_, l_) for v_, w_, l_ in e_], *more))
        else:
            add(*p_[1:])
    # ---- rockers, tail pins, links (machine frame)
    for key, n in (('bksp', 46), ('back', 47)):
        f = st.pressed.get(n, 0.0)
        pc = tail_pin_centre(key, f)
        xp = ROCK['xpin'][key]
        out.append(Part(f'{key} tail pin', 'levers', 'buy', cyl((xp, TAIL_PIN['y'][0], pc[1]), (xp, TAIL_PIN['y'][1][key], pc[1]), 1.2, 12).translate((0, pc[0] - 24.75, 0)),
                        COL['steel'], 'pin2x8', 'сталь', 'палец в торце хвоста рычага', mov=f'key{n}'))
        phi = rocker_phi(key, f)
        def rocker(key=key):
            xa, z = ROCK['xa'][key], ROCK['z']; xp = ROCK['xpin'][key]
            y0, y1 = ROCK['yin'][key]; ro = ROCK['r_out'][key]; up = ROCK['up'][key]
            s_ = 1.0 if xp > xa else -1.0
            rk = cyl((xa, y0, z), (xa, ROCK['yout'][1], z), 3.0, 16)
            L = abs(xp - xa); Lmax = math.hypot(L, 8.45) + 1.3
            a0, a1 = sorted((xa, xa + s_ * (Lmax + 0.3)))
            rk = rk + box(a0, a1, y0, y1, z - 2.5, z + 2.5)
            r0, r1 = sorted((xa + s_ * (L - 1.5), xa + s_ * Lmax))
            rk = rk - box(r0, r1, y0 - 1, y1 + 1, z - 1.2, z + 1.2)
            zo0, zo1 = (z, z + ro + 2.0) if up else (z - ro - 2.0, z)
            rk = rk + box(xa - 2.0, xa + 2.0, *ROCK['yout'], zo0, zo1)
            zb = z + ro if up else z - ro
            yb = ROCK['yball'][key]
            rk = rk + geo.Manifold.sphere(1.6, 24).translate((xa, yb, zb)) + cyl((xa, yb, zb), (xa, (ROCK['yout'][0] + ROCK['yout'][1]) / 2, zb), 0.9, 12)
            return rk - cyl((xa, y0 - 1, z), (xa, ROCK['yout'][1] + 1, z), 1.55, 12)
        rk = roty(cached(f'rock2_{key}', rocker), rocker_rot_deg(key, phi), ROCK['xa'][key], ROCK['z'])
        out.append(Part(f'{key} rocker', 'esc', 'print', rk, COL['esc'], f'rocker_{key}', 'PETG',
                        note=f'качалка {"забоя" if key == "bksp" else "«назад на литеру»"}: плечи {abs(ROCK["xpin"][key] - ROCK["xa"][key]):.0f} и {ROCK["r_out"][key]:.0f} мм',
                        mov=f'rock{key}'))
        A = rocker_ball(key, phi)
        Bp = stud_world(key, kb if key == 'bksp' else beta)
        u_ = (Bp - A) / np.linalg.norm(Bp - A)
        lk = cyl(tuple(A + u_ * 1.9), tuple(Bp - u_ * 1.9), 0.75, 8) + geo.Manifold.sphere(2.2, 24).translate(tuple(A)) + \
            geo.Manifold.sphere(2.2, 24).translate(tuple(Bp))
        lk = lk - geo.Manifold.sphere(1.66, 32).translate(tuple(A)) - geo.Manifold.sphere(1.66, 32).translate(tuple(Bp))
        lk = lk - zcyl(Bp[0], Bp[1], Bp[2], Bp[2] + 3.0, 1.5, 16)              # B's neck goes up
        ym = (ROCK['yout'][0] + ROCK['yout'][1]) / 2
        lk = lk - cyl(tuple(A), (A[0], ym, A[2]), 1.5, 16)                        # the rocker's neck goes along Y
        out.append(Part(f'{key} link', 'esc', 'buy', lk, COL['steel'], 'ball_link', 'сталь',
                        'тяга 1,5 мм с шаровыми наконечниками' + (' и пружиной' + ('' if key == 'back' else ', упорная втулка')), mov=f'rock{key}'))
        # rev. 0.16e (springs): the link's spring -- a compression coil round the rod at its middle, between the rod's two
        # halves (a sleeve on one, a collar on the other); it gives when the stop takes the rest of the stroke
        Lk = float(np.linalg.norm(Bp - A)); cm_ = A + u_ * (Lk / 2)
        import parts as PT
        out.append(PT.spring(f'{key} link spring', 'esc', tuple(cm_ - u_ * 5.0), tuple(cm_ + u_ * 5.0), 1.6, 'spring_c_3_2x10',
                             'пружина сжатия 3,2×0,3 мм в середине тяги, между её половинами (гильза и буртик) (ред. 0.16e)',
                             f'rock{key}', wire=0.3))
    rb = box(110.0, 144.0, 33.3, 36.3, 0.0, 54.0) - box(108.0, 124.0, 32.0, 38.0, 38.0, 48.8)   # window for the backspace link
    for k_ in ('bksp', 'back'):
        rb = rb - cyl((ROCK['xa'][k_], 33.0, ROCK['z']), (ROCK['xa'][k_], 37.0, ROCK['z']), 1.55, 12)
        out.append(Part(f'{k_} rocker axle', 'esc', 'buy', cyl((ROCK['xa'][k_], ROCK['yin'][k_][0], ROCK['z']), (ROCK['xa'][k_], 36.3, ROCK['z']), 1.5, 12),
                        COL['steel'], 'rod3x12', 'сталь'))
    rb = rb - cyl((SW.BSW['xa'], 32.0, SW.BSW['za']), (SW.BSW['xa'], 37.0, SW.BSW['za']), 0.98, 12)     # rev. 0.17: the switch's axle
    out.extend(SW.bsw_parts(st, Part, COL))
    out.append(Part('rocker bracket', 'esc', 'print', rb, (110, 112, 120), 'rocker_bracket', 'PETG',
                    note='стенка качалок забоя и «назад на литеру» (оси вдоль Y)'))
    return out


def roty(m, deg, cx, cz):
    return m.translate((-cx, 0, -cz)).rotate((0, deg, 0)).translate((cx, 0, cz))


def tail_pin_centre(key, f):
    """(y, z) of the tail pin's axis for key travel f (the lever turns about its pivot)."""
    ky = P.KEY_ROW_Y[0] if key == 'bksp' else P.KEY_ROW_Y[1]
    a = math.atan2(P.KEY_TRAVEL * f, P.LEVER_PIVOT_Y - ky)
    zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    ty, tz = 24.75, TAIL_PIN['z']
    return (P.LEVER_PIVOT_Y + (ty - P.LEVER_PIVOT_Y) * math.cos(a) - (tz - zc) * math.sin(a),
            zc + (ty - P.LEVER_PIVOT_Y) * math.sin(a) + (tz - zc) * math.cos(a))


def rocker_phi(key, f):
    """Rocker angle (rad, >= 0): the input arm's end rises with the pin."""
    pc = tail_pin_centre(key, f)
    return math.atan2(pc[1] - ROCK['z'], abs(ROCK['xpin'][key] - ROCK['xa'][key]))


def rocker_rot_deg(key, phi):
    """Rotation about +Y that lifts the input arm's end (toward the pin)."""
    return -math.degrees(phi) if ROCK['xpin'][key] > ROCK['xa'][key] else math.degrees(phi)


def rocker_ball(key, phi):
    ro = ROCK['r_out'][key]; xa, z = ROCK['xa'][key], ROCK['z']
    p = np.array([0.0, ro if ROCK['up'][key] else -ro])           # (x, z) of the ball relative to the axis
    a = math.radians(rocker_rot_deg(key, phi))
    x_ = p[0] * math.cos(a) + p[1] * math.sin(a); z_ = -p[0] * math.sin(a) + p[1] * math.cos(a)
    return np.array([xa + x_, ROCK['yball'][key], z + z_])


def stud_world(key, beta):
    r, a = STUD[key]
    c = P2(r, a - beta)
    return np.array([-c[0], c[1], STUD_Z[key]])


PV = None


def pawl_lift_angle():
    """Turn of B's pawl about its pin (deg) that lifts its tip 0.3 mm off the tooth tips (sign: outward)."""
    pv = np.array(P2(25.0, 13.0)); T = np.array(P2(19.4, TH_B + B_CATCH)); c = np.array(ESC)
    v = np.array([-(T - pv)[1], (T - pv)[0]])
    sgn = 1.0 if v @ (T - c) > 0 else -1.0
    lift = R_TIP + 0.3 - (R_ROOT + 0.35)          # the tip's underside over the tooth tips
    return sgn * math.degrees(lift / np.linalg.norm(T - pv))


def guard_face():
    """Centre of the guard pin (r 0.8) and the drop direction of the pawl's tail. The pin sits a little behind the tail
    (against B's CW turn), so B's first 0.6 deg lets the tail slip off it and the pawl drop in."""
    pv = np.array(P2(25.0, 13.0)); tl = np.array(P2(27.5, 21.0))
    a = math.radians(pawl_lift_angle())
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    t_up = pv + R @ (tl - pv)
    d = tl - t_up; d = d / np.linalg.norm(d)
    r_ = t_up - np.array(ESC); tcw = np.array([r_[1], -r_[0]]) / np.linalg.norm(r_)     # CW tangent at the tail
    v = d - 0.45 * tcw; v = v / np.linalg.norm(v)
    return t_up + v * (1.2 + 0.8 + 0.03), d


def geo_split(m):
    return m


def bksp_phi_stop():
    """Rocker angle at which B has turned 1.4 teeth (found from the link geometry)."""
    return _bksp_phi()[0]


_cache = {}


def _link_len(key):
    return float(np.linalg.norm(stud_world(key, 0.0) - rocker_ball(key, 0.0)))


def rocker_for_beta(key, beta):
    """Rocker angle that turns B by beta with a rigid link."""
    L = _link_len(key)
    B = stud_world(key, beta)
    lo, hi = 0.0, 1.5
    for _ in range(60):
        mid = (lo + hi) / 2
        A = rocker_ball(key, mid)
        if np.linalg.norm(B - A) < L:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def _bksp_phi():
    if 'b' not in _cache:
        _cache['b'] = (rocker_for_beta('bksp', BKSP_DEG),)
    return _cache['b']


def stop_pad():
    """Where the backspace rocker's output arm (its back face) stands at the stop."""
    phi = bksp_phi_stop(); ro = ROCK['r_out']['bksp']
    y = ROCK['y'] - (ro + 2.0) * math.sin(phi) - 2.0 * math.cos(phi)
    z = ROCK['z'] - (ro + 2.0) * math.cos(phi) + 2.0 * math.sin(phi)
    return y, z


def summary():
    """Numbers for the document."""
    tail = P.KEY_TRAVEL * (24.75 - P.LEVER_PIVOT_Y) / (P.LEVER_PIVOT_Y - P.KEY_ROW_Y[1])
    phi_full = rocker_phi('back', 1.0)
    out = {}
    for key in ('bksp', 'back'):
        need = BKSP_DEG if key == 'bksp' else B_CATCH + 16 * PITCH + M_PLAY
        out[key] = dict(rock_need=math.degrees(rocker_for_beta(key, need)), rock_full=math.degrees(phi_full), beta_need=need,
                        link=_link_len(key))
    return dict(tail=tail, **out)
