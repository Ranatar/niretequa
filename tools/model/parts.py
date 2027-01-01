"""Parts of the TPM-2 layout model. Every builder returns Part objects in world coordinates for a State.
kind: 'print' (FDM), 'buy' (purchased), 'cut' (cut from stock), 'ref' (paper, ribbon: not made)."""
import functools
import math
import os
from dataclasses import dataclass, field
import numpy as np
from manifold3d import OpType, CrossSection, Manifold, JoinType
import links as LK
import resets as RS
import shiftdrive as SD
import trip as TR
import params as P
import data as D
import geo
import typeblocks as TB
import relief as RL
import reader as RD
import springhooks as HK
from geo import box, cbox, cyl, zcyl, union, rotz, rotx, roty

COL = {
    'frame': (175, 180, 188), 'buy': (120, 126, 136), 'steel': (150, 155, 165), 'key': (60, 62, 70),
    'lever': (214, 160, 72), 'plate': (232, 196, 120), 'bail': (96, 150, 200), 'sector': (90, 170, 150),
    'pin': (200, 90, 80), 'uframe': (130, 160, 210), 'shuttle': (210, 180, 130), 'type': (190, 150, 95),
    'drum': (160, 200, 220), 'hammer': (200, 110, 90), 'carriage': (150, 190, 140), 'paper': (248, 248, 240),
    'ribbon': (40, 40, 60), 'esc': (180, 140, 200), 'grub': (70, 70, 80),
}


@dataclass
class State:
    theta: float = None          # shuttle rotation, deg CCW; None -> from 'pos'
    pos: float = (P.NPOS - 1) / 2   # shuttle position (0..10); home = 5
    row: float = P.REST_ROW      # shuttle row at the print line (0..7); rev. 0.8: rests at -1, under the line
    slide_u: float = 0.0         # retraction of the print unit, u (unit moves -X)
    car: float = P.CAR_X_START   # carriage x offset
    pressed: dict = field(default_factory=dict)   # lever n -> fraction 0..1
    frames: dict = field(default_factory=dict)    # bail name -> travel mm (down)
    tier: int = 0
    hammer: float = 0.0          # 0 cocked, 1 striking
    cycle: float = 0.0           # cycle shaft angle, deg
    detent: float = 0.0          # 0 out, 1 engaged
    bits: tuple = ()             # raised selector bars: ('r1','r2','r4','r8','l1','l2','l4')
    ribbon: float = None         # 0 ribbon down (rest), 1 raised for the blow; None -> follows the detent cam
    cock: float = 0.0            # hammer spring cocking (cam), 0..1
    lock: float = 0.0            # lock bail (0 out, 1 in while the cycle runs)
    mem: dict = field(default_factory=dict)       # rev. 0.8b: memory held by sectors B, C, W (units; W as w - 4)
    esc_mem: int = 0             # rev. 0.9c: width of the last letter held by the memory arm M (units)
    pm_u: int = 0                # rev. 0.9c: +-u lever (-1, 0, +1)
    u_in: bool = False           # rev. 0.9c: U's finger in the teeth (for the release)
    m_couple: bool = False       # rev. 0.9c: M coupled to the wheel (during a release)
    feel: dict = field(default_factory=dict)      # rev. 0.10: feeler travels W, B, C (mm from rest)
    lock_read: float = 0.0       # rev. 0.11: read lock pin in (spaces; dead marks until 0.16): the read rocker stays up, no reading
    lock_hammer: float = 0.0     # rev. 0.11: hammer lock pin in (spaces): the idle cycle does not strike
    car_release: float = 0.0     # rev. 0.11: carriage release key pressed (0..1): the holding dog drawn out of the wheel
    margin_l: float = P.CAR_X_START   # rev. 0.11: carriage x where the line starts (left margin stop on the abutment)
    margin_r: float = P.CAR_X_END     # rev. 0.11: carriage x where the line ends (right margin stop on the abutment)
    case: bool = True            # rev. 0.12: the Noldorin case (tools/model/case.py), fixed, built once
    ret_lever: float = 0.0       # rev. 0.16: return lever, 0..1 of its rack's stroke (then it pushes the carriage)
    line_space: float = 1.0      # rev. 0.17a: the line spacing selector: 0, 1, 1.5 or 2 lines
    head_swing: float = 0.0      # rev. 0.16: the reading head lifted and swung out (0..1) for a change of the font ring
    dog_out: float = 0.0         # rev. 0.17: the cycle's cam draws the holding dog out (feed, 200..325 deg), 0..1
    ret_key: bool = False        # rev. 0.27: frame R on its way back up: the reset's dog swings aside, the memory stays
    m_reset: float = 0.0         # rev. 0.17: the cycle's cam lets M's holding pawl go (M back to zero, 100..150 deg), 0..1

    def th(self):
        if self.theta is not None:
            return self.theta
        return (self.pos - (P.NPOS - 1) / 2) * P.STEP_DEG

    def slide(self):
        return self.slide_u * P.U

    def lift(self):
        return (self.row - P.HOME_ROW) * P.RH


_STATE_FIELDS = frozenset(State.__dataclass_fields__)
State.__getattribute__ = lambda self, name: _state_get(self, name)


@dataclass
class Part:
    name: str
    group: str
    kind: str
    mesh: object
    color: tuple
    bom: str = None          # part type id for the bill of materials
    mat: str = ''
    note: str = ''
    mov: str = 'fixed'       # motion group for checks
    printable: object = None  # callable -> Manifold laid out for printing (print parts)
    cut: object = None        # rev. 0.16d: the shape cut out of the parts it sits in, when the part's own differs (a screw's drive)
    hook: object = None       # rev. 0.24: an extension spring's two ends and its loops (springhooks.py)


# rev. 0.16e (springs): the springs drawn as parts between their two seats. A spring whose ends move with two
# different parts is built in every state from its seats; at rest its ends and parts are kept here, so that the page
# stretches it between them (webexport: motion 'spr')
SPRING_ENDS = {}
HROD_LUG_Z = 170.0    # rev. 0.16e: the hammer post's lug round the cocking rod (guide, spring seat)
BAR_SPRING_X = -20.0  # rev. 0.16e: where the selector bars' return springs press (clear of every rod's arm)
RET_WALL = {}         # rev. 0.16e: y of the end wall of the bit sliders' return springs, per tree


def T_pt(T, p):
    """a point moved as T moves a mesh (T: the unit's transform, a function of a mesh)"""
    m = T(cyl(tuple(np.asarray(p) - (0.05, 0, 0)), tuple(np.asarray(p) + (0.05, 0, 0)), 0.05, 6))
    V = np.asarray(m.to_mesh().vert_properties)[:, :3]
    return V.mean(0)


def spring(name, group, p0, p1, r, bom, note, mov, a=None, b=None, st=None, wire=0.3, mat='сталь'):
    """a coil spring drawn as a tube from p0 to p1 (outer radius r, wire wire), between parts a (at p0) and b (at p1)"""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    m = cyl(tuple(p0), tuple(p1), r, 16)
    if r - wire > 0.15:
        m = m - cyl(tuple(p0 - 0.1 * u), tuple(p1 + 0.1 * u), r - wire, 12)
    if a and b and (st is None or st == State()):
        SPRING_ENDS[name] = (a, b, [float(v) for v in p0], [float(v) for v in p1])
    return Part(name, group, 'buy', m, COL['steel'], bom, mat, note, mov=mov)


def wire_cord(name, group, p0, p1, note, mov, a, b, st):
    """rev. 0.18i: the bare end of a Bowden cable's cord, from the housing's end p0 (on part a) to the part it pulls (b,
    at p1). Until 0.18i the housings ended in the air short of the levers: a spring in a wire hung by one end, and nobody
    saw that the wire R ran through a screw"""
    if st == State():
        SPRING_ENDS[name] = (a, b, [float(v) for v in p0], [float(v) for v in p1])
    return Part(name, group, 'buy', geo.sweep_tube([p0, p1], 0.25, 8), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                'открытый конец троса: шнур Dyneema 0,5 мм, ' + note + ' (ред. 0.18i)', mov=mov)


def turn_yz(p, deg, y, z):
    """the point p turned about the X axis through (y, z), as geo.rotx turns a mesh"""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return p[0], y + c * (p[1] - y) - s * (p[2] - z), z + s * (p[1] - y) + c * (p[2] - z)


def with_rebuild(fn, rebuild):
    """rev. 0.15: a printable that can be made again from the part's mesh at rest after bores.py took the parts sitting
    in it (pins, axles, inserts) out of it."""
    fn.rebuild = rebuild
    return fn


def lever_x(n):
    return P.X0_KEYS + n * P.LEVER_PITCH


def pin_x(m):
    return P.X0_KEYS + P.PIN_PITCH * m + P.LEVER_PITCH / 2


# ----------------------------------------------------------------------------------------------- keys
def key_list():
    """(id, label, x_key, y_key, keytop_z, lever_n_or_x, kind) for all keys."""
    keys = []
    for r in range(4):
        for c in range(11):
            n, m = D.key_slot(r, c)
            keys.append(dict(id=f'k{r}{c}', label=D.LEGENDS[r][c], x=lever_x(n), y=P.KEY_ROW_Y[r],
                             top=P.KEYTOP_Z[r], lx=lever_x(n), n=n, r=r, c=c, kind='char', w=P.KEYCAP))
    keys.append(dict(id='space4', label='пробел 4u', x=-50, y=P.SPACE_Y, top=93, lx=lever_x(-1), n=-1, r=4, c=0,
                     kind='space', w=90))
    keys.append(dict(id='space6', label='пробел 6u', x=50, y=P.SPACE_Y, top=93, lx=lever_x(44), n=44, r=4, c=1,
                     kind='space', w=90))
    keys.append(dict(id='shift', label='регистр', x=-127, y=P.KEY_ROW_Y[3], top=P.KEYTOP_Z[3], lx=-127, n=-5, r=3,
                     c=-1, kind='service', w=P.KEYCAP))
    keys.append(dict(id='bksp', label='забой', x=127, y=P.KEY_ROW_Y[0], top=P.KEYTOP_Z[0], lx=124, n=46, r=0, c=11,
                     kind='service', w=P.KEYCAP))
    keys.append(dict(id='back', label='назад на литеру', x=127, y=P.KEY_ROW_Y[1], top=P.KEYTOP_Z[1], lx=130, n=47,
                     r=1, c=11, kind='service', w=P.KEYCAP))
    return keys


def lever_angle(k, frac):
    L = P.LEVER_PIVOT_Y - k['y']
    return math.degrees(math.atan2(P.KEY_TRAVEL * frac, L))


def lever_move(mesh, k, frac):
    """Rotate about the pivot (axis X): front goes down, tail goes up."""
    a = lever_angle(k, frac)
    return rotx(mesh, a, P.LEVER_PIVOT_Y, (P.LEVER_Z0 + P.LEVER_Z1) / 2)


def keyboard(st):
    parts = []
    for k in key_list():
        frac = st.pressed.get(k['n'], 0.0)
        dz = -P.KEY_TRAVEL * frac
        w = k['w']
        # rev. 0.9c: the legend is debossed 0.6 mm into the cap top (relief.key_legend)
        cap = cached(f"cap_{k['id']}", lambda k=k, w=w: RL.cut_top(cbox(k['x'], k['y'], k['top'] - 4, w, 14 if k['kind'] == 'space' else w, 8),
                                                              RL.key_legend(k, k['top']), k['top'])).translate((0, 0, dz))
        parts.append(Part(f"cap {k['id']}", 'keys', 'print', cap, COL['key'], 'keycap' if k['kind'] != 'space' else 'spacebar',
                          'PETG', mov=f"key{k['n']}"))
        sx = k['lx']
        # rev. 0.14b (stage 1): the stem used to stand on the lever's riser above the comb, a ball on a post -- every cap
        # toppled at 5 deg. Now the stem comes down to the lever's top through the comb (guided over the whole stroke),
        # its pin sits in the lever's slot (the lever is kept sideways by the stem), and the collar at its foot with a
        # 0.5 mm rubber pad bears on the comb's underside: the rest stop against the return spring under the lever.
        z0 = STEM_Z0
        # rev. 0.14b: every stem is 3 x 4 mm, as wide as the lever: its lower end goes down between the code plates of
        # the neighbouring levers (0.2 mm on each side of a lever); not round, so no cap turns about its stem
        # rev. 0.16b: the stem goes 4 mm up into its cap (a socket, press fit, no glue); it used to end at the cap's
        # underside, the cap standing on its end. A cap on a bridge (below) has its socket in the bridge
        top = k['top'] - (8 if abs(sx - k['x']) > 0.1 else 4)
        stem = box(sx - STEM_X, sx + STEM_X, k['y'] - STEM_Y, k['y'] + STEM_Y, z0 + 1.0, top)
        # the collar's foot is an arc (R 6 about X): it rolls on the lever, which tilts 5 deg over the stroke
        foot = cyl((sx - 3, k['y'], z0 + COLLAR_R), (sx + 3, k['y'], z0 + COLLAR_R), COLLAR_R, 48)
        stem = stem + (box(sx - STEM_X, sx + STEM_X, k['y'] - COLLAR_Y, k['y'] + COLLAR_Y, z0, P.COMB_Z[0]) ^ foot) + \
            box(sx - PIN_X, sx + PIN_X, k['y'] - PIN_Y, k['y'] + PIN_Y, z0 - PIN_H, z0 + 1.0)
        stem = stem.translate((0, 0, dz))
        if abs(sx - k['x']) > 0.1:
            # rev. 0.16b (order of assembly): the bridge from the stem to a cap standing aside of it (space bars,
            # backspace, back) is the cap's, not the stem's: with the collar under the comb and the bridge over it the
            # stem could go through the comb neither way. Now the stem goes up through the comb from below like the
            # others, and the cap with its bridge is pressed onto the stem's end (a socket 3 mm deep, press fit)
            bridge = box(min(sx, k['x']) - 2, max(sx, k['x']) + 2, k['y'] - 2, k['y'] + 2, k['top'] - 11, k['top'] - 7.5)   # 0.5 into the cap: one body
            socket = box(sx - STEM_X, sx + STEM_X, k['y'] - STEM_Y, k['y'] + STEM_Y, k['top'] - 11.5, k['top'] - 8)
            parts[-1].mesh = parts[-1].mesh + (bridge - socket).translate((0, 0, dz))
            parts[-1].note = 'колпачок с перемычкой к штоку, стоящему в стороне: надевается на конец штока гнездом 3 мм с натягом (ред. 0.16b)'
        parts.append(Part(f"stem {k['id']}", 'keys', 'print', stem, COL['key'], 'keystem', 'PETG', mov=f"key{k['n']}"))
    # key comb: guides the stems
    comb = box(-138, 140, P.KEY_ROW_Y[3] - 10, P.KEY_ROW_Y[0] + 9, *P.COMB_Z)
    def hole(k):
        # rev. 0.14b: guides the stem itself (3 x 4 in 3.5 x 4.5)
        return box(k['lx'] - STEM_X - 0.25, k['lx'] + STEM_X + 0.25, k['y'] - STEM_Y - 0.25, k['y'] + STEM_Y + 0.25,
                   P.COMB_Z[0] - 1, P.COMB_Z[1] + 1)
    holes = [hole(k) for k in key_list() if k['kind'] != 'space']
    comb = comb - union(holes) - box(-127.8, -124.2, -317.2, -315.0, P.COMB_Z[0] - 1, P.COMB_Z[0] + 1.3)         # rev. 0.27: over the bend of the housing O
    parts.append(Part('key comb', 'keys', 'print', comb, (110, 112, 120), 'comb', 'PETG',
                      note='печатается двумя частями; стык над средней лапкой бруса, по винту М2 в каждую половину (ред. 0.16b)', printable=with_rebuild(lambda comb=comb: split_planes(comb, 0, [0.0]), lambda m: split_planes(m, 0, [0.0]))))
    # space bar guide: a second, short comb under the space bars
    sc = box(-120, 120, P.SPACE_Y - 9, P.SPACE_Y + 9, *P.COMB_Z) - union(
        [hole(k) for k in key_list() if k['kind'] == 'space'])
    parts.append(Part('space comb', 'keys', 'print', sc, (110, 112, 120), 'comb_space', 'PETG',
                      note='печатается целиком, по диагонали стола (ред. 0.16b)'))
    return parts


# --------------------------------------------------------------------------------------------- levers
RISER_TOP = 70.0                    # rev. 0.14b: no riser any more; kept for the cap and stem heights elsewhere
STEM_Z0 = P.LEVER_Z1                # rev. 0.14b: the stem stands on the lever's top
STEM_X, STEM_Y = P.LEVER_T / 2, 2.0  # half sizes of the stem
COLLAR_Y, COLLAR_R, PIN_X, PIN_Y, PIN_H = 4.0, 6.0, 0.5, 0.7, 3.0    # stem collar (rest stop), pin into the lever's slot
SLOT_X, SLOT_Y = 0.7, 1.9                                 # the lever's slot: 1.4 wide; under the stem the lever moves 0.2 mm along Y and tilts 3.5-5 deg over the stroke
KRS_Y, KRS_PRE, KRS_K = P.KRS_Y, P.KRS_PRE, P.KRS_K    # rev. 0.14b: key return springs under the levers (params)
KRS_BAR_Z = (19.0, 25.0)            # their steel bar between the code bars and the lock bail
LOCK_Y = -200.0                     # rev. 0.8: lock comb under the levers
LOCK_Z = (40.5, 42.5)               # comb plane: under the tabs of the levers at rest, over the tab of a pressed lever
LOCK_TAB = (LOCK_Z[1] + 0.5, P.LEVER_Z0)      # tab under each lever (full width)
LOCK_NECK = (P.LEVER_Z0, P.LEVER_Z0 + 6.5)    # neck above the tab: only the right 1 mm of the lever is left
WL_WIRE = dict(x=150.0, z=26.5, stop=160.0)     # rev. 0.17: the W latch's wire on the lock link
LOCK_SPR = (151.2, 160.5)           # rev. 0.27: the lock link's right end, the face its spring stands on
LOCK_SHIFT = 1.55                   # the comb shifts 1.55 mm along X while the cycle runs: teeth under the tabs, the neck in a slot
RACE_Y, FIN_H = -180.0, 5.0         # ball race
# selector bars along X above the lever tails: lift bits l1, l2 (rows), l4 (shift); rotate bits r1..r8 (column)
BIT_Y = {'l1': -5.0, 'l2': -1.0, 'l4': 3.0, 'r1': 7.0, 'r2': 11.0, 'r4': 15.0, 'r8': 19.0}   # rev. 0.8: under the latch lanes
BIT_Z = P.LEVER_Z1 + 3.0          # underside of the lift-bit bails at rest


def has_return_spring(k):
    """rev. 0.14b: the keys of one frame (letters, spaces) carry the return spring of node A (params.KEY_RETURN_N)."""
    return k['kind'] in ('char', 'space')


def krs_top(k, frac):
    """Height of the lever's underside over the return spring (the boss's root) at the key's stroke `frac`."""
    a = math.radians(lever_angle(k, frac))
    zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    dy, dzz = KRS_Y - P.LEVER_PIVOT_Y, P.LEVER_Z0 - zc
    return zc + dy * math.sin(a) + dzz * math.cos(a), P.LEVER_PIVOT_Y + dy * math.cos(a) - dzz * math.sin(a)


def key_return(st):
    """rev. 0.14b: return springs of the keys (compression 3.5 x 0.3 mm on the bar's bosses, under the levers' bosses)
    and their bar on two posts at the ends."""
    parts = []
    xs = [k['lx'] for k in key_list() if has_return_spring(k)]
    x0, x1 = min(xs) - 4.0, max(xs) + 4.0
    bar = box(x0, x1, KRS_Y - 2.0, KRS_Y + 2.0, *KRS_BAR_Z) + union(
        [zcyl(x, KRS_Y, KRS_BAR_Z[1] - 0.5, KRS_BAR_Z[1] + 3.0, 1.2, 16) for x in xs])
    parts.append(Part('key return bar', 'levers', 'cut', bar, COL['steel'], 'bar4x6', 'сталь',
                      f'полоса 4×6 мм, {x1 - x0:.0f} мм, с бобышками под пружины (запрессованные штифты)'))
    for sx, xx in ((-1, x0), (1, x1)):
        xa, xb = sorted((xx, xx + sx * 4.0))
        # the foot reaches back only: the tier carriages and the O plates come to y = -226.5 on tier 1
        post = box(xa, xb, KRS_Y - 2.0, KRS_Y + 2.0, 0.0, KRS_BAR_Z[1]) + box(xa - 3, xb + 3, KRS_Y - 2.0, KRS_Y + 9.0, 0.0, 2.0)
        post = post + cyl((xa, KRS_Y, SD.TS['z']), (xb, KRS_Y, SD.TS['z']), 4.2, 32) - cyl((xa - 1, KRS_Y, SD.TS['z']), (xb + 1, KRS_Y, SD.TS['z']), SD.TS['r'] + 0.05, 24)      # rev. 0.27: the shift's shaft
        parts.append(Part(f'key return bar post {sx:+d}', 'levers', 'print', post, (110, 112, 120), 'krs_post', 'PETG',
                          note='стойка на основании, два самореза'))
    for k in key_list():
        if not has_return_spring(k):
            continue
        zt, yt = krs_top(k, st.pressed.get(k['n'], 0.0))
        sp = geo.tube(k['lx'], KRS_Y, KRS_BAR_Z[1], zt, 1.75, 1.45)
        parts.append(Part(f"key return spring {k['id']}", 'levers', 'buy', sp, COL['steel'], 'spring_key', 'сталь',
                          f'пружина сжатия 3,5×0,3 мм, {KRS_PRE:.2f} Н в покое, {KRS_K} Н/мм'.replace('.', ',', 1), mov=f"kspring{k['n']}"))
    return parts


GB_X0 = 167.6               # rev. 0.14 stage 2b: the governor's brake, left of the cycle stop arm's sweep (x 176.5..180.5)


def governor_brake(yD, zC):
    """rev. 0.14, stage 2b of the physics checks: the fan alone let the shaft run twice its design speed at full wind
    (its drag goes with w^2). A gramophone governor on the same arbor caps it: three brass weights on flat springs
    between a fixed and a sliding collar; above the setting (params.GOV_T_FREE per free turn of the cycle shaft) the
    weights fly out, the springs draw the sliding collar to the left and its felt presses the fixed brake plate.
    The plate on its post also carries the arbor's left end; the setting is the plate's screw (axial position)."""
    out = []
    x0 = GB_X0
    plate = cyl((x0, yD, zC), (x0 + 1.2, yD, zC), 9.0, 48) + box(x0, x0 + 1.2, yD - 4, yD + 4, 0.0, zC) + \
        box(x0, x0 + 4.5, yD - 6, yD + 6, 0.0, 2.0)
    plate = plate - cyl((x0 + 0.05, yD, zC), (x0 + 2.5, yD, zC), 1.6, 16)
    out.append(Part('governor brake plate', 'drive', 'print', plate, (110, 112, 120), 'gov_brake_plate', 'PETG',
                    note='тормозная шайба регулятора на стойке (два самореза в основание); левая опора оси; винт уставки скорости'))
    pad = cyl((x0 + 1.2, yD, zC), (x0 + 1.8, yD, zC), 6.5, 48) - cyl((x0 + 1, yD, zC), (x0 + 3, yD, zC), 2.5, 16)
    out.append(Part('governor brake pad', 'drive', 'buy', pad, (90, 70, 60), 'felt13', 'войлок',
                    note='войлочное кольцо 13×5×0,6 мм, наклеено на шайбу'))
    xs0, xs1 = x0 + 1.9, x0 + 3.4                       # sliding collar (a 0.1 mm gap to the felt at rest)
    xf0, xf1 = x0 + 7.4, x0 + 8.7                       # fixed collar, pinned to the arbor (clear of the stop arm at 176.5)
    out.append(Part('governor sliding collar', 'drive', 'buy',
                    cyl((xs0, yD, zC), (xs1, yD, zC), 6.5, 48) - cyl((xs0 - 1, yD, zC), (xs1 + 1, yD, zC), 1.55, 16),
                    COL['brass'] if 'brass' in COL else (190, 160, 80), 'gov_collar', 'латунь', note='скользящая муфта: латунь, торец по войлоку'))
    out.append(Part('governor fixed collar', 'drive', 'buy',
                    cyl((xf0, yD, zC), (xf1, yD, zC), 5.0, 32) - cyl((xf0 - 1, yD, zC), (xf1 + 1, yD, zC), 1.55, 16),
                    COL['brass'] if 'brass' in COL else (190, 160, 80), 'gov_collar_fix', 'латунь', note='неподвижная муфта: латунь, штифт 1 мм в оси'))
    xm = 0.5 * (xs1 + xf0)
    for i in range(3):
        a = math.radians(90.0 + 120.0 * i)
        cy, cz = math.cos(a), math.sin(a)
        r_end, r_mid = 4.6, 7.0
        # rev. 0.14: the ends go into the collars (soldered in holes), not against their faces
        p0 = (xs0 + 0.4, yD + r_end * cy, zC + r_end * cz); p1 = (xm, yD + r_mid * cy, zC + r_mid * cz); p2 = (xf1 - 0.4, yD + r_end * cy, zC + r_end * cz)
        leaf = cyl(p0, p1, 0.35, 8) + cyl(p1, p2, 0.35, 8)
        out.append(Part(f'governor leaf spring {i + 1}', 'drive', 'buy', leaf, COL['steel'], 'gov_leaf', 'сталь',
                        note='плоская пружина 0,1×2 мм между муфтами'))
        w = Manifold.sphere(2.0, 20).translate((xm, yD + 9.0 * cy, zC + 9.0 * cz)) + \
            cyl((xm, yD + 6.4 * cy, zC + 6.4 * cz), (xm, yD + 8.0 * cy, zC + 8.0 * cz), 0.6, 8)    # rev. 0.14: the stem rivets through the leaf
        out.append(Part(f'governor weight {i + 1}', 'drive', 'buy', w, (190, 160, 80), 'gov_weight', 'латунь',
                        note='грузик регулятора: латунный шарик Ø4 мм на пружине'))
    return out


def lever_mesh(k):
    x = k['lx']; t = P.LEVER_T / 2
    y_front = k['y'] - 4
    zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    body = box(x - t, x + t, y_front, P.LEVER_TAIL_Y, P.LEVER_Z0, P.LEVER_Z1)
    # rev. 0.14b: no riser; a slot for the stem's pin (the stem is guided by the comb, the lever by the stem)
    body = body - box(x - SLOT_X, x + SLOT_X, k['y'] - SLOT_Y, k['y'] + SLOT_Y, P.LEVER_Z1 - PIN_H - 0.5, P.LEVER_Z1 + 1)
    if plate_lugs(k):                # rev. 0.26: rows whose plate stands before the key: a tongue forward over the strap, for the plate's M2
        yf = plate_screw_y(k) - 4.0
        if yf < y_front - 0.01:
            body = body + box(x - t, x + t, yf, y_front + 1.0, P.LEVER_Z0, P.LEVER_Z0 + 6.5)
    if has_return_spring(k):         # boss for the return spring
        body = body + zcyl(x, KRS_Y, P.LEVER_Z0 - 3.0, P.LEVER_Z0 + 0.5, 1.2, 16)
    body = body - cyl((x - 3, P.LEVER_PIVOT_Y, zc), (x + 3, P.LEVER_PIVOT_Y, zc), 2.15, 16)
    # rev. 0.16b (order of assembly): the pivot hole is open downwards. The lever, with its code plate screwed on at the
    # bench, is laid onto the rod from above; the closed hole had it threaded along the rod, where the plate cannot
    # pass the bails' side plates, and the plate stood before its lever on its grubs' ends on the round bail bars.
    # The lever keeper over the rod (levers()) keeps it down; the key and the tail push it onto the rod anyway
    body = body - box(x - 3, x + 3, P.LEVER_PIVOT_Y - 2.15, P.LEVER_PIVOT_Y + 2.15, P.LEVER_Z0 - 1, zc)
    if k['kind'] == 'char' or k['id'] == 'shift':
        # notch under the row-bit bails; lugs only where the key's row (or shift) sets the bit
        body = body - box(x - 3, x + 3, -10, P.LEVER_TAIL_Y + 1, P.LEVER_Z1 - 7, P.LEVER_Z1 + 1)
        r = P.ROW_CODE[k['r']]          # rev. 0.8: row code by frequency, not the keyboard row itself
        for bit, yb in ((1, BIT_Y['l1']), (2, BIT_Y['l2'])):
            if k['kind'] == 'char' and (r & bit):
                body = body + box(x - t, x + t, yb - 1.2, yb + 1.2, P.LEVER_Z1 - 7, BIT_Z - lug_gap(k, yb + 1.2))
        if k['id'] == 'shift':
            yb = BIT_Y['l4']
            body = body + box(x - t, x + t, yb - 1.2, yb + 1.2, P.LEVER_Z1 - 7, BIT_Z - lug_gap(k, yb + 1.2))
        if k['kind'] == 'char':          # lug under the column pusher
            body = body + box(x - t, x + t, TAIL_LUG[0], TAIL_LUG[1], P.LEVER_Z1 - 7, PUSH_Z0 - lug_gap(k, TAIL_LUG[1]))
    if k['kind'] not in ('char',) and k['id'] != 'shift':
        body = body - box(x - 3, x + 3, -10, P.LEVER_TAIL_Y + 1, P.LEVER_Z1 - 7, P.LEVER_Z1 + 1)   # no selector work
    if k['kind'] == 'space':             # rev. 0.11: the spaces set r1 + r4 (position 5: the shuttle stays in the middle)
        body = body + box(x - t, x + t, TAIL_LUG[0], TAIL_LUG[1], P.LEVER_Z1 - 7, PUSH_Z0 - lug_gap(k, TAIL_LUG[1]))
    # rev. 0.8 interlocks: a tab under the lever for the lock bail and a fin into the ball race (code keys only)
    if k['kind'] in ('char', 'space') or k['id'] == 'shift':
        body = body + box(x - t, x + t, LOCK_Y - 1.5, LOCK_Y + 1.5, *LOCK_TAB)
        body = body - box(x - t - 0.1, x + t - 1.0, LOCK_Y - 4.2, LOCK_Y + 4.2, *LOCK_NECK)
        body = body + box(x - 1.0, x + 1.0, RACE_Y - 1.0, RACE_Y + 1.0, P.LEVER_Z0 - FIN_H, P.LEVER_Z0)
    lug = SD.lever_lug(k)                # rev. 0.27: the shift and the spaces press the cranks of their shafts
    return body if lug is None else body + lug


def levers(st):
    parts = []
    for k in key_list():
        frac = st.pressed.get(k['n'], 0.0)
        m = lever_move(lever_mesh(k), k, frac)
        parts.append(Part(f"lever {k['id']}", 'levers', 'print', m, COL['lever'], 'lever', 'PETG',
                          mov=f"key{k['n']}", printable=with_rebuild(lambda k=k: lever_pieces(k), lambda m, k=k: lever_pieces(k, m))))
        if lever_split(k):
            for i, pin in enumerate(lap_pins(k)):
                parts.append(Part(f"lever lap pin {k['id']} {i + 1}", 'levers', 'buy', lever_move(pin, k, frac), COL['steel'], 'pin2x3',
                                  'сталь', note='штифт 2×3 мм поперёк нахлёста рычага, в натяг, заподлицо с гранями (ред. 0.16b)',
                                  mov=f"key{k['n']}"))
    zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    # rev. 0.14 (physics checks): the rod ended 2 mm short of its brackets; it passes through them, E-clips outside
    parts.append(Part('lever pivot rod', 'levers', 'buy', cyl((-157.5, P.LEVER_PIVOT_Y, zc), (157.5, P.LEVER_PIVOT_Y, zc), 2.0, 16),
                      COL['steel'], 'rod4x315', 'сталь', 'пруток 4 мм, 315 мм, с канавками под стопорные кольца'))
    # rev. 0.8 interlocks: the lock bail slides 6 mm under the tabs while the cycle runs (the pressed lever cannot rise,
    # the others cannot go down); the ball race lets one fin in at a time; R or O at 15.5 mm trips the cycle.
    xl0, xl1 = lever_x(-1) - 3, lever_x(44) + 3
    dl = LOCK_SHIFT * lock_eff(st)               # rev. 0.17: the right margin locks the keys too
    lb = box(xl0 - 4, xl1 + 4, LOCK_Y - 3.0, LOCK_Y + 3.0, *LOCK_Z)
    # rev. 0.16h: the left end into its guide's slot (it stopped 1 mm short of both guides and lay on nothing: stage 1
    # found it held by friction alone); 7.4 mm in, 1.55 + 0.05 short of the guide's far side when the comb is shifted.
    # (The right end needs none: the lock link, the same piece, lies in the right guide's notch.)
    lb = lb + box(-(xl1 + 7.4), xl0 - 4 + 0.01, LOCK_Y - 3.0, LOCK_Y + 3.0, *LOCK_Z)
    lb = lb - union([box(lever_x(n) - 1.7, lever_x(n) + 1.7, LOCK_Y - 4, LOCK_Y + 4, LOCK_Z[0] - 1, LOCK_Z[1] + 1)
                     for n in range(-1, 45)])
    # rev. 0.16b: those slots go across the comb's whole width (a pressed lever goes 12 mm down here, its neck through
    # the comb's plane, and its full body past the comb in front and behind), so the teeth were 47 loose pieces -- a
    # steel part, the build's one-body check did not look at it. The teeth now stand on a spine under the comb, in
    # front of the levers' tabs and under the lowest pressed lever (z 33..35.6, 0.5 mm under it): a leg between each
    # two levers; the comb is milled from one bar
    legs = [box(lever_x(n) + 1.7, lever_x(n + 1) - 1.7, LOCK_Y - 3.0, LOCK_Y - 2.0, 35.5, LOCK_Z[0] + 0.1) for n in range(-1, 44)]
    legs += [box(xl0 - 1, lever_x(-1) - 1.7, LOCK_Y - 3.0, LOCK_Y - 2.0, 35.5, LOCK_Z[0] + 0.1),
             box(lever_x(44) + 1.7, xl1 + 1, LOCK_Y - 3.0, LOCK_Y - 2.0, 35.5, LOCK_Z[0] + 0.1)]
    lb = lb + union(legs) + box(xl0 - 1, xl1 + 1, LOCK_Y - 4.0, LOCK_Y - 2.0, 33.0, 35.6)
    parts.append(Part('lock bail', 'levers', 'cut', lb.translate((dl, 0, 0)), COL['steel'], 'comb_plate', 'сталь',
                      'запорная гребёнка 2 мм: прорези под рычаги, сдвиг на полшага на время цикла; зубья на ножках к хребту под ней, фрезерована из одного бруска (ред. 0.16b)', mov='lock'))
    for sx in (-1, 1):
        g0, g1 = sorted((sx * (xl1 + 5), sx * (xl1 + 9)))
        g = box(g0, g1, LOCK_Y - 6, LOCK_Y + 6, 0, LOCK_Z[1] + 2)
        g = g - box(-200, 200, LOCK_Y - 3.3, LOCK_Y + 3.3, LOCK_Z[0], LOCK_Z[1] + 0.3)   # rev. 0.16: the comb lies on the slot floor
        if sx > 0:          # rev. 0.15: a notch for the lock link's drop (it ran 0.9 mm through the guide)
            g = g - box(117.8, 123.0, LOCK_Y - 2.7, LOCK_Y + 7.0, 22.0, LOCK_Z[1] + 0.3)   # the link lies on its floor
        parts.append(Part(f'lock bail guide {sx:+d}', 'levers', 'print', g, (110, 112, 120), 'lock_guide', 'PETG'))
    # lock link: route: along X to x = 121 (between lane O and the backspace lever), down to z 22 (over the cross member), along Y to
    # y = -35 (clear of the cams), there along X: to the right for the wires, to the left to the face cam on the cycle shaft, which
    # pushes its finger while the cycle runs (rev. 0.27, trip.py; until then the link ended by the latch and nothing moved it)
    zl = (22.0, 24.5)
    xr = 119.0          # (rev. 0.15: the right guide has a notch for the drop -- with the lock in, 1.55 mm on, the drop
                        # comes within 0.4 mm of the backspace lever, so it cannot move right instead)
    ll = box(xl1 + 3, xr + 1.5, LOCK_Y - 2.5, LOCK_Y + 0.5, LOCK_Z[0], LOCK_Z[1]) + \
        box(xr - 1.0, xr + 1.5, LOCK_Y - 2.5, LOCK_Y + 0.5, zl[0], LOCK_Z[1]) + \
        box(xr - 1.0, xr + 1.5, LOCK_Y - 2.5, CAM_Y - 35.0, *zl) + box(xr - 1.0, LOCK_SPR[0], CAM_Y - 38.0, CAM_Y - 35.0, *zl) + \
        TR.lock_link(xr + 1.5, (CAM_Y - 38.0, CAM_Y - 35.0), zl)
    # rev. 0.17: a tab bent up on the run along X holds the W latch's wire: its sheath stop is 10 mm to the right, so the
    # wire is tight while the bail is back (at rest: the pawl held up) and slack while the cycle runs (the pawl drops in)
    # rev. 0.17: the margin lock's wire pulls the link the same way from a second tab (MLOCK)
    for wt, nm_, txt in ((WL_WIRE, 'W latch', 'собачки тяги Y'), (MLOCK['wire'], 'margin lock', 'запора на правом поле')):
        wt = dict(wt, z=WL_WIRE['z'])
        ll = ll + box(wt['x'], wt['x'] + 0.8, CAM_Y - 38.0, CAM_Y - 35.0, zl[1], wt['z'] + 1.5)
        yw = CAM_Y - 36.5
        parts.append(Part(f'{nm_} wire anchor', 'levers', 'buy', (cyl((wt['x'] - 2.0, yw, wt['z']), (wt['x'], yw, wt['z']), 1.0, 12) +
                          cyl((wt['x'], yw, wt['z']), (wt['stop'] - 0.3 - LOCK_SHIFT, yw, wt['z']), 0.3, 8)).translate((dl, 0, 0)), COL['steel'],
                          'cable_end', 'сталь', f'наконечник троса {txt} за отогнутым ушком запорной тяги (ред. 0.17)', mov='lock'))
        pst = (box(wt['stop'], wt['stop'] + 3.5, CAM_Y - 39.0, CAM_Y - 34.0, 0.0, wt['z'] - 1.8) if nm_ == 'W latch' else Manifold()) + \
            box(wt['stop'] + 0.5, wt['stop'] + 3.5, CAM_Y - 34.5, CAM_Y - 31.0, 0.0, wt['z'] + 2.5) + \
            box(wt['stop'] + 0.5, wt['stop'] + 3.5, yw - 2.2, CAM_Y - 34.5, wt['z'] - 1.9, wt['z'] + 2.5)
        parts.append(Part(f'{nm_} wire post', 'levers', 'print', pst, (110, 112, 120), 'wl_wire_post', 'PETG',
                          note=f'стойка упора оболочки троса {txt} на основании, за запорной тягой, ушком над ней (ред. 0.17)'))
        parts.append(Part(f'{nm_} cam sheath stop', 'levers', 'buy', cyl((wt['stop'], yw, wt['z']), (wt['stop'] + 7.0, yw, wt['z']), 1.6, 20) -
                          cyl((wt['stop'] - 1.0, yw, wt['z']), (wt['stop'] + 8.0, yw, wt['z']), 0.55, 12), COL['steel'], 'sheath_ferrule', 'сталь',
                          f'упор оболочки троса {txt} у запорной тяги (ред. 0.17)'))
    parts.append(Part('lock link', 'levers', 'cut', ll.translate((dl, 0, 0)), COL['steel'], 'strip3x2_5', 'сталь', mov='lock'))
    # rev. 0.27: the spring that brings the comb back (the cam only pushes): from the W latch wire's post to the link's end
    parts.append(spring('lock spring', 'levers', (LOCK_SPR[0] + dl + 0.05, CAM_Y - 36.5, 23.0), (LOCK_SPR[1] - 0.05, CAM_Y - 36.5, 23.0), 1.7, 'spring_c_3_4x12',
                        'пружина сжатия 3,4×0,35 мм между концом запорной тяги и стойкой троса: возвращает запорную гребёнку, 1,5 Н (ред. 0.27)', 'lock',
                        a='lock link', b='W latch wire post', st=st, wire=0.35))
    race = box(xl0 - 2, xl1 + 2, RACE_Y - 4, RACE_Y + 4, P.LEVER_Z0 - FIN_H - 14, P.LEVER_Z0 - FIN_H - 0.5)
    race = race - box(xl0 - 1, xl1 + 1, RACE_Y - 3, RACE_Y + 3, P.LEVER_Z0 - FIN_H - 13, P.LEVER_Z0 - FIN_H - 1.5)
    race = race - box(xl0 - 1, xl1 + 1, RACE_Y - 1.2, RACE_Y + 1.2, P.LEVER_Z0 - FIN_H - 2, P.LEVER_Z0)
    for sx in (-1, 1):
        race = race + box(sx * (xl1 + 2) - 2, sx * (xl1 + 2) + 2, RACE_Y - 4, RACE_Y + 4, 0, P.LEVER_Z0 - FIN_H - 0.5)
    parts.append(Part('ball race', 'levers', 'print', race, (110, 112, 120), 'ball_race', 'PETG',
                      note='шариковый замок: шарики 4,75 мм, свободный ход на одно перо 2 мм'))
    # rev. 0.16b: the lever keeper -- a steel strip over the levers at the pivot, 0.4 mm over their tops, screwed down on
    # the pivot brackets (two M3); the levers' pivot holes are open downwards (lever_mesh)
    KEEP_Z = P.LEVER_Z1 + 0.4
    parts.append(Part('lever keeper', 'levers', 'cut', box(-154, 154, P.LEVER_PIVOT_Y - 1.5, P.LEVER_PIVOT_Y + 1.5, KEEP_Z, KEEP_Z + 2),
                      COL['steel'], 'strip3x2x308', 'сталь', 'прижимная планка рычагов: полоса 3×2 мм, 308 мм, два винта М3 в кронштейны оси'))
    for sx in (-148, 148):
        parts.append(Part(f'pivot bracket {sx:+.0f}', 'levers', 'print',
                          box(sx - 6, sx + 6, P.LEVER_PIVOT_Y - 8, P.LEVER_PIVOT_Y + 8, 20, KEEP_Z) -
                          cyl((sx - 7, P.LEVER_PIVOT_Y, zc), (sx + 7, P.LEVER_PIVOT_Y, zc), 2.05, 16),
                          (110, 112, 120), 'pivot_bracket', 'PETG'))
    return parts


def split_planes(m, axis, cuts):
    """Cut a mesh into pieces by planes normal to axis (0, 1, 2) at the given coordinates."""
    b = m.bounding_box(); lo = list(b[:3]); hi = list(b[3:])
    edges = [lo[axis] - 1] + list(cuts) + [hi[axis] + 1]
    out = []
    for a, c in zip(edges[:-1], edges[1:]):
        l2 = [v - 1 for v in lo]; h2 = [v + 1 for v in hi]; l2[axis] = a; h2[axis] = c
        piece = m ^ box(l2[0], h2[0], l2[1], h2[1], l2[2], h2[2])
        if not piece.is_empty():
            out.append(piece)
    return out


LAP_Y = (-160.0, -120.0)              # rev. 0.16b: the lap of a lever printed in two pieces (was -150 .. -130)
LAP_PIN_Y = (-155.0, -125.0)          # two steel pins 2 x 3 across the lap, pressed in, flush with both faces
BED_DIAG = 215.0                      # the bed is 220 x 220; a lever laid diagonally fits if (L + H) / sqrt 2 <= this


def lever_split(k):
    """rev. 0.16b: a lever is printed in two pieces only if it does not fit the bed laid diagonally (row 0 fits)."""
    b = lever_mesh(k).bounding_box()
    return (b[4] - b[1] + b[5] - b[2]) / math.sqrt(2) > BED_DIAG


def lap_pins(k):
    """The two pins of a split lever's lap, at rest (axis X, through the lever's thickness)."""
    x = k['lx']; zc = (P.LEVER_Z0 + P.LEVER_Z1) / 2
    return [cyl((x - P.LEVER_T / 2, y, zc), (x + P.LEVER_T / 2, y, zc), 1.0, 16) for y in LAP_PIN_Y]


def lever_pieces(k, m=None):
    """Levers longer than the bed's diagonal are printed in two pieces with a lap 40 mm long, half the thickness each,
    and two steel pins 2 x 3 pressed across it flush with both faces (rev. 0.16b: no glue; screw heads would not pass
    between the levers, 1.75 mm apart)."""
    m = lever_mesh(k) if m is None else m; x = k['lx']
    if not lever_split(k):
        return [lay_flat_x(m)]
    y0, y1 = LAP_Y
    big = 1000
    front = (m ^ box(x - 5, x + 5, -big, y0, -big, big)) + (m ^ box(x - 5, x, y0, y1, -big, big))
    rear = (m ^ box(x - 5, x + 5, y1, big, -big, big)) + (m ^ box(x, x + 5, y0, y1, -big, big))
    return [lay_flat_x(front), lay_flat_x(rear)]


def _lay_back_y(m):
    """rev. 0.16b: a part flat in Y laid with its back (-Y) on the bed (Y -> Z)."""
    m = m.rotate((90, 0, 0))
    b = m.bounding_box()
    return m.translate((-b[0], -b[1], -b[2]))


def lay_flat_x(m):
    """Lay a part whose thin direction is X onto the bed (X -> Z)."""
    m = m.rotate((0, 90, 0))
    b = m.bounding_box()
    return m.translate((-b[0], -b[1], -b[2]))


# --------------------------------------------------------------------------------------- code plates
def bar_y(zone, k, tier=0):
    return zone[0] + 4 + P.BAIL_PITCH * k + P.TIER_SHIFT * tier


def bail_slot(bail):
    """rev. 0.15: slot of a lug on the bail bars; 'T' (the bar pad) takes the free slot of the old frame B."""
    return P.BAIL_ORDER.index('B' if bail == 'T' else bail)


def plate_lugs(k):
    """[(bail name, tier, gap mm)] for the code plate of key k."""
    if k['kind'] == 'space':
        w = 4 if k['id'] == 'space4' else 6
        return [('R', t, 0.0) for t in (0, 1)] + [('W', t, P.TP - P.K_STEP * (w - P.W_OFFSET)) for t in (0, 1)]
    if k['kind'] != 'char':
        return []
    out = []
    for tier in (0, 1):
        item = D.ROWS[k['r']][k['c']][tier]
        if item is None:
            continue
        it = D.ITEMS[item]
        if it['kind'] in D.ADV:
            # rev. 0.10: W, B and C are read from the shuttle; the plate only resets the memory and trips the cycle
            out += [('R', tier, 0.0)]
        else:
            out.append(('O', tier, 0.0))
            if it.get('below'):
                out.append(('N', tier, 0.0))
    return out


GRUBS = [3, 4, 5, 6, 8, 10, 12, 16, 20, 25]


def grub_length(gap):
    prot = P.BOSS_Z[0] - P.BAIL_Z - gap        # visible length below the boss
    for L in GRUBS:
        if prot + 4 <= L <= prot + (P.BOSS_Z[1] - P.BOSS_Z[0]):
            return L, prot
    return None, prot


def plate_zone(k):
    return P.ZONE_A if k['n'] % 2 == 0 else P.ZONE_B


def plate_screw_y(k):
    """rev. 0.26: where the plate's M2 stands: in its boss, 4 mm or more off its set screws, as near the key as that allows"""
    zone = plate_zone(k); lugs = [bar_y(zone, bail_slot(b), t) for b, t, _ in plate_lugs(k)]
    ys = [y for y in np.arange(zone[0] + 2.5, zone[1] - 2.4, 0.5) if min(abs(y - v) for v in lugs) >= 4.2]
    return float(min(ys, key=lambda y: abs(y - k['y'])))


def plate_mesh(k):
    x = k['lx']; zone = plate_zone(k)
    y0, y1 = zone[0] - 1, zone[1] + 1
    ya = k['y']
    bw = P.BOSS_W / 2; st = P.STRAP_T / 2
    m = box(x - bw, x + bw, y0, y1, *P.BOSS_Z)
    # rev. 0.9b: a strap 3 mm wide under the lever (its full width) from the boss to the key; an M2 screw at the key
    # holds the plate to the lever. One solid body (earlier the hanger tongue could hang free of the strap).
    t = P.LEVER_T / 2
    ys0, ys1 = min(y0, ya - 4), max(y1, ya + 4)
    m = m + box(x - t, x + t, ys0, ys1, P.LEVER_Z0 - 3.0, P.LEVER_Z0)
    # rev. 0.26: the screw goes up through the boss, its head sunk (at the key it stood in the neighbours' bosses, 4.75 mm away)
    yk = plate_screw_y(k)
    holes = [zcyl(x, yk, P.LEVER_Z0 - 4, P.LEVER_Z0 + 1, 0.8, 10), zcyl(x, yk, P.BOSS_Z[0] - 1, P.LEVER_Z0 - 3.0, 2.1, 16)]
    for bail, tier, gap in plate_lugs(k):
        yb = bar_y(zone, bail_slot(bail), tier)
        holes.append(zcyl(x, yb, P.BOSS_Z[0] - 1, P.BOSS_Z[1] + 1, 1.25, 12))
    return m - union(holes)


def plates(st):
    parts = []
    for k in key_list():
        lugs = plate_lugs(k)
        if not lugs:
            continue
        dz = -P.TP * st.pressed.get(k['n'], 0.0)
        zone = plate_zone(k)
        parts.append(Part(f"plate {k['id']}", 'plates', 'print', plate_mesh(k).translate((0, 0, dz)), COL['plate'],
                          'code_plate', 'PETG', mov=f"key{k['n']}", printable=with_rebuild(lambda k=k: lay_flat_x(plate_mesh(k)), lay_flat_x)))
        for bail, tier, gap in lugs:
            L, prot = grub_length(gap)
            yb = bar_y(zone, bail_slot(bail), tier)
            ztip = P.BAIL_Z + gap
            g = zcyl(k['lx'], yb, ztip, ztip + L, 1.5, 12).translate((0, 0, dz))
            # rev. 0.16d: its hex socket at the top (the code is set by turning it from above), the cut keeps the plain end
            import fasteners as FAST_
            shown = g - FAST_.drive_recess((k['lx'], yb, ztip + L + dz), (0.0, 0.0, -1.0), 'M3', grub=True)
            parts.append(Part(f"grub {k['id']} {bail}{tier}", 'plates', 'buy', shown, COL['grub'], f'grubM3x{L}',
                              'сталь', f'установочный винт М3×{L}, плоский конец', mov=f"key{k['n']}", cut=g))
    return parts


# --------------------------------------------------------------------------------------------- bails
BAR_R = 2.5


# rev. 0.8: each gauge frame moves on four vertical guides (pure translation). Side plates sit in their own lanes
# (|x|), clear of the service levers at x = 124, 130 and -127 and of the space-key levers at 106.9; the beam that joins
# the two bars of a frame runs over every other frame's bars with 1 mm to spare when it is fully down.
LANES = LK.LANES
GUIDE_Y = {'front': (-386.0, -380.0), 'rear': (-241.0, -235.0)}   # sleeves of neighbouring lanes alternate in y
BEAM_Z = (P.BAIL_Z + 17.0, P.BAIL_Z + 20.0)                         # 39..42: 1 mm over the other bars at full travel
SLEEVE_Z = (BEAM_Z[0] - 2.0, BEAM_Z[1] + 6.0)
TIER_TOP_Z = (SLEEVE_Z[1] + 2.0, SLEEVE_Z[1] + 5.0)                 # front guide bracket (rods hang from it)
TIER_BOT_Z = (0.0, 4.0)                                             # rear guide strip (rods stand on it)


def lane_order():
    return sorted(LANES, key=lambda n: LANES[n])


def guide_y(name):
    k = lane_order().index(name) % 2
    return GUIDE_Y['front'][k], GUIDE_Y['rear'][k]


def bail_plate(name, sx):
    i = P.BAIL_ORDER.index(name)
    x = sx * LANES[name]
    ya = bar_y(P.ZONE_A, i); yb_ = bar_y(P.ZONE_B, i)
    zc = P.BAIL_Z - BAR_R
    yf, yr = guide_y(name)
    m = box(x - 2, x + 2, yf, yr, *BEAM_Z)
    for yy in (ya, yb_):
        m = m + box(x - 2, x + 2, yy - 4, yy + 4, zc - 4, BEAM_Z[1])
    for yy in (yf, yr):
        m = m + zcyl(x, yy, *SLEEVE_Z, 3.0, 24)
        m = m - zcyl(x, yy, SLEEVE_Z[0] - 1, SLEEVE_Z[1] + 1, 1.55, 16)
    for yy in (ya, yb_):
        m = m - cyl((x - 3, yy, zc), (x + 3, yy, zc), BAR_R + 0.05, 24)
    if (sx < 0 and name in ('W', 'O')) or (sx > 0 and name == 'R'):
        m = follower_track(m, name, x)
    return m


LIP_GAP = 0.05                       # rev. 0.27: over the roller


def follower_track(m, name, x):
    """rev. 0.27: the left plates of W and O take their follower's roller between the beam and a lip over it: the frame
    goes down and would leave a roller that only lies on it. The lip is on the -X half of the lane (the arm on the +X
    half, as at the slides of B and C); long enough for the roller's arc and for the shift key's 4.5 mm."""
    ys, zs = LK.SLEEVE_AXIS; R = LK.ROLLER_R; t = 1.5
    r, h0 = (LK.FOLLOW_R, LK.H0) if name == 'W' else (LK.O_FOL['r'], LK.O_FOL['h0']) if name == 'O' else (LK.R_FOL['r'], LK.R_FOL['h0'])
    smax = LK.frames()[name]['travel']
    y0 = ys - math.sqrt(r * r - h0 * h0)                        # the roller's centre at rest and at the end of the stroke
    y1 = ys - math.sqrt(r * r - (h0 + smax) ** 2)
    ya, yb = y0 - P.TIER_SHIFT - R - 0.4, y1 + 0.6
    zr = zs - h0                                                # the roller's centre
    zl = zr + R + LIP_GAP
    xw = x - 1.5 - 0.2                                          # the roller's left face, the web beside it
    if name in ('O', 'R'):                                      # the track is sunk into the beam (rod A runs beside it: no room for
        ye = y1 + R + 0.8                                       # a web): a floor under it, the lip held at both its ends
        m = m - box(x - 3.0, x + 3.0, ya, ye, zr - R, BEAM_Z[1] + 1.0)
        if name == 'O':                                         # (R's roller is 3 mm higher: the beam itself is the floor; other frames' bars are under it)
            m = m + box(x - 2.0, x + 2.0, ya - 3.0, -330.5, zr - R - 3.0, zr - R) + box(x - 2.0, x + 2.0, ya - 3.0, ya, zr - R - 0.01, BEAM_Z[1])
        # the lip is a strip of its own on two screws (follower_lip): the roller does not go in under it from any side
        return m + box(x - 2.0, x + 2.0, ya - 11.0, ya, BEAM_Z[1] - 0.01, zl)
    else:
        m = m + box(xw - 1.5, xw, ya, yb, BEAM_Z[0], zl + t) + box(xw - 1.5, x, ya, yb, *BEAM_Z)
    return m + box(xw - 0.01, x - LK.HALF, ya, yb, zl, zl + t)


def follower_lip(x, F=LK.O_FOL):
    """rev. 0.27: the lip over the rollers of O and R: a steel strip 1.5 mm, half the lane wide where the arm goes, held at
    its rear end by two M2 into the plate (at the front the arm lies too low for a screw: 3 N bend its free 24 mm by 0.04 mm). -> (mesh, [the screws' (x, y, z of the head's face)])"""
    ys, zs = LK.SLEEVE_AXIS; R = LK.ROLLER_R; t = 1.5; r, h0 = F['r'], F['h0']
    ya = ys - math.sqrt(r * r - h0 * h0) - P.TIER_SHIFT - R - 0.4
    ye = ys - math.sqrt(r * r - (h0 + LK.frames()['O']['travel']) ** 2) + R + 0.8
    zl = zs - h0 + R + LIP_GAP
    m = box(x - 2.0, x - LK.HALF, ya - 1.0, ye, zl, zl + t) + box(x - 2.0, x + 2.0, ya - 11.0, ya, zl, zl + t)
    return m, [(x, ya - 3.0, zl + t), (x, ya - 8.0, zl + t)]


FRAMES = ('R', 'W', 'O', 'N')      # rev. 0.10: the B and C frames are gone (slides under their followers, reader.py)


def bails(st):
    parts = []
    dy = P.TIER_SHIFT * st.tier
    for i, name in enumerate(P.BAIL_ORDER):
        if name not in FRAMES:
            continue
        dz = -st.frames.get(name, 0.0)
        xa = LANES[name]
        for zone, zn in ((P.ZONE_A, 'A'), (P.ZONE_B, 'B')):
            yb = bar_y(zone, i); zc = P.BAIL_Z - BAR_R
            parts.append(Part(f'bail {name} bar {zn}', 'bails', 'buy',
                              cyl((-xa - 2, yb, zc), (xa + 2, yb, zc), BAR_R, 24).translate((0, dy, dz)), COL['steel'],
                              f'rod5x{int(2 * xa + 4)}', 'сталь', f'пруток 5 мм, {int(2 * xa + 4)} мм', mov=f'bail{name}'))
        for sx in (-1, 1):
            parts.append(Part(f'bail {name} plate {sx:+d}', 'bails', 'print', bail_plate(name, sx).translate((0, dy, dz)), COL['bail'],
                              f'bail_plate_{name}' + ('_l' if sx < 0 and name in ('W', 'O') else '_r' if sx > 0 and name == 'R' else ''), 'PETG',
                              note='боковина рамки с двумя гильзами на направляющих 3 мм' +
                                   (f'; губа над роликом повторителя {name} ведёт его вниз (ред. 0.27)' if (sx < 0 and name in ('W', 'O')) or (sx > 0 and name == 'R') else ''),
                              mov=f'bail{name}'))
        if name in ('O', 'R'):
            parts.append(Part(f'bail {name} lip', 'bails', 'cut', (follower_lip(-xa) if name == 'O' else follower_lip(xa, LK.R_FOL))[0].translate((0, dy, dz)), COL['steel'], f'bail_lip_{name}', 'сталь',
                              note=f'губа рамки {name} над роликом повторителя: сталь 1,5 мм, два винта М2 в боковину (ред. 0.27)', mov=f'bail{name}'))
        # four guide rods (front ones hang from the bracket, rear ones stand on the strip)
        yf, yr = guide_y(name)
        for sx in (-1, 1):
            x = sx * xa
            rods = zcyl(x, yf, P.FRAME_Y0 * 0 + 21.0, TIER_TOP_Z[0], 1.5, 16) + zcyl(x, yr, TIER_BOT_Z[1], SLEEVE_Z[1] + 1.5, 1.5, 16)
            parts.append(Part(f'bail {name} guides {sx:+d}', 'bails', 'buy', rods.translate((0, dy, 0)), COL['steel'], 'rod3x30',
                              'сталь', 'направляющие 3 мм', mov='tier'))
    # tier carriages: one per side, slide 4.5 mm in Y with the shift key; they carry all guide rods
    x0, x1 = min(LANES.values()) - 4, max(LANES.values()) + 4
    for sx in (-1, 1):
        lo, hi = sorted((sx * x0, sx * (x1 + 6)))
        fy0, fy1 = min(GUIDE_Y['front']) - 4, max(GUIDE_Y['front']) + 4
        ry0, ry1 = min(GUIDE_Y['rear']) - 4, max(GUIDE_Y['rear']) + 4
        xr0, xr1 = sorted((sx * (x1 + 2), sx * (x1 + 6)))
        yfr = P.FRAME_Y0 + P.EXT + 1.0                     # just behind the front frame member
        c = box(lo, hi, fy0, fy1, *TIER_TOP_Z) + box(lo, hi, ry0, ry1, *TIER_BOT_Z) + \
            box(xr0, xr1, yfr, ry1, *TIER_BOT_Z) + box(xr0, xr1, yfr, yfr + 4, TIER_BOT_Z[0], P.EXT + 4.5) + \
            box(xr0, xr1, fy0, yfr + 4, P.EXT + 0.5, P.EXT + 4.5) + box(xr0, xr1, fy0, fy0 + 4, P.EXT + 0.5, TIER_TOP_Z[1])
        c = c + SD.carriage_lug(sx)                         # rev. 0.27: the shift's arm draws it by this
        parts.append(Part(f'tier carriage {sx:+d}', 'bails', 'print', c.translate((0, dy, 0)), (110, 112, 120), 'tier_carriage', 'PETG',
                          note='салазки регистра: несут направляющие рамок, ход 4,5 мм по Y; сзади ушко с пазом под палец вала регистра (ред. 0.27)', mov='tier'))
    return parts


# ------------------------------------------------------------------------------------ memory sectors
# rev. 0.8: the sectors ride on nested sleeves over the frames; a follower arm with a roller on the flat top of its
# frame's beam turns each sleeve (the shift key moves the frames in Y; a roller on a flat does not care).
SECT_SHAFT = LK.SLEEVE_AXIS          # (y, z), axis along X; fixed in the right motor cheek
# rev. 0.11: sector W removed (nobody read it since 0.9.1; the memory arm M of the escapement keeps the width): tubes 5/6/7
SLEEVE = {'R': (5.0, 110.0, 170.0), 'B': (6.0, 139.0, 162.0), 'C': (7.0, 144.0, 157.0)}  # OD, x0, x1
SECTOR_X = {'C': 155.5, 'B': 160.5}
TRIP_X = 168.5
NOTCH_L, NOTCH_W = 2.5, 2.0          # rev. 0.16b: the notch in the right end of tubes B and R for their hubs' tongues


def follower_delta(st, name):
    """Turn of a follower (deg, from rest) for the current travel of its frame."""
    s = max(st.frames.get(name, 0.0), st.mem.get(name, 0.0))   # a sector held by its pawl keeps its follower up
    if name == 'R':                                       # rev. 0.27: the lip takes it along over the whole stroke, as O's
        return LK.r_turn(s)
    s = min(s, 12.0)
    return LK.follower_angle(s) - LK.THETA0


def follower_mesh(x, ys, zs, half=False, r=LK.FOLLOW_R, th0=LK.THETA0):
    """Arm toward -Y with a roller at r, at its rest angle. half: rev. 0.21 -- the arm on the +X half of the roller only (a
    slide's lip lies on the other half)."""
    if half:
        arm = box(x + LK.HALF, x + 1.5, ys - r, ys, zs - 1.5, zs + 1.5) + cyl((x - 1.5, ys - r, zs), (x + 1.5, ys - r, zs), LK.ROLLER_R, 16)
        return rotx(arm, th0, ys, zs)
    arm = box(x - 1.5, x + 1.5, ys - r, ys, zs - 1.5, zs + 1.5) + cyl((x - 1.5, ys - r, zs), (x + 1.5, ys - r, zs), LK.ROLLER_R, 16)
    return rotx(arm, th0, ys, zs)


def stair_profile(name, ys, zs):
    """rev. 0.8b: staircase lobe toward +Y; step k (radius R0 - (8 + k) u) sits at -theta_k and comes to the feeler
    finger (at the axis height, +Y side) when the sector holds k."""
    st_ = LK.stops()['stairs'][name]
    R, th = st_['R'], st_['theta']
    n = len(R)
    mids = [2.0] + [-(th[k] + th[k + 1]) / 2 for k in range(n - 1)] + [-th[-1] - 2.0]
    pol = lambda r, a: (ys + r * math.cos(math.radians(a)), zs + r * math.sin(math.radians(a)))
    pts = [pol(5.5, mids[0])]
    for k in range(n):
        a0, a1 = mids[k], mids[k + 1]
        for t in np.linspace(a0, a1, 4):
            pts.append(pol(R[k], t))
    pts.append(pol(5.5, mids[-1]))
    return pts


def sector_mesh(name, x, ys, zs):
    """Sector plate in the YZ plane, ratchet teeth at the angles where the pawl (straight above the axis) meets tooth k."""
    th = LK.sectors()[name]['theta']
    R = 42.0
    pts = []
    a_lo, a_hi = 90.0 - th[-1] - 4.0, 90.0 + 4.0
    n = 2 * len(th) + 2
    pts.append((ys + 6 * math.cos(math.radians(a_lo)), zs + 6 * math.sin(math.radians(a_lo))))
    for k, t in enumerate(reversed(th)):
        a = 90.0 - t
        for da, rr in ((-1.2, R - 1.8), (0.0, R)):          # saw teeth: the pawl drops behind each crest
            aa = math.radians(a + da)
            pts.append((ys + rr * math.cos(aa), zs + rr * math.sin(aa)))
    aa = math.radians(a_hi)
    pts.append((ys + R * math.cos(aa), zs + R * math.sin(aa)))
    pts.append((ys + 6 * math.cos(aa), zs + 6 * math.sin(aa)))
    polys = [geo._ccw(pts)]
    if name in ('B', 'C'):
        polys.append(geo._ccw(stair_profile(name, ys, zs)))
    prof = CrossSection(polys) if len(polys) == 1 else CrossSection([polys[0]]) + CrossSection([polys[1]])
    m = prof.extrude(3.0).transform(np.array([[0, 0, 1, x - 1.5], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    m = m + cyl((x - 1.5, ys, zs), (x + 1.5, ys, zs), 6.0, 24)
    return m - cyl((x - 2, ys, zs), (x + 2, ys, zs), SLEEVE[name][0] / 2 - 0.5, 24)     # rev. 0.9b: one body with its tube


# rev. 0.27: the reset (resets.py): the plane of the finger and the dog, the lug of the lifter's stop and of the wire's housing
RS_X = (168.5, 170.6)
RS_LUG = dict(x=(164.6, 171.1), y=(1.0, 8.0))


def reset_lift(st):
    """the turn of the lifters (deg): the finger of tube R on its way down, or the state's own word"""
    if st.ret_key:
        return 0.0
    return max(RS.push(round(follower_delta(st, 'R'), 6)), 14.0 * float(st.mem.get('reset', 0.0)))


def reset_aside(st):
    return RS.aside(follower_delta(st, 'R')) if st.ret_key else 0.0


def pawl_lift(lift):
    return max(0.0, lift - RS.FREE)


def sectors(st):
    parts = []
    ys, zs = SECT_SHAFT
    parts.append(Part('sector axis', 'sectors', 'buy', cyl((109.5, ys, zs), (176.0, ys, zs), 2.0, 16), COL['steel'],
                      'rod4x70', 'сталь', 'ось 4 мм, запрессована в правую щёку двигателя'))
    for name in ('R', 'B', 'C'):
        od, x0, x1 = SLEEVE[name]
        d = follower_delta(st, name)
        m = cyl((x0, ys, zs), (x1, ys, zs), od / 2, 24) - cyl((x0 - 1, ys, zs), (x1 + 1, ys, zs), od / 2 - 0.5, 24)
        m = m + (follower_mesh(LK.LANES[name], ys, zs, half=True, r=LK.R_FOL['r'], th0=LK.R_THETA0) if name == 'R' else follower_mesh(LK.LANES[name], ys, zs, half=True))
        hub = None
        if name == 'C':
            m = m + sector_mesh(name, SECTOR_X[name], ys, zs)
        else:
            # rev. 0.16b (order of assembly): the tubes go one into another, and a tube with something on both sides of
            # the one over it cannot (R: follower at x 112 and trip finger at 168.5 either side of B; B: follower at 141
            # and sector at 160.5 either side of C). So sector B and the trip finger of R are hubs of their own, put on
            # the right ends of their tubes after the tubes are in. No glue: a tongue in the hub's bore sits in a notch
            # 2.5 mm deep in the tube's end (it gives the angle and carries the turn); the trip hub runs on to the face
            # of sector B's hub and holds it there, and the sector bracket on the motor cheek holds the trip hub
            m = m - box(x1 - NOTCH_L, x1 + 1.0, ys - NOTCH_W / 2, ys + NOTCH_W / 2, zs, zs + od / 2 + 1.0)
            tongue = box(x1 - NOTCH_L + 0.05, x1, ys - NOTCH_W / 2 + 0.05, ys + NOTCH_W / 2 - 0.05, zs + od / 2 - 0.45, zs + od / 2 + 0.01)
            if name == 'B':
                hub = sector_mesh('B', SECTOR_X['B'], ys, zs) - cyl((SECTOR_X['B'] - 2, ys, zs), (SECTOR_X['B'] + 2, ys, zs), od / 2, 24)
                hub = hub + tongue
            else:   # R: trip finger that lifts the three pawls at the start of every advancing stroke
                h0 = SLEEVE['B'][2] + 0.05
                hub = box(RS_X[0], RS_X[1], ys - RS.FING['w'] / 2, ys + RS.FING['w'] / 2, zs, zs + RS.FING['L']) + cyl((TRIP_X - 2, ys, zs), (TRIP_X + 2, ys, zs), 4.0, 16) + \
                    cyl((h0, ys, zs), (TRIP_X - 2 + 0.01, ys, zs), 3.5, 16)
                hub = hub - cyl((h0 - 1, ys, zs), (TRIP_X + 3, ys, zs), od / 2, 16) + tongue
        # rev. 0.15: the bore through all of it (the follower's arm and the hubs ran to the axis, through the inner tube),
        # 0.05 mm over the inner tube's outside
        m = m - cyl((x0 - 1, ys, zs), (x1 + 1, ys, zs), od / 2 - 0.45, 24)
        parts.append(Part(f'memory sleeve {name}', 'sectors', 'print', rotx(m, d, ys, zs), COL['sector'], f'sleeve_{name}', 'PETG',
                          note=('втулка-трубка с повторителем и сектором' if name == 'C' else
                                f'втулка {name} с повторителем; на правом торце паз под шпонку ступицы (ред. 0.16b)'),
                          mov=f'follow{name}'))
        if hub is not None:
            if name == 'B':
                parts.append(Part('memory sector B', 'sectors', 'print', rotx(hub, d, ys, zs), COL['sector'], 'sector_hub_B', 'PETG',
                                  note='сектор B на ступице: надевается на торец втулки B, шпонка в её пазу; держит его ступица '
                                       'пальца сброса (ред. 0.16b)', mov=f'follow{name}'))
            else:
                parts.append(Part('memory trip hub R', 'sectors', 'print', rotx(hub, d, ys, zs), COL['sector'], 'trip_hub_R', 'PETG',
                                  note='палец сброса на ступице: надевается на торец втулки R, шпонка в её пазу; упирается в '
                                       'ступицу сектора B и в накладку на щёке двигателя (ред. 0.16b)', mov=f'follow{name}'))
    lift = reset_lift(st)                                      # rev. 0.27: the lifter's turn, the pawls' behind it
    pl = pawl_lift(lift)
    # pawls on their own shaft above the sectors, held by a bracket on the motor cheek
    pz = zs + 42.0 + 3.0
    # rev. 0.9b: each sector has its own pawl (they hold different teeth); a lifter under all three, raised by the
    # trip finger of sleeve R, lifts them together
    ax_y, ax_z = ys + 9.0, pz + 3.0
    parts.append(Part('memory pawl shaft', 'sectors', 'buy', cyl((150.3, ax_y, ax_z), (172.9, ax_y, ax_z), 1.5, 12), COL['steel'],
                      'rod3x23', 'сталь', 'ось собачек памяти (ред. 0.16e: на 2,7 мм длиннее — слева на ней пружина собачки C)'))
    for name, x in SECTOR_X.items():
        paw = box(x - 1.5, x + 1.5, ys - 1.0, ax_y, pz - 1.0, pz + 1.0) + box(x - 1.5, x + 1.5, ys - 1.0, ys + 1.0, pz - 3.0, pz) + \
            cyl((x - 1.5, ax_y, ax_z), (x + 1.5, ax_y, ax_z), 2.8, 16)
        paw = paw - cyl((x - 2, ax_y, ax_z), (x + 2, ax_y, ax_z), 1.55, 12)
        parts.append(Part(f'memory pawl {name}', 'sectors', 'print', rotx(paw, -pl, ax_y, ax_z), COL['sector'], f'memory_pawl', 'PETG',
                          note='собачка храповика памяти, пружина 0,15 Н', mov='mpawl'))
    # rev. 0.16e (springs): the pawls' springs -- torsion coils on the pawl shaft (C: on its left end, 150.5..152.5,
    # beside the pawl's hub; B: 164.8..167, between the reset wire's clip and the lifter -- between the pawls the hubs'
    # bosses leave no room), one leg on the pawl, the other on the lifter's bar
    for nm_, (x0_, x1_) in (('C', (150.5, 152.5)), ('B', (164.8, 166.9))):
        parts.append(spring(f'memory pawl spring {nm_}', 'sectors', (x0_, ax_y, ax_z), (x1_, ax_y, ax_z), 2.5, 'spring_t_5',
                            f'пружина кручения 5×0,4 мм на оси собачек рядом с собачкой {nm_}, 0,15 Н (ред. 0.16e)', 'fixed', wire=0.4))
    # rev. 0.16e (springs): the sectors' return springs -- torsion coils on the sleeves: C on its tube between the
    # follower and the sector, B on its tube where C ends, before sector B's hub; the fixed legs on the motor cheek
    parts.append(spring('sector return spring C', 'sectors', (148.2, ys, zs), (153.6, ys, zs), 4.3, 'spring_t_8_6',
                        'пружина кручения 8,6×0,5 мм на втулке C, ножка на щеке двигателя, 0,2 Н (ред. 0.16e)', 'followC', wire=0.5))
    parts.append(spring('sector return spring B', 'sectors', (157.15, ys, zs), (158.85, ys, zs), 3.7, 'spring_t_7_4',
                        'пружина кручения 7,4×0,5 мм на втулке B между втулкой C и ступицей сектора B, 0,2 Н (ред. 0.16e)', 'followB', wire=0.5))
    lif = box(153.0, 170.0, ys + 2.0, ys + 4.0, pz - 2.7, pz - 1.1) + box(TRIP_X - 1.5, TRIP_X + 1.5, ys + 2.0, ax_y, pz - 2.7, pz + 3.0) + \
        cyl((TRIP_X - 1.5, ax_y, ax_z), (TRIP_X + 1.5, ax_y, ax_z), 2.8, 16) + box(TRIP_X - 1.5, TRIP_X + 1.5, ys + 4.0, ax_y, pz + 1.0, pz + 3.0)
    lif = lif - cyl((TRIP_X - 2, ax_y, ax_z), (TRIP_X + 2, ax_y, ax_z), 1.55, 12)
    # rev. 0.27 (resets.py): an ear down from the hub, the dog on a pin in it, its stop, the nipple of H's wire
    yz = lambda p: (ys + p[0], zs + p[1])
    hy, hz = yz((RS.DOG['y'], RS.DOG['z'])); wy, wz = yz(RS.WIRE)
    ear = geo.Manifold.batch_hull([cyl((RS_X[0] - 1.5, ax_y, ax_z), (RS_X[0] - 0.3, ax_y, ax_z), 2.2, 16), cyl((RS_X[0] - 1.5, ys + 0.2, zs + 41.0), (RS_X[0] - 0.3, ys + 0.2, zs + 41.0), 2.0, 16)])
    ear = ear + geo.Manifold.batch_hull([cyl((RS_X[0] - 2.7, y_, z_), (RS_X[0] - 0.3, y_, z_), r_, 16) for y_, z_, r_ in
                                         ((ys - 0.9, zs + 40.6, 1.9), (ys - 0.9, zs + 36.6, 1.9), (hy - 0.2, hz + 0.6, 1.8))])
    ear = ear + box(RS_X[0] - 0.4, RS_X[1] - 0.2, hy + RS.DOG['t'] / 2, hy + RS.DOG['t'] / 2 + 1.8, zs + RS.DOG['top'] - 1.8, zs + RS.DOG['top'] + 0.6)
    ear = ear - cyl((RS_X[0] - 3.0, hy, hz), (RS_X[0], hy, hz), 0.73, 12) - cyl((RS_X[0] - 1.5, ys - 8.0, wz), (RS_X[0] - 1.5, ys + 8.0, wz), 0.5, 10)
    lif = lif + ear
    lug_way = geo.union([rotx(lif, -a_, ax_y, ax_z).translate((0, 0.05, 0)) for a_ in (0.0, 3.0, 6.0, 9.0, 12.0, 15.0)]) ^ box(RS_X[0] - 6.0, 170.95, ys - 10.0, ys + 6.0, zs + 30.0, zs + 44.0)
    parts.append(Part('memory pawl lifter', 'sectors', 'print', rotx(lif, -lift, ax_y, ax_z), COL['sector'], 'pawl_lifter', 'PETG',
                      note='подъёмник собачек B и C: палец втулки R толкает собачку сброса на его ухе (ред. 0.27)', mov='mlift'))
    dog = box(RS_X[0] + 0.1, RS_X[1] - 0.1, hy - RS.DOG['t'] / 2, hy + RS.DOG['t'] / 2, zs + RS.DOG['tip'], zs + RS.DOG['top']) - \
        cyl((RS_X[0], hy, hz), (RS_X[1], hy, hz), 0.8, 12)
    parts.append(Part('reset dog', 'sectors', 'print', rotx(rotx(dog, reset_aside(st), hy, hz), -lift, ax_y, ax_z), COL['pin'], 'reset_dog', 'PETG',
                      note='собачка сброса: висит на ухе подъёмника; вниз палец втулки R ведёт её и выскальзывает из-под неё, обратно отклоняет (ред. 0.27)', mov='mdog'))
    parts.append(Part('reset dog pin', 'sectors', 'buy', rotx(cyl((RS_X[0] - 2.7, hy, hz), (RS_X[1] - 0.1, hy, hz), 0.75, 12) +
                      cyl((RS_X[1] - 0.1, hy, hz), (RS_X[1] + 0.3, hy, hz), 1.4, 16), -lift, ax_y, ax_z), COL['steel'], 'rivet1_5x5', 'сталь',
                      'ось собачки сброса: штифт 1,5×4,6 с головкой, запрессован в ухо подъёмника (ред. 0.27)', mov='mlift'))
    br = box(171.0, 173.0, ys - 4, ys + 14, zs - 4, pz + 6) + (box(*RS_LUG['x'], ys + RS_LUG['y'][0], ys + RS_LUG['y'][1], wz - 2.6, wz + 2.6) - lug_way) - \
        cyl((RS_X[0] - 1.5, ys, wz), (RS_X[0] - 1.5, ys + 20.0, wz), 0.9, 10) - cyl((RS_X[0] - 1.5, ys + 3.0, wz), (RS_X[0] - 1.5, ys + 20.0, wz), 1.58, 20) - cyl((170, ys, zs), (174, ys, zs), 2.05, 16) - \
        cyl((170, ys + 9.0, pz + 3.0), (174, ys + 9.0, pz + 3.0), 1.55, 12)
    parts.append(Part('sector bracket', 'sectors', 'print', br, (110, 112, 120), 'sector_bracket', 'PETG',
                      note='накладка на щёку двигателя: ось секторов и ось собачек'))
    parts += escape_link(st)
    return parts


ESC_ROD_X = -175.0


def esc_w(st):
    """rev. 0.10: travel of the escapement rods: the W frame (spaces) or the W wire (letters), whichever is further."""
    return max(st.frames.get('W', 0.0), st.frames.get('Wr', 0.0))
ESC_FOL_X = (-178.0, -132.0)


WL_TOOTH = 0.6                    # rev. 0.17: the W latch strip's teeth
WL = dict(piv_dy=7.7, piv_z=71.5, tail=8.0, stop_dy=15.0, lift_deg=11.0, x=(ESC_ROD_X - 1.0, ESC_ROD_X + 3.0))


def w_latch(st, yh, zs):
    """rev. 0.17: the W latch's pawl -- a lever on an axle along X over the strip (until 0.17 a fixed block): its tooth
    falls into the strip's teeth under a torsion spring; while the machine is at rest a wire from the lock link holds
    it up (the link stands 1.55 mm to the left then, the wire's sheath stop is to its right), so rod Y is free; when the
    cycle shifts the lock bail (5 deg), the wire goes slack and the pawl holds rod Y from the reading on; at 345 deg the
    bail comes back and lifts it. 1.55 mm of wire on an 8 mm tail turns it 11 deg: the tooth lifts 1.2 mm."""
    parts = []
    yt, zt = yh + 1.5, zs + 20.0                       # the tooth's tip: in the gap behind an upright face
    yp, zp = yh + 1.5 + WL['piv_dy'], WL['piv_z']
    WL['piv'] = (yp, zp)
    up = WL['lift_deg'] * (1.0 - lock_eff(st))
    x0, x1 = WL['x']
    tooth = geo.shapely_to_cs(__import__('shapely.geometry', fromlist=['Polygon']).Polygon(
        [(yt - 0.35, zt - WL_TOOTH + 0.1), (yt - 0.35, zt + 0.6), (yt + 0.8, zt + 0.6), (yt + 0.8, zt + 0.1 - WL_TOOTH + 0.6 * 1.15)])).extrude(x1 - x0)
    tooth = tooth.transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    arm = geo.Manifold.batch_hull([cyl((x0, yp, zp), (x1, yp, zp), 2.2, 16), cyl((x0, yt + 0.2, zt + 1.3), (x1, yt + 0.2, zt + 1.3), 0.8, 12)])
    tail = box(x0, x1, yp - 1.2, yp + 1.2, zp, zp + WL['tail'] + 1.2)
    pw = tooth + arm + tail - cyl((x0 - 1, yp, zp), (x1 + 1, yp, zp), 1.05, 12) - \
        cyl((x0 - 1, yp, zp + WL['tail']), (x1 + 1, yp, zp + WL['tail']), 0.6, 12)
    parts.append(Part('W latch pawl', 'sectors', 'print', rotx(pw, up, yp, zp), COL['esc'], 'w_latch_pawl', 'PETG',
                      note='собачка тяги Y на оси над храповой планкой: держит считанную ширину до подачи; в покое её держит '
                           'поднятой трос от запорной гребёнки (ред. 0.17)', mov='wlatch'))
    # the post: from the W wire bracket's front up beside the strip, the axle in it, the sheath stop behind on its top
    xp0, xp1 = x1 + 1.5, x1 + 4.5
    post = box(xp0, xp1, yh - 7.0, yh - 1.0, zs + 8.0, zp + 3.0) + box(xp0, xp1, yh - 7.0, yp + WL['stop_dy'] + 2.0, zp + 1.0, zp + 3.0) + \
        box(xp0, xp1, yp + WL['stop_dy'], yp + WL['stop_dy'] + 2.0, zp + 3.0, zp + WL['tail'] + 3.0) + \
        box(x0 - 0.5, xp1, yp + WL['stop_dy'], yp + WL['stop_dy'] + 2.0, zp + WL['tail'] - 2.0, zp + WL['tail'] + 3.0)
    # rev. 0.18g: the axle is pressed in (the bore was 2.1 mm for a 2 mm rod, and nothing held it along its axis)
    post = post - cyl((xp0 - 1, yp, zp), (xp1 + 1, yp, zp), 0.95, 12)
    WL['post'] = post                                  # printed with the W wire bracket (escape_link)
    parts.append(Part('W latch axle', 'sectors', 'buy', cyl((x0 - 0.3, yp, zp), (xp1 + 0.3, yp, zp), 1.0, 12) +
                      cyl((x0 - 1.0, yp, zp), (x0 - 0.2, yp, zp), 1.9, 20), COL['steel'], 'rivet2x9',
                      'сталь', 'ось собачки тяги Y: штифт 2×9,8 с головкой Ø3,8, запрессован в стойку; головка держит собачку (ред. 0.18g)'))
    parts.append(spring('W latch spring', 'sectors', (x1 + 0.05, yp, zp), (xp0 - 0.05, yp, zp), 1.6, 'spring_t_3_2',
                        'пружина кручения 3,2×0,3 мм на оси собачки тяги Y: опускает её на планку, 0,1 Н на зубе (ред. 0.17)', 'wlatch',
                        a='W wire bracket', b='W latch pawl', st=st, wire=0.3))
    th = math.radians(up)
    hy, hz = yp - WL['tail'] * math.sin(th), zp + WL['tail'] * math.cos(th)
    xw = (x0 + x1) / 2
    parts.append(Part('W latch wire end', 'sectors', 'buy', cyl((xw - 2.4, hy, hz), (xw + 2.4, hy, hz), 0.6, 12).translate((0, 0, 0)) +
                      cyl((xw, hy, hz), (xw, yp + WL['stop_dy'] - 0.2, zp + WL['tail']), 0.3, 8), COL['steel'], 'cable_end', 'сталь',
                      'наконечник троса собачки тяги Y в хвосте собачки (ред. 0.17)', mov='wlatch'))
    fe = cyl((xw, yp + WL['stop_dy'] - 0.3, zp + WL['tail']), (xw, yp + WL['stop_dy'] + 6.0, zp + WL['tail']), 1.6, 20) - \
        cyl((xw, yp + WL['stop_dy'] - 1.0, zp + WL['tail']), (xw, yp + WL['stop_dy'] + 7.0, zp + WL['tail']), 0.55, 12)
    parts.append(Part('W latch sheath stop', 'sectors', 'buy', fe, COL['steel'], 'sheath_ferrule', 'сталь',
                      'упор оболочки троса собачки тяги Y на стойке собачки (ред. 0.17)'))
    return parts


def escape_link(st):
    """W frame -> stop of the escapement: left follower (sine lever 1:1), rod along Y, bellcrank, rod along X, stop arm.
    rev. 0.10: the W wire of the reading head pulls rod Y forward too (frames['Wr']); the frame stays for the spaces."""
    parts = []
    ys, zs = SECT_SHAFT
    s_f = st.frames.get('W', 0.0)
    s = esc_w(st)
    th = LK.follower_angle(s_f)
    d = th - LK.THETA0
    r = LK.FOLLOW_R
    # bracket from the left frame side
    br = box(-248.0, -176.0, ys - 5, ys + 5, 20.0, 24.0) + box(-182.0, -178.0, ys - 5, ys + 5, 20.0, zs + 5) - \
        cyl((-183, ys, zs), (-177, ys, zs), 2.05, 16)
    parts.append(Part('W follower bracket', 'sectors', 'print', br, (110, 112, 120), 'wfol_bracket', 'PETG'))
    parts.append(Part('W follower axis', 'sectors', 'buy', cyl((-180.0, ys, zs), (-110.0, ys, zs), 2.0, 16), COL['steel'], 'rod4x70', 'сталь',
                      'ось 4 мм, 70 мм (повторители W и O слева)'))
    m = cyl((ESC_FOL_X[0], ys, zs), (ESC_FOL_X[1], ys, zs), 3.0, 24) - cyl((ESC_FOL_X[0] - 1, ys, zs), (ESC_FOL_X[1] + 1, ys, zs), 2.05, 16)
    m = m + follower_mesh(-LK.LANES['W'], ys, zs, half=True)
    xo = ESC_ROD_X + 3.0
    out = box(xo - 1.5, xo + 1.5, ys - 1.5, ys + 1.5, zs, zs + r) + cyl((xo - 1.5, ys, zs + r), (xo + 1.5, ys, zs + r), LK.ROLLER_R, 16)
    m = m + rotx(out, LK.THETA0, ys, zs)
    m = m - cyl((ESC_FOL_X[0] - 1, ys, zs), (ESC_FOL_X[1] + 1, ys, zs), 2.05, 16)     # rev. 0.15: the arms reached the axis
    parts.append(Part('W follower', 'sectors', 'print', rotx(m, d, ys, zs), COL['sector'], 'w_follower', 'PETG',
                      note='синусный рычаг 1:1: ролик на балке W, ролик на упоре тяги', mov='followW'))
    # rod along Y: a flat plate in front of the output roller, pulled forward by s; tension spring at the escapement
    y_roll0 = ys - r * math.sin(math.radians(LK.THETA0))
    yf = y_roll0 - LK.ROLLER_R - 0.2
    z_r = zs + 0.5 * r + 3.0                     # 58: over the escapement bracket plate (z 54), under the wheel (66)
    E_ = LK.escape_link()
    ESCY = 116.05
    # rev. 0.9c: rod X runs along the bottom of U's drum (tape tangent at y = ESCY - R) and pulls toward -X, so the
    # drum turns CW, the way the wheel goes forward; the bellcrank turns CCW: input arm -X (rod Y), output arm +Y
    ra = 19.1
    yx = ESCY - E_['r_a']                    # rod X
    yb = yx - ra                             # rod Y end and the bellcrank's pivot
    flat = box(ESC_ROD_X - 1.0, ESC_ROD_X + 5.0, yf - 1.5, yf, zs + 2.0, zs + r + 2.0)
    # rev. 0.16d: behind the flat the output roller runs over its whole height (x -173.5..-170.5), so nothing fastened to
    # it could have a nut or a tip there; left of the roller, over the round rod, the flat goes on 3.5 mm (an ear): the
    # strip with the wire's clamp is screwed through it, the nut behind the ear (fasteners.MANUAL)
    flat = flat + box(ESC_ROD_X - 4.5, ESC_ROD_X - 1.0, yf - 1.5, yf, zs + 9.0, zs + r + 2.0)
    rod1 = flat + cyl((ESC_ROD_X, yf, z_r), (ESC_ROD_X, yb, z_r), 1.0, 12)
    parts.append(Part('escapement rod Y', 'sectors', 'buy', rod1.translate((0, -s, 0)), (40, 40, 44), 'cfrod2x430', 'углепластик',
                      'тяга 2 мм, 416 мм, углепластиковый пруток (работает на растяжение; ред. 0.14: вместо стали — щупу W вчетверо легче)', mov='followW'))
    # rev. 0.10: the W wire of the reading head is clamped to the front of the flat and leaves forward along the rod into
    # its housing, held by a bracket on the W follower's upright; a ratchet strip on the flat and a pawl hold the rod
    # from the reading to the feed (the pawl is lifted when the keyboard lock lets go, at 345 deg)
    zw = z_r
    # rev. 0.16d: the wire's clamp is printed with the ratchet strip (it was a brass clamp of its own, held by nothing)
    clamp = box(ESC_ROD_X - 1.5, ESC_ROD_X + 3.5, yf - 4.0, yf - 1.5, zw - 2.5, zs + 13.7)
    yh = yf - 1.5 - P.K_STEP * 12 - 2.5 - 9.0          # housing end: the clamp stops 6 mm short of it at w = 16
    brk = box(-182.0, -178.0, yh - 6.0, ys - 5.0, zs + 1.0, zs + 5.0) + box(-182.0, ESC_ROD_X + 6.0, yh - 6.0, yh, zs + 1.0, zw + 5.0)
    # rev. 0.14: a wall beside the flat's lower half, 0.2 mm off its left face, along the whole travel: the flat, the clamp
    # and the strip hang 0.4 mm to the right of the round rod, and without it the rod rolls in its eye until the flat
    # leans on this bracket 13 deg over (stage 1); under the flat there is no room -- the follower's roller goes to z 47
    brk = brk + box(-178.0, ESC_ROD_X - 1.0, yh, ys - 5.4, zs + 2.5, zs + 8.2)    # rev. 0.16: touching the flat
    brk = brk - cyl((ESC_ROD_X + 1.0, yh - 7.0, zw), (ESC_ROD_X + 1.0, yh + 1.0, zw), 0.6, 12)         # rev. 0.27: for the cord alone (1.8: the housing went through it)
    parts.append(Part('W wire bracket', 'sectors', 'print', brk, (110, 112, 120), 'w_wire_bracket', 'PETG',
                      note='кронштейн оболочки троса W и собачки тяги Y на стойке повторителя W; стенка вдоль площадки тяги — от проворота (ред. 0.14)'))
    # rev. 0.14: the strip lies on the flat's top and a lug goes down its front face (M2 screw); it met the flat by one edge
    # rev. 0.16d: the lug reaches over the flat's ear, the M2 goes through it and the ear into a nut behind; the wire's
    # clamp is the lug's lower half
    # rev. 0.17: the strip reaches 1 mm in front of the pawl at rest (it reached it only past w = 13) and has teeth: 1 mm
    # pitch, 0.6 deep, the upright face toward +Y (the rod cannot go back), the slope lets it go on forward
    y_r0 = yh - 1.0
    rack = box(ESC_ROD_X - 1.0, ESC_ROD_X + 3.0, y_r0, yf, zs + 18.0, zs + 20.0) + \
        box(ESC_ROD_X - 4.5, ESC_ROD_X + 3.0, yf - 3.0, yf - 1.5, zs + 13.7, zs + 18.0) + clamp
    from shapely.geometry import Polygon as _Pg
    teeth = [_Pg([(y_k, zs + 20.01), (y_k, zs + 20.0 - WL_TOOTH), (y_k + 1.0, zs + 20.01)])
             for y_k in np.arange(y_r0 + 1.0, yf - 4.0, 1.0)]
    from shapely.ops import unary_union as _uu
    tg = geo.shapely_to_cs(_uu(teeth)).extrude(6.0)        # (y, z) profile, extruded along +x from the strip's left face
    tg = tg.transform(np.array([[0, 0, 1, ESC_ROD_X - 1.5], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    rack = rack - tg
    parts.append(Part('W latch rack', 'sectors', 'print', rack.translate((0, -s, 0)), COL['esc'], 'w_latch_rack', 'PETG',
                      note='храповая планка на площадке тяги Y, шаг 1 мм, с зажимом троса W (трос зажат винтом нуля М2 в латунной '
                           'вставке зажима); ушко на винте М2 сквозь ухо площадки, гайка за ним (ред. 0.16d)', mov='followW'))
    parts.append(wire_cord('wire cord W', 'sectors', (ESC_ROD_X + 1.0, yh - 7.0, zw), (ESC_ROD_X + 1.0, yf - 4.0 - s, zw),
                           'от оболочки троса W к зажиму на храповой планке', 'followW', 'W wire bracket', 'W latch rack', st))
    parts += w_latch(st, yh, zs)
    for i_, q_ in enumerate(parts):                     # rev. 0.17: the pawl's post is printed with the W wire bracket
        if q_.name == 'W wire bracket':
            q_.mesh = q_.mesh + WL['post']
            q_.note = q_.note + '; с ним одной деталью — стойка собачки тяги Y с осью и упором оболочки (ред. 0.17)'
    # +-u: the bellcrank's pivot sits on an eccentric (e = 1 mm along X) turned by a small lever with three notches;
    # it moves rod X, so U's rest and every advance change by one unit
    pm = st.pm_u
    px, py = ESC_ROD_X + ra - pm * 1.0, yb
    ang = math.degrees(s / ra)
    z_x = 77.5                               # rev. 0.9c: rod X at the level of U's drum, over the wheel
    bc = box(px - ra, px, py - 1.5, py + 1.5, z_r - 1.5, z_r + 1.5) + box(px - 1.5, px + 1.5, py, py + ra, z_x - 1.5, z_x + 1.5) + \
        zcyl(px, py, z_r - 3, z_x + 1.5, 3.0, 16)
    bc = bc - zcyl(px, py, z_r - 4, z_x + 4, 2.05, 16)
    parts.append(Part('escapement bellcrank', 'sectors', 'print', rotz(bc, ang, px, py), COL['esc'], 'esc_bellcrank', 'PETG',
                      note='угловой рычаг 1:1 (кулисы) на эксцентрике ±u', mov='followW'))
    ex = zcyl(px, py, z_r - 6.5, z_r - 3.2, 2.0, 16) + zcyl(px, py, z_r - 3.2, z_r + 3.0, 2.0, 16)
    lev = box(px + pm * 1.0, px + pm * 1.0 + 16.0, py - 1.5, py + 1.5, z_r - 6.5, z_r - 4.5) + zcyl(px + pm * 1.0, py, z_r - 6.5, z_r - 4.5, 3.6, 24)
    lev = lev + geo.Manifold.sphere(1.3, 16).translate((px + pm * 1.0 + 16.0, py, z_r - 6.6))
    lev = rotz(lev, 30.0 * pm, px + pm * 1.0, py)
    # rev. 0.16b (check of what holds each part): the eccentric had no journal and nothing to turn in, the detent comb
    # stood on nothing: a journal under the lever's disc on the fixed axis (the disc's centre), turning in the bore of
    # a bracket on the frame's back member, and the detent comb lies on that bracket (an M2)
    cj = ESC_ROD_X + ra
    ex = ex + zcyl(cj, py, z_r - 16.0, z_r - 6.5, 2.0, 16)
    parts.append(Part('pm-u eccentric', 'sectors', 'print', ex + lev, (200, 160, 60), 'pmu_eccentric', 'PETG',
                      note='рычажок ±u: эксцентрик 1 мм под осью углового рычага, три положения (−u, 0, +u)', mov='pmu'))
    cx0 = ESC_ROD_X + ra
    ntch = box(cx0 + 13.5, cx0 + 20.5, py - 10.0, py + 10.0, z_r - 9.5, z_r - 6.6)
    for k in (-1, 0, 1):
        c = (cx0 + 16.0 * math.cos(math.radians(30.0 * k)), py + 16.0 * math.sin(math.radians(30.0 * k)))
        ntch = ntch - zcyl(c[0], c[1], z_r - 10, z_r - 6, 1.3, 16)
    parts.append(Part('pm-u detent', 'sectors', 'print', ntch, (110, 112, 120), 'pmu_detent', 'PETG',
                      note='гребёнка рычажка ±u: три гнезда под шарик рычажка'))
    yfb = P.FRAME_Y1 - P.EXT                  # the frame's back member: y 110..130, z 0..20
    # (the leg stands on the base plate against the back member's front face: on top of the member it kept the member
    # from going in from above before it)
    brp = box(cj - 4.5, cj + 21.5, py - 10.5, yfb, z_r - 13.5, z_r - 9.5) + \
        box(cj - 4.5, cj + 21.5, yfb - 6.0, yfb, 0.0, z_r - 9.5)
    brp = brp - zcyl(cj, py, z_r - 17.0, z_r - 9.0, 2.1, 16)
    parts.append(Part('pm-u bracket', 'sectors', 'print', brp, (110, 112, 120), 'pmu_bracket', 'PETG',
                      note='кронштейн рычажка ±u: стойка на основании у заднего профиля рамы (винт М5 с Т-гайкой в профиль), гнездо оси эксцентрика, площадка гребёнки (ред. 0.16b)'))
    rod2 = cyl((px - 1.5, yx, z_x), (-6.0, yx, z_x), 1.0, 12)
    parts.append(Part('escapement rod X', 'sectors', 'buy', rod2.translate((-s, 0, 0)), (40, 40, 44), 'cfrod2x160', 'углепластик',
                      'тяга 2 мм к упору спуска, углепластиковый пруток (ред. 0.14)', mov='followW'))
    return parts


# -------------------------------------------------------------------------------------------- frame
SLOT_OPEN, SLOT_LIP, SLOT_DEPTH, CORE_BORE = 6.2, 1.8, 6.1, 2.1
SLOT_W_LIP, SLOT_W_BOT = 10.0, 5.5          # the cavity: 10 wide under the lip, 5.5 at its bottom (the corner webs between)


def slot_section(m):
    """the profile's axis and centre: (ax, c, lo, hi)"""
    b = m.bounding_box()
    lo, hi = np.array(b[:3]), np.array(b[3:])
    return int(np.argmax(hi - lo)), (lo + hi) / 2, lo, hi


def slot_cavity(ax, k, sgn, c, a0, a1, w_lip=SLOT_W_LIP, w_bot=SLOT_W_BOT, d0=SLOT_LIP, d1=SLOT_DEPTH):
    """the trapezoid under the lip of the slot in face k (sgn) of a profile along ax, from a0 to a1 along ax"""
    j = 3 - ax - k
    face = c[k] + sgn * 10.0
    slabs = []
    for w, d in ((w_lip, d0), (w_bot, d1)):
        bl, bh = [0.0] * 3, [0.0] * 3
        bl[ax], bh[ax] = a0, a1
        bl[j], bh[j] = c[j] - w / 2, c[j] + w / 2
        z = face - sgn * d
        bl[k], bh[k] = min(z, z + sgn * 0.01), max(z, z + sgn * 0.01)
        slabs.append(box(bl[0], bh[0], bl[1], bh[1], bl[2], bh[2]))
    return geo.Manifold.batch_hull(slabs)


def slotted(m):
    """rev. 0.16b: a 2020 profile with its four T-slots (opening 6.2 through a lip of 1.8, a cavity 10 -> 5.5 wide to a
    depth of 6.1, webs at the corners) and the core's bore 4.2, along its longest side (was a plain bar: the T-nuts of
    the fasteners had nowhere to sit)"""
    ax, c, lo, hi = slot_section(m)
    out = m
    for k in range(3):
        if k == ax:
            continue
        j = 3 - ax - k
        for sgn in (-1, 1):
            face = c[k] + sgn * 10.0
            bl, bh = [0.0] * 3, [0.0] * 3
            bl[ax], bh[ax] = lo[ax] - 1, hi[ax] + 1
            bl[j], bh[j] = c[j] - SLOT_OPEN / 2, c[j] + SLOT_OPEN / 2
            bl[k], bh[k] = sorted((face + sgn * 0.5, face - sgn * (SLOT_LIP + 0.05)))
            out = out - box(bl[0], bh[0], bl[1], bh[1], bl[2], bh[2])
            out = out - slot_cavity(ax, k, sgn, c, lo[ax] - 1, hi[ax] + 1)
    p0, p1 = c.copy(), c.copy()
    p0[ax], p1[ax] = lo[ax] - 1, hi[ax] + 1
    return out - cyl(tuple(p0), tuple(p1), CORE_BORE, 16)


def frame(st):
    parts = []
    X, Y0, Y1, E = P.FRAME_X, P.FRAME_Y0, P.FRAME_Y1, P.EXT
    def ext(name, m, L):
        m = slotted(m)
        parts.append(Part(name, 'frame', 'cut', m, COL['frame'], f'2020x{int(round(L))}', 'алюминий',
                          f'профиль 2020, {int(round(L))} мм'))
    ext('frame front', box(-X, X, Y0, Y0 + E, 0, E), 2 * X)
    ext('frame back', box(-X, X, Y1 - E, Y1, 0, E), 2 * X)
    for sx in (-1, 1):
        ext(f'frame side {sx:+d}', box(sx * X - E if sx > 0 else -X, sx * X if sx > 0 else -X + E, Y0 + E, Y1 - E, 0, E), Y1 - Y0 - 2 * E)
    for yr in P.RAIL_Y:
        for sx in (-1, 1):
            x0 = X - E if sx > 0 else -X
            # rev. 0.14: the post rises to the beam's top -- the beam's end face stands on the post's side (20x20, corner
            # bracket M5 + T-nuts); before, the beam lay between the posts' top edges and met them by one edge only
            ext(f'beam post {yr:.0f} {sx:+d}', box(x0, x0 + E, yr - E / 2, yr + E / 2, E, P.RAIL_Z), P.RAIL_Z - E)
        ext(f'beam {yr:.0f}', box(-X + E, X - E, yr - E / 2, yr + E / 2, P.RAIL_Z - E, P.RAIL_Z), 2 * X - 2 * E)
        parts.append(Part(f'rail MGN12 {yr:.0f}', 'frame', 'buy', box(-150, 150, yr - 6, yr + 6, P.RAIL_Z, P.RAIL_Z + 8),
                          COL['buy'], 'MGN12_300', 'сталь', 'линейная направляющая MGN12, 300 мм'))
    for (yy, zz), nm in ((P.CAR_RAIL_LO, 'lo'), (P.CAR_RAIL_HI, 'hi')):
        for sx in (-1, 1):
            x0 = X - E if sx > 0 else -X
            ext(f'carriage post {nm} {sx:+d}', box(x0, x0 + E, yy - E / 2, yy + E / 2, E, zz + 10), zz + 10 - E)
        parts.append(Part(f'carriage rod {nm}', 'frame', 'buy', cyl((-X + E, yy, zz), (X - E, yy, zz), 4.0, 24),
                          COL['steel'], 'rod8x460', 'сталь', 'калиброванный пруток 8 мм, 460 мм'))
    # inner cross member under the lever pivot brackets
    ext('frame cross pivot', box(-X + E, X - E, P.LEVER_PIVOT_Y - E / 2, P.LEVER_PIVOT_Y + E / 2, 0, E), 2 * X - 2 * E)
    # ribbon spool posts on the rear beam, outside the MGN12 rail
    # rev. 0.15: the post's top and its arm stood inside the spool; now the column stops under the spool, a spindle
    # carries the spool, and the arm to the ribbon guide runs under the spool
    zsp = P.ZP - P.RIBBON_DROP - 10.0 - 7.0          # the spool's bottom (ribbon(): zs - 7)
    for sx in (-1, 1):
        parts.append(Part(f'ribbon post {sx:+d}', 'frame', 'print',
                          box(sx * 165 - 4, sx * 165 + 4, -24, -16, P.RAIL_Z, zsp - 0.2) +
                          box(min(sx * 152, sx * 165) - 4, max(sx * 152, sx * 165) + 4, -24, -16, zsp - 7.0, zsp - 3.0),
                          (110, 112, 120), 'ribbon_post', 'PETG'))
        parts.append(Part(f'ribbon spindle {sx:+d}', 'frame', 'buy', zcyl(sx * 165, -20, zsp - 6.0, zsp + 15.0, 2.5, 16),
                          COL['steel'], 'pin5x21', 'сталь', 'ось катушки ленты (ред. 0.15)'))
    return parts


# ------------------------------------------------------------------------- selectors (fixed, under the U-frame)
BAR_X1 = 138.0
ROD_OUT_X = 112.0                 # rev. 0.8: the bent selector rods leave the bars here, outside the lever field
ROD_ARM_Z = 77.5                  # their arm along X runs over the lever tails, under the selector comb
ROD_X = {'l1': -122.0, 'l2': -116.0, 'l4': -110.0, 'r1': 118.0, 'r2': 124.0, 'r4': 130.0, 'r8': 136.0}
SEL_RISE = 4.0


PUSH_Z0 = P.LEVER_Z1 + 0.3        # underside of a column pusher at rest (it rests on the guide by its tongue)
TAIL_LUG = (19.0, 23.0)            # rev. 0.9b: lug on each code lever's tail under its column pusher


def tail_rise(k, f, y):
    """Rise of the lever's top edge at y when the key is down by the fraction f."""
    return (y - P.LEVER_PIVOT_Y) * math.tan(math.radians(lever_angle(k, f)))


def lug_gap(k, y):
    """rev. 0.9b: rest gap of a tail lug so that the full stroke lifts its bar exactly SEL_RISE; the front rows
    (longer levers) need less, so every lever gets its own lug height."""
    return tail_rise(k, 1.0, y) - SEL_RISE


def lug_rise(k, f, y):
    return min(SEL_RISE, max(0.0, tail_rise(k, f, y) - lug_gap(k, y)))


def bit_rises(st):
    """rev. 0.9b: rise of each selector bar (and its rod) from the levers pressed now."""
    ks = {k['n']: k for k in key_list()}
    out = {}
    for n, f in st.pressed.items():
        k = ks[n]
        if not f or k['kind'] not in ('char', 'space') and k['id'] != 'shift':
            continue
        if k['kind'] == 'space':
            for b in SPACE_BITS:
                out[b] = max(out.get(b, 0.0), lug_rise(k, f, TAIL_LUG[1]))
            continue
        if k['kind'] == 'char':
            for b in column_bits(k['n'] // 4):
                out[b] = max(out.get(b, 0.0), lug_rise(k, f, TAIL_LUG[1]))
            r = P.ROW_CODE[k['r']]
            for b, bit in (('l1', 1), ('l2', 2)):
                if r & bit:
                    out[b] = max(out.get(b, 0.0), lug_rise(k, f, BIT_Y[b] + 1.2))
        else:
            out['l4'] = max(out.get('l4', 0.0), lug_rise(k, f, BIT_Y['l4'] + 1.2))
    return out


def column_bits(c):
    return [b for b, v in (('r1', 1), ('r2', 2), ('r4', 4), ('r8', 8)) if c & v]


SPACE_POS = (P.NPOS - 1) // 2             # rev. 0.11: a space selects the middle position (the shuttle does not turn)
SPACE_BITS = column_bits(SPACE_POS)        # r1, r4


def selectors(st):
    """Column pushers on the lever tails set the rotate bits; row bails set the lift bits."""
    parts = []
    tail = P.LEVER_TAIL_Y
    ks = {k['n']: k for k in key_list()}
    bar_rise = {}
    for c in range(P.NPOS):
        x0 = lever_x(4 * c) - 2.0; x1 = lever_x(4 * c + 3) + 2.0
        rise = 0.0
        for n in range(4 * c, 4 * c + 4):
            f = st.pressed.get(n, 0.0)
            if f and ks[n]['kind'] == 'char':
                rise = max(rise, lug_rise(ks[n], f, TAIL_LUG[1]))
        for b in column_bits(c):
            bar_rise[b] = max(bar_rise.get(b, 0.0), rise)
        z0 = PUSH_Z0 + rise
        xc = (x0 + x1) / 2
        m = box(x0, x1, 6.5, tail - 0.5, z0, z0 + 2.0)
        for b in column_bits(c):
            m = m + box(x0 + 2, x1 - 2, BIT_Y[b] - 1.2, BIT_Y[b] + 1.2, z0 + 2.0, z0 + 4.0)
        # guide tongue (rev. 0.9b: joined to the body; at rest it sits on the floor of its slot in the guide)
        m = m + box(xc - 1.5, xc + 1.5, tail + 0.5, tail + 2.98, z0 - 3, z0 + 2.0) + box(xc - 1.5, xc + 1.5, tail - 0.5, tail + 0.5, z0, z0 + 2.0)
        parts.append(Part(f'column pusher {c}', 'select', 'print', m, COL['pin'], 'col_pusher', 'PETG', mov=f'sel{c}'))
    # rev. 0.11: a pusher over each space lever's tail with the lugs of r1 and r4 (beside the pushers of columns 0, 10)
    for k in key_list():
        if k['kind'] != 'space':
            continue
        x0, x1 = k['lx'] - 2.0, k['lx'] + 2.0
        f = st.pressed.get(k['n'], 0.0)
        rise = lug_rise(k, f, TAIL_LUG[1]) if f else 0.0
        for b in SPACE_BITS:
            bar_rise[b] = max(bar_rise.get(b, 0.0), rise)
        z0 = PUSH_Z0 + rise
        xc = k['lx']
        m = box(x0, x1, 6.5, tail - 0.5, z0, z0 + 2.0)
        for b in SPACE_BITS:
            m = m + box(x0 + 0.5, x1 - 0.5, BIT_Y[b] - 1.2, BIT_Y[b] + 1.2, z0 + 2.0, z0 + 4.0)
        m = m + box(xc - 1.5, xc + 1.5, tail + 0.5, tail + 2.98, z0 - 3, z0 + 2.0) + box(xc - 1.5, xc + 1.5, tail - 0.5, tail + 0.5, z0, z0 + 2.0)
        parts.append(Part(f"column pusher {k['id']}", 'select', 'print', m, COL['pin'], 'col_pusher_sp', 'PETG', mov=f"selS{k['n']}"))
    # rev. 0.9b: one piece: slots open to the front only, a back strip joins the blocks; slot floor = rest of the tongues
    guide = box(lever_x(-1) - 4, lever_x(44) + 4, tail + 0.3, tail + 5.0, P.LEVER_Z1 - 6, P.LEVER_Z1 + 9)
    guide = guide - union([box((lever_x(4 * c) + lever_x(4 * c + 3)) / 2 - 1.8, (lever_x(4 * c) + lever_x(4 * c + 3)) / 2 + 1.8,
                               tail, tail + 3.0, PUSH_Z0 - 3.0, P.LEVER_Z1 + 10) for c in range(P.NPOS)] +
                          [box(lever_x(n) - 1.8, lever_x(n) + 1.8, tail, tail + 3.0, PUSH_Z0 - 3.0, P.LEVER_Z1 + 10) for n in (-1, 44)])
    # rev. 0.16 (stage 1): the pushers lay on the slot floors by their tongues alone and tipped forward onto the lugs;
    # now their front ends rest on a comb in front: teeth between the lever tails (which pass between them as they
    # rise), a spine under the tails, side arms back to the guide
    ts = [lever_x(n) for n in range(-1, 45)]
    xt = [ts[0] - 2.4] + [(a_ + b_) / 2 for a_, b_ in zip(ts[:-1], ts[1:])] + [ts[-1] + 2.4]
    zs0 = P.LEVER_Z0 - 3.0
    comb = box(xt[0] - 1.5, xt[-1] + 1.5, 7.0, 9.5, zs0, zs0 + 2.0)
    comb = comb + union([box(x - 0.575, x + 0.575, 7.0, 9.5, zs0, PUSH_Z0) for x in xt])
    for sx in (-1, 1):
        xa = sx * (abs(xt[0]) + 1.4)
        comb = comb + box(min(xa, xa + 1.6 * sx), max(xa, xa + 1.6 * sx), 7.0, tail + 0.6, zs0, zs0 + 2.0) + \
            box(min(xa, xa + 1.6 * sx), max(xa, xa + 1.6 * sx), tail - 1.0, tail + 0.6, zs0, P.LEVER_Z1 - 5.0)
    guide = guide + comb
    parts.append(Part('pusher guide', 'select', 'print', guide, (110, 112, 120), 'pusher_guide', 'PETG',
                      note='направляющая толкателей; спереди — гребёнка, на зубьях лежат передние концы толкателей (ред. 0.16)'))
    for sx in (-1, 1):
        parts.append(Part(f'selector post {sx:+d}', 'select', 'print',
                          box(sx * 164 - 3, sx * 164 + 3, 8, 25, 0, 84) if sx < 0 else box(163.0, 167.5, 8, 25, 0, 84),
                          (110, 112, 120), 'sel_post', 'PETG'))
    # bars: lift bits above the tails, rotate bits above the pushers
    bar_rise = bit_rises(st)
    for b, yb in BIT_Y.items():
        if b[0] == 'l':
            zb = BIT_Z
        else:
            zb = PUSH_Z0 + 4.0          # rev. 0.9b: r bars rest on the pushers' lugs
        up = SEL_RISE if b in st.bits else bar_rise.get(b, 0.0)
        bar = box(-140 if b[0] == 'l' else lever_x(-1) - 3, BAR_X1 if b[0] == 'r' else 125, yb - 1.4, yb + 1.4, zb, zb + 3.0)
        rx = ROD_X[b]
        # rev. 0.8: the latch pins lie over the lever field, so the rod is a bent wire: up from the bar end outside
        # the field, along X over the lever tails, up again under the pin to its finger
        xo = ROD_OUT_X if b[0] == 'r' else -ROD_OUT_X
        bar = bar + box(xo - 2, xo + 2, yb - 1.4, yb + 1.4, zb, zb + 3)
        rod = zcyl(xo, yb, zb + 3, ROD_ARM_Z + 1.5, 1.5, 12) + cyl((xo, yb, ROD_ARM_Z), (rx, yb, ROD_ARM_Z), 1.5, 12) + \
            zcyl(rx, yb, ROD_ARM_Z - 1.5, P.UF_Z - 2.0, 1.5, 12)
        fy = finger_y('rotate' if b[0] == 'r' else 'lift')          # finger under the latch pin lane
        rod = rod + box(rx + FINGER_X[0], rx + FINGER_X[1], fy[0], fy[1], P.UF_Z - 4.0, P.UF_Z - 2.0)
        rod = rod + zcyl(rx, yb, 87.0, 88.5, 2.4, 16)          # rev. 0.9b: collar resting on the comb (the rest stop of the bar)
        parts.append(Part(f'selector bar {b}', 'select', 'print', bar.translate((0, 0, up)), COL['bail'], f'sel_bar_{b[0]}', 'PETG',
                          note='планка выбора; печатается целиком, по диагонали стола (ред. 0.16b: была из двух частей встык)', mov=f'bit{b}'))
        parts.append(Part(f'selector rod {b}', 'select', 'buy', rod.translate((0, 0, up)), COL['steel'], 'rod3x40', 'сталь',
                          'пруток 3 мм', mov=f'bit{b}'))
        # rev. 0.16e (springs): the bar's return spring -- compression, from the comb's underside down onto the bar at
        # x = -20 (no rod's arm runs over any bar there), on a peg of the comb (16.7 mm, 12.7 when the bar is up)
        parts.append(spring(f'selector bar return spring {b}', 'select', (BAR_SPRING_X, yb, zb + 3.0 + up), (BAR_SPRING_X, yb, 84.0), 1.2,
                            'spring_c_2_4x17', 'пружина сжатия 2,4×0,25 мм, 17 мм, на штырьке гребёнки тяг выбора, 0,2 Н (ред. 0.16e)',
                            f'bit{b}', a=f'selector bar {b}', b='selector comb', st=st, wire=0.25))
    # comb guiding the selector rods (fixed, on the selector posts)
    comb = box(-164, 167, -9, 25, 84, 87) - union([zcyl(ROD_X[b], yb, 83, 88, 1.5 if b in ('l1', 'l2') else 1.8, 12) for b, yb in BIT_Y.items()])   # rev. 0.16: l1, l2 in a sliding fit (they wandered in X)
    comb = comb - union([box(-150, -140, -10, 26, 83, 88), box(138.5, 162.2, -10, 23, 83, 88),
                         box(-24, 14, 21, 26, 83, 88)])     # cam push rods and the U-frame arm pass here
    comb = comb + box(-154, -136, 25, 29, 84, 87) + box(134.5, 162, 25, 29, 84, 87)       # rev. 0.9b: bridges
    comb = comb + union([zcyl(BAR_SPRING_X, yb, 76.0, 84.1, 0.75, 12) for yb in BIT_Y.values()])   # rev. 0.16e: pegs in the bars' springs
    # rev. 0.16b (order of assembly): a rod has its bend under the comb and its finger and collar over it, so it could go
    # through a closed hole neither way. Each hole is open to the comb's front edge: the rod comes in from the front
    # whole (before the beam in front of the comb, 1 mm off its edge), and a keeper closes the slot -- a tongue that
    # fills it up to the hole (the hole is as before) on a foot under the comb's front strip, one M2 screw up into the
    # comb beside the slot
    full = comb
    for b, yb in BIT_Y.items():
        rx, hr = ROD_X[b], (1.5 if b in ('l1', 'l2') else 1.8)
        slot = box(rx - hr, rx + hr, -10.0, yb, 83, 88)
        comb = comb - slot
        if b == 'l2':
            # rev. 0.16d: under keeper l2 the arm of rod l1 runs the whole way (y -6.5..-3.5, rising 4 mm), and the comb's
            # front strip is 2 mm deep in front of it: no screw has room (0.16b's lug and screw from below were in that
            # lane). The keeper is a clip round the comb's front edge -- the foot under it, a lip over it, a plate down its
            # front face -- slid on from the front with the rods, before beam -20; the beam, 0.1 mm in front of the plate,
            # then keeps it in (the rod pushes the tongue forward, the beam takes it)
            kp = (full ^ slot) + box(rx - 3.0, rx + 7.0, -9.0, -7.0, 82.0, 84.0) + box(rx - hr, rx + hr, -9.0, -7.0, 83.5, 84.5) + \
                box(rx - 3.0, rx + 7.0, -9.9, -9.0, 82.0, 88.5) + box(rx - 3.0, rx + 7.0, -9.9, -7.5, 87.0, 88.5)
            kp = kp - zcyl(rx, yb, 81, 89, hr, 12)
            knote = 'замок отверстия гребёнки тяг выбора: охватывает передний край гребёнки (лапка снизу, губа сверху), вперёд его держит балка (ред. 0.16d)'
        else:
            kp = (full ^ slot) + box(rx - 3.0, rx + 7.0, -9.0, -7.0, 82.0, 84.0) + box(rx + 2.5, rx + 7.0, -9.0, -3.5, 82.0, 84.0) + \
                box(rx - hr, rx + hr, -9.0, -7.0, 83.5, 84.5)
            kp = kp - zcyl(rx, yb, 81, 88, hr, 12) - zcyl(rx + 4.75, -6.25, 81.0, 84.5, 1.1, 12)
            comb = comb - zcyl(rx + 4.75, -6.25, 83.0, 86.0, 0.8, 12)
            knote = 'замок отверстия гребёнки тяг выбора: язычок до стержня на лапке под гребёнкой, винт М2 снизу (ред. 0.16b)'
        parts.append(Part(f'selector comb keeper {b}', 'select', 'print', kp, (110, 112, 120), 'sel_comb_keeper', 'PETG', note=knote))
    # rev. 0.16b: the comb is printed in two pieces split at x = 0 and each was held only at its outer end (the posts):
    # a plate of Д16Т 1.5 mm over the split, two M2 into each piece
    parts.append(Part('selector comb splice', 'select', 'cut', box(-20.0, 20.0, -8.0, 20.0, 87.0, 88.5), COL['steel'], 'sel_comb_splice',
                      'Д16Т', note='накладка на стык половин гребёнки тяг выбора: лист 1,5 мм, по два винта М2 в каждую половину (ред. 0.16b)'))
    parts.append(Part('selector comb', 'select', 'print', comb, (110, 112, 120), 'sel_comb', 'PETG',
                      note='гребёнка тяг выбора: отверстия открыты к переднему краю, их закрывают замки; печатается двумя частями, стык под накладкой (ред. 0.16b)',
                      printable=with_rebuild(lambda comb=comb: split_planes(comb, 0, [0.0]), lambda m: split_planes(m, 0, [0.0]))))
    return parts


# --------------------------------------------------------------------------------------- the U-frame
Z_B0 = P.UF_Z + P.UF_T                         # top of the U-frame base
CAM_X = {'lift': -145.0, 'rotate': 140.0, 'detent': 145.0, 'hammer': 150.0, 'ribbon': 160.0}
CAM_Y = 3.0
WT_Z = (Z_B0, Z_B0 + 8.0)                      # whiffletree layer on the base
SLIDER_X = P.PULLEY_R                          # tape leaves the pulley tangentially at x = +R, toward +Y
TAPE_Z1 = (P.Z_PULLEY[0] + 0.3, P.Z_PULLEY[0] + 2.8)      # rev. 0.14: two tracks of the pulley's band
TAPE_Z2 = (P.Z_PULLEY[0] + 3.4, P.Z_PULLEY[0] + 5.9)
RET_IDLER_Y, RET_IDLER_R = -96.0, 4.0
SLIDER_Y0 = -14.0                              # slider at home (rev. 0.8: off the pulley flange at position 0)


TENS_DY = 27.0                         # rev. 0.16e: the tensioner's front, mm in front of the slider's centre (was 14: room for its spring; rev. 0.24: 18 -> 27, for a coil between two eyes)


def tape_y(st):
    """rev. 0.8: the rotate tree moves its output toward -Y; the tape is wound the other way round the pulley."""
    return SLIDER_Y0 - (st.pos - (P.NPOS - 1) / 2) * P.TAPE_PER_POS


# ------------------------------------------------------------------- rev. 0.8: selection unit worked out
SEL = LK.selection()
S_STROKE = LK.S
SL_Z = (Z_B0 + 0.5, Z_B0 + 3.5)                 # bit and node sliders: steel strip 4 x 3 in grooves of a guide plate
LEV_Z = [(SL_Z[1] + 1.0 + 2.0 * k, SL_Z[1] + 2.5 + 2.0 * k) for k in range(3)]   # summing levers, one layer each
DB_Z = (Z_B0 + 9.6, Z_B0 + 13.0)                # drive bail (catches raised latch pins only)
AMP_Z = (Z_B0 + 13.5, Z_B0 + 15.0)              # amplifier lever, above the bail
FS_Z = (AMP_Z[1] + 0.5, AMP_Z[1] + 3.5)         # fulcrum slide, above the amplifier
PIN_LOW = (P.UF_Z - 2.0, Z_B0 + 8.5)            # latch pin at rest: on the rod finger (its spring presses it down), top under the bail
LIFT_BC_Z = SL_Z[1] - 25.5                      # pivot of the lift output bellcrank (under the base)
# each tree: the direction its sliders move (+1: +Y, -1: -Y), the latch lane (pin y at rest), the band of the levers.
# Everything stays in front of y = 28: behind that the carriage end plates sweep down to z = 84.
TREE = {
    'rotate': dict(bits=['r1', 'r2', 'r4', 'r8'], sel=SEL['rotate'], y_amp=None, cam='rotate', dir=-1, y_pin=19.0, y_tree=2.0),
    'lift': dict(bits=['l1', 'l2', 'l4'], sel=SEL['lift'], y_amp=-36.0, cam='lift', dir=+1, y_pin=-4.0, y_tree=13.0),
}
FINGER_X = (-P.SLIDE_MAX - 2.0, 2.0)            # rod finger along X (the U-frame slides up to 9 mm toward -X)
CAM_FINGER_Y = {'rotate': -8.0, 'detent': 3.0, 'hammer': 20.0, 'lift': -22.0, 'ribbon': -1.35}
# finger extent along X: wide under the narrow bellcrank arms; narrow under the long links (the links reach over the slide)
CAM_FINGER_X = {'rotate': FINGER_X, 'lift': FINGER_X, 'detent': (-2.0, 2.0), 'hammer': (-2.0, 2.0), 'rowdet': (-2.0, 2.0), 'ribbon': (-2.0, 2.0)}
ROD_X = {}
for _name, _t in TREE.items():
    for _b, _x in zip(_t['bits'], _t['sel']['tree']['b']):
        ROD_X[_b] = _x


def finger_y(name):
    t = TREE[name]
    return (t['y_pin'] - 2.0, t['y_pin'] + S_STROKE + 2.0) if t['dir'] > 0 else (t['y_pin'] - S_STROKE - 2.0, t['y_pin'] + 2.0)


def tree_pose(st, name):
    """Bits (0/1 per weight) and drive phase f of a whiffletree, consistent with the shuttle position in st."""
    t = TREE[name]; nb = len(t['bits'])
    raised = [1 if b in st.bits else 0 for b in t['bits']]
    c_bits = sum(v << i for i, v in enumerate(raised))
    if name == 'rotate':
        h = (P.NPOS - 1) / 2; d = st.pos - h
        if any(raised) and abs(c_bits - h) > 1e-9:
            c = c_bits
        elif abs(d) > 1e-9:
            c = P.NPOS - 1 if d > 0 else 0
        else:
            c = c_bits
        f = d / (c - h) if abs(c - h) > 1e-9 else (cam_lift('out', st.cycle) if st.cycle else 0.0)
    else:
        d = st.row - P.REST_ROW
        # rev. 0.21: in a cycle no bits means row 0 (code 0, the full stroke), not a part of the stroke to row 7
        c = c_bits if any(raised) or st.cycle else (P.NROWS - 1 if d > 1e-9 else 0)
        f = d / (c - P.REST_ROW)
    f = min(max(f, 0.0), 1.0)
    return [(c >> i) & 1 for i in range(nb)], f


def tree_nodes(name, bits, f):
    sel = TREE[name]['sel']
    y, n = LK.node_y(sel['tree'], bits, f)
    amp = sel['amp']
    yF = amp['delta'] * f
    yo = amp['G'] * n[-1] + (1 - amp['G']) * yF
    return y, n, yF, yo


def slot_lever(ds, tan, z, w=5.0):
    """rev. 0.26: a flat steel lever that turns on a pin at the origin, with slots along X for the pins at the distances ds (their way
    is across it: at the steepest turn, of tangent tan, they stand farther out). Until then the levers of the trees had no slots
    and were drawn anew between their pins in every pose"""
    out = [d * math.hypot(1.0, tan) for d in ds]; r = 1.05
    ends = [-2.4, 2.4] + [d + math.copysign(r + 1.2, d) for d in out]
    if min(out) > 0 or max(out) < 0:                    # the pin at the lever's end: the end round it (its corners swept 0.6 mm out)
        ends = [0.0] + ends[2:]
    m = box(min(ends), max(ends), -w / 2, w / 2, *z) + zcyl(0, 0, *z, 2.4, 24) - zcyl(0, 0, z[0] - 1, z[1] + 1, r, 16)
    for d, e in zip(ds, out):
        a, b = sorted((d, e)); a -= 0.05; b += 0.05
        r = 1.03
        m = m - box(a, b, -r, r, z[0] - 1, z[1] + 1) - zcyl(a, 0, z[0] - 1, z[1] + 1, r, 16) - zcyl(b, 0, z[0] - 1, z[1] + 1, r, 16)
    return m


def laid(m, x0, y0, x1, y1):
    """a lever of slot_lever() put on its pin (x0, y0), its far pin at (x1, y1)"""
    a = math.degrees(math.atan((y1 - y0) / (x1 - x0)))
    return rotz(m, a, 0, 0).translate((x0, y0, 0))


def tree_pin(x, y, top, shoulder=None):
    """a pin of 2 mm pressed in a slider; shoulder: 3 mm thick up to there (its lever lies on it)"""
    m = zcyl(x, y, SL_Z[0], top, 1.0, 16)
    return m + zcyl(x, y, SL_Z[1], shoulder, 1.5, 16) if shoulder else m


def tree_clip(x, y, z):
    return zcyl(x, y, z + 0.05, z + 0.45, 1.9, 16) - zcyl(x, y, z - 1, z + 1, 0.75, 12)


LIFT_BC_H = 22.0          # rev. 0.9b: arms of the lift bellcrank
SL_PIN_Z = 111.0          # height of the output slider's pin
DET_TIP = P.DETENT_R + 0.15                 # rev. 0.9c: pawl nose at rest; it goes in 3 mm
DET_WEDGE = (3.9, 2.5)                      # wedge length along X and half-width
DET_RISE = 3.0            # rev. 0.9c: rise of the detent link (incline 1:1 -> pawl 3 mm)
DET_INC_X = 86.0          # rev. 0.9b: foot of the pawl's incline (x at the bottom of the detent plane)


def row_incline_normal():
    """Normal (x, z) of the plane between the row link (moves -3 along X) and the wedge's roller (moves -5 along the
    wedge direction): equal normal speeds; it points from the link to the roller."""
    ux, uz = math.cos(math.radians(ROWDET_DIR)), math.sin(math.radians(ROWDET_DIR))
    # -3 nx = -5 (nx ux + nz uz)  ->  nz = nx (3 - 5 ux) / (5 uz)
    nx = 1.0; nz = nx * (3.0 - 5.0 * ux) / (5.0 * uz)
    n = math.hypot(nx, nz)
    nx, nz = nx / n, nz / n
    return (-nx, -nz) if nx > 0 else (nx, nz)


# rev. 0.26: what carries the drive bails and moves the fulcrum slides. Until then a bail hung on one pin at one of its ends
# and a fulcrum slide lay on the amplifier's end: both moved in the model because the formula moved them.
# * a bail has two rods of 2 mm pressed through it, along its way; each runs in two bushes (one on the guide plate beside the
#   bail's place at full stroke, one far in front), 30..46 mm apart: they carry it and keep it from turning, whichever pins it pushes;
# * the fulcrum slide runs on two rods of 2 mm; a flat lever on a post turns it by the bail: slots on one line through its
#   pivot, so the slide goes exactly offset_ratio of the bail's stroke (rotate: the same way, lift: the other way)
BAIL_ROD = {'rotate': dict(x=(58.0, 96.5), z=Z_B0 + 11.3, back=(6.2, 8.2), front=((-34.0, -29.0), (-34.0, -29.0)), y=((-35.0, 24.5), (-35.0, 24.5))),
            'lift': dict(x=(-65.0, -112.0), z=Z_B0 + 11.3, back=(7.0, 9.7), front=((-25.5, -20.0), (-25.5, -20.0)), y=((-38.0, 10.0), (-38.0, 10.0)))}
FS_ROD_Z = FS_Z[0] + 2.0
OFFSET = {'rotate': dict(xb=122.0, z=(Z_B0 + 11.4, Z_B0 + 12.6), rods=(108.5, 117.5), rod_y=(-31.0, -8.0), slide=(106.4, 119.6, -20.2, -9.0)),
          'lift': dict(xb=-44.0, z=(Z_B0 + 7.4, Z_B0 + 8.6), rods=(-61.0, -51.0), rod_y=(-42.5, -20.0), slide=(-63.0, -48.5, -38.2, -26.2))}
COVER_Z = (SL_Z[1] + 0.1, SL_Z[1] + 0.7)        # rev. 0.26: the steel sheet over the sliders


def offset_geom(name):
    """the offset lever of a tree: its pivot (x, y), the x of the bail's pin and of the slide's, the bail pin's y at rest, the
    slide pin's"""
    t = TREE[name]; s = t['dir']; amp = t['sel']['amp']; o = OFFSET[name]; k = amp['offset_ratio']
    xf = amp['x_F']
    y_amp = t['y_amp'] if t['y_amp'] is not None else SLIDER_Y0
    xp = (xf - k * o['xb']) / (1.0 - k)
    yp = y_amp + s * amp['delta'] / 2
    return dict(xp=xp, yp=yp, xb=o['xb'], xf=xf, yb=yp - s * S_STROKE / 2, yf=y_amp, s=s, k=k)


def offset_angle(name, f):
    """its turn about the pivot (deg) at the drive's phase f"""
    g = offset_geom(name)
    return math.degrees(math.atan2(g['s'] * S_STROKE * (f - 0.5), abs(g['xb'] - g['xp']))) * (1 if g['xb'] > g['xp'] else -1)


def offset_lever(name):
    """flat, its slots along X through the pivot at the origin"""
    g = offset_geom(name); z = OFFSET[name]['z']; ab, af = g['xb'] - g['xp'], g['xf'] - g['xp']
    far = lambda a, h: math.copysign(math.hypot(a, h), a)
    m = None; cut = cyl((0, 0, z[0] - 1), (0, 0, z[1] + 1), 1.05, 16)
    ends = []
    for a, h in ((ab, S_STROKE / 2), (af, abs(g['k']) * S_STROKE / 2)):
        x0, x1 = sorted((a, far(a, h))); ends += [x0 - 1.05 - 1.2, x1 + 1.05 + 1.2]
        cut = cut + box(x0 - 0.1, x1 + 0.1, -1.03, 1.03, z[0] - 1, z[1] + 1) + zcyl(x0 - 0.1, 0, z[0] - 1, z[1] + 1, 1.03, 16) + zcyl(x1 + 0.1, 0, z[0] - 1, z[1] + 1, 1.03, 16)
    return box(min(ends + [-2.6]), max(ends + [2.6]), -2.4, 2.4, *z) - cut


def carried_bails(name, f, T):
    """rev. 0.26: the bail's two rods, the fulcrum slide on its rods, the offset lever, their brackets on the U-frame's plate"""
    t = TREE[name]; s = t['dir']; amp = t['sel']['amp']; R = BAIL_ROD[name]; o = OFFSET[name]; g = offset_geom(name); out = []
    db, df = s * S_STROKE * f, s * amp['delta'] * f; ycyl = lambda x, z, y0, y1, r, n=16: cyl((x, y0, z), (x, y1, z), r, n)
    add = lambda n, kind, m, col, bom, mat, note, mov: out.append(Part(f'{name} {n}', 'uframe', kind, T(m), col, bom, mat, note, mov=mov))
    for i, x in enumerate(R['x']):
        y0, y1 = R['y'][i]
        add(f'bail rod {i + 1}', 'buy', ycyl(x, R['z'], y0 + db, y1 + db, 1.0), COL['steel'], f'rod2x{y1 - y0:.0f}', 'сталь',
            'пруток 2 мм, запрессован в ведущую планку: ходит в двух втулках, несёт планку и не даёт ей повернуться (ред. 0.26)', 'wtree')
    x0, x1, y0, y1 = o['slide']; xF = amp['x_F']
    sl = box(x0, x1, y0, y1, FS_Z[0], FS_Z[0] + 4.0)
    for x in o['rods']:
        sl = sl - ycyl(x, FS_ROD_Z, y0 - 1, y1 + 1, 1.05)
        add(f'fulcrum rod {o["rods"].index(x) + 1}', 'buy', ycyl(x, FS_ROD_Z, *o['rod_y'], 1.0), COL['steel'], f'rod2x{o["rod_y"][1] - o["rod_y"][0]:.0f}', 'сталь',
            'направляющая ползуна опоры, пруток 2 мм, запрессован в кронштейн (ред. 0.26)', 'uframe')
    add('fulcrum slide', 'print', sl.translate((0, df, 0)), COL['pin'], f'fulcrum_slide_{name}', 'PETG',
        'ползун опоры усилителя на двух прутках: смещение нуля, его двигает рычаг смещения (ред. 0.26)', 'wtree')
    low = o['z'][0] - 0.2
    add('fulcrum pin', 'buy', zcyl(xF, g['yf'] + df, low, FS_Z[0] + 3.0, 1.0, 16), COL['steel'], f'pin2x{FS_Z[0] + 3.0 - low:.0f}', 'сталь',
        'палец ползуна опоры в пазах усилителя и рычага смещения, запрессован в ползун (ред. 0.26)', 'wtree')
    lev = rotz(offset_lever(name), offset_angle(name, f), 0, 0).translate((g['xp'], g['yp'], 0))
    add('offset lever', 'cut', lev, COL['sector'], f'offset_lever_{name}', 'сталь',
        f'рычаг смещения, лист 1,2 мм: ведущая планка поворачивает его, он сдвигает опору усилителя на {abs(g["k"]):.3f} хода планки (ред. 0.26)'.replace('.', ',', 1), 'wtree')
    z0, z1 = o['z']
    add('offset pivot', 'buy', zcyl(g['xp'], g['yp'], z0 - 6.0, z1 + 0.47, 1.0, 16), COL['steel'], f'pin2x{z1 + 6.47 - z0:.0f}', 'сталь', 'ось рычага смещения, запрессована в стойку (ред. 0.26)', 'uframe')
    add('offset clip', 'buy', zcyl(g['xp'], g['yp'], z1 + 0.05, z1 + 0.45, 1.9, 16) - zcyl(g['xp'], g['yp'], z1 - 1, z1 + 1, 0.75, 12), COL['steel'], 'eclip1_5', 'сталь',
        'стопорное кольцо DIN 6799 на оси рычага смещения (ред. 0.26)', 'uframe')
    bush = lambda m, x, z: m - ycyl(x, z, -60.0, 30.0, 1.05)
    posts = []
    if name == 'rotate':
        m = box(105.6, 120.8, -31.0, -26.0, Z_B0, FS_Z[0] + 4.6) + box(105.6, 120.8, -31.0, -13.2, Z_B0, Z_B0 + 3.0) + \
            box(g['xp'] - 2.7, g['xp'] + 2.7, -19.4, -13.2, Z_B0, z0 - 0.1)
        posts = [box(x - 2.5, x + 2.5, *R['front'][i], Z_B0, R['z'] + 1.8) + box(x - 2.5, x + 2.5, -44.0, -29.0, Z_B0, Z_B0 + 3.0) for i, x in enumerate(R['x'])]
    else:
        m = box(-68.0, -47.6, -25.5, -20.0, Z_B0, FS_Z[0] + 4.6) + box(-68.0, -48.6, -43.0, -20.0, Z_B0, Z_B0 + 3.0) + \
            box(g['xp'] - 2.9, g['xp'] + 2.9, -43.0, -36.2, Z_B0, z0 - 0.1)
        m = m - zcyl(-58.7757, -22.2349, Z_B0 - 1, Z_B0 + 1.4, 3.2, 24)                     # the rail block's screw head
        m = bush(m, R['x'][0], R['z'])
        posts = [None, box(-114.4, -109.4, *R['front'][1], Z_B0, R['z'] + 1.8) + box(-114.4, -107.4, -34.0, -20.0, Z_B0, Z_B0 + 3.0)]
    for i, p in enumerate(posts):
        if p is not None:
            add(f'bail post {i + 1}', 'print', bush(p, R['x'][i], R['z']), (110, 112, 120), f'bail_post_{name}', 'PETG', 'передняя втулка прутка ведущей планки на плите рамы U (ред. 0.26)', 'uframe')
    add('fulcrum bracket', 'print', m, (110, 112, 120), f'fulcrum_bracket_{name}', 'PETG',
        'кронштейн на плите рамы U: прутки ползуна опоры, стойка рычага смещения, передняя втулка прутка ведущей планки (ред. 0.26)', 'uframe')
    return out


def drive_bc_geom(name):
    """rev. 0.9b: drive bellcrank of a tree: pivot, arm length, where the cam rod's pin and the bail's pin sit."""
    t = TREE[name]; s = t['dir']
    yP = t['y_pin']
    yb0 = yP - s * 5.5                     # the bail's edge touches a raised latch pin
    zp = Z_B0 + 3.0
    L = (DB_Z[0] + DB_Z[1]) / 2 - zp       # both arms: the bail's pin height over the pivot
    xc = CAM_X[t['cam']]
    xa = xc - 6.0                          # rev. 0.9c: output arm on the -X side (the slide moves away from the rod's riser)
    if s > 0:
        yp = yb0 + 2.0; ytip = yp - L
    else:
        ytip = CAM_FINGER_Y[t['cam']]; yp = ytip - L
    return dict(yb0=yb0, yp=yp, zp=zp, L=L, ytip=ytip, xc=xc, xa=xa)


def selection_unit(st, T):
    """Whiffletrees on the U-frame base: bit sliders with latch pins, node sliders, summing levers, the drive bail
    with its bellcrank, the amplifier with its fulcrum slide; for the lift, the output slider and the 1:1 bellcrank
    that pushes the fork yoke."""
    parts = []
    RISES = bit_rises(st)
    for name, t in TREE.items():
        sel = t['sel']; tr = sel['tree']; amp = sel['amp']; s = t['dir']
        y_amp = t['y_amp'] if t['y_amp'] is not None else SLIDER_Y0
        yP, yT = t['y_pin'], t['y_tree']
        bits, f = tree_pose(st, name)
        yb, yn, yF, yo = tree_nodes(name, bits, f)
        xs_b, xs_n = tr['b'], tr['n']
        nb = len(xs_b)
        allx = xs_b + xs_n[1:]
        x0g, x1g = min(allx) - 6, max(allx) + 6
        # guide plate with grooves (covers the latch lane and the lever band)
        ya0, ya1 = sorted((yP, yT))
        # rev. 0.26: the grooves as deep as the sliders (1 mm before) and a steel sheet 0.6 mm over them (the cover): nothing held a
        # slider down, and a latch pin, pushed 8 mm over its slider, lifts the slider's end. The sheet's slots keep the pins' lanes
        g = box(x0g, x1g, ya0 - 5, ya1 + 5, Z_B0, SL_Z[1] + 0.1)
        g = g - union([box(x - 2.1, x + 2.1, ya0 - 6, ya1 + 6, Z_B0 + 0.5, Z_B0 + 8) for x in allx])
        if name == 'rotate':
            g = g - box(x0g - 1, xs_b[0] - 2.1, ya0 - 6, ya1 + 6, Z_B0 + 1.0, Z_B0 + 8)      # beside the tape's carriage: the sheet's slots alone
        fy = finger_y(name)
        g = g - union([box(x - 2.2, x + 2.2, fy[0], fy[1], Z_B0 - 1, Z_B0 + 8) for x in xs_b])
        xc_ = CAM_X[t['cam']]
        yf_ = CAM_FINGER_Y[t['cam']]
        x_cut = xc_ + P.SLIDE_MAX + 3
        if t['cam'] in ('rotate', 'lift'):
            # rev. 0.11: these rods carry their finger at x + 2.6..4 out to the bellcrank's tip; with the unit retracted
            # the full 17 u (a mark under the line after a wide letter) the plate's end met the lifted finger -- found
            # by the idle-cycle scenario, which is the first to turn the shaft with the unit retracted
            yf_ = drive_bc_geom(t['cam'])['ytip']
            x_cut = max(x_cut, xc_ + 5.0 + P.SLIDE_MAX + 0.4)
        cam_way = box(xc_ + CAM_FINGER_X[t['cam']][0] - 3, x_cut, min(CAM_Y, yf_) - 3, max(CAM_Y, yf_) + 3, Z_B0 - 1, Z_B0 + 8)
        g = g - cam_way
        # rev. 0.16e (springs): the bit sliders' return springs, past the slider's -Y end in the groove's continuation (a
        # tongue of the plate with walls round the spring and an end wall). Rotate (its sliders go -Y): a compression
        # spring from the end wall to the slider's end, 17 mm, 5 when the bit is set; lift (they go +Y, over the base's
        # edge): an extension spring from the end wall to the slider's end, 10 mm, 22 when set
        ye = ya0 - 3.0
        yw = ye - (18.0 if s < 0 else 10.0)
        for x in xs_b:
            if s < 0:           # walls 0.65 mm: lane r4 runs 0.2 mm beside the tape's carriage; lane r8 has the bellcrank's
                # post 0.1 mm beside its +X side for that wall
                xr_ = min(x + 2.8, 126.9) if name == 'rotate' else x + 2.8
                g = g + (box(x - 2.8, xr_, yw - 2.0, ya0 - 4.5, Z_B0, SL_Z[1] + 0.6) -
                         box(x - 2.15, x + 2.15, yw, ya0 - 3.5, Z_B0 + 0.5, SL_Z[1] + 1.0))
            else:               # an anchor post on a strip of plate (lane l4 runs beside the output guide's wall)
                g = g + box(x - 1.5, x + 1.5, yw - 3.0, ya0 - 4.5, Z_B0, Z_B0 + 1.5)
                zh = SL_Z[0] + 2.3                               # rev. 0.24: a fin with the spring's eye (was a post its end stood against)
                g = g + (geo.Manifold.batch_hull([cyl((x - 0.6, yw - 0.6, zh), (x + 0.6, yw - 0.6, zh), 1.4, 24), box(x - 0.6, x + 0.6, yw - 3.0, yw + 0.4, Z_B0 + 1.0, Z_B0 + 1.4)]) -
                         cyl((x - 2, yw - 0.6, zh), (x + 2, yw - 0.6, zh), HK.eye_r(1.2, 0.2, 2.4), 16))
        RET_WALL[name] = yw
        if name == 'rotate':
            # rev. 0.16d: the tape's carriage MGN7C (17 wide, 1.5 mm over the base) runs over the plate's -X edge: 0.5 mm off it
            g = g - box(x0g - 1, SLIDER_X + 19.5, -60.0, 30.0, Z_B0 + 1.0, Z_B0 + 8)
            # rev. 0.26: a foot between the first two spring channels, screwed down (the plate's end by the tape was held by nothing)
            g = g + (box(xs_b[0] + 2.8, xs_b[1] - 2.8, -19.0, -12.9, Z_B0, Z_B0 + 3.0) - zcyl(59.0143, -20.5217, Z_B0 - 1, Z_B0 + 1.4, 3.2, 24))
        for x in BAIL_ROD[name]['x']:          # rev. 0.26: the bail rods' bushes at the end of its way
            zr = BAIL_ROD[name]['z']; b0, b1 = BAIL_ROD[name]['back']
            g = g + (box(x - 2.4, x + 2.4, b0, b1, Z_B0, zr + 1.5) - cyl((x, b0 - 1, zr), (x, b1 + 1, zr), 1.05, 16))
        parts.append(Part(f'{name} guide plate', 'uframe', 'print', T(g), (110, 112, 120), f'guide_{name}', 'PETG', mov='uframe'))
        # rev. 0.26: the cover
        way = lambda x, y, r: box(x - r, x + r, min(y, y + s * S_STROKE) - r, max(y, y + s * S_STROKE) + r, COVER_Z[0] - 1, COVER_Z[1] + 1)
        sh = [2.0 <= k for k in range(nb)]                  # the pins with a shoulder: of bit k and node k from the second lever on
        cv = box(xs_b[0] - 2.2 if name == 'rotate' else x0g + 1, x1g - 1, ya0 - 5 + (0.7 if s < 0 else 0.0), ya1 + 5, *COVER_Z)
        cv = cv - union([way(x, yP, 1.6) for x in xs_b] + [way(x, yT, 1.6 if sh[k] else 1.1) for k, x in enumerate(xs_b)] +
                        [way(x, yT, 1.6 if sh[k] else 1.1) for k, x in enumerate(xs_n) if k])
        if s > 0:                                           # lift: the return springs come in under it, 0.4 mm higher than it lies
            cv = cv - union([box(x - 1.4, x + 1.4, ya0 - 6, yP, COVER_Z[0] - 1, COVER_Z[1] + 1) for x in xs_b])
        cv = cv - cam_way - union([box(x - 2.6, x + 2.6, BAIL_ROD[name]['back'][0] - 0.2, BAIL_ROD[name]['back'][1] + 0.2, *(COVER_Z[0] - 1, COVER_Z[1] + 1)) for x in BAIL_ROD[name]['x']])
        cv = max(cv.decompose(), key=lambda m: m.volume())
        parts.append(Part(f'{name} guide cover', 'uframe', 'cut', T(cv), COL['steel'], f'guide_cover_{name}', 'сталь',
                          'лист 0,6 мм над ползунами: держит их в канавках, пальцы ходят в его прорезях (ред. 0.26)', mov='uframe'))
        # bit sliders with latch pins
        for i, (b, x) in enumerate(zip(t['bits'], xs_b)):
            dy = s * yb[i]
            sl = box(x - 2, x + 2, ya0 - 3, ya1 + (3 if s < 0 else 2.5), *SL_Z)
            if s > 0:                                        # rev. 0.24: its end filed to a tongue 1 mm thick, the spring's eye in it
                yh, zh = ya0 - 3 - 1.1, SL_Z[0] + 2.3
                sl = sl + (box(x - 1.4, x + 1.4, ya0 - 3 - 2.4, ya0 - 2.9, zh - 0.5, zh + 0.5) - zcyl(x, yh, zh - 1, zh + 1, HK.eye_r(1.0, 0.2, 2.4), 16))
            sl = sl.translate((0, dy, 0))
            parts.append(Part(f'{name} bit slider {b}', 'uframe', 'buy', T(sl), COL['steel'], 'strip4x3x40', 'сталь',
                              'ползун разряда: полоса 4×3 мм', mov='wtree'))
            up = SEL_RISE if b in st.bits else RISES.get(b, 0.0)   # rev. 0.9b: the rod lifts the pin; rev. 0.16: the pin rides on the finger
            pin = zcyl(x, yP + dy, PIN_LOW[0] + up, PIN_LOW[1] + up, 1.5, 12)
            # rev. 0.16e (springs): a collar at the pin's foot and a compression spring from it up to the slider's
            # underside (through the base's slot and the guide plate's window): it holds the pin down on the rod's
            # finger and is 4 mm shorter when the rod lifts the pin
            pin = pin + zcyl(x, yP + dy, PIN_LOW[0] + up, PIN_LOW[0] + up + 1.0, 1.9, 16)
            parts.append(Part(f'{name} latch pin {b}', 'uframe', 'buy', T(pin), COL['steel'], 'pin3x17', 'сталь',
                              'палец защёлки 3 мм с буртиком внизу, пружина на нём (ред. 0.16e)', mov='wtree'))
            ye_ = ya0 - 3.0
            if s < 0:
                q0, q1 = (x, ye_ + dy, SL_Z[0] + 1.8), (x, RET_WALL[name], SL_Z[0] + 1.8)
                parts.append(spring(f'{name} slider return spring {b}', 'uframe', T_pt(T, q0), T_pt(T, q1), 1.75, 'spring_c_3_5x17',
                                    'пружина сжатия 3,5×0,3 мм, 17 мм, возврат ползуна разряда, 0,4 Н (ред. 0.16e)', 'wtree',
                                    a=f'{name} bit slider {b}', b=f'{name} guide plate', st=st))
            else:
                zh = SL_Z[0] + 2.3
                q0, q1 = HK.turn_at((x, ye_ - 1.1 + dy, zh), (0, -1, 0), 1.0, 0.2, 2.4), HK.turn_at((x, RET_WALL[name] - 0.6, zh), (0, 1, 0), 1.2, 0.2, 2.4)
                parts.append(HK.hooked(f'{name} slider return spring {b}', 'uframe', T_pt(T, q0), T_pt(T, q1), 2.4, 0.2,
                                       (HK.eye(1.0, (0, 0, 1), 0.2, 2.4), HK.eye(1.2, (1, 0, 0), 0.2, 2.4)), 'spring_e_2_4x10',
                                       'пружина растяжения 2,4×0,2 мм, 10 мм с петлями, возврат ползуна разряда, 0,4 Н', 'wtree',
                                       a=f'{name} bit slider {b}', b=f'{name} guide plate', st=st))
            p0_, p1_ = T_pt(T, (x, yP + dy, PIN_LOW[0] + up + 1.0)), T_pt(T, (x, yP + dy, SL_Z[0]))
            parts.append(spring(f'latch pin spring {b}', 'uframe', p0_, p1_, 1.85, 'spring_c_3_2',
                                'пружина сжатия 3,7×0,3 мм на пальце защёлки, 0,2 Н (ред. 0.16e)', 'wtree',
                                a=f'{name} latch pin {b}', b=f'{name} bit slider {b}', st=st))
        # node sliders (intermediate nodes and the tree output). rev. 0.26: long enough to stay in the plate's grooves at full stroke
        for k in range(1, nb):
            x = xs_n[k]; dy = s * yn[k]
            y0, y1 = (yT - 2.5, yP + 2.0) if s < 0 else (yP - 5.0, yT + 2.5)
            if k == nb - 1:
                y0 = y_amp - (1.5 if s < 0 else 3.0)
            sl = box(x - 2, x + 2, y0, y1, *SL_Z).translate((0, dy, 0))
            parts.append(Part(f'{name} node slider {k}', 'uframe', 'buy', T(sl), COL['steel'], f'strip4x3x{y1 - y0:.0f}', 'сталь', 'ползун узла: полоса 4×3 мм', mov='wtree'))
        # rev. 0.26: the levers are flat steel with slots and turn on pins pressed in the sliders (they were strips of PETG without a
        # slot, their pins standing on the sliders' tops): lever k turns on bit k's pin (lever 1 on bit 0's), the other two run in slots
        P2 = lambda n_, m, top, mv, note, clip=False: parts.append(Part(f'{name} {n_}', 'uframe', 'buy', T(m), COL['steel'], f'pin{"3" if "ступень" in note else "2"}x{top - SL_Z[0]:.0f}', 'сталь', note + ' (ред. 0.26)', mov=mv))
        for k in range(nb):
            top = LEV_Z[max(k, 1) - 1][1]; last = k in (0,) or k >= 2
            P2(f'bit pin {k}', tree_pin(xs_b[k], yT + s * yb[k], top + (0.47 if last else 0.25), LEV_Z[k - 1][0] - 0.05 if k >= 2 else None), top, 'wtree',
               'палец в ползуне разряда' + (', ступень 3 мм под рычагом' if k >= 2 else ''))
            if last:
                parts.append(Part(f'{name} lever clip {max(k, 1)}', 'uframe', 'buy', T(tree_clip(xs_b[k], yT + s * yb[k], top)), COL['steel'], 'eclip1_5', 'сталь',
                                  'стопорное кольцо DIN 6799 над рычагом (ред. 0.26)', mov='wtree'))
            if k:
                top = LEV_Z[min(k, nb - 2)][1]
                P2(f'node pin {k}', tree_pin(xs_n[k], yT + s * yn[k], top + 0.25, LEV_Z[k - 1][0] - 0.05 if k >= 2 else None), top, 'wtree',
                   'палец в ползуне узла' + (', ступень 3 мм под рычагом' if k >= 2 else ''))
        for k in range(1, nb):
            r_, o_ = (0, 1) if k == 1 else (k, None)
            x0, d0 = xs_b[r_], yb[r_]
            x1, d1 = (xs_b[1], yb[1]) if k == 1 else (xs_n[k - 1], yn[k - 1])
            lv = slot_lever([x1 - x0, xs_n[k] - x0], S_STROKE / abs(x1 - x0), LEV_Z[k - 1])
            parts.append(Part(f'{name} summing lever {k}', 'uframe', 'cut', T(laid(lv, x0, yT + s * d0, x1, yT + s * d1)), COL['sector'], f'wlever_{name}_{k}', 'сталь',
                              note='коромысло, лист 1,5 мм: отверстие на одном пальце, пазы под два других', mov='wtree'))
        # amplifier: second-class lever: it turns on the output's pin, the input's and the fulcrum's run in slots
        xF, xi, xo = amp['x_F'], amp['x_in'], amp['x_out']
        lv = laid(slot_lever([xi - xo, xF - xo], math.tan(math.radians(amp['theta_max'])), AMP_Z), xo, y_amp + s * yo, xF, y_amp + s * yF)
        parts.append(Part(f'{name} amplifier', 'uframe', 'cut', T(lv), COL['sector'], f'amp_{name}', 'сталь',
                          note=f'усилитель {amp["G"]:.2f}, лист 1,5 мм: отверстие на выходном пальце, пазы на входном и на пальце опоры', mov='wtree'))
        P2('input pin', tree_pin(xi, y_amp + s * yn[-1], AMP_Z[1] + 0.25, AMP_Z[0] - 0.05), AMP_Z[1], 'wtree', 'палец последнего ползуна узла, ступень 3 мм под усилителем')
        yo_ = y_amp + s * yo
        if name == 'lift':
            P2('amplifier pin', tree_pin(xo, yo_, AMP_Z[1] + 0.47, AMP_Z[0] - 0.05), AMP_Z[1], 'wtree', 'палец выходного ползуна, ступень 3 мм под усилителем')
        else:                                               # in the plate on the tape's carriage
            P2('amplifier pin', zcyl(xo, yo_, Z_B0 + 8.05, AMP_Z[1] + 0.47, 1.0, 16) + zcyl(xo, yo_, Z_B0 + 10.0, AMP_Z[0] - 0.05, 1.5, 16), AMP_Z[1], 'tape',
               'палец в плите каретки ленты, ступень 3 мм под усилителем')
        parts.append(Part(f'{name} amplifier clip', 'uframe', 'buy', T(tree_clip(xo, yo_, AMP_Z[1])), COL['steel'], 'eclip1_5', 'сталь',
                          'стопорное кольцо DIN 6799 над усилителем (ред. 0.26)', mov='wtree' if name == 'lift' else 'tape'))
        parts += carried_bails(name, f, T)          # rev. 0.26: the fulcrum slide on its rods, the offset lever, the bail's rods
        # drive bail: on the far side of the pins from the direction of motion... it pushes the raised pins along
        g = drive_bc_geom(name)
        yb0, yp, zp, L, ytip, xc, xa = g['yb0'], g['yp'], g['zp'], g['L'], g['ytip'], g['xc'], g['xa']
        lift_in = S_STROKE * f                              # rise of the cam rod's pin
        ylo, yhi = min(yb0, yb0 + s * 4), max(yb0, yb0 + s * 4)
        bar = box(x0g - 2, x1g + 2, ylo, yhi, *DB_Z)
        # rev. 0.9b: the bail's arm ends beside the bellcrank's output arm; its pin runs in the arm's slot
        if xc < 0:
            bar = bar + box(xa + 2.2, x0g, ylo, yhi, *DB_Z)
        if s > 0:
            bar = bar + cyl((xa - 3.0, yp, zp + L), (xa + 2.2, yp, zp + L), 1.2, 12)
        og = offset_geom(name)                              # rev. 0.26: its rods' bosses; lift: the arm to the offset lever
        if name == 'lift':
            bar = bar + box(og['xb'] - 2, og['xb'] + 2, og['yb'] - 2.0, yhi, *DB_Z) + zcyl(og['xb'], og['yb'], OFFSET[name]['z'][0] - 0.2, DB_Z[0] + 0.5, 1.0, 16)
        for x in BAIL_ROD[name]['x']:
            bar = bar - cyl((x, ylo - 1, BAIL_ROD[name]['z']), (x, yhi + 1, BAIL_ROD[name]['z']), 1.0, 16)
        bar = bar.translate((0, s * S_STROKE * f, 0))
        parts.append(Part(f'{name} drive bail', 'uframe', 'cut', T(bar), COL['steel'],
                          'bail_plate', 'сталь', 'ведущая планка 3 мм, ход 12 мм', mov='wtree'))
        # rev. 0.9b: bellcrank with two radial slots; the pins sit on the parts that move straight (the cam rod's finger
        # and the bail or its link), so the bail travels exactly as far as the rod: L tan(phi) both sides
        ang = math.degrees(math.atan2(lift_in, L)) * (-1 if s > 0 else 1)
        rmax = math.hypot(L, S_STROKE) + 2.0                # the pins slide out to L / cos(phi_max)
        sy = -1 if s > 0 else 1
        r0 = L - 2.5
        yi0, yi1 = sorted((yp, yp + sy * (rmax + 1.5)))
        sl0, sl1 = sorted((yp + sy * r0, yp + sy * rmax))
        bc = box(xc - 2, xc + 2, yi0, yi1, zp - 2.5, zp + 2.5) - box(xc - 3, xc + 3, sl0, sl1, zp - 1.2, zp + 1.2)
        bc = bc + (box(xa - 2, xa + 2, yp - 2.5, yp + 2.5, zp, zp + rmax + 1.5) - box(xa - 3, xa + 3, yp - 1.2, yp + 1.2, zp + r0, zp + rmax))
        bc = bc + cyl((min(xc, xa) - 2.5, yp, zp), (max(xc, xa) + 2.5, yp, zp), 2.5, 16) - cyl((min(xc, xa) - 3, yp, zp), (max(xc, xa) + 3, yp, zp), 1.05, 12)
        parts.append(Part(f'{name} drive bellcrank', 'uframe', 'print', T(rotx(bc, ang, yp, zp)), COL['pin'], f'bellcrank_{name}', 'PETG',
                          note='качалка с двумя радиальными пазами от толкателя кулачка к ведущей планке', mov='wtree'))
        # rev. 0.16b (check of what holds each part): the bellcrank had its bore but no axle, and lay 0.5 mm over the
        # base: a post on the base on its -X side (on the +X side the cam rod's slot leaves no plate under it) and a
        # 2 mm pin pressed into the post, the bellcrank on its free end held by an E-clip
        xl, xr = min(xc, xa) - 2.5, max(xc, xa) + 2.5
        post_ = box(xl - 4.5, xl - 0.5, yp - 3.0, yp + 3.0, Z_B0, zp + 3.0)
        # rev. 0.16d: the post (4 x 6, its axle 3 mm over the plate) had no room for a screw: from below the screw met the
        # axle's hole, beside it the post sits half over the cam rod's slot (lift). A foot 3 mm thick on whole plate, where
        # nothing moves over it: rotate -- toward -Y (the bellcrank is on +X, bit slider r8's lane on -X), two M2 from
        # above into the plate's thread (fasteners.MANUAL); lift -- along +Y on the strip of plate beside the cam rod's slot
        # and on to where the plate is whole
        if name == 'rotate':
            post_ = post_ + box(xl - 4.5, xl - 0.5, yp - 12.0, yp - 3.0, Z_B0, Z_B0 + 3.0)
        else:
            post_ = post_ + box(xl - 6.5, xl - 2.5, yp + 3.0, yp + 15.0, Z_B0, Z_B0 + 3.0) + box(xl - 6.5, xl - 4.5, yp - 3.0, yp + 3.0, Z_B0, Z_B0 + 3.0)
        post_ = post_ - cyl((xl - 5.5, yp, zp), (xl + 0.5, yp, zp), 1.05, 12)
        parts.append(Part(f'{name} drive bellcrank post', 'uframe', 'print', T(post_), (110, 112, 120), 'bellcrank_post', 'PETG',
                          note='стойка оси качалки на плите рамы U с лапкой 3 мм, винты М2 сверху в резьбу плиты (ред. 0.16d)', mov='uframe'))
        parts.append(Part(f'{name} drive bellcrank axle', 'uframe', 'buy', T(cyl((xl - 4.5, yp, zp), (xr + 1.0, yp, zp), 1.0, 12)),
                          COL['steel'], 'pin2x16', 'сталь', 'ось качалки, штифт 2×16,5 с натягом в стойке, качалка — на стопорном кольце (ред. 0.16b)', mov='uframe'))
        parts.append(Part(f'{name} drive bellcrank clip', 'uframe', 'buy', T(cyl((xr + 0.1, yp, zp), (xr + 0.5, yp, zp), 1.9, 16) - cyl((xr - 1, yp, zp), (xr + 2, yp, zp), 0.75, 12)),
                          COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 на оси качалки (ред. 0.26: было названо, но не построено)', mov='uframe'))
        if s < 0:
            # rev. 0.9c: the link runs at x < xa - 6, outside the lane of the cam rod's long pin (x 128..144)
            # rev. 0.18g: 1.1 mm thick (was 1.8): latch pin r8, in for columns 9..11, stood 0.5 mm in it (no scenario looked at
            # two parts of one motion group)
            link = box(xa - 7.3, xa - 6.2, yp - 3.0, yb0 + s * 2.0, zp + L - 0.3, zp + L + 2.7) + \
                cyl((xa - 7.3, yp, zp + L), (xa + 2.2, yp, zp + L), 1.2, 12)
            # rev. 0.26: a tab bent off its lower edge under the offset lever, with the lever's pin
            link = link + box(og['xb'] - 1.6, xa - 6.2, og['yb'] - 1.6, og['yb'] + 1.6, Z_B0 + 10.3, Z_B0 + 11.2) + \
                box(xa - 7.3, xa - 6.2, og['yb'] - 1.6, og['yb'] + 1.6, Z_B0 + 10.3, zp + L) + zcyl(og['xb'], og['yb'], Z_B0 + 10.5, OFFSET[name]['z'][1] + 0.25, 1.0, 16)
            parts.append(Part(f'{name} drive link', 'uframe', 'cut', T(link.translate((0, -S_STROKE * f, 0))), COL['steel'], 'strip3x1', 'сталь',
                              'тяга от качалки к ведущей планке, палец в пазу качалки', mov='wtree'))
        if name == 'lift':
            # output slider at x_out moving along +Y, the 1:1 bellcrank (axis along X) and the push rod to the fork yoke
            os_ = box(xo - 2, xo + 2, y_amp - 4, y_amp + 8, *SL_Z).translate((0, yo, 0))
            parts.append(Part('lift output slider', 'uframe', 'buy', T(os_), COL['steel'], 'strip4x3x12', 'сталь', mov='wtree'))
            # rev. 0.9b: equal arms h = 22 (pin of the output slider) and 22 (pin of the push rod), both pins on the parts
            # that move straight, slots in the arms: the push rod rises exactly as far as the slider moves
            hb = LIFT_BC_H
            yb_p, zb_p = P.AXIS_Y + hb, SL_PIN_Z - hb
            angb = -math.degrees(math.atan2(yo, hb))
            xb0, xb1 = xo + 2.2, xo + 5.0
            # rev. 0.9c: the pins slide out along the arms to hypot(h, yo) (28.6 mm at row 7): slots to there plus 1 mm
            yo_max = tree_nodes('lift', [(P.NROWS - 1 >> i) & 1 for i in range(len(t['bits']))], 1.0)[3]
            rb = math.hypot(hb, yo_max) + 1.0
            bcl = box(xb0, xb1, yb_p - 2.5, yb_p + 2.5, zb_p, zb_p + rb + 2.0) - box(xb0 - 1, xb1 + 1, yb_p - 1.2, yb_p + 1.2, zb_p + hb - 2.0, zb_p + rb)
            bcl = bcl + box(xb0, xb1, yb_p - rb - 2.0, yb_p, zb_p - 2.5, zb_p + 2.5) - box(xb0 - 1, xb1 + 1, yb_p - rb, yb_p - hb + 2.0, zb_p - 1.2, zb_p + 1.2)
            bcl = bcl + cyl((xo - 3, yb_p, zb_p), (xb1, yb_p, zb_p), 2.5, 16) - cyl((xo - 4, yb_p, zb_p), (xb1 + 1, yb_p, zb_p), 1.05, 12)
            parts.append(Part('lift bellcrank', 'uframe', 'print', T(rotx(bcl, angb, yb_p, zb_p)), COL['pin'], 'bellcrank_lift_out', 'PETG',
                              note='угловая качалка 1:1 с пазами от выходного ползуна к толкателю вилки', mov='wtree'))
            spin = cyl((xo - 1.0, yb_p, SL_PIN_Z), (xb1 + 0.5, yb_p, SL_PIN_Z), 1.2, 12).translate((0, yo, 0))
            parts.append(Part('lift output pin', 'uframe', 'buy', T(spin), COL['steel'], 'pin2x8', 'сталь', 'палец выходного ползуна', mov='wtree'))
            zf = FORK_Z + 2.0
            xp_f = LK.FORK['x_piv'] + LK.FORK['D']
            # rev. 0.16d: the pin in the bellcrank's slot is a pin of its own too (it was one piece with the rod, so the rod could
            # not go through a closed bush, and the bush was a slot closed by a cap the plan could not screw): the rod goes
            # down through the bush, then the pin is pressed in across it through the bellcrank's slot
            push = zcyl(xo, P.AXIS_Y, zb_p - 2.5, FORK_Z - 2.5, 2.0, 16)
            # rev. 0.21: slots in the clevis's cheeks, the pin in the fork's tongue (it was the other way round)
            sx0, sx1 = CLEVIS_SLOT
            push = push + box(sx0 - 2.0, sx1 + 2.0, P.AXIS_Y + 3.2, P.AXIS_Y + 5.2, FORK_Z - 4.0, zf + 3.2) + \
                box(sx0 - 2.0, sx1 + 2.0, P.AXIS_Y - 5.2, P.AXIS_Y - 3.2, FORK_Z - 4.0, zf + 3.2) + \
                box(xo - 2, xo + 2, P.AXIS_Y - 5.2, P.AXIS_Y + 5.2, FORK_Z - 4.0, FORK_Z - 2.5)
            push = push - box(sx0, sx1, P.AXIS_Y - 6.0, P.AXIS_Y + 6.0, zf - 1.25, zf + 1.25)
            # rev. 0.16b (order of assembly): the clevis pin is a pin of its own (it was one piece with the push rod, and the
            # clevis could not be put over the fork's tongue): it goes in through the hole in the fork's arm (fork_mesh),
            # the clevis's cheeks and the tongue's slot
            push = push - cyl((xo - 2.5, P.AXIS_Y, zb_p), (xo + 2.5, P.AXIS_Y, zb_p), 1.2, 12)
            parts.append(Part('lift push rod', 'uframe', 'buy', T(push.translate((0, 0, yo))), COL['steel'], 'rod4x40', 'сталь',
                              'толкатель вилки с вилкой-серьгой', mov='wtree'))
            parts.append(Part('lift push rod pin', 'uframe', 'buy', T(fork_pose(cyl((xp_f, P.AXIS_Y - 5.2, zf), (xp_f, P.AXIS_Y + 5.2, zf), 1.2, 32), st)),
                              COL['steel'], 'pin2_4x10', 'сталь',
                              'палец вилки 2,4×10,4 с натягом в языке вилки, концы ходят в пазах щёчек серьги толкателя; вставляется через отверстие в боковине и плече вилки (ред. 0.16b, 0.21)', mov='lift'))
            parts.append(Part('lift push rod cross pin', 'uframe', 'buy',
                              T(cyl((xo - 2.0, P.AXIS_Y, zb_p), (xb1 + 0.5, P.AXIS_Y, zb_p), 1.2, 12).translate((0, 0, yo))),
                              COL['steel'], 'pin2_4x8', 'сталь',
                              'палец толкателя в пазу угловой качалки 2,4×7,5, с натягом в толкателе; вставляется через паз качалки после того, '
                              'как толкатель прошёл втулку (ред. 0.16d)', mov='wtree'))
            hang = box(xo - 7, xo - 3, yb_p - 4, yb_p + 4, zb_p - 4, P.UF_Z) - cyl((xo - 8, yb_p, zb_p), (xo - 2, yb_p, zb_p), 1.05, 12)
            # rev. 0.16d: a flange under the plate along +Y (the lug hangs from a strip of plate 7 mm wide between the
            # selector rods' slot and the output slot; over it the output guide stands, toward -Y the guide's own screw):
            # screws from below through the flange into the plate's thread, clear of the rail MGN12 under it
            hang = hang + box(xo - 10, xo - 3, yb_p + 4, yb_p + 11, P.UF_Z - 3.0, P.UF_Z)
            parts.append(Part('lift bellcrank bracket', 'uframe', 'print', T(hang), (110, 112, 120), 'bellcrank_bracket', 'PETG',
                              note='кронштейн оси угловой качалки под плитой рамы U, полка под плитой, винты М3 снизу в резьбу плиты (ред. 0.16d)', mov='uframe'))
            # rev. 0.16b (check of what holds each part): the bellcrank's axle was not built (both bores were there): a
            # 2 mm pin through the bracket and the bellcrank
            parts.append(Part('lift bellcrank axle', 'uframe', 'buy', T(cyl((xo - 7.5, yb_p, zb_p), (xb1 + 0.5, yb_p, zb_p), 1.0, 12)),
                              COL['steel'], 'pin2x13', 'сталь', 'ось угловой качалки подъёма, штифт 2×13 (ред. 0.16b)', mov='uframe'))
            # rev. 0.16b: the output slider ran over the base's open slot with nothing under or beside it, and the push
            # rod stood free in that slot: a guide on the base -- a channel for the slider (floor and the wall away
            # from the bellcrank; the pin's side stays open) and a bush for the push rod; two M3 into the base
            ax_y = P.AXIS_Y
            gd = box(xo - 6, xo - 2.1, -42.0, -9.6, Z_B0, SL_Z[1] - 0.5) + \
                box(xo - 2.8, xo + 2.0, -42.0, -15.2, SL_Z[0] - 2.1, SL_Z[0] - 0.1) + \
                box(xo - 6, xo + 2.0, -15.0, -9.6, Z_B0, SL_Z[0] - 0.1)
            # (0.16b: the push rod had its pin below and its clevis above, so the bush was a slot open to the front with a cap;
            # rev. 0.16d: the pin is a part of its own, the bush is a closed hole and the cap is gone)
            # rev. 0.17a: no wall on the bellcrank's side (x > xo + 2.1): the bellcrank's arm swept through it at rows 6..7
            # (an overlap since 0.16b); the hole is open there by 0.9 mm, the 4 mm rod stays in it
            gd = gd + (box(xo - 7, xo + 2.1, ax_y - 4, ax_y + 4, Z_B0, Z_B0 + 6) - zcyl(xo, ax_y, Z_B0 - 1, Z_B0 + 7, 2.15, 16)) + \
                box(xo - 7, xo - 4, ax_y - 4, -40.0, Z_B0, Z_B0 + 3)
            parts.append(Part('lift output guide', 'uframe', 'print', T(gd), (110, 112, 120), 'lift_out_guide', 'PETG',
                              note='направляющая выходного ползуна и втулка толкателя вилки на плите рамы U (ред. 0.16b); втулка — глухое отверстие, крышки нет (ред. 0.16d)', mov='uframe'))
    return parts



def whiffletree(x0, x1, y0, y1, nbits, out_x, out_y, name):
    """Schematic whiffletree: input latches (one per bit), summing levers in a ladder, output link."""
    zl, zh = WT_Z
    parts = []
    span = x1 - x0
    for i in range(nbits):
        y = y0 + 3 + i * (y1 - y0 - 6) / max(1, nbits - 1)
        parts.append(box(x0, x1 - 6, y - 1.2, y + 1.2, zl + 1, zl + 3.5))          # bit link
    for i in range(nbits - 1):
        xm = x0 + 10 + i * (span - 30) / max(1, nbits - 2)
        parts.append(box(xm - 1.2, xm + 1.2, y0 + 2, y1 - 2, zl + 4, zl + 6.5))     # summing lever
    parts.append(box(min(out_x, x0), max(out_x, x0) + 2, out_y - 1.2, out_y + 1.2, zl + 4, zl + 6.5))  # output link
    return union(parts)


def uframe(st):
    parts = []; dx = -st.slide()
    T = lambda m: m.translate((dx, 0, 0))
    base = box(-130, 140, -165, 23, P.UF_Z, Z_B0)
    base = base + box(-160, -130, -16, 20, P.UF_Z, Z_B0) + box(140, 166, -10, 20, P.UF_Z, Z_B0)    # pads over the cam rods
    base = base - zcyl(0, P.AXIS_Y, P.UF_Z - 1, Z_B0 + 1, 11.05, 32)
    # slots for the fixed selector and cam rods (the base slides up to 9 mm toward -X)
    slots = []
    for name, t in TREE.items():                                   # latch pins and the rod fingers under them
        fy = finger_y(name)
        slots += [box(x - 2.2 + FINGER_X[0] + 2.0, x + 2.2 + P.SLIDE_MAX, fy[0] - 0.5, fy[1] + 0.5, P.UF_Z - 1, Z_B0 + 1)
                  for x in t['sel']['tree']['b']]
    xo_l = SEL['lift']['amp']['x_out']                              # lift output bellcrank and push rod pass the base
    slots.append(box(xo_l - 3, xo_l + 6, P.AXIS_Y - 12, TREE['lift']['y_amp'] + 21, P.UF_Z - 1, Z_B0 + 1))
    for kind, x in CAM_X.items():                                  # cam rod fingers reach the bellcranks and links
        yf = drive_bc_geom(kind)['ytip'] if kind in ('rotate', 'lift') else CAM_FINGER_Y[kind]
        x_hi = x + 5.2 + P.SLIDE_MAX if kind in ('rotate', 'lift') else x + P.SLIDE_MAX + 2.2   # rev. 0.9c: the riser lane
        slots.append(box(x + CAM_FINGER_X[kind][0] - 0.2, x_hi, min(CAM_Y, yf) - 2.2, max(CAM_Y, yf) + 2.2, P.UF_Z - 1, Z_B0 + 1))
    base = base - union(slots)
    # rev. 0.16b: the cam rods' slots cut two corners off the +X pad: islands in a plate cut out of sheet fall out --
    # only the plate itself is kept
    base = max(base.decompose(), key=lambda m: m.volume())
    arm = box(-12, 12, 23, 29, P.ARM_Z0, Z_B0) + box(-12, 12, 23, P.POST_Y[1], P.ARM_Z0, P.ARM_Z1)
    post = box(-8, 8, *P.POST_Y, P.ARM_Z1, P.HAMMER_PIVOT[1] + 7)
    post = post - cyl((-9, P.HAMMER_PIVOT[0], P.HAMMER_PIVOT[1]), (9, P.HAMMER_PIVOT[0], P.HAMMER_PIVOT[1]), 2.05, 16)
    post = post - box(-4.5, 4.5, P.POST_Y[0] - 1, P.POST_Y[1] + 1, P.HAMMER_PIVOT[1] - 8, P.HAMMER_PIVOT[1] + 8)
    parts.append(Part('U-frame base', 'uframe', 'cut', T(base), COL['uframe'], 'uframe_plate', 'Д16Т',
                      note='плита 326×188×6 мм из алюминиевого сплава, сверловка по шаблону', mov='uframe'))
    # rev. 0.16e (springs): a lug from the post round the cocking rod at z 170: the rod's guide and the seat of its return
    # spring (compression, down onto a clip on the rod); the slot is open to +X: the rod comes in that way (a closed eye
    # held it captive between its clip and its cross pin)
    yr_ = P.HAMMER_PIVOT[0] + HAM_RC
    post = post + (box(4.0, 16.0, 76.0, yr_ + 6.0, HROD_LUG_Z, HROD_LUG_Z + 3.0) - box(11.8, 17.0, yr_ - 1.7, yr_ + 1.7, HROD_LUG_Z - 1, HROD_LUG_Z + 4))
    # rev. 0.26: the slot stayed open and the rod could leave it: a keeper on top of the lug, its tongue in the slot, two M2 beside it
    kp = box(13.75, 16.0, yr_ - 1.6, yr_ + 1.6, HROD_LUG_Z, HROD_LUG_Z + 3.0) + box(13.75, 16.0, yr_ - 6.0, yr_ + 6.0, HROD_LUG_Z + 3.0, HROD_LUG_Z + 5.0) + \
        box(10.6, 14.0, yr_ + 2.0, yr_ + 6.0, HROD_LUG_Z + 3.0, HROD_LUG_Z + 5.0) + box(10.6, 14.0, yr_ - 6.0, yr_ - 2.0, HROD_LUG_Z + 3.0, HROD_LUG_Z + 5.0)
    parts.append(Part('hammer rod keeper', 'uframe', 'print', T(kp), (110, 112, 120), 'hammer_rod_keeper', 'PETG',
                      note='замок прорези ушка: шип закрывает её сбоку, сверху пластинка на двух винтах М2 (ред. 0.26)', mov='uframe'))
    parts.append(Part('U-frame arm and hammer post', 'uframe', 'print', T(arm + post), COL['uframe'], 'uframe_arm', 'PETG',
                      mov='uframe'))
    for yr in P.RAIL_Y:
        for sx in (-60, 60):
            # rev. 0.16d: an MGN12H is 45.4 mm long (it was drawn 27, an MGN12C's body)
            parts.append(Part(f'MGN12H block {yr:.0f} {sx:+d}', 'uframe', 'buy',
                              T(box(sx - 22.7, sx + 22.7, yr - 13.5, yr + 13.5, P.RAIL_Z + 3, P.UF_Z)), COL['buy'],
                              'MGN12H', 'сталь', 'каретка MGN12H', mov='uframe'))
    tower = zcyl(0, P.AXIS_Y, 76, P.UF_Z, 16, 48) - zcyl(0, P.AXIS_Y, 75, P.UF_Z + 1, 11.05, 32)
    tower = tower + zcyl(0, P.AXIS_Y, 76, 79, 16, 48) - zcyl(0, P.AXIS_Y, 75, 80, 4.5, 24)
    parts.append(Part('shaft tower', 'uframe', 'print', T(tower), COL['uframe'], 'tower', 'PETG', mov='uframe'))
    for z in (80.0, P.UF_Z - 1):
        parts.append(Part(f'bearing 608 z{z:.0f}', 'uframe', 'buy', T(zcyl(0, P.AXIS_Y, z, z + 7, 11, 32) - zcyl(0, P.AXIS_Y, z - 1, z + 8, 4.02, 24)),
                          COL['buy'], '608', 'сталь', 'подшипник 608 (8×22×7)', mov='uframe'))
    # rotate output: tape slider on a short MGN7 rail along Y, tangent to the pulley
    # rev. 0.16d: the carriage was drawn 10 x 22 mm (an MGN7 is 17 wide) and the clamp and tensioner stood on nothing.
    # Now an MGN7C as it is (17 x 22.5, 8 high over the rail's foot, M2 x 2.5 at 12 x 8) beside the tape's plane (its
    # rail 5.5 mm further to +X), and a printed plate on its top: it takes the tape on a tab at the tape's plane, the
    # amplifier's output pin in a bore (the pin no longer goes into the carriage), and is held by two countersunk M2
    # in the carriage's holes on the -X side (the +X ones are under the drive bail's way)
    xr = SLIDER_X + 10.5                       # the rail's (and carriage's) centre line
    parts.append(Part('tape rail MGN7', 'uframe', 'buy', T(box(xr - 3.5, xr + 3.5, -52, 23, Z_B0, Z_B0 + 5)), COL['buy'],
                      'MGN7_75', 'сталь', 'линейная направляющая MGN7, 75 мм', mov='uframe'))
    ty = tape_y(st)
    sl = box(xr - 8.5, xr + 8.5, ty - 11.25, ty + 11.25, Z_B0 + 1.5, Z_B0 + 8)
    parts.append(Part('tape slider MGN7C', 'uframe', 'buy', T(sl), COL['buy'], 'MGN7C', 'сталь', 'каретка MGN7C (ред. 0.16d: была MGN7H)', mov='tape'))
    clamp = box(SLIDER_X, SLIDER_X + 1.8, ty - 8, ty + 8, Z_B0 + 1.5, Z_B0 + 8) + \
        box(SLIDER_X, xr + 3.5, ty - 6.5, ty + 11.25, Z_B0 + 8, Z_B0 + 10)
    xt_ = SLIDER_X + 2 * RET_IDLER_R
    # rev. 0.16e: the lug of the tensioner's spring: the plate reaches over the carriage's top and down its front
    clamp = clamp + box(xt_ - 2.0, xt_ + 2.0, ty - 12.4, ty - 6.0, Z_B0 + 8.05, Z_B0 + 9.95) + box(xt_ - 1.9, xt_ + 1.9, ty - 12.3, ty - 11.35, Z_B0 + 6.0, Z_B0 + 9.9)
    clamp = clamp + HK.eye_lug((xt_, ty - 13.8, Z_B0 + 8.2), (xt_, ty - 11.95, Z_B0 + 8.2), (1, 0, 0), 1.6, 0.6, 3.4, r=1.7)       # rev. 0.24: its eye
    parts.append(Part('tape clamp', 'uframe', 'print', T(clamp), COL['pin'], 'tape_clamp', 'PETG',
                      note='плита на каретке ленты: лента на лапке, палец усилителя во втулке, два винта М2 с потайной головкой в отверстия каретки (ред. 0.16d)',
                      mov='tape'))
    # rev. 0.14 (physics checks, node B): a closed tape loop. The tape alone could only pull the pulley one way (the
    # shuttle's return relied on a spring); a second tape, wound the other way round the pulley in the band's upper
    # track, runs to an idler and back to the slider's front through a tensioner (spring 10 N), so the slider drives the
    # pulley both ways and the tapes stay taut. Both tapes 2.5 x 0.1 mm steel.
    tape = box(SLIDER_X - 0.1, SLIDER_X, P.AXIS_Y, ty - 8, *TAPE_Z1)
    parts.append(Part('rotate tape', 'uframe', 'buy', T(tape), (60, 60, 70), 'tape', 'сталь',
                      'стальная лента 2,5×0,1 мм (прямая ветвь)', mov='tape'))
    xi = SLIDER_X + RET_IDLER_R
    ret = box(SLIDER_X - 0.1, SLIDER_X, RET_IDLER_Y, P.AXIS_Y, *TAPE_Z2) + \
        geo.sector_xy(xi, RET_IDLER_Y, RET_IDLER_R, RET_IDLER_R + 0.1, 90.0, 270.0, *TAPE_Z2) + \
        box(xi + RET_IDLER_R, xi + RET_IDLER_R + 0.1, RET_IDLER_Y, ty - TENS_DY, *TAPE_Z2)
    parts.append(Part('rotate tape return', 'uframe', 'buy', T(ret), (60, 60, 70), 'tape', 'сталь',
                      'стальная лента 2,5×0,1 мм (обратная ветвь, ред. 0.14)', mov='tape'))
    parts.append(Part('rotate tape idler', 'uframe', 'buy', T(zcyl(xi, RET_IDLER_Y, TAPE_Z2[0] - 0.5, TAPE_Z2[1] + 0.5, RET_IDLER_R, 32) - zcyl(xi, RET_IDLER_Y, Z_B0, TAPE_Z2[1] + 2, 1.05, 16)),
                      COL['buy'], 'idler8x3', 'сталь', 'ролик обратной ветви ленты (ред. 0.14)', mov='uframe'))
    parts.append(Part('rotate tape idler post', 'uframe', 'buy', T(zcyl(xi, RET_IDLER_Y, Z_B0 - 5.5, TAPE_Z2[0] - 0.55, 1.5, 16) + zcyl(xi, RET_IDLER_Y, TAPE_Z2[0] - 0.6, TAPE_Z2[1] + 1.0, 1.0, 16)),
                      COL['steel'], 'pin3x15', 'сталь', 'ось ролика: запрессована в плиту рамы U, ступень под роликом (ред. 0.26: стояла на плите, а ролик — на её торце)', mov='uframe'))
    parts.append(Part('rotate tape idler clip', 'uframe', 'buy', T(zcyl(xi, RET_IDLER_Y, TAPE_Z2[1] + 0.55, TAPE_Z2[1] + 0.95, 1.9, 16) - zcyl(xi, RET_IDLER_Y, TAPE_Z2[1], TAPE_Z2[1] + 2, 0.75, 12)),
                      COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 над роликом (ред. 0.26)', mov='uframe'))
    # rev. 0.16d: the tensioner is the return tape's end fitting in front of the carriage, held by the tape and by its
    # spring (10 N) hooked over the carriage's front to the plate (it was a block touching the carriage, held by nothing)
    xt_ = xi + RET_IDLER_R
    tens = box(xt_ - 5.0, xt_ + 5.0, ty - TENS_DY, ty - TENS_DY + 1.5, Z_B0 + 5.5, TAPE_Z2[1]) + \
        box(xt_ - 1.0, xt_ + 1.0, ty - TENS_DY + 0.5, ty - TENS_DY + 1.5, TAPE_Z2[1], Z_B0 + 9.8)
    tens = tens + HK.eye_lug((xt_, ty - TENS_DY + 3.0, Z_B0 + 8.2), (xt_, ty - TENS_DY + 0.8, Z_B0 + 8.2), (1, 0, 0), 1.6, 0.6, 3.4, r=1.7)
    parts.append(Part('rotate tape tensioner', 'uframe', 'print', T(tens), COL['pin'], 'tape_tensioner', 'PETG',
                      note=f'натяжитель обратной ветви: наконечник ленты, пружина растяжения {P.TAPE_PRELOAD_N:.0f} Н к плите на каретке (ред. 0.16d)', mov='tape'))
    parts.append(HK.hooked('rotate tape tensioner spring', 'uframe', T_pt(T, HK.turn_at((xt_, ty - TENS_DY + 3.0, Z_B0 + 8.2), (0, 1, 0), 1.6, 0.6, 3.4)),
                           T_pt(T, HK.turn_at((xt_, ty - 13.8, Z_B0 + 8.2), (0, -1, 0), 1.6, 0.6, 3.4)), 3.4, 0.6,
                           (HK.eye(1.6, (1, 0, 0), 0.6, 3.4, 1.7), HK.eye(1.6, (1, 0, 0), 0.6, 3.4, 1.7)), 'spring_e_3x0_6',
                           f'пружина растяжения 3,4×0,6 мм: петли в ушках натяжителя и плиты перед кареткой, {P.TAPE_PRELOAD_N:.0f} Н', 'tape'))
    # rev. 0.8: the selection unit worked out (whiffletrees with latches, bails, amplifiers, output links)
    parts += selection_unit(st, T)
    # detent: notched wheel on the shaft, pawl from +X
    # rev. 0.9b: the cam lifts the detent link 6 mm; its tongue slides down a 2:1 incline on the pawl's end, so the pawl
    # (a rigid slider, with the row-detent link screwed to it) goes in 3 mm exactly; a spring returns it
    eng = st.detent
    zd0, zd1 = P.Z_DETENT
    zl = (zd1 + 4.0, zd1 + 7.0)
    inc = lambda z: DET_INC_X + (z - zd0) * 3.0 / DET_RISE   # the incline: x of the face at height z (rev. 0.9c: 1:1)
    yA = P.AXIS_Y
    xw = DET_TIP + DET_WEDGE[0]
    pts = [(xw - 0.01, zd0), (inc(zd0), zd0), (inc(zl[0] - 0.5), zl[0] - 0.5), (xw - 0.01, zl[0] - 0.5)]
    pawl = CrossSection([geo._ccw(pts)]).extrude(5.0).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yA - 2.5], [0, 1, 0, 0]], float))
    # rev. 0.9c: the pawl's nose is a wedge that fits the wheel's V notches (tip 0.15 mm off the rim at rest)
    pawl = pawl + CrossSection([geo._ccw([(DET_TIP, yA), (xw, yA - DET_WEDGE[1]), (xw, yA + DET_WEDGE[1])])]).extrude(zl[0] - 0.5 - zd0).translate((0, 0, zd0))
    # rev. 0.16i: the slider's foot has ledges 1.5 mm high on both sides: the gibs of its guide lie over them (the
    # spring pulled the pawl against the link's tongue, whose 1:1 incline lifted it off the base: it stayed down by
    # friction only, and nothing but the tongue set its rest -- now the guide's back bar is the rest stop)
    pawl = pawl + box(78, 84, yA - 4.0, yA + 4.0, Z_B0, zd0 + 0.01) + box(78, 84, yA - 6, yA + 6, Z_B0, Z_B0 + 1.5)
    pawl = pawl + HK.eye_lug((85.3, yA, Z_B0 + 4.0), (83.0, yA, Z_B0 + 4.0), (0, 1, 0), 1.6, 0.3, 3.0, r=1.35)      # rev. 0.24: the spring's eye
    parts.append(Part('detent pawl', 'uframe', 'print', T(pawl.translate((-3.0 * eng, 0, 0))), COL['pin'], 'detent_pawl', 'PETG',
                      note='клин из стали 3 мм в печатном ползуне; наклон 2:1 под язык тяги', mov='detent'))
    gd = box(73.0, 84.0, yA - 9.0, yA - 4.2, Z_B0 + 1.6, Z_B0 + 3.0) + box(73.0, 84.0, yA - 9.0, yA - 6.2, Z_B0, Z_B0 + 1.6) + \
        box(73.0, 84.0, yA + 4.2, yA + 9.0, Z_B0 + 1.6, Z_B0 + 3.0) + box(73.0, 84.0, yA + 6.2, yA + 9.0, Z_B0, Z_B0 + 1.6) + \
        box(84.0, 86.5, yA - 9.0, yA + 9.0, Z_B0, Z_B0 + 2.3)
    parts.append(Part('detent pawl guide', 'uframe', 'print', T(gd), (110, 112, 120), 'detent_guide', 'PETG',
                      note='направляющая ползуна фиксатора на основании П-рамы: две планки над его закраинами и задняя '
                      'перемычка — упор покоя (ред. 0.16i)', mov='uframe'))
    # rev. 0.16e (springs): the return spring -- an extension spring from the slider's back face to a post in the U-frame's base
    parts.append(Part('detent pawl peg', 'uframe', 'buy', T(zcyl(96.0, yA, Z_B0 - 6.0, Z_B0 + 8.0, 1.5, 16) - (zcyl(96.0, yA, Z_B0 + 3.6, Z_B0 + 4.4, 2.0, 16) - zcyl(96.0, yA, Z_B0 + 3.0, Z_B0 + 5.0, 1.15, 16))), COL['steel'], 'pin3x14',
                      'сталь', 'штырь пружины фиксатора, запрессован в основание П-рамы (ред. 0.16e)', mov='uframe'))
    parts.append(HK.hooked('detent pawl spring', 'uframe', T_pt(T, HK.turn_at((85.3 - 3.0 * eng, yA, Z_B0 + 4.0), (1, 0, 0), 1.6, 0.3, 3.0)),
                           T_pt(T, HK.round_pin((96.0, yA, Z_B0 + 4.0), (-1, 0, 0), 1.15, 0.3)), 3.0, 0.3,
                           (HK.eye(1.6, (0, 1, 0), 0.3, 3.0, 1.35), HK.pin(1.15, (0, 1, 0), 0.3, 3.0)), 'spring_e_3x0_4',
                           'пружина растяжения 3×0,3 мм: петля в ушке ползуна фиксатора, петля в канавке штыря на основании, 0,6 Н',
                           'uframe', a='detent pawl', b='detent pawl peg', st=st))
    xtr = inc(zl[1]) + 3.0
    tpts = [(inc(zd0 + 0.5), zd0 + 0.5), (xtr, zd0 + 0.5), (xtr, zl[1]), (inc(zl[1]), zl[1])]
    tongue = CrossSection([geo._ccw(tpts)]).extrude(5.0).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yA - 2.5], [0, 1, 0, 0]], float))
    xt = inc(zl[1]) + 1.0          # rev. 0.9c: over the tongue's top (the 1:1 incline moved it out)
    # rev. 0.9c: the post bridges over the ribbon link (y -2.6..-0.1, up to 137.5 when lifted) at z 138..141
    zb_ = (138.0, 141.0)
    link = tongue + box(xt - 2, xt + 2, yA - 2.5, -4.0, *zl) + box(xt - 2, xt + 2, -6.0, -4.0, zl[0], zb_[1]) + \
        box(xt - 2, xt + 2, -6.0, 2.0, *zb_) + box(xt - 2, xt + 2, 0.2, 2.0, zl[0], zb_[1]) + \
        box(xt - 2, xt + 2, 0.2, CAM_Y + 3, *zl) + box(xt - 2, CAM_X['detent'] + 4 + P.SLIDE_MAX, CAM_Y - 3, CAM_Y + 3, *zl)
    parts.append(Part('detent link', 'uframe', 'print', T(link.translate((0, 0, DET_RISE * eng))), COL['pin'], 'detent_link', 'PETG',
                      note='тяга фиксаторов: кулачок поднимает её на 3 мм', mov='detent'))
    # rev. 0.16i: the link stood on its cam rod and the pawl's incline and nothing held it in X or Y (the incline's
    # push on the pawl had no reaction): a channel on the U-frame's base round its tongue -- a back wall behind the
    # tongue's back face (it takes the wedge's push) and two cheeks at its sides; they end under the link's cross bar
    lg = box(xtr + 0.2, xtr + 3.2, yA - 5.0, yA + 5.0, Z_B0, zl[0] - 0.5) + \
        box(95.0, xtr + 0.2, yA - 5.0, yA - 2.7, Z_B0, zl[0] - 0.5) + box(95.0, xtr + 0.2, yA + 2.7, yA + 5.0, Z_B0, zl[0] - 0.5)
    parts.append(Part('detent link guide', 'uframe', 'print', T(lg), (110, 112, 120), 'detent_link_guide', 'PETG',
                      note='направляющая языка тяги фиксаторов на основании П-рамы: стенка за языком и две щеки (ред. 0.16i)', mov='uframe'))
    # hammer trip link to the post
    # rev. 0.8: hammer cocking; rev. 0.14: the lever winds the spring against the sear and throws the hammer free
    zc_ = CAM_LIFT['hammer'] * st.cock
    yp_, zp_ = P.HAMMER_PIVOT
    hl = box(10, CAM_X['hammer'] + 4 + P.SLIDE_MAX, 13, 22, P.Z_DETENT[1] + 0.5, P.Z_DETENT[1] + 3.5) + \
        box(10, 14, 13, yp_ + HAM_RC + 2, P.Z_DETENT[1] + 0.5, P.Z_DETENT[1] + 3.5)
    parts.append(Part('hammer trip link', 'uframe', 'print', T(hl.translate((0, 0, zc_))), COL['hammer'], 'hammer_link', 'PETG',
                      note='тяга взвода от кулачка молотка', mov='cock'))
    rc = HAM_RC
    # rev. 0.9c: the rod carries a pin (on the part that moves straight) in a radial slot of the lever: exact rc tan(phi)
    rod = box(12.0, 13.5, yp_ + rc - 1.5, yp_ + rc + 1.5, P.Z_DETENT[1] + 3.5, zp_ + 1.5) + cyl((8.0, yp_ + rc, zp_), (13.5, yp_ + rc, zp_), 1.2, 12)
    rod = rod + box(11.3, 14.2, yp_ + rc - 2.2, yp_ + rc + 2.2, HROD_LUG_Z - 13.0, HROD_LUG_Z - 12.0)    # rev. 0.16e: the spring's clip
    parts.append(Part('hammer cocking rod', 'uframe', 'buy', T(rod.translate((0, 0, zc_))), COL['steel'], 'rod3x80', 'сталь',
                      'толкатель взвода; пружина возврата на нём (ред. 0.16e)', mov='cock'))
    parts.append(spring('hammer rod return spring', 'uframe', T_pt(T, (12.75, yp_ + rc, HROD_LUG_Z - 12.0 + zc_)), T_pt(T, (12.75, yp_ + rc, HROD_LUG_Z)),
                        2.4, 'spring_c_4_8x12', 'пружина сжатия 4,8×0,5 мм, 12 мм, от ушка стойки вниз на зажим толкателя взвода, 3 Н (ред. 0.16e)',
                        'cock', a='hammer cocking rod', b='U-frame arm and hammer post', st=st, wire=0.5))
    r_sl = math.hypot(rc, CAM_LIFT['hammer']) + 1.5
    lev = box(8.6, 11.9, yp_, yp_ + rc - 3.0, zp_ - 1.5, zp_ + 1.5) + box(8.6, 11.9, yp_ + rc - 3.0, yp_ + r_sl + 1.5, zp_ - 3.0, zp_ + 3.0) + \
        cyl((8.6, yp_, zp_), (11.9, yp_, zp_), 4.0, 16)
    lev = lev - box(8, 12.5, yp_ + rc - 2.0, yp_ + r_sl, zp_ - 1.2, zp_ + 1.2)
    # rev. 0.14: the lip (on the hammer's tab) and the trip lug (under the sear's toe), on arms out to the collar's plane
    r0, r1, a0, a1 = HAM_LIP
    lev = lev + sector_yz(yp_, zp_, 3.9, r1, a0, a1, 8.6, 11.9) + sector_yz(yp_, zp_, r0, r1, a0, a1, 11.9, HX[1])
    r0, r1, a0, a1 = HAM_LUG
    lev = lev + sector_yz(yp_, zp_, 3.9, r1, a0, a1, 8.6, 11.9) + sector_yz(yp_, zp_, r0, r1, a0, a1, 11.9, HX[1])
    lev = lev - cyl((8, yp_, zp_), (12.5, yp_, zp_), 2.05, 16)
    a_c = ham_lever_deg(st.cock)
    parts.append(Part('hammer cocking lever', 'uframe', 'print', T(rotx(lev, a_c, yp_, zp_)), COL['hammer'], 'cock_lever', 'PETG',
                      note='взводной рычаг на оси молотка: губа на упоре молотка, кулачок спуска шептала (ред. 0.14)', mov='cock'))
    spr = cyl((12.2, yp_, zp_), (15.4, yp_, zp_), 4.5, 24) - cyl((11.5, yp_, zp_), (16, yp_, zp_), 2.3, 16)
    parts.append(Part('hammer spring', 'uframe', 'buy', T(spr), COL['steel'], 'torsion_spring', 'сталь',
                      'пружина кручения между рычагом взвода и молотком (ред. 0.14)', mov='uframe'))
    b = sear_beta(st.cock, st.hammer)
    piv = _polar(*SEAR_PIV)
    sear = rotx(cached('sear', sear_mesh), math.degrees(b), *piv)
    parts.append(Part('hammer sear', 'uframe', 'print', T(sear), COL['pin'], 'hammer_sear', 'PETG',
                      note='шептало: держит зуб втулки молотка; пружина 0,3 Н (ред. 0.14)', mov='cock'))
    parts.append(Part('hammer sear pin', 'uframe', 'buy', T(cyl((13.0, piv[0], piv[1]), (HX[1] + 1.2, piv[0], piv[1]), 1.0, 12)), COL['steel'],
                      'pin2x6', 'сталь', 'ось шептала (ред. 0.14; 0.16h: на 0,4 мм длиннее — под кольцо)', mov='uframe'))
    # rev. 0.16h (axial stops): the sear slid 2.25 mm along its pin into its spring one way and freely off the pin the
    # other: a spacer tube inside the spring (bracket to sear) and an E-clip past the sear
    parts.append(Part('hammer sear spacer', 'uframe', 'buy', T(cyl((13.65, piv[0], piv[1]), (HX[0] - 0.05, piv[0], piv[1]), 1.35, 16) -
                                                                cyl((13.0, piv[0], piv[1]), (HX[0] + 1, piv[0], piv[1]), 1.05, 12)),
                      COL['steel'], 'tube2_7x2_1x1_9', 'сталь', 'дистанционная втулка внутри пружины шептала (ред. 0.16h)', mov='uframe'))
    parts.append(Part('hammer sear clip', 'uframe', 'buy', T(cyl((HX[1] + 0.05, piv[0], piv[1]), (HX[1] + 0.45, piv[0], piv[1]), 1.9, 16) -
                                                              cyl((HX[1], piv[0], piv[1]), (HX[1] + 1, piv[0], piv[1]), 0.75, 12)),
                      COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 на оси шептала (ред. 0.16h)', mov='uframe'))
    # rev. 0.16e (springs): the sear's spring -- a torsion coil on its pin between the bracket and the sear, one leg on
    # the sear, the other on the bracket
    parts.append(spring('hammer sear spring', 'uframe', T_pt(T, (13.7, piv[0], piv[1])), T_pt(T, (15.5, piv[0], piv[1])), 1.7,
                        'spring_t_3_4', 'пружина кручения 3,4×0,3 мм на оси шептала, ножки на шептале и кронштейне, 0,3 Н (ред. 0.16e)', 'uframe'))
    brk = box(8.0, 13.6, 74.0, piv[0] + 2.0, 217.6, piv[1] + 2.0) + box(8.0, 13.6, 74.0, 79.5, zp_ + 4.3, 219.0)   # rev. 0.15: over the lever's hub
    parts.append(Part('hammer sear bracket', 'uframe', 'print', T(brk), COL['uframe'], 'sear_bracket', 'PETG',
                      note='кронштейн шептала на стойке молотка (ред. 0.14)', mov='uframe'))
    # lift fork (rev. 0.21: a printed hub, two steel arms with the lifting pins in their ends, the row comb a part of its own)
    fT = lambda m: T(fork_pose(m, st))
    parts.append(Part('lift fork', 'uframe', 'print', fT(cached('fork_hub', fork_mesh)), COL['uframe'], 'lift_fork', 'PETG', mov='lift',
                      note='ступица вилки подъёма: ось, язык с пальцем толкателя, две боковины под стальные плечи (ред. 0.21)'))
    parts.append(Part('lift fork comb', 'uframe', 'print', fT(cached('fork_comb', fork_comb_mesh)), COL['uframe'], 'lift_fork_comb', 'PETG', mov='lift',
                      note='гребёнка ряда R 62 с восемью вырезами, на винтах переднего плеча вилки (ред. 0.21: отдельная деталь)'))
    for s_ in (-1, 1):
        parts.append(Part(f'lift fork arm {s_:+d}', 'uframe', 'cut', fT(cached(f'fork_arm{s_}', lambda s_=s_: fork_arm_mesh(s_))), COL['steel'], 'lift_fork_arm', 'сталь',
                          note='плечо вилки: сталь 2 мм, лазерная резка; под челноком высота 4 мм, до него 6,5 (ред. 0.21; было PETG 4×4 и гнулось)', mov='lift'))
        ya, yb = sorted((P.AXIS_Y + s_ * (GROOVE_Y[0] + 0.2), P.AXIS_Y + s_ * FORK_Y[1]))
        parts.append(Part(f'lift fork arm pin {s_:+d}', 'uframe', 'buy', fT(cyl((FORK_TIP, ya, FORK_Z + 2), (FORK_TIP, yb, FORK_Z + 2), 1.0, 32)), COL['steel'],
                          'pin2x4', 'сталь', 'палец плеча вилки 2×3,7: в плече с натягом, ходит в канавке муфты (ред. 0.21)', mov='lift'))
        parts.append(Part(f'lift collar half {s_:+d}', 'uframe', 'print', T(cached(f'collar_half{s_}', lambda s_=s_: collar_half_mesh(s_)).translate((0, 0, st.lift() - LIFT_MIN))), COL['uframe'],
                          'lift_collar_half', 'PETG', note='половина муфты подъёма: заводится сбоку между диском челнока и лапками держателя, канавка под палец плеча вилки; '
                          'половины держат вал и плечи вилки, винтов нет (ред. 0.21)', mov='collar'))
    # row detent: wedge on a post, moved along its fixed direction by the link from the fifth cam
    xp_, zp_ = -150.0, FORK_Z + 2
    ux, uz = math.cos(math.radians(ROWDET_DIR)), math.sin(math.radians(ROWDET_DIR))
    yw0, yw1 = P.AXIS_Y - ROWDET_Y - 1.5, P.AXIS_Y - ROWDET_Y + 1.5
    rw = 63.4 - 5.0 * st.detent         # tip stops 0.4 mm short of the notch bottom (r = 58)
    nx, nz = -uz, ux                       # across the wedge
    def at(r, w):
        return (xp_ + r * ux + w * nx, zp_ + r * uz + w * nz)
    poly = [at(rw, 0.0), at(rw + 6.0, -6.0 * math.tan(math.radians(30))), at(rw + 6.0, -1.2), at(rw + 20.0, -1.2),
            at(rw + 20.0, 1.2), at(rw + 6.0, 1.2), at(rw + 6.0, 6.0 * math.tan(math.radians(30)))]
    wedge = CrossSection([geo._ccw(poly)]).extrude(yw1 - yw0).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yw0], [0, 1, 0, 0]], float))
    hx_, hz_ = at(rw + 18.0, 0.0)
    wedge = wedge - cyl((hx_, yw0 - 1, hz_), (hx_, yw1 + 1, hz_), 0.75, 12)        # rev. 0.16i: the roller's axle
    # rev. 0.24: its tail ends in a tongue 1 mm thick with the spring's eye across it
    ym = 0.5 * (yw0 + yw1); n_ = np.array([nx, 0.0, nz]); eyw = lambda r_, w_=0.0: np.array([at(r_, w_)[0], ym, at(r_, w_)[1]])
    tng = CrossSection([geo._ccw([at(rw + 19.9, -0.5), at(rw + 22.4, -0.5), at(rw + 22.4, 0.5), at(rw + 19.9, 0.5)])]).extrude(yw1 - yw0).transform(
        np.array([[1, 0, 0, 0], [0, 0, 1, yw0], [0, 1, 0, 0]], float))
    wedge = wedge + (tng - cyl(tuple(eyw(rw + 21.2) - n_), tuple(eyw(rw + 21.2) + n_), HK.eye_r(1.0, 0.25, 2.4), 16))
    parts.append(Part('row detent wedge', 'uframe', 'cut', T(wedge), COL['pin'], 'row_wedge', 'сталь',
                      note='клин фиксатора ряда, 60°, ход 5 мм', mov='detent'))
    xg, zg = xp_ + 76 * ux, zp_ + 76 * uz
    post = box(xg - 4, xg + 4, yw0 - 5, yw0 - 1, Z_B0, zg + 6) + box(xg - 10, xg + 4, yw0 - 1, yw1 + 1, zg - 6, zg - 3)
    # rev. 0.15: the wedge's tail ran through the guide shelf; a channel for its whole travel, 0.1 mm clear
    # (the lower side, w < 0, is the wedge's own face: it lies on the channel's floor; head and tail swept separately,
    # each a convex piece hulled over the wedge's whole travel)
    t30 = 6.0 * math.tan(math.radians(30))
    def _ext(poly):
        return CrossSection([geo._ccw(poly)]).extrude(yw1 - yw0 + 0.2).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yw0 - 0.1], [0, 1, 0, 0]], float))
    def _head(r_):
        return [at(r_ - 0.1, 0.0), at(r_ + 6.0, -t30), at(r_ + 6.0, t30 + 0.15), at(r_ - 0.1, 0.1)]
    def _tail(r_):
        return [at(r_ + 5.9, -1.2), at(r_ + 20.1, -1.2), at(r_ + 20.1, 1.3), at(r_ + 5.9, 1.3)]
    chan = geo.Manifold.batch_hull([_ext(_head(58.4)), _ext(_head(63.4))]) + geo.Manifold.batch_hull([_ext(_tail(58.4)), _ext(_tail(63.4))])
    post = post - chan
    parts.append(Part('row detent post', 'uframe', 'print', T(post), (110, 112, 120), 'row_post', 'PETG',
                      note='стойка с направляющей клина', mov='uframe'))
    # rev. 0.14 (stage 1: the wedge and its roller fell out): an extension spring 0.5 N from the wedge's tail to a lug
    # beyond it holds the wedge out against the roller and the link
    r_lug = 98.0                                     # rev. 0.24: 6 mm farther out, for a coil between the two eyes
    u_ = np.array([ux, 0.0, uz])
    parts.append(HK.hooked('row detent wedge spring', 'uframe', T_pt(T, HK.turn_at(eyw(rw + 21.2), u_, 1.0, 0.25, 2.4)), T_pt(T, HK.turn_at(eyw(r_lug - 1.2), -u_, 1.2, 0.25, 2.4)),
                           2.4, 0.25, (HK.eye(1.0, tuple(n_), 0.25, 2.4, 1.2), HK.eye(1.2, (0, 1, 0), 0.25, 2.4)), 'spring_ext_0.5N',
                           'пружина растяжения клина ряда 2,4×0,25 мм, 0,5 Н: петли в хвосте клина и в ушке', 'detent'))
    lg = (xp_ + (r_lug + 1.5) * ux, zp_ + (r_lug + 1.5) * uz)
    lug = box(lg[0] - 1.5, lg[0] + 1.5, yw0 - 5, ym + 0.6, lg[1] - 1.5, lg[1] + 1.5) + box(xg - 4, xg + 4, yw0 - 5, yw0 - 1, zg + 6, lg[1] + 1.5) + \
        box(min(xg - 4, lg[0] - 1.5), max(xg + 4, lg[0] + 1.5), yw0 - 5, yw0 - 1, lg[1] - 1.5, lg[1] + 1.5)
    lug = lug + HK.eye_lug(eyw(r_lug - 1.2), eyw(r_lug + 1.5), (0, 1, 0), 1.2, 0.25, 2.4)
    parts.append(Part('row detent wedge lug', 'uframe', 'print', T(lug), (110, 112, 120), 'row_lug', 'PETG',
                      note='ушко пружины клина на стойке (ред. 0.14)', mov='uframe'))
    # rev. 0.9b: the row link is screwed to the detent pawl (it moves 3 mm toward -X with it) and runs round the
    # shuttle to an incline that pushes a roller on the wedge: two straight motions joined by a plane, so the wedge
    # goes in exactly 5/3 of the link's travel
    zr0, zr1 = P.Z_DETENT[0], P.Z_DETENT[0] + 3.0
    ux_, uz_ = math.cos(math.radians(ROWDET_DIR)), math.sin(math.radians(ROWDET_DIR))
    mx, mz = row_incline_normal()
    rr_ = 63.4 + 18.0
    cx0, cz0 = xp_ + rr_ * ux_, zp_ + rr_ * uz_               # roller centre at rest (wedge out)
    rcx, rcz = cx0 - 5.0 * st.detent * ux_, cz0 - 5.0 * st.detent * uz_
    roller = cyl((rcx, yw1, rcz), (rcx, yw1 + 3.5, rcz), 2.0, 16) - cyl((rcx, yw1 - 1, rcz), (rcx, yw1 + 4.5, rcz), 0.8, 12)
    parts.append(Part('row detent roller', 'uframe', 'buy', T(roller), COL['steel'], 'roller4x3_5', 'сталь',
                      'ролик на клине ряда: втулка Ø4 на оси Ø1,5 (ред. 0.16i)', mov='detent'))
    # rev. 0.16i: the roller lay against the wedge's face with nothing through it (it could slide off along Y): an axle
    # 1.5 mm riveted in the wedge's tail, a head over the roller's outer end
    # (drawn with its set head only: it goes in from +Y through the roller, its tail is peened behind the wedge)
    ax_ = cyl((rcx, yw0 - 0.3, rcz), (rcx, yw1 + 3.55, rcz), 0.75, 12) + cyl((rcx, yw1 + 3.55, rcz), (rcx, yw1 + 4.0, rcz), 1.5, 12)
    parts.append(Part('row detent roller axle', 'uframe', 'buy', T(ax_), COL['steel'], 'rivet1_5x8', 'сталь',
                      'ось ролика: заклёпка Ø1,5 в хвосте клина, головка держит ролик (ред. 0.16i)', mov='detent'))
    p0x, p0z = cx0 - 2.0 * mx, cz0 - 2.0 * mz
    tx, tz = -mz, mx
    plate = [(p0x + 6 * tx, p0z + 6 * tz), (p0x - 6 * tx, p0z - 6 * tz), (p0x - 6 * tx - 4 * mx, p0z - 6 * tz - 4 * mz),
             (p0x + 6 * tx - 4 * mx, p0z + 6 * tz - 4 * mz)]
    pl = CrossSection([geo._ccw(plate)]).extrude(2.9).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yw1 + 0.5], [0, 1, 0, 0]], float))
    xr_ = p0x - 4 * mx - 1.5
    zt_ = min(p0z + 6 * tz, p0z - 6 * tz)
    link = box(80, 84, -126, P.AXIS_Y - 1.5, zr0, zr1) + box(xr_ - 1.5, 84, -126, -122, zr0, zr1) + \
        box(xr_ - 1.5, xr_ + 1.5, -126, yw1 + 3.4, zr0, zr1) + box(xr_ - 1.5, xr_ + 1.5, yw1 + 0.5, yw1 + 3.4, zr0, zt_ + 1.0) + pl      # rev. 0.21: 0.6 narrower, off the fork's arm
    parts.append(Part('row detent link', 'uframe', 'print', T(link.translate((-3.0 * st.detent, 0, 0))), COL['pin'], 'row_link', 'PETG',
                      note='тяга фиксатора ряда: на ползуне фиксатора позиции, наклонная площадка давит на ролик клина', mov='detent'))
    parts.append(Part('lift fork bracket', 'uframe', 'print',
                      T(box(-156, -144, P.AXIS_Y + 6.2, P.AXIS_Y + 10, Z_B0, FORK_Z + 8) + box(-156, -144, P.AXIS_Y - 10, P.AXIS_Y - 6.2, Z_B0, FORK_Z + 8)
                        + box(-156, -144, P.AXIS_Y - 10, P.AXIS_Y + 10, P.UF_Z, Z_B0 + 0.01)
                        + box(-160, -155.9, P.AXIS_Y + 6.2, P.AXIS_Y + 10, Z_B0, Z_B0 + 7.5)        # rev. 0.21: takes the balance spring's fixed leg
                        - cyl((-150, P.AXIS_Y - 11, FORK_Z + 2), (-150, P.AXIS_Y + 11, FORK_Z + 2), 1.98, 16)),
                      COL['uframe'], 'fork_bracket', 'PETG', mov='uframe'))
    # rev. 0.21: the pin runs on behind the bracket and carries the shuttle's balance spring (links.LIFT_BAL): on a bush, an
    # E-clip behind it; its fixed leg in the bracket, the other through the fork's rear arm into the hub (data/spring_legs.json)
    parts.append(Part('lift fork pin', 'uframe', 'buy', T(cyl((-150, P.AXIS_Y - 10, FORK_Z + 2), (-150, P.AXIS_Y + 31.2, FORK_Z + 2), 2.0, 16)),
                      COL['steel'], 'rod4x41', 'сталь', 'ось вилки подъёма: в натяг в кронштейне, сзади несёт пружину веса челнока (ред. 0.21)', mov='uframe'))
    yb_ = P.AXIS_Y + 10.1
    sl_ = (LK.LIFT_BAL['n'] + 1) * LK.LIFT_BAL['d']
    ax4 = lambda a, b, r: cyl((-150, a, FORK_Z + 2), (-150, b, FORK_Z + 2), r, 24)
    parts.append(Part('lift balance bush', 'uframe', 'print', T(ax4(yb_, yb_ + sl_ + 1.0, 4.8) - ax4(yb_ - 1, yb_ + sl_ + 2, 2.05)), COL['uframe'], 'lift_bal_bush', 'PETG',
                      note='втулка Ø9,6 на оси вилки под пружину веса челнока (ред. 0.21)', mov='uframe'))
    parts.append(Part('lift fork pin clip', 'uframe', 'buy', T(ax4(yb_ + sl_ + 1.1, yb_ + sl_ + 1.8, 4.5) - ax4(yb_, yb_ + sl_ + 3, 1.98)), COL['steel'], 'eclip3_2', 'сталь',
                      'стопорное кольцо DIN 6799 на оси вилки (ред. 0.21)', mov='uframe'))
    parts.append(spring('lift balance spring', 'uframe', tuple(np.array([-150 + dx, yb_ + 0.5, FORK_Z + 2])), tuple(np.array([-150 + dx, yb_ + 0.5 + sl_, FORK_Z + 2])),
                        (LK.LIFT_BAL['D'] + LK.LIFT_BAL['d']) / 2, 'spring_t_13_3', 'пружина кручения 13,3×1,3 мм, 13 витков, на оси вилки: несёт вес челнока, 193 Н·мм в покое, 157 Н·мм на верхнем ряду (ред. 0.21)',
                        'uframe', wire=LK.LIFT_BAL['d']))
    parts += hammer(st, dx)
    parts += hammer_lock(st, dx)
    return parts


FORK_Z = P.BLOCK_BOT - 6.0 + (P.REST_ROW - P.HOME_ROW) * P.RH - 4.5     # fork under the hub at the lowest lift (rest)


# rev. 0.21. Until then the pins were the collar's and rode in slots along the fork's arms (lift = 150 tan theta): the arms
# had to reach 32 mm past the axis, and tilted they went up to 7 mm into the shuttle's web; and an arm of PETG 4 x 4 mm
# and 108 mm long sagged 7 mm under the shuttle's own weight. Now the pins are in the ends of the arms, the slots in the
# collar: nothing of the fork is above its pin
FORK_Y = (14.8, 16.8)          # the steel arms, either side of the shaft axis (inside the guide rod's circle, r = 30 - 3)
FORK_TIP = LK.FORK['x_piv'] + LK.FORK['R']
FORK_CB = math.cos(math.asin((P.NROWS - 1 - P.REST_ROW) * P.RH / LK.FORK['R']))          # at the top row
CLEVIS_SLOT = (LK.FORK['x_piv'] + LK.FORK['D'] * FORK_CB - 1.45, LK.FORK['x_piv'] + LK.FORK['D'] + 1.45)
GROOVE_Y = (12.9, 14.6)        # the collar's groove: its bottom and its mouth
COLLAR_SLOT = (LK.FORK['x_piv'] + LK.FORK['R'] * FORK_CB - 1.25, FORK_TIP + 1.25)
FORK_SCREW_X = (-133.0, -108.0)


def fork_angle(st):
    """the fork's turn (deg) at the shuttle's lift"""
    return math.degrees(math.asin((st.lift() - LIFT_MIN) / LK.FORK['R']))


def fork_pose(m, st):
    return geo.roty(m, -fork_angle(st), LK.FORK['x_piv'], FORK_Z + 2)


def fork_mesh():
    """rev. 0.21: the fork's hub: the pivot between the bracket's cheeks, the tongue with the push rod's pin at 31 mm (the
    clevis straddles it), two side pieces the steel arms are screwed to, two cross pieces"""
    zc, y = FORK_Z + 2, P.AXIS_Y
    m = box(-154, -131, y - 6, y + 6, zc - 4, zc + 4)
    for s in (-1, 1):
        a, b = sorted((y + s * 8.0, y + s * FORK_Y[0]))
        m = m + box(-137, -97, a, b, zc - 4.5, zc + 4.5)
    m = m + box(-137, -131, y - FORK_Y[0], y + FORK_Y[0], zc - 4.5, zc + 4.5) + box(-104, -97, y - FORK_Y[0], y + FORK_Y[0], zc - 4.5, zc + 4.5)
    m = m + box(-132, -115.5, y - 3.0, y + 3.0, zc - 3.0, zc + 3.0)
    xp = LK.FORK['x_piv'] + LK.FORK['D']
    m = m - cyl((-150, y - 7, zc), (-150, y + 7, zc), 2.05, 16) - cyl((xp, y - 4, zc), (xp, y + 4, zc), 1.2, 12)
    return m - cyl((xp, y + 7, zc), (xp, y + FORK_Y[0] + 1, zc), 1.4, 12)         # the pin's way in


def fork_arm_mesh(s):
    zc = FORK_Z + 2
    prof = [(-139.0, zc - 4.5), (-64.0, zc - 4.5), (-60.0, zc - 2.0), (FORK_TIP, zc - 2.0), (FORK_TIP, zc + 2.0), (-139.0, zc + 2.0)]
    a, b = sorted((P.AXIS_Y + s * FORK_Y[0], P.AXIS_Y + s * FORK_Y[1]))
    m = CrossSection([geo._ccw(prof)]).extrude(b - a).transform(np.array([[1, 0, 0, 0], [0, 0, 1, a], [0, 1, 0, 0]], float))
    m = m + cyl((FORK_TIP, a, zc), (FORK_TIP, b, zc), 2.0, 32) - cyl((FORK_TIP, a - 1, zc), (FORK_TIP, b + 1, zc), 1.0, 16)
    if s > 0:
        xp = LK.FORK['x_piv'] + LK.FORK['D']
        m = m - cyl((xp, a - 1, zc), (xp, b + 1, zc), 1.4, 12)
    else:
        for x in FORK_SCREW_X:                  # the comb's screws go through this arm
            m = m - cyl((x, a - 1, zc - 1.25), (x, b + 1, zc - 1.25), 1.6, 16)
    return m


def fork_comb_mesh():
    """the row detent's comb at r 62 from the fork's pivot, in its own plane beside the front arm; notch k faces the fixed
    wedge (direction 40 deg above the arm) when the fork stands at row k; its foot lies on the arm, under the same screws"""
    zc, y = FORK_Z + 2, P.AXIS_Y
    yc0, yc1 = y - ROWDET_Y - 1.5, y - ROWDET_Y + 1.5
    comb = row_comb(yc0, yc1, -150.0, zc)
    th = LK.row_detent()['theta']
    am = math.radians(ROWDET_DIR - (th[0] + th[-1]) / 2)
    ux, uz = math.cos(am), math.sin(am); vx, vz = -uz, ux
    sp = [(-150.0 + r * ux + w * vx, zc + r * uz + w * vz) for r, w in ((20.0, -4.0), (ROWDET_R[0] + 1.0, -4.0), (ROWDET_R[0] + 1.0, 4.0), (20.0, 4.0))]
    spoke = CrossSection([geo._ccw(sp)]).extrude(yc1 - yc0).transform(np.array([[1, 0, 0, 0], [0, 0, 1, yc0], [0, 1, 0, 0]], float))
    foot = box(-137.0, -103.5, yc0, y - FORK_Y[1], zc - 4.5, zc + 2.0) + box(-128.0, -113.0, yc0, yc1, zc - 4.5, zc + 9.0)      # the web between the screws: carries the spoke
    for x in FORK_SCREW_X:
        foot = foot - cyl((x, yc0 - 1, zc - 1.25), (x, y - FORK_Y[1] - 3.0, zc - 1.25), 3.0, 24)
        spoke = spoke - cyl((x, yc0 - 1, zc - 1.25), (x, y - FORK_Y[1] - 3.0, zc - 1.25), 3.0, 24)
    return comb + spoke + foot


ROWDET_Y = 22.0              # comb plane: 22 mm in front of the shaft axis
ROWDET_DIR = 40.0            # fixed direction of the wedge from the fork pivot (deg above the arm)
ROWDET_R = (52.0, 62.0)


def row_comb(y0, y1, xp, zp):
    th = LK.row_detent()['theta']
    a_lo, a_hi = ROWDET_DIR - th[-1] - 4.0, ROWDET_DIR - th[0] + 4.0
    pts = []
    r0, r1 = ROWDET_R
    for i in range(25):
        a = math.radians(a_lo + (a_hi - a_lo) * i / 24)
        pts.append((xp + r0 * math.cos(a), zp + r0 * math.sin(a)))
    outer = []
    for i in range(241):
        a = a_hi - (a_hi - a_lo) * i / 240
        outer.append(a)
    for a in outer:
        rr = r1
        for t in th:
            d = abs(a - (ROWDET_DIR - t))
            half = math.degrees(4.0 * math.tan(math.radians(30.0)) / r1)      # 60-degree V, 4 mm deep
            if d < half:
                rr = min(rr, r1 - 4.0 * (1 - d / half))
        pts.append((xp + rr * math.cos(math.radians(a)), zp + rr * math.sin(math.radians(a))))
    prof = CrossSection([geo._ccw(pts)])
    return prof.extrude(y1 - y0).transform(np.array([[1, 0, 0, 0], [0, 0, 1, y0], [0, 1, 0, 0]], float))


COLLAR_Z = (FORK_Z - 0.2, FORK_Z + 4.45)       # over the detent wheel, 0.05 under the shuttle's web


def collar_half_mesh(s):
    """rev. 0.21: the lift collar, in two halves that meet at the shaft's plane. It lifts with the shuttle and does not turn:
    the fork's arms stand along its sides. Its top lies on the shuttle's web over the pins themselves, so the lift is not
    carried by its lips. The keeper's stems turn round it (+-48 deg) in the window r 11..12.3"""
    y, zc = P.AXIS_Y, FORK_Z + 2
    z0, z1 = COLLAR_Z
    side = box(-60, 60, y + 0.05, y + 60, z0, z1) if s > 0 else box(-60, 60, y - 60, y - 0.05, z0, z1)
    x0, x1 = COLLAR_SLOT[0] - 1.9, COLLAR_SLOT[1] + 1.9
    a, b = sorted((y + s * 7.0, y + s * GROOVE_Y[1]))
    m = zcyl(0, y, z0, z1, 11.0, 64) + box(x0, x1, a, b, z0, z1)
    win = zcyl(0, y, z0 - 1, z1 + 1, 12.3, 64) - zcyl(0, y, z0 - 2, z1 + 2, 11.0, 64)
    for a0 in (0.0, 180.0):
        # +-61 deg about the X axis
        q = [(0.0, 0.0)] + [(20.0 * math.cos(math.radians(a0 + t)), 20.0 * math.sin(math.radians(a0 + t))) for t in range(-61, 62, 2)]
        sec = CrossSection([geo._ccw(q)]).extrude(z1 - z0 + 4).translate((0, y, z0 - 2))
        m = m - (win ^ sec)
    a, b = sorted((y + s * GROOVE_Y[0], y + s * (GROOVE_Y[1] + 1.0)))
    m = m - box(COLLAR_SLOT[0], COLLAR_SLOT[1], a, b, zc - 1.05, zc + 1.05) - zcyl(0, y, z0 - 1, z1 + 1, 4.6, 24)
    return m ^ side


PAPER_BACK = 0.1          # back face of the sheet at the line
PAPER_T = RIBBON_T = 0.1
R_STRIKE = P.R_FACE + RIBBON_T + PAPER_T   # rev. 0.9.2: radius of the hammer face at the blow, about the shuttle axis


HAMMER_EDGE = 0.1        # face beyond the ink of the widest glyphs, mm


def sector_yz(cy, cz, r0, r1, p0, p1, x0, x1):
    """rev. 0.14: annular sector about an axis along X through (cy, cz); angles from +Y toward +Z (as rotx turns)."""
    n = max(6, int(abs(p1 - p0) / 2) + 2)
    pts = [(cy + r1 * math.cos(math.radians(p0 + (p1 - p0) * i / n)), cz + r1 * math.sin(math.radians(p0 + (p1 - p0) * i / n))) for i in range(n + 1)]
    pts += [(cy + r0 * math.cos(math.radians(p0 + (p1 - p0) * i / n)), cz + r0 * math.sin(math.radians(p0 + (p1 - p0) * i / n))) for i in range(n, -1, -1)]
    return CrossSection([geo._ccw(pts)]).extrude(x1 - x0).transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))


# rev. 0.14 (physics checks, node C): the hammer flies alone. A torsion spring between the cocking lever and the hammer
# (on the axle, x 12.2..15.4) presses the hammer's tab against the lever's lip; at home a sear (a pawl on a bracket of
# the post) holds a tooth of the hammer's collar. The cam turns the lever HAM_LEVER_MAX deg ahead, winding the spring
# against the sear; at the end of the rise the lever's lug lifts the pawl's toe, the hammer is thrown free (no link, no
# rod, no lever in its flight), stays pressed on the sheet until the returning lip lifts it off (195 deg) and is
# brought home, where the pawl drops in front of the tooth again. Angles about the hammer axle, from +Y toward +Z.
HX = (15.6, 17.6)                        # collar, pawl, lug and lip's working plane
HAM_TOOTH = (5.0, 7.0, 38.0, 42.0)       # collar tooth (r0, r1, phi0, phi1) at home
HAM_TAB = (5.0, 8.5, -110.0, -90.0)      # collar tab at home (its +phi face on the lever's lip)
HAM_LIP = (6.5, 8.5, -90.0, -70.0)       # lever's lip at the lever's rest
HAM_LUG = (7.5, 9.5, 6.5, 16.5)          # lever's trip lug at the lever's rest
SEAR_PIV = (8.6, 89.0)                   # pawl pivot (r, phi)
SEAR_NOSE = (5.3, 7.4, 42.5, 50.0)       # pawl nose, engaged (in front of the tooth)
SEAR_TOE = (7.6, 9.6, 28.6, 36.0)        # pawl toe the lug lifts


def _polar(r, ph):
    yp, zp = P.HAMMER_PIVOT
    return (yp + r * math.cos(math.radians(ph)), zp + r * math.sin(math.radians(ph)))


def _rot_about(pt, c, b):
    cb, sb = math.cos(b), math.sin(b)
    dy, dz = pt[0] - c[0], pt[1] - c[1]
    return (c[0] + dy * cb - dz * sb, c[1] + dy * sb + dz * cb)


def _ang_r(pt):
    yp, zp = P.HAMMER_PIVOT
    return math.degrees(math.atan2(pt[1] - zp, pt[0] - yp)), math.hypot(pt[0] - yp, pt[1] - zp)


def sear_beta(cock, ham):
    """Pawl turn (rad, + lifts the nose) for the lever at `cock` and the hammer at `ham` (0 home .. 1 on the sheet)."""
    piv = _polar(*SEAR_PIV)
    lug = HAM_LUG[3] + ham_lever_deg(cock) + 0.15                   # the lug's leading face (deg)
    toe = [_polar(r, SEAR_TOE[2]) for r in (SEAR_TOE[0], 0.5 * (SEAR_TOE[0] + SEAR_TOE[1]), SEAR_TOE[1])]
    nose = [_polar(SEAR_NOSE[0], ph) for ph in np.linspace(SEAR_NOSE[2], SEAR_NOSE[3], 5)]
    d = HAM_SWING * ham                                               # hammer turned from home (deg)
    t0, t1 = HAM_TOOTH[2] + d, HAM_TOOTH[3] + d
    tooth_under = t1 > SEAR_NOSE[2] - 0.2 and t0 < SEAR_NOSE[3] + 0.2
    def ok(b):
        if min(_ang_r(_rot_about(q, piv, b))[0] for q in toe) < lug and lug > SEAR_TOE[2] - 0.5:
            return False
        if tooth_under and min(_ang_r(_rot_about(q, piv, b))[1] for q in nose) < HAM_TOOTH[1] + 0.2:
            return False
        return True
    if ok(0.0):
        return 0.0
    lo, hi = 0.0, math.radians(45.0)
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if ok(mid) else (mid, hi)
    return hi


def sear_mesh():
    piv = _polar(*SEAR_PIV)
    x0, x1 = HX
    nose = sector_yz(*P.HAMMER_PIVOT, *SEAR_NOSE, x0, x1)
    toe = sector_yz(*P.HAMMER_PIVOT, *SEAR_TOE, x0, x1)
    def bar(a, b, w):
        dy, dz = b[0] - a[0], b[1] - a[1]; L = math.hypot(dy, dz); ny, nz = -dz / L * w / 2, dy / L * w / 2
        pts = [(a[0] + ny, a[1] + nz), (b[0] + ny, b[1] + nz), (b[0] - ny, b[1] - nz), (a[0] - ny, a[1] - nz)]
        return CrossSection([geo._ccw(pts)]).extrude(x1 - x0).transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    m = nose + toe + bar(piv, _polar(8.4, 47.0), 2.0) + bar(piv, _polar(8.8, 32.0), 2.0) + \
        cyl((x0, piv[0], piv[1]), (x1, piv[0], piv[1]), 2.0, 16)
    return m - cyl((x0 - 1, piv[0], piv[1]), (x1 + 1, piv[0], piv[1]), 1.05, 12)


def collar_h_mesh():
    """The hammer's collar on the axle (pinned): tooth for the sear, tab against the lever's lip (strike pose)."""
    yp, zp = P.HAMMER_PIVOT; x0, x1 = HX
    m = cyl((x0, yp, zp), (x1, yp, zp), 5.0, 32) - cyl((x0 - 1, yp, zp), (x1 + 1, yp, zp), 2.0, 16)
    r0, r1, a0, a1 = HAM_TOOTH; m = m + sector_yz(yp, zp, r0 - 0.3, r1, a0 + HAM_SWING, a1 + HAM_SWING, x0, x1)
    r0, r1, a0, a1 = HAM_TAB; m = m + sector_yz(yp, zp, r0 - 0.3, r1, a0 + HAM_SWING, a1 + HAM_SWING, x0, x1)
    return m


def hammer_face():
    """rev. 0.9.2: the window of the hammer face (x0, x1, z0, z1): the ink of all items on the shuttle plus HAMMER_EDGE,
    no more -- the neighbouring positions' glyphs stay about 1 mm outside it.
    rev. 0.11: one hammer for every font set: the window is Alcarin's (fontprof.WIN_X, WIN_Z); another font's set is
    measured to fit inside it."""
    import fontprof as FPR
    base = P.ZP - 0.18 * P.EM
    if D.FONT_ID != 'alcarin':
        return (FPR.WIN_X[0] - 1e-4, FPR.WIN_X[1] + 1e-4, base + FPR.WIN_Z[0] - 1e-4, base + FPR.WIN_Z[1] + 1e-4)
    # rev. 0.11: the face spans fontprof.WIN_Z (-4.2..6.6 mm) for the long stems of other fonts
    def f():
        e = TB.extents(); base = P.ZP - 0.18 * P.EM
        return (min(v[0] for v in e.values()) * P.U - HAMMER_EDGE, max(v[1] for v in e.values()) * P.U + HAMMER_EDGE,
                min(base + min(v[2] for v in e.values()) - HAMMER_EDGE, base + FPR.WIN_Z[0]),
                max(base + max(v[3] for v in e.values()) + HAMMER_EDGE, base + FPR.WIN_Z[1]))
    return cached('hammer_face', f)


def hammer_mesh():
    """rev. 0.9.2: the face is concave, a cylinder R_STRIKE about the shuttle axis: at the blow it lays the sheet and
    the ribbon onto the cylindrical type face over the window of hammer_face()."""
    yp, zp = P.HAMMER_PIVOT
    x0, x1, z0, z1 = hammer_face()
    head = box(x0, x1, P.AXIS_Y + R_STRIKE - 2.0, 7, z0, z1)
    head = head - zcyl(0, P.AXIS_Y, P.ZP - 8, P.ZP + 8, R_STRIKE, 1440)
    hub = cyl((-4.2, yp, zp), (4.2, yp, zp), 6.5, 24) - cyl((-5, yp, zp), (5, yp, zp), 2.05, 16)
    arm = cyl((0, yp, zp), (4, 6, P.ZP), 3.0, 16)
    return head + arm + hub


def hammer_now(st, dx):
    yp, zp = P.HAMMER_PIVOT
    return rotx(cached('hammer_mesh', hammer_mesh), -18.0 * (1 - st.hammer), yp, zp).translate((dx, 0, 0))


def hammer(st, dx):
    yp, zp = P.HAMMER_PIVOT
    h = hammer_now(st, dx)
    return [Part('hammer', 'hammer', 'print', h, COL['hammer'], 'hammer', 'PETG',
                 note='боёк с накладкой из резины 1 мм', mov='hammer'),
            # rev. 0.16i: the axle is pressed into the hammer and turns with it in the post (it stood still in the model,
            # and the registry took the hammer for a part touching its axle, held on it by friction)
            Part('hammer axle', 'hammer', 'buy', rotx(cyl((-6 + dx, yp, zp), (18.5 + dx, yp, zp), 2.0, 16), -18.0 * (1 - st.hammer), yp, zp), COL['steel'],
                 'rod4x25', 'сталь', 'ось 4 мм, запрессована в молоток, вращается в стойке (ред. 0.14)', mov='hammer'),
            Part('hammer collar', 'hammer', 'print', rotx(cached('ham_collar', collar_h_mesh), -HAM_SWING * (1 - st.hammer), yp, zp).translate((dx, 0, 0)),
                 COL['hammer'], 'hammer_collar', 'PETG', note='втулка молотка на оси: зуб под шептало, упор под губу рычага (ред. 0.14)',
                 mov='hammer')]


def pressed(sheet, pusher, t, y_back):
    """rev. 0.9.2: a thin sheet (thickness t, back face at y_back) where the pusher has gone past it: the part under
    the pusher is carried in front of it as a layer of the same thickness. Returns (new sheet, pusher + layer)."""
    lo = pusher.bounding_box()
    if lo[1] > y_back + 1e-6:
        return sheet, pusher
    swept = pusher + pusher.translate((0, -t, 0))
    layer = (swept - pusher) ^ box(lo[0] - 1, lo[3] + 1, y_back - 5, y_back, lo[2] - 1, lo[5] + 1)
    return (sheet - swept) + layer, swept


# ---------------------------------------------------------------------------------------- shuttle
HUB_Z0 = P.BLOCK_BOT - 6.0                    # hub bottom at home
# rev. 0.10: anti-rotation rod at GUIDE_ANG (CCW from +Y) in the shuttle frame; 180 = behind the shaft
GUIDE_XY = (-P.GUIDE_R * math.sin(math.radians(P.GUIDE_ANG)), P.AXIS_Y + P.GUIDE_R * math.cos(math.radians(P.GUIDE_ANG)))
LIFT_MIN = (P.REST_ROW - P.HOME_ROW) * P.RH      # rest, under the line
LIFT_MAX = (P.NROWS - 1 - P.HOME_ROW) * P.RH


def shaft_hub_mesh():
    """Tape pulley and detent wheel on the shaft (rotate with it, do not lift)."""
    pul = zcyl(0, P.AXIS_Y, P.Z_PULLEY[0], P.Z_PULLEY[1], P.PULLEY_R - 0.1, 96)     # rev. 0.15: the tape (0.1) lies on it
    pul = pul + zcyl(0, P.AXIS_Y, P.Z_PULLEY[0] - 1, P.Z_PULLEY[0], P.PULLEY_R + 2, 96) + zcyl(0, P.AXIS_Y, P.Z_PULLEY[1], P.Z_PULLEY[1] + 1, P.PULLEY_R + 2, 96)
    wheel = zcyl(0, P.AXIS_Y, P.Z_DETENT[0], P.Z_DETENT[1], P.DETENT_R, 96)
    for m in range(P.NPOS):
        a = -TB.home_angle(m) + 90.0    # notch m faces the pawl (+X) when position m is at print
        # rev. 0.9c: the notch matches the pawl's wedge (half-angle 32.7 deg); its apex is where the wedge's tip lands
        v = geo.CrossSection([geo._ccw([(P.DETENT_R + 1, -DET_WEDGE[1] * (DET_WEDGE[0] + 1.0) / DET_WEDGE[0] - 0.0),
                                        (P.DETENT_R + 1, DET_WEDGE[1] * (DET_WEDGE[0] + 1.0) / DET_WEDGE[0]),
                                        (DET_TIP - 3.0 - 0.05, 0)])]).extrude(10).translate((0, 0, P.Z_DETENT[0] - 1))
        v = v.translate((0, P.AXIS_Y, 0))
        wheel = wheel - rotz(v, TB.home_angle(m), 0, P.AXIS_Y)     # notch m faces the pawl (+X) at print
    hub = zcyl(0, P.AXIS_Y, Z_B0 + 1, P.Z_DETENT[1], 12, 48)
    boss = zcyl(*GUIDE_XY, P.Z_DETENT[0], P.Z_DETENT[1] + 1.5, 5, 24)   # rev. 0.8: lower, under the fork arms
    m = pul + wheel + hub + boss
    m = m - zcyl(0, P.AXIS_Y, Z_B0, P.Z_DETENT[1] + 4, 4.02, 24) - zcyl(*GUIDE_XY, P.Z_DETENT[0] + 1, P.Z_DETENT[1] + 4, 3.0, 16)
    for a in (45, 135, 225, 315):      # rev. 0.10: windows between the rod's boss (180) and the front (0)
        m = m - geo.sector_xy(0, P.AXIS_Y, 16, P.PULLEY_R - 4, a - 30, a + 30, P.Z_PULLEY[0] - 2, P.Z_DETENT[1] + 1)
    return m


# rev. 0.16: the font ring. The band with the type blocks and the code combs is one unit, the font set; it sits on the
# shuttle's spokes on three dowels and is held by two knurled screws at its ends (tabs that reach past the arc). To
# change the font: the reading head lifted and swung out (reader.py), the two screws out, the ring up 90 mm, 8 mm
# toward the typist and up out of the machine (checked against the model, tools/model/ringswap.py). Nothing is set
# again: the blocks were set in their sockets once, on their own ring; the dowels put the ring back where it was.
BLOCK_PLAY = 0.3
RING_DOWEL_R = 1.5
RING_SCREW_R = 1.7               # M3 clearance in the tab; a brass insert M3 in the spoke under it
RING_TAB = 9.0                   # deg the tabs reach past the arc
RING_TAB_H = 8.0
RING_SPOKE_R = 54.0              # the spokes' ends: inside the ribbon vibrator's reach at the extreme positions


def ring_arc():
    lo = min(-TB.home_angle(m) + math.degrees(math.atan2(P.BLOCK_U0 * P.U, P.R_FACE)) for m in range(P.NPOS))
    hi = max(-TB.home_angle(m) + math.degrees(math.atan2(P.BLOCK_U1 * P.U, P.R_FACE)) for m in range(P.NPOS))
    return lo - 1.5, hi + 1.5


def ring_fix_points():
    """(dowels, screws): [(angle deg, radius)] of the ring's dowels (two in the tabs, one at the middle) and screws."""
    a0, a1 = ring_arc()
    rm = P.RING_R0 + 1.2                                 # inside the band, and the spokes stay within r 54 (the ribbon vibrator)
    dow = [(a0 - 2.0, rm), ((a0 + a1) / 2, rm), (a1 + 2.0, rm)]
    scr = [(a0 - RING_TAB + 2.5, rm), (a1 + RING_TAB - 2.5, rm)]
    return dow, scr


def _pt(a, r, z0, z1, rad):
    x, y = r * math.sin(math.radians(a)), P.AXIS_Y + r * math.cos(math.radians(a))      # as geo.sector_xy: from +Y toward +X
    return zcyl(x, y, z0, z1, rad, 16)


def font_ring_mesh():
    """The band (rev. 0.16: alone; until 0.16 one piece with the web, the spokes and the hub)."""
    a0, a1 = ring_arc()
    z0, z1 = P.BLOCK_BOT - 3, P.BLOCK_TOP + 2
    ring = geo.sector_xy(0, P.AXIS_Y, P.RING_R0, P.RING_R1, a0, a1, z0, z1)
    ring = ring + geo.sector_xy(0, P.AXIS_Y, P.RING_R0, P.RING_R1, a0 - RING_TAB, a0 + 0.5, z0, z0 + RING_TAB_H) + \
        geo.sector_xy(0, P.AXIS_Y, P.RING_R0, P.RING_R1, a1 - 0.5, a1 + RING_TAB, z0, z0 + RING_TAB_H)
    lo, hi = a0 + 1.5, a1 - 1.5
    # lattice windows between the block rows keep the ring light
    for r in range(P.NROWS):
        zc = P.BLOCK_TOP - (r + 0.5) * P.RH
        ring = ring - geo.sector_xy(0, P.AXIS_Y, P.RING_R0 - 1, P.RING_R1 - 2.5, lo + 2, hi - 2, zc - 3.5, zc + 3.5)
    # rev. 0.24: the sockets are BLOCK_PLAY wider than the blocks to either side: a block is set along the line by feeler
    # strips between it and its neighbours and clamped by its two screws, one at either end (their holes in the rims are
    # slots: fasteners.block_screws)
    pockets = union([geo.rotz(TB.block_print(m, with_relief=False).translate((e_, 0, 0)), TB.home_angle(m), 0, P.AXIS_Y) for m in range(P.NPOS) for e_ in (-BLOCK_PLAY, 0.0, BLOCK_PLAY)])
    ring = ring - pockets - RD.ring_pin_holes()          # rev. 0.10: holes for the code combs' pins
    dow, scr = ring_fix_points()
    for a, r in dow:                                     # rev. 0.16: the dowels' holes (2.5 mm up into the band)
        ring = ring - _pt(a, r, z0 - 1.0, z0 + 2.5, RING_DOWEL_R + 0.02)
    for a, r in scr:
        ring = ring - _pt(a, r, z0 - 1.0, z0 + RING_TAB_H + 1.0, RING_SCREW_R)
    return ring


def ring_mesh():
    """rev. 0.16: the shuttle without its band: web, spokes, hub and the guide rod's boss (the name 'shuttle' stays)."""
    a0, a1 = ring_arc()
    z0 = P.BLOCK_BOT - 3
    # rev. 0.10: web and spokes hang under the band, so the reading head clears them at the highest lift
    web = zcyl(0, P.AXIS_Y, z0 - 3, z0, P.GUIDE_R + 8, 64)
    dow, scr = ring_fix_points()
    sp_a = [dow[0][0] - 2.5, dow[1][0], dow[2][0] + 2.5]          # under the tabs and the middle
    spokes = union([geo.sector_xy(0, P.AXIS_Y, P.GUIDE_R + 6, RING_SPOKE_R, a - 5, a + 5, z0 - 3, z0) for a in sp_a])
    hub = zcyl(0, P.AXIS_Y, HUB_Z0, HUB_Z0 + 14, 11, 48)
    boss = zcyl(*GUIDE_XY, HUB_Z0, HUB_Z0 + 14, 6, 24)
    m = web + spokes + hub + boss
    m = m - zcyl(0, P.AXIS_Y, HUB_Z0 - 1, HUB_Z0 + 15, 4.1, 24) - zcyl(*GUIDE_XY, HUB_Z0 - 1, HUB_Z0 + 15, 3.1, 16)
    for a, r in dow:
        m = m - _pt(a, r, z0 - 3.5, z0 + 0.5, RING_DOWEL_R - 0.02)          # pressed in
    for a, r in scr:
        m = m - _pt(a, r, z0 - 3.5, z0 + 0.5, 1.75)                          # the insert's hole (M3 x 3, OD 3.6)
    # rev. 0.20: the keeper's way in from above: two grooves down the hub and two windows through the web, as wide as its
    # hooks (keeper_mesh). Until then only the hooks' stems had slots, cut to their own shape: the hooks could not pass
    for a0 in (90.0, 270.0):
        m = m - geo.sector_xy(0, P.AXIS_Y, KEEP_R - 0.12, 12.12, a0 - 25.6, a0 + 25.6, HUB_Z0 - 1.0, HUB_Z0 + 15.0)
    return m


KEEP_R = 9.6                    # rev. 0.20: the keeper's hooks reach in to here under the collar (its radius is 11)


def ring_fixings():
    """Dowels, screws (knurled heads on the tabs) and inserts, in the home frame."""
    z0 = P.BLOCK_BOT - 3
    dow, scr = ring_fix_points()
    d = union([_pt(a, r, z0 - 3.0, z0 + 2.4, RING_DOWEL_R) for a, r in dow])
    s = union([_pt(a, r, z0 - 3.0, z0 + RING_TAB_H, 1.4) + _pt(a, r, z0 + RING_TAB_H, z0 + RING_TAB_H + 3.0, 3.5) for a, r in scr])
    ins = union([_pt(a, r, z0 - 3.0, z0, 1.8) - _pt(a, r, z0 - 4.0, z0 + 1.0, 1.4) for a, r in scr])
    return d, s, ins


_cache = {}


def cached(name, fn):
    if name not in _cache:
        _cache[name] = fn()
    return _cache[name]


def shuttle(st):
    parts = []; th = st.th(); dx = -st.slide(); lz = st.lift()
    def T(m, lift=True):
        m = rotz(m, th, 0, P.AXIS_Y)
        return m.translate((dx, 0, lz if lift else 0))
    parts.append(Part('shuttle', 'shuttle', 'print', T(cached('ring', ring_mesh)), COL['shuttle'], 'shuttle', 'PETG',
                      note='челнок: ступица, диск и три спицы; на спицах — сменное кольцо шрифта (ред. 0.16)', mov='shuttle',
                      printable=with_rebuild(lambda: cached('ring', ring_mesh),
                                             lambda m: rotz(m.translate((-dx, 0, -lz)), -th, 0, P.AXIS_Y))))
    parts.append(Part('font ring', 'shuttle', 'print', T(cached('fring', font_ring_mesh)), COL['shuttle'], 'font_ring', 'PETG',
                      note='кольцо шрифта 106°, R 60, с окнами между рядами: несёт литерные блоки и кодовые гребёнки; на трёх штифтах, два винта с накаткой (ред. 0.16)',
                      mov='shuttle', printable=with_rebuild(lambda: cached('fring', font_ring_mesh),
                                                            lambda m: rotz(m.translate((-dx, 0, -lz)), -th, 0, P.AXIS_Y))))
    fd, fs, fi = cached('rfix', ring_fixings)
    parts.append(Part('font ring dowels', 'shuttle', 'buy', T(fd), COL['steel'], 'pin3x8', 'сталь', 'штифты 3×5,4 мм в спицах: место кольца шрифта (ред. 0.16)', mov='shuttle'))
    parts.append(Part('font ring screws', 'shuttle', 'buy', T(fs), COL['steel'], 'screwM3x11_knurl', 'сталь',
                      'винты М3×11 с накатанной головкой Ø7: кольцо шрифта к спицам, без инструмента (ред. 0.16)', mov='shuttle'))
    parts.append(Part('font ring inserts', 'shuttle', 'buy', T(fi), COL['buy'], 'insertM3x3', 'латунь', 'резьбовые втулки М3×3 (Ø3,6) в спицах (ред. 0.16)', mov='shuttle'))
    for m in range(P.NPOS):
        parts.append(Part(f'type block {m}', 'shuttle', 'print', T(cached(f'blk{m}', lambda m=m: TB.block_home(m))),
                          COL['type'], f'type_block_{m:02d}', 'PETG', note='литерный блок: 8 литер, лицом вверх, слой 0,1',
                          mov='shuttle', printable=with_rebuild(lambda m=m: TB.block_print_bed(m),      # rev. 0.24: with its screws' holes (the files had none)
                                                 lambda q, m=m: TB.to_bed(rotz(rotz(q.translate((-dx, 0, -lz)), -th, 0, P.AXIS_Y), -TB.home_angle(m), 0, P.AXIS_Y)))))
    parts.append(Part('pulley and detent wheel', 'shuttle', 'print', T(cached('shub', shaft_hub_mesh), lift=False), COL['drum'],
                      'shaft_hub', 'PETG', note='шкив ленты R 30 и колесо фиксатора с 11 вырезами', mov='drum',
                      printable=lambda: cached('shub', shaft_hub_mesh)))
    ztop = HUB_Z0 + 14 + LIFT_MAX + 4
    parts.append(Part('shaft', 'shuttle', 'buy', T(zcyl(0, P.AXIS_Y, 80, ztop, 4.0, 24), lift=False), COL['steel'],
                      f'shaft8x{int(round(ztop - 80, -1))}', 'сталь', f'вал 8 мм, {int(round(ztop - 80, -1))} мм', mov='drum'))
    parts.append(Part('guide rod', 'shuttle', 'buy',
                      T(zcyl(*GUIDE_XY, P.Z_DETENT[0] + 1, ztop + 2, 2.95, 16), lift=False), COL['steel'],
                      f'rod6x{int(round(ztop + 1 - P.Z_DETENT[0], -1))}', 'сталь', 'пруток 6 мм — поводок челнока', mov='drum'))
    parts.append(Part('shuttle bushing', 'shuttle', 'buy',
                      T(zcyl(*GUIDE_XY, HUB_Z0, HUB_Z0 + 14, 4.5, 24) - zcyl(*GUIDE_XY, HUB_Z0 - 1, HUB_Z0 + 15, 3.0, 16)),
                      COL['buy'], 'bushing6', 'бронза', 'втулка 6×9×14 с поджимом', mov='shuttle'))
    # rev. 0.14 (physics checks, node B): the shuttle could leave its lift collar (up to 6.2 mm at the lift's reversal);
    # a keeper on the hub hooks under the collar, so the collar drives the shuttle both up and down
    parts.append(Part('lift collar keeper', 'shuttle', 'print', T(cached('keeper', keeper_mesh)), COL['shuttle'],
                      'collar_keeper', 'PETG', note='держатель: две лапки под воротник подъёма; проходит сверху в пазы ступицы, на двух винтах М2 (ред. 0.14, 0.20)', mov='shuttle'))
    return parts


def keeper_mesh():
    z_cb = HUB_Z0 - 5.0                 # collar bottom
    # rev. 0.15: the ring sat inside the shuttle's web (z HUB_Z0 .. +3), and under the web there is no room (the fork's
    # arms pass 0.5 mm below it); now a flange on the web round the hub, screwed to it, and the hooks go down through
    # two arc slots of the web (bores.py cuts them)
    m = zcyl(0, P.AXIS_Y, HUB_Z0 + 3.0, HUB_Z0 + 4.5, 16.0, 48) - zcyl(0, P.AXIS_Y, HUB_Z0 + 2, HUB_Z0 + 5.5, 11.15, 48)
    for a0 in (90.0, 270.0):            # clear of the collar's fork pins (along Y)
        # rev. 0.20: the stems +-10 deg (were +-25): the collar goes in between them from the side, over the hooks
        m = m + geo.sector_xy(0, P.AXIS_Y, 11.3, 12.0, a0 - 10, a0 + 10, z_cb - 1.7, HUB_Z0 + 3.0 + 0.01)
        m = m + geo.sector_xy(0, P.AXIS_Y, KEEP_R, 12.0, a0 - 25, a0 + 25, z_cb - 1.7, z_cb + 0.25)          # rev. 0.21: up to the halves of the collar   # rev. 0.15: 0.05 under the collar (was 0.2; the ring had touched its top)
    return m


# --------------------------------------------------------------------------------------- carriage
def end_plate_profile():
    yl, zl = P.CAR_RAIL_LO; yh, zh = P.CAR_RAIL_HI
    # rev. 0.17: a seat for the paper tube's end under the guide (the tube moved down there)
    ty, tz, tr = P.TUBE
    return [(30, zl - 8), (yh + 12, zl - 8), (yh + 12, zh + 12), (30, P.ROLLER[1] + 12), (-6, P.ROLLER[1] + 12),
            (-6, P.ROLLER[1] - 8), (0, P.ROLLER[1] - 12), (0, P.ZP - 77), (ty - tr - 2.5, P.ZP - 77), (ty - tr - 2.5, tz - 4.0),
            (ty - 6.0, tz - tr - 1.8), (30, tz - tr - 1.8)]


PINCH_Y, PINCH_R = -3.6, 1.0           # rev. 0.14: pinch rollers' shaft (y of its axis, radius)
KNOB_X = (-152.0, -140.0)             # rev. 0.16: the left roller knob (x - xc); the right one mirrored at +128 .. +140
PINCH_POST_Y = 12.0                   # the spring's boss on the end plate's outer face
PINCH_POST_DZ = 8.5                   # rev. 0.16: the boss under the roller's axis: the spring passes under its shaft (rev. 0.16e: 8.5, was 8 -- the line space pawl's spring passes over it)


# rev. 0.16f: the carriage motor. A spiral spring in a barrel turns a snail (a drum whose groove runs from R 9.5 down to
# R 5): the cord comes off it round a pulley and along X to the lug under the left end plate. The spring is weakest
# at the end of a line, where the cord is on the small radius: the pull is the same 8 N (params.CAR_SPRING_N; 7 N in 0.16f) along
# the whole line (the snail's groove is cut to the spring's own curve on the bench). The spring: strip 13 x 0.2 mm,
# 1.47 m, 5.4 turns of preload at the end of a line (rev. 0.16g: 8 N; 4.7 turns for 7 N), 4.2 turns more at its start,
# 9.6 of the 15.5 the strip can take between arbor and wall; 880 MPa at most (770 at 7 N) -- a long life for one turn a line.
# The preload is set by turning the arbor (a ratchet and a click under the bracket). Under the carriage's path at its
# left end, the carriage passes over it (the snail's top 4 mm under the end plate at the end of a line).
CM_C = (-211.0, 46.0)            # the barrel's axis
CM_R = (5.0, 9.5)                # the snail's radii (end of line, start of line)
CM_CORD_Y, CM_CORD_Z = 72.95, 76.5     # the cord off the pulley's top (5 + 0.4 + 0.05 from its axis)
CM_PULLEY = (-219.5, 67.5, 5.0)  # x, y, radius (the cord leaves its top along X)
CM_Z = dict(bracket=(53.0, 57.0), barrel=(57.5, 73.0), snail=(73.2, 80.0), ratchet=(49.0, 52.8))


def carriage_motor(st):
    parts = []
    cx, cy = CM_C
    z0, z1 = CM_Z['bracket']
    px, py, pr = CM_PULLEY
    br = box(-229.9, -194.0, 28.0, 75.0, z0, z1) + box(-229.9, -227.0, 48.0, 68.0, 30.0, z0)     # plate and the web on the post
    br = br + zcyl(cx, cy, z1, z1 + 0.4, 6.0, 32)                                                  # the barrel's seat
    br = br - zcyl(cx, cy, z0 - 1, z1 + 1, 3.05, 24) - zcyl(px, py, z0 - 1, z1 + 1, 1.45, 16)
    # the click: a springy tongue of the bracket hanging down beside the ratchet, its tip on a tooth (printed with it)
    br = br + box(cx + 8.05, cx + 9.25, cy - 14.0, cy + 1.0, CM_Z['ratchet'][0], z0)
    parts.append(Part('carriage motor bracket', 'frame', 'print', br, (110, 112, 120), 'car_motor_bracket', 'PETG',
                      'кронштейн двигателя каретки на левой нижней стойке каретки: ось барабана, ось ролика; гибкий язычок — собачка храповика натяга (ред. 0.16f)'))
    parts.append(Part('carriage motor arbor', 'frame', 'buy', zcyl(cx, cy, CM_Z['ratchet'][0] - 1.0, CM_Z['snail'][1] + 1.2, 3.0, 24),
                      COL['steel'], 'rod6x33', 'сталь', 'ось барабана двигателя каретки; на ней внутренний конец пружины (ред. 0.16f)'))
    # axially: the ratchet under the bracket stops it going up, an E-clip on the snail's top going down (barrel and snail
    # sit on the bracket's seat)
    s1_ = CM_Z['snail'][1]
    parts.append(Part('carriage motor arbor clip', 'frame', 'buy', zcyl(cx, cy, s1_ + 0.05, s1_ + 0.75, 5.5, 32) - zcyl(cx, cy, s1_, s1_ + 1, 2.5, 24),
                      COL['steel'], 'eclip5', 'сталь', 'стопорное кольцо DIN 6799 на оси барабана над улиткой (ред. 0.16f)'))
    rt = geo.ratchet_profile(24, 6.5, 8.0, cx, cy).extrude(CM_Z['ratchet'][1] - CM_Z['ratchet'][0]).translate((0, 0, CM_Z['ratchet'][0]))
    parts.append(Part('carriage motor ratchet', 'frame', 'print', rt - zcyl(cx, cy, 40, 60, 3.0, 24), (110, 112, 120), 'car_motor_ratchet', 'PETG',
                      'храповик натяга на оси под кронштейном (на шлице оси), 24 зуба (ред. 0.16f)'))
    b0, b1 = CM_Z['barrel']
    bar_ = geo.tube(cx, cy, b0, b1, 15.5, 14.0, 64) + (zcyl(cx, cy, b0, b0 + 1.2, 15.5, 64) - zcyl(cx, cy, b0 - 1, b0 + 2, 3.2, 24))
    parts.append(Part('carriage motor barrel', 'frame', 'print', bar_, (110, 112, 120), 'car_motor_barrel', 'PETG',
                      'барабан пружины двигателя каретки Ø31, вращается на оси (ред. 0.16f)'))
    # the spring drawn as the strip's own volume (13 x 0.2 x 1470 mm) wound on the arbor: 30 g, as the masses take it
    # rev. 0.24: both ends hang on pins: the inner on one through the arbor, the outer (the last turn, drawn on its way to
    # the wall) on one pressed into the barrel's wall
    zm = (b0 + 1.6 + b1 - 0.4) / 2
    th_ = np.radians(np.linspace(0.0, 270.0, 55)); ro_ = 9.9 + (13.8 - 9.9) * (th_ / th_[-1]) ** 0.8
    side_ = lambda q: [(cx + (r_ + q) * math.cos(a_), cy + (r_ + q) * math.sin(a_)) for r_, a_ in zip(ro_, th_)]
    tail_ = CrossSection([geo._ccw(side_(0.1) + side_(-0.1)[::-1])]).extrude(b1 - b0 - 2.0).translate((0, 0, b0 + 1.6))
    sprg = geo.tube(cx, cy, b0 + 1.6, b1 - 0.4, 10.0, 3.2, 64) + tail_
    sprg = sprg - cyl((cx + 2.5, cy, zm), (cx + 3.8, cy, zm), 0.85, 16) - cyl((cx, cy - 13.4, zm), (cx, cy - 15.0, zm), 0.85, 16)
    parts.append(Part('carriage drive spring', 'frame', 'buy', sprg, COL['steel'], 'flat_spring_13x0_2x1470',
                      'сталь', 'спиральная пружина двигателя каретки: лента 13×0,2 мм, 1,47 м, в барабане; внутренний конец на штифте оси, наружный на штифте стенки барабана (ред. 0.16f)'))
    for q in parts:                                               # the pins' holes; the barrel's is printed 0.05 mm under size
        if q.name == 'carriage motor arbor':
            q.mesh = q.mesh - cyl((cx - 2.6, cy, zm), (cx + 4.0, cy, zm), 0.75, 16)
        elif q.name == 'carriage motor barrel':
            q.mesh = q.mesh - cyl((cx, cy - 13.0, zm), (cx, cy - 17.0, zm), 0.725, 16)
    parts.append(Part('carriage motor arbor pin', 'frame', 'buy', cyl((cx - 2.6, cy, zm), (cx + 3.5, cy, zm), 0.75, 16), COL['steel'], 'pin1_5x6', 'сталь',
                      'штифт 1,5×6 в оси двигателя каретки, выступает на 0,5 мм: внутренний конец пружины'))
    parts.append(Part('carriage motor wall pin', 'frame', 'buy', cyl((cx, cy - 13.6, zm), (cx, cy - 15.4, zm), 0.75, 16), COL['steel'], 'pin1_5x2', 'сталь',
                      'штифт 1,5×1,8 в стенке барабана двигателя каретки: наружный конец пружины'))
    s0, s1 = CM_Z['snail']
    sn = geo.Manifold.cylinder(s1 - s0 - 1.2, CM_R[1], CM_R[0], 48).translate((cx, cy, s0 + 0.6))
    sn = sn + zcyl(cx, cy, s0, s0 + 0.6, 15.5, 64) + zcyl(cx, cy, s1 - 0.6, s1, CM_R[1] + 1.0, 48) + zcyl(cx, cy, s0, s1, CM_R[0], 32)
    sn = sn - zcyl(cx, cy, s0 - 1, s1 + 1, 3.1, 24)
    parts.append(Part('carriage motor snail', 'frame', 'print', sn, (110, 112, 120), 'car_motor_snail', 'PETG',
                      'улитка: крышка барабана с конусом R 9,5→5 мм и винтовой канавкой под шнур (4,2 оборота) (ред. 0.16f)'))
    parts.append(Part('carriage motor pulley pin', 'frame', 'buy', zcyl(px, py, z0, CM_CORD_Z + 3.0, 1.5, 16), COL['steel'], 'pin3x26', 'сталь',
                      'ось ролика шнура (ред. 0.16f)'))
    # the pulley between a spacer on the bracket and an E-clip on the pin's top
    parts.append(Part('carriage motor pulley spacer', 'frame', 'buy', zcyl(px, py, z1, CM_CORD_Z - 2.05, 3.0, 24) - zcyl(px, py, z0, CM_CORD_Z, 1.55, 16),
                      COL['steel'], 'tube6x3x17_5', 'сталь', 'дистанционная втулка ролика на кронштейне (ред. 0.16f)'))
    parts.append(Part('carriage motor pulley clip', 'frame', 'buy', zcyl(px, py, CM_CORD_Z + 2.05, CM_CORD_Z + 2.55, 3.0, 24) - zcyl(px, py, 70, 90, 1.15, 16),
                      COL['steel'], 'eclip2_3', 'сталь', 'стопорное кольцо DIN 6799 на оси ролика (ред. 0.16f)'))
    parts.append(Part('carriage motor pulley', 'frame', 'buy', zcyl(px, py, CM_CORD_Z - 2.0, CM_CORD_Z + 2.0, pr, 32) - zcyl(px, py, 60, 90, 1.55, 16),
                      COL['buy'], 'pulley10x4_bearing', 'сталь', 'ролик шнура Ø10 на подшипнике (ред. 0.16f)'))
    rm = (CM_R[0] + CM_R[1]) / 2
    a_ = cyl((cx - rm - 0.55, cy, CM_CORD_Z), (px - pr - 0.5, py - 1.5, CM_CORD_Z), 0.4, 8)    # touching the snail and the pulley
    parts.append(Part('carriage motor cord A', 'frame', 'buy', a_, (230, 230, 220), 'cord_dyneema_0_8', 'СВМПЭ',
                      'шнур от улитки к ролику (нарисован на среднем радиусе улитки) (ред. 0.16f)'))
    xl = st.car - P.CAR_HALF - 3.0                                      # the lug's -X face
    parts.append(Part('carriage motor cord', 'frame', 'buy', cyl((px, CM_CORD_Y, CM_CORD_Z), (xl - 0.1, CM_CORD_Y, CM_CORD_Z), 0.4, 8),
                      (230, 230, 220), 'cord_dyneema_0_8', 'СВМПЭ', 'шнур двигателя каретки от ролика к ушку под левой стенкой каретки (ред. 0.16f)', mov='cmcord'))
    return parts


def guide_low():
    """rev. 0.17: the paper guide's lower end -- on the tube's outer face, at its slot"""
    ty, tz, tr = P.TUBE
    a = math.radians(P.TUBE_SLOT)
    return ty + (tr + 0.9) * math.cos(a), tz + (tr + 0.9) * math.sin(a)


def carriage(st):
    parts = []; xc = st.car
    yl, zl = P.CAR_RAIL_LO; yh, zh = P.CAR_RAIL_HI
    prof = geo.CrossSection([geo._ccw(end_plate_profile())])
    for sx in (-1, 1):
        x = xc + sx * P.CAR_HALF
        m = prof.extrude(6).transform(np.array([[0, 0, 1, x - 3], [1, 0, 0, 0], [0, 1, 0, 0]], float))
        m = m - cyl((x - 4, yl, zl), (x + 4, yl, zl), 4.2, 24) - cyl((x - 4, yh, zh), (x + 4, yh, zh), 4.2, 24)
        # rev. 0.14: the pinch rollers' shaft runs in a slot along Y (0.2 mm in front, 1 mm behind for the rubber's wear);
        # a boss on the outer face takes the far hook of its spring
        ry_, rz_ = P.ROLLER[0], P.ROLLER[1]
        m = m - box(x - 4, x + 4, PINCH_Y - PINCH_R - 0.2, PINCH_Y + PINCH_R + 1.0, rz_ - PINCH_R, rz_ + PINCH_R + 0.1)   # rev. 0.16: the shaft lies on the slot's floor (its springs pull it down too)
        xo = x + 3 * sx                                            # outer face
        m = m + cyl((xo - 0.01 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), (xo + 2.0 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), 1.5, 16) - (cyl((xo + 0.7 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), (xo + 1.3 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), 2.5, 16) - cyl((xo + 0.6 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), (xo + 1.4 * sx, PINCH_POST_Y, rz_ - PINCH_POST_DZ), 1.15, 16))   # rev. 0.17a: 2 mm (was 3.5): the line space pawl's 2 lines pass by
        m = m - cyl((x - 4, ry_, rz_), (x + 4, ry_, rz_), 3.05, 20)     # rev. 0.16: the roller's shaft runs through (knobs outside)
        if sx < 0:      # rev. 0.16f: the lug of the carriage motor's cord under the left end plate (the cord pulls toward -X)
            m = m + (box(x - 3, x + 3, CM_CORD_Y - 2.0, CM_CORD_Y + 2.0, CM_CORD_Z - 2.5, 84.5) -
                     cyl((x - 4, CM_CORD_Y, CM_CORD_Z), (x + 4, CM_CORD_Y, CM_CORD_Z), 0.6, 12))
        if sx > 0:      # rev. 0.27: it passes the bell's finger and lever 56 units before the line's end (a dense sweep of the carriage)
            m = m - box(x - 4, x + 4, BELL['H'][1] - 3.3, 111.0, BELL['z'][0] - 1.0, BELL['arm_z'][1] + 3.8)
        parts.append(Part(f'carriage end plate {sx:+d}', 'carriage', 'print', m, COL['carriage'], 'car_end', 'PETG',
                          mov='carriage', note='торцевая стенка каретки; паз оси прижимных роликов и бобышка её пружины (ред. 0.14)' +
                          ('; снизу ушко шнура двигателя каретки (ред. 0.16f)' if sx < 0 else '')))
        for (yy, zz) in ((yl, zl), (yh, zh)):
            bb = cyl((x - 15 * sx - 3 * sx, yy, zz), (x - 3 * sx, yy, zz), 7, 24) - cyl((x - 20 * sx, yy, zz), (x, yy, zz), 4.05, 24)
            parts.append(Part(f'carriage bushing {sx:+d} {zz:.0f}', 'carriage', 'buy', bb, COL['buy'], 'LM8UU', 'сталь',
                              'линейный подшипник LM8UU', mov='carriage'))
    ty, tz, tr = P.TUBE
    tube = cyl((xc - P.CAR_HALF + 3, ty, tz), (xc + P.CAR_HALF - 3, ty, tz), tr, 48) - \
        cyl((xc - P.CAR_HALF + 2, ty, tz), (xc + P.CAR_HALF - 2, ty, tz), tr - 1.5, 48)
    # rev. 0.17: the slot faces the guide's lower end (the sheet's tail goes from the guide into the tube)
    gy, gz = guide_low()
    a_ = math.radians(P.TUBE_SLOT)
    slot = geo.Manifold.batch_hull([cyl((xc - 110, ty, tz), (xc + 110, ty, tz), 0.1, 8),
                                    cyl((xc - 110, ty + 20 * math.cos(a_ - 0.12), tz + 20 * math.sin(a_ - 0.12)), (xc + 110, ty + 20 * math.cos(a_ - 0.12), tz + 20 * math.sin(a_ - 0.12)), 0.1, 8),
                                    cyl((xc - 110, ty + 20 * math.cos(a_ + 0.12), tz + 20 * math.sin(a_ + 0.12)), (xc + 110, ty + 20 * math.cos(a_ + 0.12), tz + 20 * math.sin(a_ + 0.12)), 0.1, 8)])
    tube = tube - (slot - cyl((xc - 120, ty, tz), (xc + 120, ty, tz), tr - 2.0, 32))
    parts.append(Part('paper tube', 'carriage', 'cut', tube, COL['carriage'], 'pipe32x230', 'ПВХ',
                      'труба 30 мм (ПВХ или печать), 230 мм, с прорезью к нижнему концу направляющей; в ней свёрнут хвост листа (ред. 0.17)', mov='carriage'))
    guide = geo.Manifold.batch_hull([cyl((xc - 110, gy, gz), (xc + 110, gy, gz), 0.8, 8),
                                     cyl((xc - 110, 1.0, 150), (xc + 110, 1.0, 150), 0.8, 8)])
    # rev. 0.16a: printed (the drawn strip is 1.6 mm thick; as tin 0.5 mm it was counted at 77 g of steel in the masses)
    parts.append(Part('paper guide', 'carriage', 'print', guide, COL['carriage'], 'paper_guide', 'PETG',
                      'направляющая бумаги — печатная пластина 1,6 мм (ред. 0.16a)', mov='carriage'))
    # rev. 0.14 (physics checks, stage 1): the guide and the rest hung in the air; cheeks on the end plates carry them
    xe0, xe1 = xc - P.CAR_HALF + 3, xc + P.CAR_HALF - 3          # inner faces of the end plates
    for sx, (u0, u1) in ((-1, (xe0, xc - 110)), (1, (xc + 110, xe1))):
        ch = geo.Manifold.batch_hull([cyl((u0, gy, gz), (u1, gy, gz), 1.6, 12), cyl((u0, 1.0, 150), (u1, 1.0, 150), 1.6, 12)])
        ch = ch + box(u0, u1, 6.0, 24.0, 146.0, 158.0)      # the end plate is a frame: the cheek reaches its rim (z > 155)
        parts.append(Part(f'paper guide cheek {sx:+d}', 'carriage', 'print', ch, COL['carriage'], 'guide_cheek', 'PETG',
                          note='щёчка направляющей бумаги на торцевой стенке, винт М3 (ред. 0.14)', mov='carriage'))
    ry, rz, rr = P.ROLLER
    import heightblock as HB_
    parts.append(Part('feed roller', 'carriage', 'buy', rotx(cyl((xc - 110.0, ry, rz), (xc + P.CAR_HALF - 3, ry, rz), rr, 32), HB_.rocker_deg(st) + HB_.lf_deg(st), ry, rz),   # rev. 0.15: rubber from -110 (the detent wheel and rocker left of it); rev. 0.16: turned with the roller
                      (60, 60, 60), 'roller14', 'сталь+резина', 'вал 6 мм с резиновой трубкой 14 мм', mov='carriage'))
    # rev. 0.14 (edge audit): the pinch rollers had no axle -- the registry screwed them to the feed roller, which they
    # touch by a line. Now: a bail as on office typewriters -- a 2 mm steel shaft across the carriage through both
    # rollers (pressed on), its ends in slots of the end plates, two extension springs on the plates' outer faces pull
    # it toward the feed roller (PINCH_N each)
    for sx in (-1, 1):
        parts.append(Part(f'pinch roller {sx:+d}', 'carriage', 'buy',
                          cyl((xc + sx * 80 - 6, PINCH_Y, rz), (xc + sx * 80 + 6, PINCH_Y, rz), 3.5, 24) -
                          cyl((xc + sx * 80 - 7, PINCH_Y, rz), (xc + sx * 80 + 7, PINCH_Y, rz), PINCH_R - 0.05, 16),
                          (60, 60, 60), 'pinch7', 'резина', 'прижимной ролик 7 мм, надет на ось с натягом', mov='carriage'))
    xs0, xs1 = xc - P.CAR_HALF - 3.0 - 3.0, xc + P.CAR_HALF + 3.0 + 3.0
    parts.append(Part('pinch roller shaft', 'carriage', 'buy', cyl((xs0, PINCH_Y, rz), (xs1, PINCH_Y, rz), PINCH_R, 16), COL['steel'],
                      f'rod2x{int(round(xs1 - xs0))}', 'сталь',
                      f'ось прижимных роликов 2 мм, {xs1 - xs0:.0f} мм, концы в пазах торцевых стенок, канавки под пружины и стопорные кольца (ред. 0.14, 0.18e)',
                      mov='carriage'))
    # rev. 0.18e: along its axis only the springs' hooks in its grooves held the shaft (stage 1: at 15 deg sideways the
    # shaft with the rollers slid out): an E-clip on it at the inner face of each end plate
    for sx in (-1, 1):
        xi_ = xc + sx * (P.CAR_HALF - 3.0)
        a0, a1 = sorted((xi_ - sx * 0.05, xi_ - sx * 0.45))
        parts.append(Part(f'pinch roller shaft clip {sx:+d}', 'carriage', 'buy',
                          cyl((a0, PINCH_Y, rz), (a1, PINCH_Y, rz), 1.9, 16) - cyl((a0 - 0.5, PINCH_Y, rz), (a1 + 0.5, PINCH_Y, rz), 0.75, 12),
                          COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 на оси прижимных роликов у внутренней грани торцевой стенки (ред. 0.18e)',
                          mov='carriage'))
    for sx in (-1, 1):
        xsp = xc + sx * (P.CAR_HALF + 3.0 + 1.0)       # rev. 0.17a: 0.6 closer to the plate, 1.8 mm across (was 2.4): the line space
        # pawl's 2 lines' sweep passes 0.2 mm beside it
        A_, B_ = np.array([xsp, PINCH_Y, rz]), np.array([xsp, PINCH_POST_Y, rz - PINCH_POST_DZ]); u_ = (B_ - A_) / np.linalg.norm(B_ - A_); v_ = (0.0, -u_[2], u_[1])
        parts.append(HK.hooked(f'pinch spring {sx:+d}', 'carriage', HK.round_pin(A_, u_, PINCH_R, 0.3), HK.round_pin(B_, -u_, 1.15, 0.3), 1.8, 0.3,
                               (HK.pin(PINCH_R, v_, 0.3, 1.8), HK.pin(1.15, v_, 0.3, 1.8)), 'ext_spring_1_8',
                               f'пружина растяжения 1,8×0,3 мм: петля на оси роликов, петля в канавке бобышки стенки, натяг {P.PINCH_N:.1f} Н', 'carriage'))
    # rack along the back, teeth toward +Y
    rack_y = 110.0
    teeth = []
    pitch = math.pi * 1.0106
    # rev. 0.16j: the basic rack of the 20 deg involute (straight flanks at 20 deg, tooth 0.45 of the pitch at the pitch
    # line, rack_y): the flanks were at 10 deg and would not have run with the pinion's involute; the teeth keep their
    # places (centres at x + pitch / 4), so the pinion's phase stays
    mr_, t20_ = 1.0106, math.tan(math.radians(20.0))
    for i in range(int(230 / pitch)):
        x = xc - 115 + i * pitch + pitch * 0.25
        hw = 0.225 * pitch
        teeth.append(geo.CrossSection([geo._ccw([(x - hw - 1.25 * mr_ * t20_, rack_y - 1.25 * mr_), (x + hw + 1.25 * mr_ * t20_, rack_y - 1.25 * mr_),
                                                 (x + hw - mr_ * t20_, rack_y + mr_), (x - hw + mr_ * t20_, rack_y + mr_)])]))
    rack = box(xc - 115, xc + 115, rack_y - 7, rack_y - 1.2, P.CAR_RAIL_LO[1] - 2, P.CAR_RAIL_LO[1] + 4)
    rack = rack + CrossSection.batch_boolean(teeth, OpType.Add).extrude(6).translate((0, 0, P.CAR_RAIL_LO[1] - 2))
    rack = rack + box(xc - P.CAR_HALF - 3, xc - 115, P.CAR_RAIL_HI[0] + 6, rack_y - 1.2, P.CAR_RAIL_LO[1] - 2, P.CAR_RAIL_LO[1] + 4)
    rack = rack + box(xc + 115, xc + P.CAR_HALF + 3, P.CAR_RAIL_HI[0] + 6, rack_y - 1.2, P.CAR_RAIL_LO[1] - 2, P.CAR_RAIL_LO[1] + 4)
    parts.append(Part('carriage rack', 'carriage', 'print', rack, COL['carriage'], 'rack', 'PETG',
                      note='модуль 1,0106 мм; печатается целиком, по диагонали стола', mov='carriage'))
    parts += margins(st, rack_y)
    parts += roller_knobs(st) + return_lever(st)
    # paper: from the guide up past the print line, round the roller onto the rest. rev. 0.16a: out of the nip (the pinch
    # rollers in front, at the roller's axis) the sheet would stand straight up in front of the rest; the deflector turns
    # it round the roller to SHEET_WRAP, where it leaves the roller along the rest's slope. The path is fixed: the rocker
    # and the line feed turn the roller and the sheet runs along it (before 0.16a the whole strip was let down).
    pts = paper_path(xc)
    pap = box(xc - 108, xc + 108, 0.0, 0.1, 150, rz)
    # rev. 0.17: below the print line the sheet runs down the guide into the tube's slot and lies coiled in the tube
    tail = [(0.05, 150.0), (1.0 + 0.9, 150.0 - 0.6)] + [(guide_low()[0] + 0.9 * math.cos(math.radians(P.TUBE_SLOT + 90)) * 0, guide_low()[1] + 0.9)]
    ty_, tz_, tr_ = P.TUBE
    for k in range(0, 31):                         # one and a half turns, from 12.5 mm down to 9.5
        a_ = math.radians(P.TUBE_SLOT + 180.0 + 18.0 * k)
        r_ = 12.5 - 3.0 * k / 30
        tail.append((ty_ + r_ * math.cos(a_ - math.pi), tz_ + r_ * math.sin(a_ - math.pi)))
    for a, b in zip(tail[:-1], tail[1:]):
        pap = pap + geo.Manifold.batch_hull([box(xc - 108, xc + 108, a[0] - 0.05, a[0] + 0.05, a[1] - 0.05, a[1] + 0.05),
                                             box(xc - 108, xc + 108, b[0] - 0.05, b[0] + 0.05, b[1] - 0.05, b[1] + 0.05)])
    for a, b in zip(pts[:-1], pts[1:]):
        pap = pap + geo.Manifold.batch_hull([box(xc - 108, xc + 108, a[0] - 0.05, a[0] + 0.05, a[1] - 0.05, a[1] + 0.05),
                                             box(xc - 108, xc + 108, b[0] - 0.05, b[0] + 0.05, b[1] - 0.05, b[1] + 0.05)])
    parts.append(Part('paper', 'paper', 'ref', pap, COL['paper'], None, mov='carriage'))
    for q in deflector(P.CAR_X_START):          # built at the carriage's start and moved: the same vertices in every state
        q.mesh = q.mesh.translate((xc - P.CAR_X_START, 0, 0))
        parts.append(q)
    parts.append(Part('paper rest', 'carriage', 'print', rotx(box(xc - 100, xc + 100, ry + 6, ry + 80, rz + rr - 2.5, rz + rr - 0.5), 25, ry, rz + rr),
                      COL['carriage'], 'paper_rest', 'PETG', mov='carriage', printable=lambda: box(0, 200, 0, 74, 0, 2)))
    for sx, (u0, u1) in ((-1, (xc - P.CAR_HALF + 3, xc - 100)), (1, (xc + 100, xc + P.CAR_HALF - 3))):   # rev. 0.14
        arm = rotx(box(u0, u1, ry + 6, ry + 40, rz + rr - 6.0, rz + rr - 0.5), 25, ry, rz + rr)
        parts.append(Part(f'paper rest arm {sx:+d}', 'carriage', 'print', arm, COL['carriage'], 'rest_arm', 'PETG',
                          note='кронштейн подставки бумаги на торцевой стенке (ред. 0.14)', mov='carriage'))
    return parts


# ------------------------------------------------------------------ rev. 0.16a: the paper deflector
SHEET_WRAP = 90.0 - 25.0       # deg from the nip round the roller: there the roller's tangent has the rest's slope
DEFL_GAP = 2.0                 # the deflector's inner face over the roller's surface
DEFL_A0 = 30.0                 # its front end, deg from the nip (over the pinch rollers, 1.8 mm clear of them)
DEFL_RUN = 10.0                # its straight end along the rest's slope, from the end of the arc
DEFL_T = 1.2                   # rev. 0.16a: printed PETG, three perimeters of a 0.4 mm nozzle (paper presses it with grams)


def paper_path(xc, step=5.0, rest_len=86.0):
    """rev. 0.16a: the sheet's path past the nip as [(y, z)]: round the roller to SHEET_WRAP, then along the rest's
    slope, tangent to the roller (about 1 mm over the rest's face, to its end)."""
    ry, rz, rr = P.ROLLER
    pts = [(ry - rr * math.cos(math.radians(a)), rz + rr * math.sin(math.radians(a)))
           for a in np.arange(0.0, SHEET_WRAP + 1e-9, step)]
    if pts[-1] != (ry - rr * math.cos(math.radians(SHEET_WRAP)), rz + rr * math.sin(math.radians(SHEET_WRAP))):
        a = math.radians(SHEET_WRAP); pts.append((ry - rr * math.cos(a), rz + rr * math.sin(a)))
    k = math.radians(25.0)
    y, z = pts[-1]
    pts.append((y + rest_len * math.cos(k), z + rest_len * math.sin(k)))
    return pts


def deflector_profile(r, a0=DEFL_A0, run=DEFL_RUN, step=5.0):
    """Centre line of the deflector at radius r about the roller's axis: arc from a0 to SHEET_WRAP, then straight."""
    ry, rz, rr = P.ROLLER
    pts = [(ry - r * math.cos(math.radians(a)), rz + r * math.sin(math.radians(a)))
           for a in list(np.arange(a0, SHEET_WRAP, step)) + [SHEET_WRAP]]
    k = math.radians(25.0)
    y, z = pts[-1]
    return pts + [(y + run * math.cos(k), z + run * math.sin(k))]


def _swept(x0, x1, pts, rad):
    m = None
    for a, b in zip(pts[:-1], pts[1:]):
        h = geo.Manifold.batch_hull([cyl((x0, a[0], a[1]), (x1, a[0], a[1]), rad, 12), cyl((x0, b[0], b[1]), (x1, b[0], b[1]), rad, 12)])
        m = h if m is None else m + h
    return m


def deflector(xc):
    """rev. 0.16a: the paper deflector -- a printed strip over the feed roller, DEFL_GAP off its surface, from just over the
    pinch rollers round to SHEET_WRAP and on along the rest's slope over the rest's front edge; it turns the sheet out of
    the nip back over the roller onto the rest. Its ends lie in cheeks on the end plates (as the paper guide's)."""
    rr = P.ROLLER[2]
    rc = rr + DEFL_GAP + DEFL_T / 2
    # rev. 0.16d: the ends go 1.5 mm into slots of the cheeks (the cheeks are printed with the end plates now): the end
    # plates hold the deflector, no screw (a strip of 1.2 mm took none)
    out = [Part('paper deflector', 'carriage', 'print', _swept(xc - 111.5, xc + 111.5, deflector_profile(rc), DEFL_T / 2), COL['carriage'],
                'deflector', 'PETG', 'отклонитель бумаги — изогнутая по валику пластина 1,2 мм; концы в пазах щёчек стенок каретки (ред. 0.16a, 0.16d)', mov='carriage')]
    xe0, xe1 = xc - P.CAR_HALF + 3, xc + P.CAR_HALF - 3          # inner faces of the end plates
    for sx, (u0, u1) in ((-1, (xe0, xc - 110)), (1, (xc + 110, xe1))):
        # rev. 0.16d: round the deflector's line (walls of 1.3 mm each side of the slot; 0.7 mm over the feed roller)
        ch = _swept(u0, u1, deflector_profile(rc), 1.9)
        out.append(Part(f'paper deflector cheek {sx:+d}', 'carriage', 'print', ch, COL['carriage'], 'deflector_cheek', 'PETG',
                        note='щёчка отклонителя бумаги на торцевой стенке, паз под конец отклонителя (ред. 0.16a, 0.16d)', mov='carriage'))
    return out


# ------------------------------------------------------------------ rev. 0.16: roller knobs, the return lever with line feed
# A lever on the left end plate, as on office typewriters: pushed to the right it first turns the roller one line, then
# meets its stop and takes the carriage back to the left margin. Its short arm moves a rack on the plate's outer face
# that turns a pinion free on the roller's shaft (rev. 0.16b: the lever reaches toward the typist and turns about a
# vertical pin; the rack lies over the pinion and goes back); a pawl on the pinion drives a ratchet fixed on the shaft. At rest the
# pawl's tail lies under a shield on the plate and its nose stands clear of the ratchet, so the roller turns freely either
# way by the shift rocker or by the knobs; after 3 deg the tail leaves the shield, the nose drops into a tooth and the
# pinion takes the roller four notches of the detent wheel (heightblock.py) round, a line; then the rack meets its stop
# and the lever pushes the carriage. Let go, the rack's spring takes the lever back, the pawl clicks back over the
# ratchet onto the shield, the roller stays in its notch.
RL_A = (-163.0, 17.0, 348.0)          # the lever's pivot (x - xc, y, z of the plate), rev. 0.16b: a vertical pin
RL_BEND_Y = -42.0                      # rev. 0.16b: the arm bends down in front of the carriage (clear of the guide turned 30 deg)
RL_GRIP = (-105.0, 300.0)              # rev. 0.16b: the arm's end (y, z): the grip toward the typist
LS_X = (-137.0, -127.0)                # pinion and rack along X (x - xc)
LS_RAT_X = (-126.5, -124.5)            # the ratchet and the pawl's plane
PAWL_HUB_IN = 0.47                     # rev. 0.16h: the line space pawl's hub reaches this far toward the pinion
LS_PIN_Y = RL_A[1]                     # rev. 0.16b: the rack's pin at rest, on the lever's line
LS_RACK_Y = (-19.0, 20.0)              # rev. 0.16b: the rack at rest (over the pinion, it goes back for a line)
LS_RACK_SHIFT = 0.23                   # rev. 0.17a: the rack's teeth moved along +Y onto the pinion's flank (backlash at rest)
LS_SPRING_SOLID = 6.0                  # rev. 0.16b: room for the return spring squeezed at full stroke
LS_PAWL_ROT = 0.0                      # (the pawl and its shield turned further on about the roller: not needed, kept 0)
LS_PAWL_A = 70.0                       # the pawl's pin on the pinion at rest: radius 8.5, 70 deg from +Y toward +Z
LS_SPRING_N = 1.5                      # its preload: the rack and the lever's weight, the pawl's spring


def _at_car(fn):
    """rev. 0.16: build at the carriage's start and move the finished meshes along X: the same vertices in every state
    (the physics snapshot fits each part's pose by its vertices)."""
    import dataclasses
    def wrap(st):
        dx = st.car - P.CAR_X_START
        # rev. 0.16a: the copy reads every field of the state; not a dependency of the builder (its own reads of the
        # copy are recorded as usual)
        rec = _READS.pop() if _READS else None
        try:
            s2 = dataclasses.replace(st, car=P.CAR_X_START)
        finally:
            if rec is not None:
                _READS.append(rec)
        out = fn(s2)
        for q in out:
            q.mesh = q.mesh.translate((dx, 0, 0))
        return out
    return wrap


@_at_car
def roller_knobs(st):
    import heightblock as HB
    xc = st.car; ry, rz, rr = P.ROLLER
    psi = HB.rocker_deg(st) + HB.lf_deg(st)
    out = []
    for sx, (k0, k1) in ((-1, KNOB_X), (1, (128.0, 140.0))):
        kn = cyl((xc + k0, ry, rz), (xc + k1, ry, rz), 11.0, 48)
        ki0, ki1 = (k0 + 2.0, k1 + 0.01) if sx < 0 else (k0 - 0.01, k1 - 2.0)          # rev. 0.16: a cup, open toward the plate
        kn = kn - (cyl((xc + ki0, ry, rz), (xc + ki1, ry, rz), 9.0, 48) - cyl((xc + ki0 - 1, ry, rz), (xc + ki1 + 1, ry, rz), 4.5, 24))
        for j in range(12):                                  # knurl: twelve flutes
            a = 2 * math.pi * j / 12
            kn = kn - cyl((xc + k0 - 1, ry + 11.6 * math.cos(a), rz + 11.6 * math.sin(a)), (xc + k1 + 1, ry + 11.6 * math.cos(a), rz + 11.6 * math.sin(a)), 1.4, 10)
        if sx > 0:
            out.append(Part('feed roller shaft right', 'carriage', 'buy', rotx(cyl((xc + P.CAR_HALF - 3.0, ry, rz), (xc + k1 - 1.0, ry, rz), 3.0, 20), psi, ry, rz),
                            COL['steel'], 'rod6x24', 'сталь', 'правый конец вала валика: через стенку в ручку (ред. 0.16)', mov='roller'))
        out.append(Part(f'roller knob {sx:+d}', 'carriage', 'print', rotx(kn, psi, ry, rz), (60, 62, 70), 'roller_knob', 'PETG',
                        note='ручка валика Ø22 с рифлением, чашкой, на валу с винтом на лыске (ред. 0.16)', mov='roller'))
    return out


def ls_stroke(st):
    import heightblock as HB
    return min(1.0, max(0.0, st.ret_lever)) * HB.ls_stroke_n(st.line_space)       # rev. 0.17a: to the selector's stop


@_at_car
def return_lever(st):
    import heightblock as HB
    parts = []
    xc = st.car; ry, rz, rr = P.ROLLER
    xA, yA, zA = xc + RL_A[0], RL_A[1], RL_A[2]
    x0, x1 = xc + LS_X[0], xc + LS_X[1]
    xs = (x0 + x1) / 2                                       # the rack's centre line (its top pin)
    s = ls_stroke(st)
    a_pin = -math.degrees(s / HB.LS_R)                       # the pinion turns with the rack all the way
    yp = ry + HB.LS_R                                        # pitch line of the rack (behind the pinion: the shuttle passes in front)
    m_ = 1.0
    phase0 = math.pi / 9                                     # a gap of the pinion faces a rack tooth on the line of centres (rev. 0.16b: over it)
    pin = gear_x(18, m_, ry, rz, x0, x1 - x0, phase0)
    pin = pin + cyl((x1 - 0.01, ry, rz), (x1 + 0.5, ry, rz), 5.0, 24)          # a boss: the pawl's plane clears the face
    pin = pin - cyl((x0 - 1, ry, rz), (x1 + 1, ry, rz), 3.1, 20)
    parts.append(Part('line space pinion', 'carriage', 'print', rotx(pin, a_pin, ry, rz), COL['carriage'], 'ls_pinion', 'PETG',
                      note='шестерня перевода строки m1 z18, свободно на валу валика; на ней собачка храповика (ред. 0.16)', mov='lspin'))
    # rev. 0.16h (axial stops): the pinion could slide 3 mm along the shaft toward the knob -- a spacer tube between them
    parts.append(Part('line space pinion spacer', 'carriage', 'buy', cyl((x0 - 2.95, ry, rz), (x0 - 0.05, ry, rz), 4.5, 24) - cyl((x0 - 4, ry, rz), (x0 + 1, ry, rz), 3.05, 20),
                      COL['steel'], 'tube9x6_1x2_9', 'сталь', 'дистанционная втулка на валу валика между ручкой и шестернёй перевода строки (ред. 0.16h)', mov='roller'))
    # ratchet on the shaft (39 saw teeth, the steep face toward the feed), turned with the roller
    rat_pts = []
    for k in range(HB.LS_RATCHET):
        a0 = 2 * math.pi * k / HB.LS_RATCHET
        da = 2 * math.pi / HB.LS_RATCHET
        rat_pts += [(ry + 5.4 * math.cos(a0), rz + 5.4 * math.sin(a0)), (ry + 6.5 * math.cos(a0 + 0.02), rz + 6.5 * math.sin(a0 + 0.02)),
                    (ry + 6.5 * math.cos(a0 + 0.35 * da), rz + 6.5 * math.sin(a0 + 0.35 * da))]
    rat = CrossSection([geo._ccw(rat_pts)]).extrude(LS_RAT_X[1] - LS_RAT_X[0]).transform(
        np.array([[0, 0, 1, xc + LS_RAT_X[0]], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    rat = rat - cyl((xc + LS_RAT_X[0] - 1, ry, rz), (xc + LS_RAT_X[1] + 1, ry, rz), 3.05, 20)
    import heightblock as HB_
    psi = HB_.rocker_deg(st) + HB_.lf_deg(st)
    parts.append(Part('line space ratchet', 'carriage', 'print', rotx(rat, psi, ry, rz), COL['carriage'], 'ls_ratchet', 'PETG',
                      note=f'храповик перевода строки на валу валика, {HB.LS_RATCHET} зуба (втрое против фиксатора), на лыске вала D-образным отверстием с натягом (ред. 0.16; 0.18e: винту в диске 2 мм места нет)', mov='roller'))
    # the pawl on its pin (drawn lifted: nose 0.3 mm over the teeth, tail under the shield)
    pa = math.radians(LS_PAWL_A)
    P_ = (ry + 8.5 * math.cos(pa), rz + 8.5 * math.sin(pa))
    na = math.radians(LS_PAWL_A + 30.0)
    N_ = (ry + 7.3 * math.cos(na), rz + 7.3 * math.sin(na))
    T_ = (P_[0] + 0.8 * (P_[0] - N_[0]), P_[1] + 0.8 * (P_[1] - N_[1]))
    xr0, xr1 = xc + LS_RAT_X[0], xc + LS_RAT_X[1]
    pw = geo.Manifold.batch_hull([cyl((xr0, *N_), (xr1, *N_), 0.6, 10), cyl((xr0, *P_), (xr1, *P_), 1.6, 16)]) + \
        geo.Manifold.batch_hull([cyl((xr0, *P_), (xr1, *P_), 1.6, 16), cyl((xr0, *T_), (xr1, *T_), 0.9, 10)])
    pw = pw + cyl((xr0 - PAWL_HUB_IN, *P_), (xr0 + 0.1, *P_), 1.6, 16)   # rev. 0.16h: the hub out to the pinion (0.52 mm of play)
    pw = pw - cyl((xr0 - 1, *P_), (xr1 + 1, *P_), 0.8, 10)
    pp = cyl((x1 - 1.5, *P_), (xr1 + 1.3, *P_), 0.75, 10)          # rev. 0.17a: 0.4 shorter (the 2 lines' sweep passes the left pinch spring)          # rev. 0.16e: 1 mm longer -- the pawl's spring sits on it; 0.16h: 0.4 more, the clip
    parts.append(Part('line space pawl', 'carriage', 'print', rotx(pw, a_pin + LS_PAWL_ROT, ry, rz), COL['pin'], 'ls_pawl', 'PETG',
                      note='собачка на шестерне; пружинка прижимает её к храповику, хвост лежит под щитком (ред. 0.16)', mov='lspin'))
    parts.append(Part('line space pawl pin', 'carriage', 'buy', rotx(pp, a_pin + LS_PAWL_ROT, ry, rz), COL['steel'], 'pin1_5x5', 'сталь',
                      'ось собачки 1,5 мм, запрессована в шестерню', mov='lspin'))
    # rev. 0.16h: an E-clip on the pin beside the pawl (it slid 1.75 mm along the pin into its spring)
    parts.append(Part('line space pawl clip', 'carriage', 'buy', rotx(cyl((xr1 + 0.05, *P_), (xr1 + 0.45, *P_), 1.3, 16) - cyl((xr1, *P_), (xr1 + 1, *P_), 0.6, 10), a_pin + LS_PAWL_ROT, ry, rz),
                      COL['steel'], 'eclip1_2', 'сталь', 'стопорное кольцо DIN 6799 на оси собачки перевода строки (ред. 0.16h)', mov='lspin'))
    # rev. 0.16e (springs): a torsion coil on the pin's free end beside the pawl, one leg on the pawl, the other on the pinion's pin
    parts.append(spring('line space pawl spring', 'carriage', T_pt(lambda m_: rotx(m_, a_pin + LS_PAWL_ROT, ry, rz), (xr1 + 0.5, *P_)),
                        T_pt(lambda m_: rotx(m_, a_pin + LS_PAWL_ROT, ry, rz), (xr1 + 1.1, *P_)), 1.05, 'spring_t_2_1',
                        'пружина кручения 2,1×0,25 мм на оси собачки перевода строки, ножка на собачке, 0,2 Н (ред. 0.16e)',
                        'lspin', wire=0.25))
    tr = 0.935                                  # rev. 0.16h (was 0.98): the tail lies on the shield at rest (0.02 mm) -- at 0.98 the spring
    # put the nose on the ratchet first (0.75 deg against 1.5): the shield did not hold the pawl off the teeth
    sh = box(xc - 126.7, xc - 121.0, T_[0] - 2.0, T_[0] + 3.0, T_[1] + tr, P.ROLLER[1] + 12.0) + \
        box(xc - 123.0, xc - 121.0, T_[0] - 2.0, T_[0] + 3.0, P.ROLLER[1] + 6.0, P.ROLLER[1] + 12.0)
    parts.append(Part('line space shield', 'carriage', 'print', sh, COL['carriage'], 'ls_shield', 'PETG',
                      note='щиток собачки на левой стенке: в покое держит её над храповиком (ред. 0.16)', mov='carriage'))
    # rev. 0.16b: the lever is an arm reaching toward the typist, turning about a vertical pin, as on office typewriters
    # (pushed to the right, as before: the same push then takes the carriage back). The rack lies on top of the pinion
    # and goes back (+Y) for a line -- the same turn of the pinion as the old rack behind it going down.
    pz = rz + HB.LS_R                                        # pitch line of the rack (over the pinion)
    yP = LS_PIN_Y                                            # the rack's pin at rest (into the lever's slot)
    yr0, yr1 = LS_RACK_Y                                     # the rack at rest
    yr0 = min(yr0, ry - HB.LS_STROKE - 5.0)                  # rev. 0.18: to its last tooth -- at 1.5 and 2 lines the teeth ran past it
    zb = pz + 1.25                                           # the rack's underside (its teeth below)
    rk = box(x0, x1, yr0, yr1, zb, zb + 2.75)
    pitch = math.pi * m_
    tw = 0.40 * pitch; t20 = math.tan(math.radians(20.0))
    teeth = []
    k0, k1 = int(math.floor((ry - HB.LS_STROKE - 4.0 - ry) / pitch)), int(math.ceil(4.0 / pitch))
    for k in range(k0, k1 + 1):
        yc = ry + k * pitch + LS_RACK_SHIFT
        teeth.append([(yc - tw / 2 - 1.25 * t20, zb), (yc + tw / 2 + 1.25 * t20, zb), (yc + tw / 2 - m_ * t20, pz - m_), (yc - tw / 2 + m_ * t20, pz - m_)])
    tcs = CrossSection([geo._ccw(t) for t in teeth])
    rk = rk + tcs.extrude(x1 - x0 - 3.0).transform(np.array([[0, 0, 1, x0 + 1.0], [1, 0, 0, 0], [0, 1, 0, 0]], float))     # 7 mm: clear of the pawl's pin
    zg0, zg1 = zb + 2.75 + 0.3, zb + 2.75 + 3.3               # the guide's top plate over the rack
    # rev. 0.16b (order of assembly): the pin with its collar is a stepped steel pin of its own, pressed into the rack
    # through the guide's slot once the rack is in (one piece with the rack, the rack could not be put under the guide:
    # its body under the top plate, the collar over it, the slot closed at both ends -- they are the stroke's stops)
    pin_ = cyl((xs, yP, zb + 1.0), (xs, yP, zg1 + 4.0), 1.5, 12)                   # the pin: through the slot and the lever's slot
    pin_ = pin_ + cyl((xs, yP, zg1 + 0.05), (xs, yP, zg1 + 1.0), 2.6, 16)         # its collar on the guide: the rack hangs on it
    rk = rk - cyl((xs, yP, zb + 1.0), (xs, yP, zb + 4.0), 1.5, 12)
    # rev. 0.26: the return spring, 41 mm long and 2.6 thick, would buckle out of the open channel: it is threaded on a rod from the
    # guide's back wall, which goes into a bore of the rack beside the pin as the rack comes back
    xsp, zcs = x1 - 2.0, zb + 1.375; ytip = yr1 - 4.0
    rk = rk - cyl((xsp, ytip - HB.LS_STROKE - 1.0, zcs), (xsp, yr1 + 1.0, zcs), 0.75, 16)
    parts.append(Part('line space rack', 'carriage', 'print', rk.translate((0, s, 0)), COL['carriage'], 'ls_rack', 'PETG',
                      note='рейка перевода строки m1 поверх шестерни; в ней с натягом ступенчатый штифт, который висит буртиком на направляющей и идёт в паз рычага; концы паза — упоры хода (ред. 0.16b)', mov='lsrack'))
    parts.append(Part('line space rack pin', 'carriage', 'buy', pin_.translate((0, s, 0)), COL['steel'], 'pin3_step', 'сталь',
                      'ступенчатый штифт рейки 3 мм с буртиком 5,2×0,95: запрессовывается в рейку сквозь паз направляющей (ред. 0.16b)', mov='lsrack'))
    # the guide: a top plate with the pin's slot, two lips at the sides, a back wall for the spring, a foot on the plate's
    # top edge (two M3 screws); the inner lip stops short of the pawl's shield
    yg0 = LS_RACK_Y[0]                                       # rev. 0.18: the guide as before (the rack's longer front is out of it at rest)
    yw = yr1 + HB.LS_STROKE + LS_SPRING_SOLID                # the spring's back wall
    g = box(x0 - 2.5, x1 + 2.5, yg0 - 2.0, yw + 2.0, zg0, zg1)
    g = g + box(x0 - 2.5, x0 - 0.3, yg0 - 2.0, yw + 2.0, zb - 0.25, zg0)
    for ya, yb in ((yg0 - 2.0, 9.5), (17.5, yw + 2.0)):
        g = g + box(x1 + 0.3, x1 + 2.5, ya, yb, zb - 0.25, zg0)
    g = g + box(x0 - 0.3, x1 + 0.3, yw, yw + 2.0, zb - 0.25, zg0)
    g = g + box(x1 + 2.5, xc - 115.3, 22.0, yw + 2.0, P.ROLLER[1] + 12.0, zg1)
    g = g - box(xs - 1.6, xs + 1.6, yP - 1.5, yP + HB.LS_STROKE + 1.5, zg0 - 1, zg1 + 1)
    # rev. 0.17a: the line spacing selector -- a stop block on the guide's top before the pin's collar, its peg in one of
    # four holes beside the slot (0, 1, 1 1/2, 2 lines); the collar meets the block's face, the lever then takes the carriage
    SEL = dict(len=5.0, w=3.4, h=0.95, peg=(2.5, 0.9), rc=2.6)
    for n_ in HB.LS_LINES:
        yf_ = yP + HB.ls_stroke_n(n_) + SEL['rc']
        g = g - zcyl(xs + SEL['peg'][0] + 0.9, yf_ + SEL['len'] / 2, zg0 - 1, zg1 + 1, SEL['peg'][1] + 0.05, 12)
    yf = yP + HB.ls_stroke_n(st.line_space) + SEL['rc']
    sel = box(xs - SEL['w'], xs + SEL['w'] + 1.4, yf, yf + SEL['len'], zg1 + 0.02, zg1 + SEL['h']) + \
        zcyl(xs + SEL['peg'][0] + 0.9, yf + SEL['len'] / 2, zg0 + 0.3, zg1 + 0.1, SEL['peg'][1], 12)
    parts.append(Part('line space selector', 'carriage', 'print', sel, (200, 60, 60), 'ls_selector', 'PETG',
                      note='переключатель интервала: упор на направляющей перед буртиком штифта рейки, шпенёк в одном из четырёх '
                           'отверстий у паза — 0, 1, 1½ или 2 строки (ред. 0.17a)', mov='lssel'))
    parts.append(Part('line space guide', 'carriage', 'print', g, COL['carriage'], 'ls_guide', 'PETG',
                      note='направляющая рейки над шестерней, на верхней кромке левой стенки, два винта М3; паз штифта рейки — упоры хода (ред. 0.16b)', mov='carriage'))
    # the lever: a plate of Д16Т 2 mm in the XY plane on a vertical pin at A; the short arm to +X with a slot for the
    # rack's pin; the long arm toward the typist, bent down in front of the carriage, the grip at its end
    d0 = xs - xA
    th = math.degrees(math.atan2(s, d0))
    zl0, zl1 = zg1 + 1.5, zg1 + 3.5
    r_pin = math.hypot(d0, HB.LS_STROKE)                     # rev. 0.17a: the pin's farthest place along the arm (2 lines)
    lv = box(xA - 3.0, xA + r_pin + 3.0, yA - 3.0, yA + 3.0, zl0, zl1) + zcyl(xA, yA, zl0, zl1, 4.5, 24)
    yb_, zt = RL_BEND_Y, RL_GRIP[1]
    yt = RL_GRIP[0]
    lv = lv + box(xA - 3.0, xA + 3.0, yb_, yA, zl0, zl1)
    lv = lv + geo.Manifold.batch_hull([box(xA - 3.0, xA + 3.0, yb_, yb_ + 0.01, zl0, zl1), box(xA - 3.0, xA + 3.0, yt + 12.0, yt + 12.01, zt - 1.0, zt + 1.0)])
    lv = lv + box(xA - 3.0, xA + 3.0, yt - 8.0, yt + 12.01, zt - 1.0, zt + 1.0)                     # the end, straight, into the grip
    lv = lv - box(xA + d0 - 1.6, xA + r_pin + 1.6, yA - 1.55, yA + 1.55, zl0 - 1, zl1 + 1) - zcyl(xA, yA, zl0 - 1, zl1 + 1, 1.55, 16)
    lv = lv - zcyl(xA, yt - 2.0, zt - 2.0, zt + 2.0, 1.65, 16)          # rev. 0.16b: the hole for the grip's screw
    parts.append(Part('return lever', 'carriage', 'cut', rotz(lv, th, xA, yA), (200, 60, 60), 'return_lever', 'Д16Т',
                      note='рычаг возврата каретки и перевода строки: лист Д16Т 2 мм, рука к пишущему с отгибом вниз; ход около 30° до упора рейки, дальше ведёт каретку (ред. 0.16b)', mov='retlever'))
    grip = cyl((xA, yt + 4.0, zt), (xA, yt - 14.0, zt), 6.0, 24) - box(xA - 3.05, xA + 3.05, yt - 8.05, yt + 4.05, zt - 1.05, zt + 1.05)
    # rev. 0.16b: no glue -- an M3 from the top through the grip and the arm's end into an insert in the grip's lower half
    # (a counterbore for the head, a hole for the shank, a bore for the insert M3 x 4)
    ys = yt - 2.0
    grip = grip - zcyl(xA, ys, zt + 3.5, zt + 7.0, 2.9, 24) - zcyl(xA, ys, zt - 1.0, zt + 4.0, 1.65, 16) - zcyl(xA, ys, zt - 5.5, zt - 1.0, 2.0, 16)
    parts.append(Part('return lever grip', 'carriage', 'print', rotz(grip, th, xA, yA), (60, 62, 70), 'ret_grip', 'PETG',
                      note='грибок рычага возврата на конце руки: винт М3 сверху сквозь руку во вставку М3×4 в грибке (ред. 0.16b)', mov='retlever'))
    br = box(xA - 4.0, x0 - 2.5, yA - 4.0, yA + 4.0, zg0, zg1) + zcyl(xA, yA, zg0, zg1, 4.5, 24)
    br = br - zcyl(xA, yA, zg0 - 1, zg1 + 1, 1.55, 16)
    parts.append(Part('return lever bracket', 'carriage', 'print', br, COL['carriage'], 'ret_lever_br', 'PETG',
                      note='кронштейн оси рычага: выносит ось на 31 мм влево от рейки, к направляющей двумя винтами М3 (ред. 0.16b)', mov='carriage'))
    parts.append(Part('return lever pivot', 'carriage', 'buy', zcyl(xA, yA, zg0 - 1.6, zl1 + 0.6, 1.5, 16), COL['steel'], 'pin3x15', 'сталь',
                      'ось рычага 3 мм, вертикальная, с канавками под стопорные кольца', mov='carriage'))
    # rev. 0.16h (axial stops): the grooves were there, the clips and the spacer were not -- the lever (with its grip,
    # 9 g) lay on the rack's pin 0.5 mm down and could slide up off the pin: a spacer on the bracket under the lever, an
    # E-clip over it, one under the bracket for the pin itself
    parts.append(Part('return lever spacer', 'carriage', 'buy', zcyl(xA, yA, zg1 + 0.05, zl0 - 0.05, 3.0, 20) - zcyl(xA, yA, zg1 - 1, zl0 + 1, 1.55, 16),
                      COL['steel'], 'tube6x3_1x1_4', 'сталь', 'дистанционная втулка на оси рычага возврата, между кронштейном и рычагом (ред. 0.16h)', mov='carriage'))
    for nm_, z0_, z1_ in (('return lever clip', zl1 + 0.05, zl1 + 0.45), ('return lever pivot clip', zg0 - 0.45, zg0 - 0.05)):
        parts.append(Part(nm_, 'carriage', 'buy', zcyl(xA, yA, z0_, z1_, 3.0, 20) - zcyl(xA, yA, z0_ - 1, z1_ + 1, 1.15, 16),
                          COL['steel'], 'eclip2_3', 'сталь', 'стопорное кольцо DIN 6799 на оси рычага возврата (ред. 0.16h)', mov='carriage'))
    # the return spring: a compression spring behind the rack, against the guide's back wall; it holds the rack's pin on
    # the slot's front end and takes the rack and the lever back
    parts.append(Part('return lever spring rod', 'carriage', 'buy', cyl((xsp, ytip, zcs), (xsp, yw + 1.8, zcs), 0.6, 16), COL['steel'], f'rod1_2x{yw + 1.8 - ytip:.0f}', 'сталь',
                      'направляющий пруток пружины 1,2 мм, запрессован в заднюю стенку направляющей, входит в отверстие рейки (ред. 0.26)', mov='carriage'))
    parts.append(Part('return lever spring', 'carriage', 'buy', cyl((xsp, yr1 + s, zcs), (xsp, yw, zcs), 1.3, 16) - cyl((xsp, yr1 + s - 1, zcs), (xsp, yw + 1, zcs), 0.9, 12),
                      COL['steel'], 'comp_spring_2_6x24', 'сталь',
                      f'пружина сжатия 2,6 мм за рейкой, в направляющей: возврат рейки и рычага, поджатие {LS_SPRING_N:.1f} Н (ред. 0.16b)', mov='lsS'))
    return parts


# ------------------------------------------------------------------ rev. 0.11: margins and the print point indicator
# Two margin stops clip onto the carriage rack (one tooth = 6 u = 3.175 mm: the margins go in 6 u steps); a fixed
# abutment over the rack, on the escapement bracket, stands between them. On the return the left stop meets the
# abutment's left face: the line starts there. While typing the carriage goes -X and the right stop comes to the
# abutment's right face: the carriage cannot feed past the line's end.
MARGIN_W = 6.0                    # stop length along X
RACK_PITCH = math.pi * 1.0106
# abutment faces (x, fixed), put on the rack's tooth grid so that the stops at the default margins (the full line,
# CAR_X_START .. CAR_X_END) touch them exactly
MARGIN_AB = (MARGIN_W + P.CAR_X_START - 115.0 + round((18.0 - MARGIN_W - P.CAR_X_START + 115.0) / RACK_PITCH) * RACK_PITCH,
             P.CAR_X_END - 115.0 + round((23.0 - P.CAR_X_END + 115.0) / RACK_PITCH) * RACK_PITCH)


def margin_rel(st, side):
    """x of a stop's left end relative to the carriage (on a whole tooth of the rack)."""
    rel = MARGIN_AB[0] - MARGIN_W - st.margin_l if side == 'L' else MARGIN_AB[1] - st.margin_r
    k = round((rel + 115.0) / RACK_PITCH)
    return -115.0 + k * RACK_PITCH


def margins(st, rack_y):
    """rev. 0.11: a margin strip on top of the carriage rack (notches every rack tooth on its top), two stops that
    straddle it (a tongue in a notch, a leaf spring under the thumb tab), the abutment over the strip."""
    parts = []
    zt = P.CAR_RAIL_LO[1] + 4.0                       # top of the rack body (96)
    ys0, ys1 = rack_y - 5.5, rack_y - 2.0             # the strip (y 104.5..108), clear of the escapement's memory parts
    zs = zt + 4.0
    xc = st.car
    parts.append(Part('margin strip', 'carriage', 'print', box(xc - 112.0, xc + 112.0, ys0, ys1, zt, zs), COL['carriage'],
                      'margin_strip', 'PETG', note='планка полей на рейке каретки, пазы через зуб рейки (6u)', mov='carriage'))
    for side in ('L', 'R'):
        x0 = xc + margin_rel(st, side)
        x1 = x0 + MARGIN_W
        m = box(x0, x1, ys0 - 1.0, ys1 + 1.0, zs, zs + 3.5)                     # over the strip
        m = m + box(x0, x1, ys0 - 1.0, ys0, zt, zs + 0.01) + box(x0, x1, ys1, ys1 + 1.0, zt, zs + 0.01)   # cheeks
        if side == 'R':                            # rev. 0.17: the bell's dog behind the strip (a ramp, a step)
            d0, d1, d2 = BELL['dog']; y0_, y1_ = BELL['dog_y']
            from shapely.geometry import Polygon as _Pg
            # (raised over the escapement bracket's top plate, which the stop passes at the line's end)
            dz0, dz1 = BELL['dog_z']
            dg = geo.shapely_to_cs(_Pg([(x0 + d0, ys1 + 0.9), (x0 + d0, y0_), (x0 + d1, y1_), (x0 + d2, y1_), (x0 + d2, ys1 + 0.9)]))
            m = m + dg.extrude(dz1 - dz0).translate((0, 0, dz0)) + box(x0 + d0, x0 + d2, ys1, ys1 + 1.0, zs, dz1)
        parts.append(Part(f'margin stop {side}', 'carriage', 'print', m, (200, 60, 60), 'margin_stop', 'PETG',
                          note='упор поля: скоба на планке полей, язычок в пазу, шаг 6u' +
                               ('; сзади — кулачок звонка: скос и уступ (ред. 0.17)' if side == 'R' else ''), mov='carriage'))
    ab = box(MARGIN_AB[0], MARGIN_AB[1], ys0, 112.0, zs + 0.5, zs + 7.0)
    # rev. 0.17: the right margin's key lock -- a pin in a bore of the abutment stands 2 mm out of its right face; the
    # right stop pushes it in over the last 2 mm, the pin turns a bellcrank behind the abutment, the bellcrank pulls a
    # wire to the lock link: the lock bail shifts as in a cycle and no key goes down (backspace, back-a-letter and the
    # shift are outside the comb). Free the carriage (return, release) and the bellcrank's spring lets the bail go.
    ML = MLOCK
    ab = ab - mlock_cut()
    parts.append(Part('margin abutment', 'esc', 'print', ab, (110, 112, 120), 'margin_ab', 'PETG',
                      note='упор полей на кронштейне спуска, между упорами левого и правого поля; на обеих гранях накладки из полиуретана 1 мм (ред. 0.14, ступень 2б); '
                           'в нём штырь запора клавиш на правом поле (ред. 0.17)'))
    parts += margin_lock_parts(st)
    parts += bell_parts(st)
    return parts


# rev. 0.17: the right margin's key lock (margins())
MLOCK = dict(y=107.0, z=103.2, out=2.0, pin_x=18.6, foot_x=(17.4, 18.5), leg_y=(108.3, 109.3), piv=(20.8, 115.5), r_out=8.0,
             stop=(11.0, 15.0), lz=(102.3, 104.0), wire=dict(x=128.0, stop=137.0))


def margin_lock(st):
    """0..1: how far the right stop has pushed the abutment's pin in (it touches the pin 2 mm before the abutment)"""
    x0 = st.car + margin_rel(st, 'R')
    return min(1.0, max(0.0, (MARGIN_AB[1] + MLOCK['out'] - x0) / MLOCK['out']))


def lock_eff(st):
    """rev. 0.17: the lock bail's shift -- the cycle's, or the right margin's"""
    return max(st.lock, margin_lock(st))


def mlock_cut():
    """the abutment's bore for the pin and the slot for the bellcrank's leg and foot"""
    ML = MLOCK
    z0, z1 = ML['lz'][0] - 0.2, ML['lz'][1] + 0.2
    return cyl((ML['pin_x'] - 0.5, ML['y'], ML['z']), (MARGIN_AB[1] + 1.0, ML['y'], ML['z']), 1.05, 12) + \
        box(ML['foot_x'][0] - 0.6, ML['piv'][0] + 1.3, ML['leg_y'][0] - 0.3, 113.0, z0, z1) + \
        box(ML['foot_x'][0] - 0.6, ML['foot_x'][1] + 0.3, ML['y'] - 1.4, 113.0, z0, z1)


def mlock_groove():
    """rev. 0.18: the margin lock's housing leaves its stop along -X 0.15 mm lower than the bracket's top plate: a
    groove in the plate under it (to the plate's edge)"""
    ML = MLOCK
    px, py = ML['piv']
    zw = sum(ML['lz']) / 2
    sx0, sx1 = ML['stop']
    return cyl((sx0 - 30.0, py + ML['r_out'], zw), (sx0 - 3.5, py + ML['r_out'], zw), 1.4, 16)


def margin_lock_parts(st):
    parts = []
    ML = MLOCK
    f = margin_lock(st)
    xe = MARGIN_AB[1] + ML['out'] * (1.0 - f)            # the pin's right end
    pin = cyl((ML['pin_x'] - ML['out'] * f, ML['y'], ML['z']), (xe, ML['y'], ML['z']), 1.0, 12)
    parts.append(Part('margin lock pin', 'esc', 'buy', pin, COL['steel'], 'pin2x5_5', 'сталь',
                      'штырь запора клавиш в упоре полей: выступает на 2 мм из правой грани, его вдвигает упор правого поля (ред. 0.17)', mov='mlock'))
    px, py = ML['piv']
    zl0, zl1 = ML['lz']
    ang = -math.degrees(ML['out'] * f / (py - ML['y']))
    bc = zcyl(px, py, zl0, zl1, 2.2, 16) + box(px - 0.6, px + 0.6, ML['leg_y'][0], py, zl0, zl1) + \
        box(ML['foot_x'][0], px + 0.6, ML['leg_y'][0], ML['leg_y'][1], zl0, zl1) + \
        box(ML['foot_x'][0], ML['foot_x'][1], ML['y'] - 1.1, ML['leg_y'][1], zl0, zl1) + \
        box(px - 0.6, px + 0.6, py, py + ML['r_out'] + 1.2, zl0, zl1) + zcyl(px, py + ML['r_out'], zl0, zl1, 1.4, 16)   # an eye round the wire's hole
    bc = bc - zcyl(px, py, zl0 - 1, zl1 + 1, 1.05, 12) - zcyl(px, py + ML['r_out'], zl0 - 1, zl1 + 1, 0.6, 12) - \
        box(px - 2.0, px, py + ML['r_out'] - 0.38, py + ML['r_out'] + 0.38, zl0 - 1, zl1 + 1)      # the wire's slot out of the eye
    parts.append(Part('margin lock bellcrank', 'esc', 'print', rotz(bc, ang, px, py), (200, 120, 60), 'mlock_bellcrank', 'PETG',
                      note='угловой рычажок запора на правом поле за упором полей на верхней плите кронштейна спуска: штырь толкает его '
                           'ножку, выходное плечо тянет трос к запорной тяге (ред. 0.17)', mov='mlock'))
    parts.append(Part('margin lock axle', 'esc', 'buy', zcyl(px, py, PLATE_TOP_Z[0] + 1.0, zl1 + 0.6, 1.0, 12), COL['steel'], 'rod2x6', 'сталь',
                      'ось рычажка запора: в натяг в верхнюю плиту кронштейна спуска, сверху кольцо (ред. 0.17)'))
    th = math.radians(ang)
    ox, oy = px - ML['r_out'] * math.sin(th), py + ML['r_out'] * math.cos(th)
    zw = (zl0 + zl1) / 2
    sx0, sx1 = ML['stop']
    parts.append(Part('margin lock wire end', 'esc', 'buy', zcyl(ox, oy, zl0 - 0.3, zl1 + 0.3, 0.55, 12) +
                      cyl((ox, oy, zw), (sx1 + 0.3, py + ML['r_out'], zw), 0.3, 8), COL['steel'], 'cable_end', 'сталь',
                      'наконечник троса запора на правом поле в выходном плече рычажка (ред. 0.17)', mov='mlock'))
    blk = box(sx0, sx1, py + ML['r_out'] - 2.0, py + ML['r_out'] + 2.0, PLATE_TOP_Z[1], zl1 + 2.0)
    parts.append(Part('margin lock block', 'esc', 'print', blk, (110, 112, 120), 'mlock_block', 'PETG',
                      note='колодка упора оболочки троса запора на верхней плите кронштейна спуска (ред. 0.17)'))
    parts.append(Part('margin lock sheath stop', 'esc', 'buy', cyl((sx0 - 4.0, py + ML['r_out'], zw), (sx1 + 0.05, py + ML['r_out'], zw), 1.6, 20) -
                      cyl((sx0 - 5.0, py + ML['r_out'], zw), (sx1 + 1.0, py + ML['r_out'], zw), 0.55, 12), COL['steel'], 'sheath_ferrule', 'сталь',
                      'упор оболочки троса запора на правом поле (ред. 0.17)'))
    parts.append(spring('margin lock spring', 'esc', (px, py, zl1 + 0.1), (px, py, zl1 + 2.1), 1.8, 'spring_t_3_6',
                        'пружина кручения 3,6×0,3 мм на оси рычажка: выдвигает штырь, когда упор уходит (ред. 0.17)', 'mlock',
                        a='escapement bracket', b='margin lock bellcrank', st=st))
    return parts


# rev. 0.17: the bell before the line's end. A dog on the right margin stop (behind the margin strip, y 109..113.6) with
# a ramp in front and a step behind; a lever on a vertical axle behind the rack: its finger hangs into the dog's lane,
# the ramp pushes it 3 mm back (the lever turns 31 deg, its hammer 4.9 mm off the bell), at the step the finger drops
# and the spring throws the hammer onto the bell -- 78 units (some eight letters) before the stop meets the abutment.
# On the carriage's return the step meets the finger from the other side: the finger folds on its pin.
BELL = dict(A=(70.0, 118.0), H=(64.5, 110.6), tip_y=109.1, head=(79.0, 116.6), cup=(79.0, 123.7, 5.0), z=(102.5, 105.3),
            arm_z=(106.0, 107.5), dog=(1.0, 6.0, 9.0), dog_y=(109.0, 112.2), dog_z=(102.2, 105.5), cup_z=(108.0, 116.0))
PLATE_TOP_Z = (98.0, 102.0)          # the escapement bracket's top plate


def bell_rel(st):
    """the finger's axis from the right stop's left end, mm along X (it grows as the carriage feeds)"""
    return BELL['H'][0] - (st.car + margin_rel(st, 'R'))


@functools.lru_cache(maxsize=None)
def _bell_turn(u):
    """rev. 0.27: the lever's turn, degrees, with its finger on the dog: the spring brings the finger back until it stands on
    the dog. It is solved on the two outlines: until 0.27 it was the ramp's height over the lever's arm, the finger, which
    swings sideways as it goes back, hung 1 to 3 mm off the dog, and the lever fell before the step had come"""
    from shapely.geometry import Polygon as Pg, Point
    from shapely import affinity
    B = BELL
    (ax, ay), (hx, hy) = B['A'], B['H']
    d0, d1, d2 = B['dog']; y0, y1 = B['dog_y']; xs = hx - u; back = 97.0
    dog = Pg([(xs + d0, back), (xs + d0, y0), (xs + d1, y1), (xs + d2, y1), (xs + d2, back)])
    fing = Pg([(hx - 0.6, B['tip_y']), (hx + 0.6, B['tip_y']), (hx + 0.6, hy), (hx - 0.6, hy)]).union(Point(hx, hy).buffer(1.2, 16))
    hit = lambda a: affinity.rotate(fing, -a, origin=(ax, ay)).intersects(dog)
    a = BELL_MAX
    while a > 0.0 and not hit(a):
        a -= 0.25
    if a <= 0.0:
        return 0.0
    lo, hi = a, a + 0.25
    for _ in range(12):
        m = 0.5 * (lo + hi)
        lo, hi = (m, hi) if hit(m) else (lo, m)
    return hi


BELL_MAX = 45.0


def bell_turn(st):
    return _bell_turn(round(bell_rel(st), 4))


def T_ang(p, deg, cx, cy):
    """rev. 0.18: a point turned about the vertical through (cx, cy) as rotz turns a mesh"""
    a = math.radians(deg)
    x, y = p[0] - cx, p[1] - cy
    return (cx + x * math.cos(a) - y * math.sin(a), cy + x * math.sin(a) + y * math.cos(a), p[2])


def bell_parts(st):
    parts = []
    B = BELL
    ax, ay = B['A']; hx, hy = B['H']
    ang = -bell_turn(st)                              # CW: the finger goes back (+Y), the hammer away from the bell
    z0, z1 = B['arm_z']
    lev = zcyl(ax, ay, z0, z1, 2.4, 16) + geo.Manifold.batch_hull([zcyl(ax, ay, z0, z1, 1.2, 12), zcyl(hx, hy, z0, z1, 1.2, 12)]) + \
        geo.Manifold.batch_hull([zcyl(ax, ay, z0, z1, 1.2, 12), zcyl(B['head'][0] - 1.0, B['head'][1], z0, z1, 1.0, 12)])
    # rev. 0.18: a lug on the lever's top beside the finger's pin: the finger's tab stands on it when the ramp drags the
    # finger along -X (so the push goes into the lever), and leaves it when the step folds the finger +X
    # (rev. 0.27: it stands clear of the tab's round, which ran 0.5 mm3 into it)
    lev = lev + box(hx - 1.7, hx - 0.65, hy - 2.9, hy + 0.2, z0, z1) + box(hx - 1.7, hx - 0.65, hy - 2.9, hy - 1.35, z0, z1 + 1.2)
    lev = lev - zcyl(ax, ay, z0 - 1, z1 + 1, 1.05, 12) - zcyl(hx, hy, z0 - 1, z1 + 1, 0.55, 12)
    head = zcyl(B['head'][0], B['head'][1], z0, B['cup_z'][0] + 1.5, 1.0, 12) + \
        geo.Manifold.sphere(1.6, 16).translate((B['head'][0], B['head'][1] + 0.0, B['cup_z'][0] + 1.5))
    parts.append(Part('bell lever', 'esc', 'print', rotz(lev, ang, ax, ay), (200, 120, 60), 'bell_lever', 'PETG',
                      note='рычаг звонка на вертикальной оси за рейкой: палец в дорожке упора правого поля, молоточек у чашки (ред. 0.17)', mov='bell'))
    parts.append(Part('bell hammer', 'esc', 'buy', rotz(head, ang, ax, ay), COL['steel'], 'bell_hammer', 'сталь',
                      'молоточек звонка: стальная проволока 2 мм с шариком 3,2 мм, в натяг в рычаг (ред. 0.17)', mov='bell'))
    # the finger on its pin at the lever's end: a strip hanging into the dog's lane; it stands on a lug of the lever when
    # pushed back, folds (+X) when the step meets it from the left
    fz0, fz1 = B['z']
    fing = box(hx - 0.6, hx + 0.6, B['tip_y'], hy, fz0, z0 - 0.15) + zcyl(hx, hy, fz0, z0 - 0.15, 1.2, 12)
    fing = fing - zcyl(hx, hy, fz0 - 1, z0, 0.47, 12)                 # rev. 0.18: the pin pressed in (it turns in the lever)
    parts.append(Part('bell finger', 'esc', 'print', rotz(fing, ang, ax, ay), (200, 120, 60), 'bell_finger', 'PETG',
                      note='палец рычага звонка на штифте: от упора правого поля, идущего влево, отходит назад вместе с рычагом; '
                           'при возврате каретки складывается (ред. 0.17)', mov='bell'))
    # rev. 0.18: the pin is pressed into the finger and into a tab on the lever's top: the finger hangs from the tab and
    # turns with the pin in the lever's hole; the tab's ear stands on the lever's lug (finger dragged -X: the push goes
    # into the lever) and a torsion coil round the pin over the tab brings the finger back after a fold (+X). Until
    # 0.18 the finger lay loose on a pin loose in both: nothing held it up, nothing brought it back after a fold
    zt = (z1 + 0.05, z1 + 1.1)
    parts.append(Part('bell finger pin', 'esc', 'buy', rotz(zcyl(hx, hy, fz0 + 0.3, z1 + 3.0, 0.5, 12), ang, ax, ay), COL['steel'], 'pin1x8',
                      'сталь', 'штифт пальца звонка 1×7,7: в натяг в палец и в ушко над рычагом, вращается в рычаге (ред. 0.18)', mov='bell'))
    tab = zcyl(hx, hy, *zt, 1.2, 16) + box(hx - 0.6, hx + 0.5, hy - 2.8, hy, *zt)
    tab = tab - zcyl(hx, hy, zt[0] - 1, zt[1] + 1, 0.47, 12)
    parts.append(Part('bell finger tab', 'esc', 'print', rotz(tab, ang, ax, ay), (200, 120, 60), 'bell_finger_tab', 'PETG',
                      note='ушко пальца звонка на штифте над рычагом: держит палец на весу, стоит на упоре рычага (ред. 0.18)', mov='bell'))
    parts.append(spring('bell finger spring', 'esc', T_ang((hx, hy, zt[1] + 0.1), ang, ax, ay), T_ang((hx, hy, z1 + 2.8), ang, ax, ay), 1.0,
                        'spring_t_2_0', 'пружина кручения 2×0,2 мм на штифте пальца над ушком: ножка на ушке, ножка на рычаге; '
                        'возвращает сложенный палец на упор, 0,02 Н·мм (ред. 0.18)', 'bell', a='bell lever', b='bell finger tab', st=st, wire=0.2))
    # the cup on a stud, the lever's axle on a post: both from a bracket on the frame's back member
    cx, cy, cr = B['cup']
    k0, k1 = B['cup_z']
    cup = zcyl(cx, cy, k0, k1, cr, 32) - zcyl(cx, cy, k0 - 1.0, k1 - 0.8, cr - 0.6, 32)
    parts.append(Part('bell cup', 'esc', 'buy', cup, (200, 190, 120), 'bell_cup_10', 'латунь',
                      'чашка звонка Ø10, латунь, на шпильке М2 (ред. 0.17)'))
    br = box(ax - 3.0, cx + 3.0, ay + 2.5, cy + 3.0, 20.0, 24.0) + zcyl(ax, ay + 4.5, 24.0, z0 - 0.2, 2.5, 16) + \
        box(ax - 2.5, ax + 2.5, ay - 0.5, ay + 4.5, z0 - 3.0, z0 - 0.2) + zcyl(cx, cy, 24.0, k1 + 0.0, 1.8, 16) - zcyl(cx, cy, k1 - 1.0, k1 + 1.0, 1.8, 16)
    br = br - zcyl(ax, ay, z0 - 4.0, z0, 0.98, 12)                    # rev. 0.18: the axle pressed in
    parts.append(Part('bell bracket', 'esc', 'print', br, (110, 112, 120), 'bell_bracket', 'PETG',
                      note='кронштейн звонка на заднем профиле рамы: стойка оси рычага и стойка чашки (ред. 0.17)'))
    # rev. 0.18: longer, with a retaining ring over the lever's spring: nothing kept the lever from rising off it
    parts.append(Part('bell axle', 'esc', 'buy', zcyl(ax, ay, z0 - 3.0, z1 + 3.0, 1.0, 12), COL['steel'], 'rod2x12', 'сталь',
                      'ось рычага звонка: в натяг в стойку кронштейна, канавка под кольцо (ред. 0.18)'))
    parts.append(Part('bell axle clip', 'esc', 'buy', zcyl(ax, ay, z1 + 2.3, z1 + 2.7, 2.0, 16) - zcyl(ax, ay, z1 + 2.2, z1 + 2.8, 1.0, 12),
                      COL['steel'], 'eclip1_5', 'сталь', 'стопорное кольцо DIN 6799 на оси рычага звонка над пружиной (ред. 0.18)'))
    parts.append(Part('bell stud', 'esc', 'buy', zcyl(cx, cy, k1 - 1.5, k1 + 1.2, 1.0, 12), COL['steel'], 'screw_m2_stud', 'сталь',
                      'шпилька чашки звонка (ред. 0.17)'))
    parts.append(spring('bell spring', 'esc', (ax, ay, z1 + 0.1), (ax, ay, z1 + 2.2), 1.8, 'spring_t_3_6',
                        'пружина кручения 3,6×0,3 мм на оси рычага звонка: бросает молоточек на чашку, 0,3 Н на пальце (ред. 0.17)', 'bell',
                        a='bell bracket', b='bell lever', st=st))
    return parts


POINTER_Y, POINTER_Z = -27.5, 243.0


def pointer(st):
    """rev. 0.11: the print point indicator: a red bead on a wire on top of the reading head, on the hammer axis. From
    the typist's seat it sits on the line just where the next letter's left edge will be; it rides the U-frame, so for
    a dead mark it shows the retracted point."""
    dx = -st.slide()
    w = zcyl(0.0, POINTER_Y, 240.0, POINTER_Z - 0.6, 0.4, 12)
    b = geo.Manifold.sphere(0.8, 16).translate((0.0, POINTER_Y, POINTER_Z))
    m = w + b
    if getattr(st, 'head_swing', 0.0):               # rev. 0.16: it rides the head when the head is swung out
        import reader as RD_
        m = RD_.swing_tf(m, st.head_swing)
    return [Part('print point indicator', 'reader', 'buy', m.translate((dx, 0, 0)), (220, 30, 30), 'pointer', 'сталь',
                 'указатель точки печати: проволока 0,8 мм с красной бусиной 1,6 мм на головке чтения', mov='uframe')]


# ------------------------------------------------------------------ rev. 0.11: carriage release key
# A thumb key on the front frame, left: pressing it turns a small lever whose upright arm pulls a Bowden wire to the
# holding dog of the escapement; the dog leaves the wheel, and the carriage goes either way by hand. Let go, the dog's
# spring puts it back between two teeth: the carriage stands on a whole unit (1 u = one tooth of the wheel).
REL_KEY = dict(x=(-221.5, -208.5), y=-386.0, z=36.0, L=14.0, h=14.0)


def carriage_release(st):
    import escape
    g = REL_KEY; y, z = g['y'], g['z']
    phi = math.degrees(math.asin(min(1.0, escape.REL_LIFT * st.car_release / g['h'])))
    br = box(-224.0, -206.0, y - 6.0, y + 6.0, 20.0, 30.0)
    for x0, x1 in ((-224.0, -222.0), (-208.0, -206.0)):
        br = br + box(x0, x1, y - 3.5, y + 3.5, 30.0, z + 3.5)
    ys = y - g['h'] * 0.35 - 5.5                                                   # sheath stop: a bar over the key arm
    br = br + box(-224.0, -206.0, ys, ys + 2.0, z + 4.0, z + g['h'] + 1.5)
    for x0, x1 in ((-224.0, -222.0), (-208.0, -206.0)):
        br = br + box(x0, x1, ys, y - 3.5 + 0.01, z + 3.5 - 0.01, z + 6.0)
    br = br - cyl((-225.0, y, z), (-205.0, y, z), 1.05, 12)
    br = br - cyl((-215.0, ys - 1.0, z + g['h']), (-215.0, ys + 3.0, z + g['h']), 0.8, 12)          # rev. 0.18i: through the bar (it was bored behind it)
    parts = [Part('carriage release bracket', 'frame', 'print', br, (110, 112, 120), 'release_bracket', 'PETG',
                  note='кронштейн клавиши освобождения каретки на передней раме, с упором оболочки троса')]
    x0, x1 = g['x']
    lev = cyl((x0 - 0.45, y, z), (x1 + 0.45, y, z), 3.0, 20)   # rev. 0.16h: the hub out to the cheeks (0.52 mm of play each side)
    lev = lev + box(x0, x1, y - g['L'] - 4.0, y, z - 1.5, z + 1.5)                    # the key arm, forward
    # rev. 0.16b (order of assembly): the pad no wider than the hub (it was 1 mm wider each side): the key goes in from
    # behind between the cheeks, under the sheath stop; the wider pad could not pass the cheeks, and the bar over the
    # arm stopped it from above, so the key could not be put into its bracket at all
    lev = lev + box(x0, x1, y - g['L'] - 12.0, y - g['L'] - 4.0, z - 1.5, z + 2.5)   # the pad
    lev = lev + box(-216.5, -213.5, y - 1.5, y + 1.5, z, z + g['h'] + 1.5)             # the upright arm (wire)
    # rev. 0.16h: the key's rest -- a finger up from the arm under the sheath stop bar: its spring holds it up on the bar
    # (before, the key touched nothing but its axle at rest, and the spring had nothing to hold it against). On the key,
    # not on the bracket: the key still slides in from behind under the bar (a lug on the bar stopped its pad), so the
    # bracket can be screwed down first -- one of its screws is under the key's hub
    lev = lev + box(-220.5, -218.5, ys, ys + 2.0, z + 1.4, z + 3.95)
    lev = lev - cyl((x0 - 1, y, z), (x1 + 1, y, z), 1.05, 12)
    parts.append(Part('carriage release key', 'frame', 'print', geo.rotx(lev, phi, y, z), (200, 60, 60), 'release_key', 'PETG',
                      note='клавиша освобождения каретки: рычажок 14/14 мм, нажим 3 мм выводит собачку спуска', mov='release'))
    parts.append(Part('carriage release axle', 'frame', 'buy', cyl((-227.5, y, z), (-205.5, y, z), 1.0, 12), COL['steel'], 'rod2x22', 'сталь',
                      'ось клавиши (ред. 0.16e: на 3 мм длиннее — снаружи щеки пружина)'))
    parts.append(wire_cord('wire cord release', 'frame', (-215.0, ys, z + g['h']), turn_yz((-215.0, y - 1.5, z + g['h']), phi, y, z),
                           'от оболочки троса освобождения каретки к плечу клавиши', 'release', 'carriage release bracket', 'carriage release key', st))
    # rev. 0.16e (springs): a torsion coil on the axle outside the left cheek, its leg over the cheek onto the key's arm:
    # it holds the key up on its rest when the wire is slack (the dog's spring alone pulls the wire)
    parts.append(spring('carriage release key spring', 'frame', (-227.3, y, z), (-224.6, y, z), 1.6, 'spring_t_3_2',
                        'пружина кручения 3,2×0,3 мм на оси клавиши снаружи левой щеки, ножка через щеку на плечо клавиши, 0,1 Н (ред. 0.16e)',
                        'fixed', wire=0.3))
    return parts


# ------------------------------------------------------------------------------------- escapement
ESC = (0.0, 116.05)       # pinion axis (x, y): rack pitch line at y = 110 (+ pitch radius 5.05)


def escapement(st):
    """rev. 0.9c: escapement.py -- two-tier wheel, dog, movable stop U, +-u lever, back arm B, memory arm M, rockers."""
    import escape
    return escape.parts(st, Part, COL, cached)


# ----------------------------------------------------------------------------------------- ribbon
RIB_LINK_Z = (P.Z_DETENT[1] + 0.8, P.Z_DETENT[1] + 3.8)   # rev. 0.9c: over the rotate amplifier's pins (124.6)
RIB_LINK_Y = (-2.6, -0.1)        # rev. 0.9c: beside the drive bellcrank's sweep (it reaches y -3.8 when high)
VIB_X = 34.0          # vibrator fingers, mm either side of the hammer axis (outside the shuttle: r > 60)
Z_RIB = P.ZP - P.RIBBON_DROP     # ribbon centre at rest


VIB_GX, VIB_SLEEVE, VIB_PIN_TOP = 15.0, 12.0, 129.8      # rev. 0.16i: the vibrator's guide: pins at +-15 mm, sleeves 12 mm under the bar


def ribbon_lift(st):
    return st.ribbon if st.ribbon is not None else cam_lift('ribbon', st.cycle % 360.0) if st.cycle else st.detent


def ribbon(st):
    """rev. 0.8: the ribbon rests 10 mm under the line; a vibrator on the print unit lifts it for the blow."""
    parts = []
    zs = Z_RIB - 10.0                  # spools sit lower still, the guides lead the ribbon up to the line of the vibrator
    for sx in (-1, 1):
        parts.append(Part(f'ribbon spool {sx:+d}', 'ribbon', 'buy', zcyl(sx * 165, -20, zs - 7, zs + 7, 16, 48), (50, 50, 60),
                          'spool', 'пластик', 'катушка ленты 13 мм'))
    dx = -st.slide(); lz = P.RIBBON_DROP * ribbon_lift(st)
    xl, xr = -VIB_X + dx, VIB_X + dx
    def seg(x0, z0, x1, z1):
        return geo.Manifold.batch_hull([box(x0 - 0.05, x0 + 0.05, P.RIBBON_Y - 0.05, P.RIBBON_Y + 0.05, z0 - 6.5, z0 + 6.5),
                                        box(x1 - 0.05, x1 + 0.05, P.RIBBON_Y - 0.05, P.RIBBON_Y + 0.05, z1 - 6.5, z1 + 6.5)])
    strip = union([seg(-150, Z_RIB, xl, Z_RIB + lz), seg(xl, Z_RIB + lz, xr, Z_RIB + lz), seg(xr, Z_RIB + lz, 150, Z_RIB)])
    parts.append(Part('ribbon', 'ribbon', 'ref', strip, COL['ribbon'], None, mov='ribbon'))
    for sx in (-1, 1):
        # rev. 0.15: the guide's foot ran into the spool (to its axis); it starts clear of the spool, on the ribbon post
        zf = zs - 7.0 - 3.0                       # on the post's arm, under the spool
        g = box(sx * 152 - 2, sx * 152 + 2, -24.0, -0.5, zf, zf + 2.0) + box(sx * 152 - 2, sx * 152 + 2, -2.5, -0.5, zf, Z_RIB + 9)
        parts.append(Part(f'ribbon guide {sx:+d}', 'ribbon', 'print', g, (110, 112, 120), 'ribbon_guide', 'PETG'))
    # vibrator: a fork on a vertical slide fixed to the U-frame arm; two fingers carry the ribbon.
    # rev. 0.16b: printed PETG instead of tin 0.5 mm: the backs and the stems are thicker (to y -6, where the tin's
    # outline left 2 mm free all round in every state), the fingers keep their 4 mm (wider, they would catch the ribbon
    # where it runs down to the spools) and the lips stay where they were (the ribbon's gap to the sheet)
    fing = []
    for x in (xl, xr):
        fing.append(box(x - 2.0, x + 2.0, -6.0, P.RIBBON_Y + 0.15, Z_RIB - 8.5, Z_RIB - 6.5))      # lower lip under the ribbon
        fing.append(box(x - 2.0, x + 2.0, -6.0, -3.3, Z_RIB - 8.5, Z_RIB + 7.5))      # back of the finger (2.7 mm)
        fing.append(box(x - 2.0, x + 2.0, -6.0, P.RIBBON_Y + 0.15, Z_RIB + 6.5, Z_RIB + 7.7))      # upper lip (1.2 mm)
    # stems outside the shuttle (radius > 60 from its axis) down to a cross bar under the shuttle; rev. 0.9b: the bar
    # sits on the ribbon link, which its own cam (same profile as the detents, 10 mm) lifts
    zc0 = RIB_LINK_Z[1]
    stem = union([box(x - 2.5, x + 2.5, -6.0, -3.0, zc0, Z_RIB - 8.5) for x in (xl, xr)])          # 5 x 3 mm
    stem = stem + box(xl - 2.5, xr + 2.5, -6.0, RIB_LINK_Y[1], zc0, zc0 + 2.5)
    # rev. 0.16i: the vibrator stood on the end of its link and hung on its spring, and nothing guided it (it tipped
    # about Y and slid along X by friction only; the comment above has always said 'on a vertical slide'). Now two
    # sleeves under the cross bar slide on two steel pins pressed into the U-frame's base, and the link is riveted to
    # the bar (it was free along X and Y on its cam rod too)
    yg_ = 0.5 * (-6.0 + RIB_LINK_Y[1])
    for gx in (dx - VIB_GX, dx + VIB_GX):
        stem = stem + cyl((gx, yg_, zc0 - VIB_SLEEVE), (gx, yg_, zc0 + 0.01), 2.8, 20)
        stem = stem - cyl((gx, yg_, zc0 - VIB_SLEEVE - 1), (gx, yg_, zc0 + 3.5), 1.6, 16)
    stem = stem + HK.eye_lug((dx, -4.5, zc0 - 1.2), (dx, -4.5, zc0 + 1.0), (1, 0, 0), 1.6, 0.25, 3.0)            # rev. 0.24: the spring's eye
    xrv = xr + 0.25
    stem = stem - cyl((xrv, -1.35, zc0 - 1), (xrv, -1.35, zc0 + 3.5), 0.65, 12)
    lk = box(xr - 2.0, CAM_X['ribbon'] + 4 + P.SLIDE_MAX + dx, *RIB_LINK_Y, *RIB_LINK_Z)
    lk = lk - cyl((xrv, -1.35, RIB_LINK_Z[0] - 1), (xrv, -1.35, RIB_LINK_Z[1] + 1), 0.65, 12)
    parts.append(Part('ribbon link', 'ribbon', 'cut', lk.translate((0, 0, lz)), COL['steel'], 'strip3x3', 'сталь',
                      'тяга вибратора: кулачок ленты поднимает её на 10 мм; приклёпана к перекладине вибратора (ред. 0.16i)', mov='ribbon'))
    # (drawn with its set head only: it goes up through the link before the vibrator comes down over it, its tail is
    # peened over the cross bar)
    rv = cyl((xrv, -1.35, RIB_LINK_Z[0] - 0.4), (xrv, -1.35, zc0 + 2.5), 0.6, 12) + cyl((xrv, -1.35, RIB_LINK_Z[0] - 0.4), (xrv, -1.35, RIB_LINK_Z[0]), 1.1, 12)
    parts.append(Part('ribbon link rivet', 'ribbon', 'buy', rv.translate((0, 0, lz)), COL['steel'], 'rivet1_2x6', 'сталь',
                      'заклёпка Ø1,2: тяга к перекладине вибратора (ред. 0.16i)', mov='ribbon'))
    for i_, gx in enumerate((dx - VIB_GX, dx + VIB_GX)):
        parts.append(Part(f'ribbon vibrator guide pin {2 * i_ - 1:+d}', 'ribbon', 'buy', zcyl(gx, yg_, P.UF_Z, VIB_PIN_TOP, 1.5, 16), COL['steel'],
                          'rod3x27', 'сталь', 'направляющий штырь вибратора, запрессован в основание П-рамы (ред. 0.16i)', mov='uframe'))
    vib = (union(fing) + stem).translate((0, 0, lz))
    parts.append(Part('ribbon vibrator', 'ribbon', 'print', vib, (90, 92, 100), 'vibrator', 'PETG',
                      'вибратор ленты: печатная вилка, стойки 5×3 мм, пальцы 4 мм, губы 2 и 1,2 мм; ход 10 мм (ред. 0.16b, была жесть)', mov='ribbon',
                      printable=lambda: _lay_back_y(union(fing) + stem)))
    # rev. 0.16e (springs): the vibrator comes down on an extension spring from its cross bar to a post in the U-frame's base
    yv = -4.5
    parts.append(Part('ribbon vibrator peg', 'ribbon', 'buy', zcyl(dx, yv, 103.0, 112.0, 1.5, 16) +
                      (zcyl(dx, yv, 111.9, 114.5, 1.5, 16) ^ (box(dx - 0.6, dx + 0.6, yv - 2, yv + 2, 111, 115) - cyl((dx - 2, yv, 113.2), (dx + 2, yv, 113.2), HK.eye_r(1.2, 0.25, 3.0), 16))),
                      COL['steel'], 'pin3x12', 'сталь',
                      'штырь пружины вибратора, запрессован в основание П-рамы (ред. 0.16e)', mov='uframe'))
    parts.append(HK.hooked('ribbon vibrator spring', 'ribbon', HK.turn_at((dx, yv, zc0 + lz - 1.2), (0, 0, -1), 1.6, 0.25, 3.0), HK.turn_at((dx, yv, 113.2), (0, 0, 1), 1.2, 0.25, 3.0),
                           3.0, 0.25, (HK.eye(1.6, (1, 0, 0), 0.25, 3.0), HK.eye(1.2, (1, 0, 0), 0.25, 3.0, 1.3)), 'spring_e_3x0_35',
                           'пружина растяжения 3×0,25 мм: петля в ушке под перекладиной вибратора, петля в ушке штыря на основании, 0,7 Н',
                           'ribbon', a='ribbon vibrator', b='ribbon vibrator peg', st=st))
    return parts


# ------------------------------------------------------------------------------ spring motor and cycle
CYC = (CAM_Y, 22.5)                       # cycle shaft axis along X: (y, z)
BARREL = dict(x0=188.0, x1=226.0, y=-265.0, z=65.0, r=60.0)
X_LAY = 214.0                             # lay shaft along Y
# rev. 0.19: the second barrel, behind the first, between the beams at y -150 and y -20, and the chain between the two.
# The springs work in series: the crank turns the rear barrel (its shell), the rear spring turns the rear arbor, a chain
# 1:1 turns the front arbor, the front spring turns the front barrel and the train as before. The torque is the same
# all along, the turns add up. The chain runs between the frame and the case's wall (x 251..260), where the winding
# gears stood: no post of the frame is in its way. Nothing outside changes but the crank's place
CHAIN = dict(p=8.0, z=17, n=62, x=255.4, hub=(250.0, 257.4), r_hub=16.0)                    # 05B-1, 17 : 17 teeth, 62 links
CHAIN['R'] = CHAIN['p'] / 2 / math.sin(math.pi / CHAIN['z'])
CHAIN['C'] = CHAIN['p'] * (CHAIN['n'] - CHAIN['z']) / 2                                     # the axles' distance, 180
REAR = dict(x0=178.0, x1=228.0, z=77.537, r=48.0, t=0.7, Ra=8.0)
REAR['y'] = BARREL['y'] + math.sqrt(CHAIN['C'] ** 2 - (REAR['z'] - BARREL['z']) ** 2)
REAR['b'] = REAR['x1'] - REAR['x0'] - 6.0
# the crank's axle comes out in the middle of the side wall's middle panel, in the crown of the tree (case.py)
WINDG = dict(gear=45, pin=15, m=1.5, x0=228.0, y=-115.0)
WINDG['d'] = WINDG['m'] * (WINDG['gear'] + WINDG['pin']) / 2
WINDG['z'] = REAR['z'] + math.sqrt(WINDG['d'] ** 2 - (WINDG['y'] - REAR['y']) ** 2)
WINDG['ratio'] = WINDG['gear'] / WINDG['pin']
# gear train: barrel 80 (m 1.5) -> 12; int1 48 (m 1) -> 12; bevel 24 -> 12 on the lay shaft; lay -> cycle shaft bevel 1:1
ZG = dict(barrel=80, m1=1.5, int1=48, pin=12, bevel=24, bevpin=12, gov=32, govpin=8)


def train_axes():
    yb, zb = BARREL['y'], BARREL['z']
    d1 = ZG['m1'] * (ZG['barrel'] + ZG['pin']) / 2
    z1 = CYC[1] + 19.3
    y1 = yb + math.sqrt(d1 ** 2 - (zb - z1) ** 2)
    d2 = (ZG['int1'] + ZG['pin']) / 2
    z2 = CYC[1]
    y2 = y1 + math.sqrt(d2 ** 2 - (z1 - z2) ** 2)
    return dict(barrel=(yb, zb), int1=(y1, z1), int2=(y2, z2), C=CYC)


def train_ratio():
    return ZG['barrel'] / ZG['pin'] * ZG['int1'] / ZG['pin'] * ZG['bevel'] / ZG['bevpin']


# rev. 0.14 (node C): the hammer swings HAM_SWING deg; the cocking lever (arm HAM_RC to its rod's pin) goes
# HAM_LEVER_MAX deg, so at the blow its lip stays 3.4 deg ahead of the hammer's tab (the hammer flies alone)
HAM_SWING, HAM_LEVER_MAX = 18.0, 21.4
HAM_RC = 6.0 / math.tan(math.radians(HAM_LEVER_MAX))   # 15.3 mm: the cam's 6 mm stroke turns the lever 21.4 deg


def ham_lever_deg(cock):
    return math.degrees(math.atan2(CAM_LIFT['hammer'] * cock, HAM_RC))


CAM_PROFILE = {'lift': 'out', 'rotate': 'out', 'detent': 'detent', 'hammer': 'cock', 'rowdet': 'detent', 'ribbon': 'ribbon',
               'read': 'read', 'escG': 'escG', 'escD': 'escD', 'escR': 'escR'}
# top of each push rod (with its finger) at rest: just under the arm or link it lifts
CAM_TOP = {'rotate': Z_B0 + 0.3, 'lift': Z_B0 + 0.3, 'detent': P.Z_DETENT[1] + 4.0, 'hammer': P.Z_DETENT[1] + 0.5, 'ribbon': P.Z_DETENT[1] + 0.8,
           'rowdet': Z_B0 + 0.1}
CAM_LIFT = {'lift': 12.0, 'rotate': 12.0, 'detent': DET_RISE, 'hammer': 6.0, 'rowdet': 6.0, 'ribbon': 10.0}   # whiffletree input stroke S = 12 mm


RAMP = {'detent': 35.0, 'ribbon': 80.0}
# rev. 0.17: the escapement's switch cams (escsw.py): (rise from, risen at, fall from, fallen at), deg of the cycle shaft.
# escG: U's finger guard and M's wedge arc -- in by P.CYCLE['u_in'][0], out from u_in[1]; escD: the holding dog out from
# 'feed' to 'dog'; escR: M's holding pawl let go (M back on its zero stop) before the wedge goes in
ESC_CAMS = {'escG': (P.CYCLE['u_in'][0] - 35.0, P.CYCLE['u_in'][0], P.CYCLE['u_in'][1], P.CYCLE['u_in'][1] + 8.0),
            'escD': (P.CYCLE['feed'][0] - 35.0, P.CYCLE['feed'][0], P.CYCLE['dog'], P.CYCLE['dog'] + 7.0),
            'escR': (P.CYCLE['m_reset'][0] - 35.0, P.CYCLE['m_reset'][0], P.CYCLE['m_reset'][1], P.CYCLE['m_reset'][1] + 6.0)}


def cam_lift(kind, a):
    """Follower lift (0..1) of a cam at cycle angle a (deg)."""
    c = P.CYCLE
    def cyc(t):
        t = min(max(t, 0.0), 1.0); return t - math.sin(2 * math.pi * t) / (2 * math.pi)
    if kind == 'out':
        if a < c['out'][0]: return 0.0
        if a < c['out'][1]: return cyc((a - c['out'][0]) / (c['out'][1] - c['out'][0]))
        if a < c['back'][0]: return 1.0
        if a < c['back'][1]: return 1.0 - cyc((a - c['back'][0]) / (c['back'][1] - c['back'][0]))
        return 0.0
    if kind in ('detent', 'ribbon'):
        # rev. 0.9c: ramps of 35 deg (detent) and 80 deg (ribbon) keep the cams' pressure angle under 45 deg
        d0, d1 = c[kind]; rp = RAMP[kind]
        if a < d0 - rp or a > d1 + rp: return 0.0
        if a < d0: return cyc((a - d0 + rp) / rp)
        if a > d1: return 1.0 - cyc((a - d1) / rp)
        return 1.0
    if kind in ESC_CAMS:        # rev. 0.17: the escapement's switches -- rise over 35 deg, hold, a short fall (the follower
        r0, r1, f0, f1 = ESC_CAMS[kind]          # is pulled back onto the cam by the switch's springs)
        if a < r0 or a > f1: return 0.0
        if a < r1: return cyc((a - r0) / (r1 - r0))
        if a <= f0: return 1.0
        return 1.0 - cyc((a - f0) / (f1 - f0))
    if kind == 'lock':          # rev. 0.27: the lock comb (trip.py)
        return float(TR.lock(float(a)))
    if kind == 'read':          # rev. 0.10: high at rest (feelers held in); low while the feelers read
        r0, r1 = c['read']; g0, g1 = P.READ_RAMP
        if a < r0 - g0 or a > r1 + g1: return 1.0
        if a < r0: return 1.0 - cyc((a - r0 + g0) / g0)
        if a <= r1: return 0.0
        return cyc((a - r1) / g1)
    if kind == 'cock':
        # rev. 0.14 (physics checks, node C): the cocking lever winds the spring between itself and the hammer, which
        # the sear holds back: rise over 10..150 deg, the last 20 % over 133..171 deg trips the sear (it lets go at 160 deg) (the lever's lug
        # lifts the pawl's toe); the lever stays up to 175 deg, then comes back: 1.0 -> 0.45 by 200 deg (its lip
        # takes the hammer off the sheet before the feed, 200 deg), -> 0 by 330 deg (it brings the hammer home
        # and the sear drops in front of the collar's tooth).
        # rev. 0.14 (stage 2b): the trip segment follows the release angle (CYCLE['strike'], 158 deg since stage 2b)
        o = c['strike'] - 160.0
        if a < 10: return 0.0
        if a < 133 + o: return 0.8 * cyc((a - 10) / (123 + o))
        if a < 171 + o: return 0.8 + 0.2 * cyc((a - 133 - o) / 38)
        if a < 175: return 1.0
        if a < 200: return 1.0 - 0.55 * cyc((a - 175) / 25)
        if a < 330: return 0.45 * (1.0 - cyc((a - 200) / 130))
        return 0.0
    if kind == 'strike':
        # rev. 0.14: the hammer (0 = home, 18 deg back; 1 = on the sheet): free flight 160..168 deg, then on the
        # sheet (its spring presses it) until the lever's lip lifts it off: hammer <= lever (HAM_SWING deg of lever = 1)
        s0 = c['strike']
        if a < s0: return 0.0
        if a < s0 + 8: return cyc((a - s0) / 8)
        return min(1.0, ham_lever_deg(cam_lift('cock', a)) / HAM_SWING)
    return 0.0


def cam_mesh(kind, x, base_r=9.0, lift=6.0, roller=2.0):
    """rev. 0.9b: the roller's centre follows the pitch curve r = base + roller + lift(phi) over the top; the cam is
    the pitch curve offset inward by the roller radius, so the roller touches it at every angle."""
    pts = []
    for i in range(720):
        a = 360.0 * i / 720
        r = base_r + roller + lift * cam_lift(CAM_PROFILE[kind], (90.0 - a) % 360.0)
        th = math.radians(a)
        pts.append((r * math.cos(th), r * math.sin(th)))
    cs = geo.CrossSection([geo._ccw(pts)]).offset(-roller, JoinType.Round, 2.0, 96)
    m = cs.extrude(5).transform(np.array([[0, 0, 1, x - 2.5], [1, 0, 0, CYC[0]], [0, 1, 0, CYC[1]]], float))
    return m - cyl((x - 3, CYC[0], CYC[1]), (x + 3, CYC[0], CYC[1]), 2.05, 16)


def mesh_phase(za, pha, ca, zb, cb):
    """rev. 0.15: the phase of gear b (zb teeth, centre cb in YZ) so that its teeth go into the gaps of gear a (za, pha, ca)
    on the line of centres (the phases were guessed and the teeth ran through each other)."""
    th = math.atan2(cb[1] - ca[1], cb[0] - ca[0])
    d = (pha - th + math.pi / za) % (2 * math.pi / za) - math.pi / za      # a's tooth nearest the line, its offset
    return th + math.pi + math.pi / zb - d * za / zb


def gear_x(z, m, y0, z0, x, w=4.0, phase=0.0):
    g = geo.gear_profile(z, m, 0, 0, phase=phase).extrude(w)
    return g.transform(np.array([[0, 0, 1, x], [1, 0, 0, y0], [0, 1, 0, z0]], float))


def bevel(apex, axis, r_big, r_small, length, seg=48):
    """Bevel gear blank as a frustum along axis from the big end at 'apex' (schematic)."""
    apex = np.asarray(apex, float); axis = np.asarray(axis, float)
    return cyl(apex, apex + axis * length, r_big, seg, r1=r_small)


# rev. 0.14 (physics checks, node B): positive drive of the rotate and lift cams. A cam pushed its roller only upward;
# at the start of the return (205..215 deg) the trees and the shuttle (1.6 and 7.4 kg reflected to the rollers) would
# have needed 14 and 35 N to follow the falling cam. A balance beam (return rocker) on a fixed pivot ties each push rod to
# a short return push rod beside it, whose roller runs on a return cam: both ends of the beam hold the rods' pins in
# slots, so the rods stay vertical and their rollers parallel to the shaft; the return cam's profile is the main one
# mirrored through the beam (z_ret - zp = -(a_ret/a_main)(z_main - zp)), so the pair holds the rod in both directions.
RET = {'rotate': dict(xr=111.5, xp=120.0, zp=40.0, yp=(-10.0, -6.0)),   # beam clear of the space6 and backspace levers
       'lift': dict(xr=-112.0, xp=-122.0, zp=43.0, yp=(-10.0, -6.0))}     # clear of the shift and space4 levers
RET_PIN_DZ = 3.5                  # pins above their rollers' centres
RET_Y = (-2.0, 0.8)               # beam plane (in front of the push rods)


def ret_arms(kind):
    g = RET[kind]
    return abs(CAM_X[kind] - g['xp']), abs(g['xp'] - g['xr'])


def ret_main_pin_z(kind, a):
    return CYC[1] + 9.0 + 2.0 + RET_PIN_DZ + CAM_LIFT[kind] * cam_lift(CAM_PROFILE[kind], a % 360.0)


def ret_psi(kind, a):
    """Beam angle (rad, + = main end up) at cycle angle a."""
    am, _ = ret_arms(kind)
    return math.atan2(ret_main_pin_z(kind, a) - RET[kind]['zp'], am)


def ret_pin_z(kind, a):
    am, ar = ret_arms(kind)
    return RET[kind]['zp'] - ar / am * (ret_main_pin_z(kind, a) - RET[kind]['zp'])


def ret_roller_z(kind, a):
    return ret_pin_z(kind, a) - RET_PIN_DZ


RET_RELIEF = (0.5, 123.0, 196.0, 3.0)    # mm, from, to, ramp (deg): the return cam stands off in the dwell; rev. 0.21: from 123 (was 122): it began to give way 1 deg before
                                         # the lift ended, when the shuttle's weight, now on its spring, no longer held the push rod on its cam


def ret_relief(a):
    """rev. 0.14: in the dwell (the follower still, the detents at work) the return cam stands off by RET_RELIEF[0]: the
    detents move the shuttle as before, against the trees' own return springs only."""
    h, a0, a1, rp = RET_RELIEF
    a = a % 360.0
    if a <= a0 - rp or a >= a1 + rp:
        return 0.0
    if a < a0:
        return h * cam_ramp((a - a0 + rp) / rp)
    if a > a1:
        return h * (1.0 - cam_ramp((a - a1) / rp))
    return h


def cam_ramp(t):
    t = min(max(t, 0.0), 1.0); return t - math.sin(2 * math.pi * t) / (2 * math.pi)


def ret_cam_mesh(kind, x, roller=2.0):
    """Return cam: pitch curve = the return roller's centre (top contact), offset inward by the roller."""
    pts = []
    for i in range(720):
        aa = 360.0 * i / 720
        r = ret_roller_z(kind, (90.0 - aa) % 360.0) - CYC[1] - ret_relief((90.0 - aa) % 360.0)
        th = math.radians(aa)
        pts.append((r * math.cos(th), r * math.sin(th)))
    cs = geo.CrossSection([geo._ccw(pts)]).offset(-roller, JoinType.Round, 2.0, 96)
    m = cs.extrude(5).transform(np.array([[0, 0, 1, x - 2.5], [1, 0, 0, CYC[0]], [0, 1, 0, CYC[1]]], float))
    return m - cyl((x - 3, CYC[0], CYC[1]), (x + 3, CYC[0], CYC[1]), 2.05, 16)


def ret_guide_z(kind):
    return max(ret_pin_z(kind, a) for a in range(0, 360, 2)) + 3.0


def ret_rocker_parts(kind, st):
    g = RET[kind]; xm = CAM_X[kind]; xp = g['xp']; xr = g['xr']; zp = g['zp']; sgn = 1.0 if xm > xp else -1.0
    am, ar = ret_arms(kind)
    a = st.cycle % 360.0
    psi = ret_psi(kind, a)
    y0, y1 = RET_Y
    yC = CYC[0]
    # the beam at psi = 0 (horizontal), then turned about the pivot (axis along Y); the pins slide in the slots
    # (along the beam they sit at a/cos(psi): up to 1.1 a at 24 deg)
    e0, e1 = sorted((xp - sgn * (ar * 1.12 + 3.0), xp + sgn * (am * 1.12 + 3.0)))
    bar = box(e0, e1, y0, y1, zp - 1.8, zp + 1.8)
    for arm, sg in ((am, sgn), (ar, -sgn)):
        s0, s1 = sorted((xp + sg * (arm - 1.5), xp + sg * (arm * 1.12 + 1.6)))
        bar = bar - box(s0, s1, y0 - 1, y1 + 1, zp - 1.25, zp + 1.25)
    bar = bar + cyl((xp, y0, zp), (xp, y1, zp), 3.5, 20) - cyl((xp, y0 - 1, zp), (xp, y1 + 1, zp), 1.55, 12)
    m = geo.roty(bar, -sgn * math.degrees(psi), xp, zp)
    if kind == 'rotate':
        m = m.translate((0, 0, -0.05))      # rev. 0.16: the beam rests on the main rod's pin (it hung 0.05 mm over it)
    out = [Part(f'return rocker {kind}', 'drive', 'print', m, (200, 120, 60), f'ret_rocker_{kind}', 'PETG',
                note='коромысло-коромысло: пальцы основного и обратного толкателей в пазах (ред. 0.14)', mov='cycle')]
    # the return push rod: roller on the return cam, pin into the beam, guided above the beam
    zr = ret_roller_z(kind, a); zpin = zr + RET_PIN_DZ
    zg = ret_guide_z(kind)
    pin_min = min(ret_pin_z(kind, b) for b in range(0, 360, 2))
    top = zpin + (zg + 3.0 - pin_min) + 0.5
    rod = zcyl(xr, yC, zr + 0.3, top, 1.5, 12)
    rod = rod + cyl((xr - 1.5, yC, zr), (xr + 1.5, yC, zr), 2.0, 16)
    rod = rod + cyl((xr, y0 - 0.6, zpin), (xr, yC, zpin), 1.235, 16)
    out.append(Part(f'return rod {kind}', 'drive', 'buy', rod, COL['steel'], 'rod3x30', 'сталь',
                    'обратный толкатель с роликом (ред. 0.14)', mov='cycle'))
    py0, py1 = g['yp']
    post = box(xp - 2.0, xp + 2.0, py0, py1, 0.0, zg + 3.0)
    gx0, gx1 = sorted((xr - sgn * 2.4, xp))
    arm_ = box(gx0, gx1, py0, yC + 2.6, zg, zg + 3.0) - zcyl(xr, yC, zg - 1, zg + 4, 1.6, 16)    # under the key levers (z 53)
    # rev. 0.26: a tube behind the beam (it slid 4 mm along its pin); not a collar of the post: the beam goes there to take the rod's pin
    out.append(Part(f'return rocker spacer {kind}', 'drive', 'buy', cyl((xp, py1 + 0.05, zp), (xp, y0 - 0.1, zp), 3.0, 20) - cyl((xp, py1 - 1, zp), (xp, y0 + 1, zp), 1.55, 16),
                    COL['steel'], f'tube6x3_1x{y0 - py1 - 0.15:.1f}'.replace('.', '_'), 'сталь', 'дистанционная трубка на оси коромысла (ред. 0.26)'))
    out.append(Part(f'return rocker post {kind}', 'drive', 'print', post + arm_, (110, 112, 120), 'ret_post', 'PETG',
                    note='стойка коромысла с направляющей обратного толкателя, на основании (ред. 0.14)'))
    out.append(Part(f'return rocker pin {kind}', 'drive', 'buy', cyl((xp, py0 + 0.5, zp), (xp, y1 + 1.0, zp), 1.5, 12),
                    COL['steel'], 'pin3x12', 'сталь', 'ось коромысла (ред. 0.14)'))
    out.append(Part(f'return rocker clip {kind}', 'drive', 'buy', cyl((xp, y1 + 0.1, zp), (xp, y1 + 0.6, zp), 3.0, 20) - cyl((xp, y1 - 1, zp), (xp, y1 + 2, zp), 1.15, 12),
                    COL['steel'], 'eclip2_3', 'сталь', 'стопорное кольцо DIN 6799 на оси коромысла (ред. 0.26)'))
    return out

WCLICK_X = (234.0, 237.0)        # rev. 0.17: the winding ratchet (against the winding gear's face) and its click; rev. 0.19: on the rear barrel
WCLICK_N, WCLICK_R = 20, (17.0, 21.0)
WCLICK_FACE = -101.0             # deg: a steep face of the ratchet (the click's nose sits just past it)


def winding_click(yb, zb):
    out = []
    x0, x1 = WCLICK_X
    to_x = lambda cs, w: cs.extrude(w).transform(np.array([[0, 0, 1, x0], [1, 0, 0, yb], [0, 1, 0, zb]], float))
    # ratchet_profile: tooth k rises from the root at a0 to the tip at a1, the steep face at a1 (radial)
    ph = math.radians(WCLICK_FACE) - 2 * math.pi / WCLICK_N
    rt = geo.ratchet_profile(WCLICK_N, WCLICK_R[0], WCLICK_R[1]).rotate(math.degrees(ph))
    rt = to_x(rt, x1 - x0) - cyl((x0 - 1, yb, zb), (x1 + 1, yb, zb), 5.3, 32)
    for sg in (-1, 1):
        rt = rt - cyl((x0 - 1, yb + sg * 11.0, zb), (x1 + 1, yb + sg * 11.0, zb), 1.0, 12)
    out.append(Part('winding ratchet', 'drive', 'cut', rt, COL['steel'], 'ratchet20_3mm', 'сталь',
                    'храповик завода: 20 зубьев, Ø42, сталь 3 мм, двумя штифтами к колесу завода; ось заднего барабана проходит сквозь него свободно (ред. 0.17, 0.19)'))
    # the nose: a circle r 1.2 touching the steep face on its root side; the click pushes along the tangent
    th = math.radians(WCLICK_FACE) + math.asin(1.25 / 19.0)
    tip = (19.0 * math.cos(th), 19.0 * math.sin(th))
    t_ = (-math.sin(th), math.cos(th))
    piv = (tip[0] + 20.0 * t_[0], tip[1] + 20.0 * t_[1])
    # the nose sits by the steep face; a neck goes from it straight out beside the face past the tips (it clears the next
    # tooth's slope), the arm from there to the pivot keeps clear of the tips (until 0.17 rev. it was the hull of the nose
    # and the pivot minus the tips' circle -- the nose was cut off)
    ro = WCLICK_R[1] + 1.8
    A_ = (ro * math.cos(th), ro * math.sin(th))
    cs = geo.CrossSection.hull(geo.CrossSection.circle(3.5, 32).translate(piv) + geo.CrossSection.circle(1.0, 24).translate(A_))
    cs = cs - geo.CrossSection.circle(2.05, 24).translate(piv) - geo.CrossSection.circle(WCLICK_R[1] + 0.3, 96)
    cs = cs + geo.CrossSection.hull(geo.CrossSection.circle(1.2, 24).translate(tip) + geo.CrossSection.circle(1.0, 24).translate(A_))
    out.append(Part('winding click', 'drive', 'cut', to_x(cs, x1 - x0 - 0.2), COL['steel'], 'click_3mm', 'сталь',
                    'собачка храповика завода, сталь 3 мм (ред. 0.17)'))
    py, pz = yb + piv[0], zb + piv[1]
    out.append(Part('winding click pin', 'drive', 'buy', cyl((x0 + 0.2, py, pz), (RCHEEK_X[1], py, pz), 2.0, 16), COL['steel'], 'rod4x15',
                    'сталь', 'ось собачки 4 мм, запрессована в правую щёку заднего барабана; вдоль оси собачку держат пружина и торец колеса завода (ред. 0.17)'))
    out.append(spring('winding click spring', 'drive', (x1 - 0.15, py, pz), (x1 + 3.0, py, pz), 3.4,
                      'spring_t_6_8', 'пружина кручения 6,8×0,6 мм на оси собачки, ножки на собачке и щёке, 2 Н·мм (ред. 0.17)', 'fixed',
                      a='winding click', b='rear cheek right'))
    for sg in (-1, 1):
        out.append(Part(f'winding ratchet pin {sg:+d}', 'drive', 'buy', cyl((x0 - 3.0, yb + sg * 11.0, zb), (x1 + 0.3, yb + sg * 11.0, zb), 1.0, 12),
                        COL['steel'], 'pin2x6', 'сталь', 'штифт храповика в колесо завода (ред. 0.17)'))
    return out


RCHEEK_X = (244.5, 249.5)       # the rear barrel's right cheek (between the posts of the beams)
LCHEEK_X = (171.5, 176.0)       # its left cheek (between the beams)


def sprocket(x_hub, y, z, ph=0.0):
    """a chain wheel 05B, z teeth: a disc 2.8 mm with the rollers' seats, a hub toward the frame"""
    n, R, xc = CHAIN['z'], CHAIN['R'], CHAIN['x']
    ra = CHAIN['p'] * (0.6 + 1 / math.tan(math.pi / n)) / 2
    seats = geo.CrossSection.circle(ra, 96)
    for k in range(n):
        a = ph + 2 * math.pi * (k + 0.5) / n
        c = (R * math.cos(a), R * math.sin(a))
        o = ((R + 6.0) * math.cos(a), (R + 6.0) * math.sin(a))
        seats = seats - geo.CrossSection.hull(geo.CrossSection.circle(2.55, 20).translate(c) + geo.CrossSection.circle(4.2, 20).translate(o))
    d = seats.extrude(2.8).transform(np.array([[0, 0, 1, xc - 1.4], [1, 0, 0, y], [0, 1, 0, z]], float))
    return d + cyl((x_hub[0], y, z), (x_hub[1], y, z), CHAIN['r_hub'], 48) - cyl((x_hub[0] - 1, y, z), (x_hub[1] + 1, y, z), 5.0, 24)


def chain_points():
    """the pins of the chain's 62 links in (y, z), one pitch apart along the loop of the two equal wheels: 8.5 pitches on
    a wheel, 22.5 on a strand. The first pin is at the upper strand's end on the front wheel"""
    a, b = np.array([BARREL['y'], BARREL['z']]), np.array([REAR['y'], REAR['z']])
    u = (b - a) / np.linalg.norm(b - a); v = np.array([-u[1], u[0]]); R, st = CHAIN['R'], 2 * math.pi / CHAIN['z']
    h, l = CHAIN['z'] / 2, (CHAIN['n'] - CHAIN['z']) / 2
    out = []
    for k in range(CHAIN['n']):
        if k <= h:
            q = a + R * (math.cos(math.pi / 2 + k * st) * u + math.sin(math.pi / 2 + k * st) * v)
        elif k <= h + l:
            q = a - R * v + (b - a) * (k - h) / l
        elif k <= 2 * h + l:
            t = -math.pi / 2 + (k - h - l) * st
            q = b + R * (math.cos(t) * u + math.sin(t) * v)
        else:
            q = b + R * v + (a - b) * (k - 2 * h - l) / l
        out.append(q)
    return out


def chain_mesh():
    """05B-1: rollers 5 mm, plates 7.1 mm high, 8.6 mm over the pins"""
    pts, xc = chain_points(), CHAIN['x']
    L = []
    for k, q in enumerate(pts):
        q2 = pts[(k + 1) % len(pts)]
        L.append(cyl((xc - 1.45, *q), (xc + 1.45, *q), 2.5, 12)); L.append(cyl((xc - 4.3, *q), (xc + 4.3, *q), 1.15, 10))
        x0 = 1.5 if k % 2 else 2.5
        for sg in (-1, 1):
            a, b = sorted((xc + sg * x0, xc + sg * (x0 + 0.8)))
            L.append(geo.Manifold.batch_hull([cyl((a, *q), (b, *q), 3.4, 14), cyl((a, *q2), (b, *q2), 3.4, 14)]))
    return geo.union(L)


def clock_hooks(which, name, x0, x1, y, z, Rw, t, Ra, spec):
    """rev. 0.24: a clock spring and what holds its two ends (until then its inner end was 4 mm off the arbor and nothing held
    either). The arbor (10 mm) gets a hub as thick as the band can be wound on, pinned to it by two pins 3 mm right through;
    their heads stand out of the hub by the band's thickness, and the holes of the band's inner end hang on them. The
    outer end hangs on two pins pressed into the barrel's wall from outside."""
    xs = [x0 + (x1 - x0) * f for f in (0.28, 0.72)]
    rr = lambda xc, r0, r1, rad, u: cyl((xc, y + u[0] * r0, z + u[1] * r0), (xc, y + u[0] * r1, z + u[1] * r1), rad, 20)
    up, dn = (0.0, 1.0), (0.0, -1.0)
    m = cyl((x0, y, z), (x1, y, z), Rw - 0.5, 64) - cyl((x0 - 1, y, z), (x1 + 1, y, z), Ra, 32)
    for xc in xs:
        m = m - rr(xc, Ra - 1.0, Ra + t + 0.1, 1.6, up) - rr(xc, Rw - 0.5 - t, Rw + 1.0, 1.6, dn)
    out = [Part(name, 'drive', 'buy', m, spec['color'], spec['bom'], 'сталь', spec['note'])]
    hub = cyl((x0 + 0.5, y, z), (x1 - 0.5, y, z), Ra - 0.05, 48) - cyl((x0, y, z), (x1, y, z), 5.0, 32)
    out.append(Part(f'{which} arbor hub', 'drive', 'cut', hub, COL['steel'], f'arbor_hub_{which}', 'сталь',
                    note=f'втулка Ø{2 * Ra:.0f} на оси барабана: на неё навивается пружина; на двух сквозных штифтах 3 мм'))
    for i, xc in enumerate(xs):
        out.append(Part(f'{which} arbor hub pin {i + 1}', 'drive', 'buy', rr(xc, -(Ra - 1.0), Ra + t, 1.5, up), COL['steel'], f'pin3x{2 * Ra - 1 + t:.1f}', 'сталь',
                        f'штифт 3×{2 * Ra - 1 + t:.1f} сквозь втулку и ось барабана; выступает на толщину ленты — на нём внутренний конец пружины'.replace('.', ',')))
        out.append(Part(f'{which} wall hook pin {i + 1}', 'drive', 'buy', rr(xc, Rw - 0.5 - t, Rw + 2.4, 1.5, dn), COL['steel'], f'pin3x{2.9 + t:.1f}', 'сталь',
                        f'штифт 3×{2.9 + t:.1f} в стенке барабана с натягом, снаружи заподлицо; на нём наружный конец пружины'.replace('.', ',')))
    return out


def clock_bores(parts, which, barrel, arbor, x0, x1, y, z, Rw, Ra):
    """the holes of clock_hooks' pins: through the hub and the arbor (drilled together), and in the barrel's wall (printed, 0.05 mm
    under the pin's size)"""
    for q in parts:
        for f in (0.28, 0.72):
            xc = x0 + (x1 - x0) * f
            if q.name in (f'{which} arbor hub', arbor):
                q.mesh = q.mesh - cyl((xc, y, z - Ra - 1.0), (xc, y, z + Ra + 1.0), 1.5, 20)
            elif q.name == barrel:
                q.mesh = q.mesh - cyl((xc, y, z - Rw + 1.0), (xc, y, z - Rw - 6.0), 1.475, 20)


def rear_barrel():
    """rev. 0.19: the second barrel with its spring, arbor, cheeks, the winding pair and the crank, and the chain"""
    parts = []
    y, z, R, X0, X1 = REAR['y'], REAR['z'], REAR['r'], REAR['x0'], REAR['x1']
    bore = cyl((X0 - 1, y, z), (X1 + 1, y, z), 5.1, 32)
    sh = cyl((X0 + 2.5, y, z), (X1, y, z), R, 96) + cyl((X0 + 2.5, y, z), (X0 + 12.0, y, z), R + BARREL_RIM, 96) + \
        cyl((X0 + 12.0, y, z), (X0 + 15.0, y, z), R + BARREL_RIM, 96, r1=R) - cyl((X0, y, z), (X1 - 2.5, y, z), R - 2.5, 96) - bore
    parts.append(Part('rear barrel', 'drive', 'print', sh, (150, 120, 90), 'barrel2', 'PETG',
                      note='задний барабан Ø96×50 мм: стакан, дно справа привинчено к колесу завода; ручка вращает сам барабан (ред. 0.19)'))
    lid = cyl((X0, y, z), (X0 + 2.5, y, z), R + BARREL_RIM, 96) - bore
    parts.append(Part('rear barrel lid', 'drive', 'print', lid, (150, 120, 90), 'barrel2_lid', 'PETG', note='крышка заднего барабана, на шести потайных винтах М2×10 в стенку (ред. 0.19)'))
    parts += clock_hooks('rear', 'rear mainspring', X0 + 3.0, X1 - 3.0, y, z, R - 2.5, 0.7, REAR['Ra'],
                        dict(color=(90, 90, 100), bom='mainspring2', note=f'вторая заводная пружина {REAR["b"]:.0f}×0,7 мм, около 4,6 м; сталь {P.SPRING_SIG:.0f} МПа (ред. 0.19)'))
    x_end = CHAIN['hub'][1] + 2.0
    for nm, xc, (yy, zz) in (('front', BARREL['x0'] - 15.0, (BARREL['y'], BARREL['z'])), ('rear', LCHEEK_X[0], (y, z))):
        parts.append(Part(f'barrel arbor clip {nm}', 'drive', 'buy', cyl((xc - 1.1, yy, zz), (xc - 0.1, yy, zz), 9.0, 32) - cyl((xc - 2, yy, zz), (xc, yy, zz), 4.5, 24),
                          COL['steel'], 'eclip8', 'сталь', 'шайба стопорная 8 мм на оси барабана, снаружи левой щеки (ред. 0.19)'))
    parts.append(Part('rear arbor', 'drive', 'buy', cyl((169.4, y, z), (x_end, y, z), 5.0, 24), COL['steel'], 'rod10x90', 'сталь',
                      'вал 10 мм — ось заднего барабана: внутренний конец пружины вращает его, звёздочка на нём ведёт цепь (ред. 0.19)'))
    clock_bores(parts, 'rear', 'rear barrel', 'rear arbor', X0 + 3.0, X1 - 3.0, y, z, R - 2.5, REAR['Ra'])
    # the winding pair: the wheel on the barrel's bottom, the pinion on the crank's axle in the right cheek
    gx, w = WINDG['x0'], 6.0
    yw, zw = WINDG['y'], WINDG['z']
    parts.append(Part('winding gear', 'drive', 'buy', gear_x(WINDG['gear'], WINDG['m'], y, z, gx, w) - cyl((gx - 1, y, z), (gx + w + 1, y, z), 5.3, 32), COL['steel'], 'gear45_m15_steel', 'сталь',
                      'колесо завода 45 зубьев m 1,5, ширина 6 мм, сталь, на шести винтах М3 на дне заднего барабана (ред. 0.19; было 54 на оси)'))
    parts.append(Part('winding pinion', 'drive', 'buy', gear_x(WINDG['pin'], WINDG['m'], yw, zw, gx + 1.0, w - 1.0, mesh_phase(WINDG['gear'], 0.0, (y, z), WINDG['pin'], (yw, zw))) -
                      cyl((gx - 1, yw, zw), (gx + w + 1, yw, zw), 4.0, 24), COL['steel'], 'pinion15_m15_steel', 'сталь',
                      'шестерня завода 15 зубьев m 1,5, сталь, напрессована на ось ручки (ред. 0.19)'))
    for q in winding_click(y, z):
        parts.append(q)
    parts.append(Part('winding crank axle', 'drive', 'buy', cyl((gx + 1.0, yw, zw), (274.5, yw, zw), 4.0, 24), COL['steel'], 'rod8x48', 'сталь',
                      'ось ручки завода 8 мм: вращается в правой щеке заднего барабана, выходит из стенки в сердцевине кроны (ред. 0.19)'))
    parts.append(Part('winding crank clip', 'drive', 'buy', cyl((RCHEEK_X[1] + 0.2, yw, zw), (RCHEEK_X[1] + 1.0, yw, zw), 7.0, 24) - cyl((RCHEEK_X[1], yw, zw), (RCHEEK_X[1] + 2, yw, zw), 3.5, 16),
                      COL['steel'], 'eclip7', 'сталь', 'шайба стопорная 7 мм на оси ручки, снаружи щеки (ред. 0.19)'))
    crank = cyl((267.0, yw, zw), (275.0, yw, zw), 8.0, 32) + box(269.0, 275.0, yw - 5, yw + 5, zw, zw + 90) + cyl((274.0, yw, zw + 85), (301.0, yw, zw + 85), 6, 24)
    crank = crank - cyl((266.0, yw, zw), (274.5, yw, zw), 4.0, 24)
    parts.append(Part('winding crank', 'drive', 'print', crank, (60, 62, 70), 'crank', 'PETG', note='ручка завода R 85 мм, на оси винтом М3 (ред. 0.19)'))
    # the cheeks: plates between the beams (left) and between their posts (right), a flange at each end with M5 in the slots
    ya, yb = P.RAIL_Y[0] + P.EXT / 2, P.RAIL_Y[1] - P.EXT / 2
    if ya > yb:
        ya, yb = P.RAIL_Y[1] + P.EXT / 2, P.RAIL_Y[0] - P.EXT / 2
    x0, x1 = LCHEEK_X
    pl = geo.Manifold.batch_hull([box(x0, x1, ya, ya + 4, 72, 88), box(x0, x1, yb - 4, yb, 72, 88), cyl((x0, y, z), (x1, y, z), 14.0, 48)])
    pl = pl + box(x0 - 15.0, x1, ya, ya + 5, 72, 88) + box(x0 - 15.0, x1, yb - 5, yb, 72, 88)
    pl = pl + cyl((x1 - 1, y, z), (X0 - 0.3, y, z), 9.0, 32) - cyl((x0 - 1, y, z), (x1 + 3, y, z), 5.1, 24)
    parts.append(Part('rear cheek left', 'drive', 'print', pl, (110, 112, 120), 'rear_cheek_l', 'PETG', note='левая щека заднего барабана: между брусьями рамы, винты М5 в пазы (ред. 0.19)'))
    x0, x1 = RCHEEK_X
    pr = geo.Manifold.batch_hull([box(x0, x1, ya, ya + 4, 44, 90), box(x0, x1, yb - 4, yb, 44, 90), cyl((x0, y, z), (x1, y, z), 14.0, 48), cyl((x0, y + 17.5, z - 21.0), (x1, y + 17.5, z - 21.0), 9.0, 32)])
    pr = pr + geo.Manifold.batch_hull([cyl((x0, yw, zw), (x1, yw, zw), 9.0, 32), box(x0, x1, ya + 6, y + 6, 70, 89)]) + cyl((WCLICK_X[1] + 0.3, y, z), (x1, y, z), 9.0, 32) + cyl((235.0, yw, zw), (x1, yw, zw), 7.5, 32)
    pr = pr + box(231.0, x1, ya, ya + 5, 44, 90) + box(231.0, x1, yb - 5, yb, 44, 90)
    pr = pr - cyl((234, y, z), (x1 + 2, y, z), 5.1, 24) - cyl((234, yw, zw), (x1 + 2, yw, zw), 4.1, 24)
    parts.append(Part('rear cheek right', 'drive', 'print', pr, (110, 112, 120), 'rear_cheek_r', 'PETG',
                      note='правая щека заднего барабана: между стойками брусьев, винты М5 в пазы; в ней ось барабана, ось ручки и ось собачки завода (ред. 0.19)'))
    for nm, (yy, zz) in (('front', (BARREL['y'], BARREL['z'])), ('rear', (y, z))):
        # a tooth's seat of each wheel is at a pin of the chain on it (chain_points: pin 0 and pin 31)
        q = chain_points()[0 if nm == 'front' else 31]
        ph = math.atan2(q[1] - zz, q[0] - yy) - math.pi / CHAIN['z']
        parts.append(Part(f'chain wheel {nm}', 'drive', 'buy', sprocket(CHAIN['hub'], yy, zz, ph) - cyl((252.0, yy - 17, zz), (252.0, yy + 17, zz), 1.5, 16), COL['steel'], 'sprocket05B_17', 'сталь',
                          'звёздочка 05B, 17 зубьев, ступица Ø32, отверстие 10 мм (ред. 0.19)'))
        parts.append(Part(f'chain wheel pin {nm}', 'drive', 'buy', cyl((252.0, yy - 15.8, zz), (252.0, yy + 15.8, zz), 1.5, 16), COL['steel'], 'pin3x32', 'сталь',
                          'штифт 3×31,6 сквозь ступицу звёздочки и ось: полный момент пружины 6,8 Н·м (ред. 0.19)'))
    parts.append(Part('barrel arbor sleeve', 'drive', 'buy', cyl((234.2, BARREL['y'], BARREL['z']), (249.8, BARREL['y'], BARREL['z']), 7.0, 24) - cyl((234, BARREL['y'], BARREL['z']), (250, BARREL['y'], BARREL['z']), 5.05, 24),
                      COL['steel'], 'tube14x10x15.6', 'сталь', 'втулка на оси переднего барабана между щекой и звёздочкой (ред. 0.19)'))
    parts.append(Part('winding chain', 'drive', 'buy', cached('chain05B19', chain_mesh), (120, 122, 128), 'chain05B_62', 'сталь',
                      'роликовая цепь 05B-1, шаг 8 мм, 62 звена, с замком: ось заднего барабана вращает ось переднего (ред. 0.19)'))
    return parts


BARREL_RIM = 1.0        # rev. 0.18g: mm the barrel's wall is thicker under the lid


def drive(st):
    parts = []
    ax = train_axes()
    yb, zb = ax['barrel']; X0, X1, R = BARREL['x0'], BARREL['x1'], BARREL['r']
    bore = cyl((X0 - 1, yb, zb), (X1 + 1, yb, zb), 5.1, 32)
    # rev. 0.18g: the lid's screws had no room in the 2.5 mm wall: it is 3.5 mm thick under the lid (a cone leads to it;
    # no more, for the head of the cheek's M5)
    barrel = cyl((X0, yb, zb), (X1 - 2.5, yb, zb), R, 96) + cyl((X1 - 12.0, yb, zb), (X1 - 2.5, yb, zb), R + BARREL_RIM, 96) + \
        cyl((X1 - 15.0, yb, zb), (X1 - 12.0, yb, zb), R, 96, r1=R + BARREL_RIM) - cyl((X0 + 2.5, yb, zb), (X1, yb, zb), R - 2.5, 96) - bore
    parts.append(Part('spring barrel', 'drive', 'print', barrel, (150, 120, 90), 'barrel', 'PETG',
                      note='барабан Ø120×38 мм: стакан с дном; под крышкой стенка 3,5 мм; крышка отдельно, на винтах; дно привинчено к шестерне (ред. 0.18g)'))
    lid = cyl((X1 - 2.5, yb, zb), (X1, yb, zb), R + BARREL_RIM, 96) - bore
    parts.append(Part('spring barrel lid', 'drive', 'print', lid, (150, 120, 90), 'barrel_lid', 'PETG', note='крышка барабана, на шести потайных винтах М2×10 в стенку (ред. 0.18g)'))
    parts += clock_hooks('barrel', 'mainspring', X0 + 3.0, X1 - 3.0, yb, zb, R - 2.5, 0.8, 9.0,
                        dict(color=(90, 90, 100), bom='mainspring', note=f'заводная пружина 32×0,8 мм, около 6 м; сталь с допускаемым напряжением изгиба {P.SPRING_SIG:.0f} МПа (ред. 0.14)'))
    # rev. 0.19: the arbor is no longer held by the crank's click: the chain from the rear barrel's arbor turns it (the
    # winding pair, the ratchet and the crank are on the rear barrel: rear_barrel)
    parts.append(Part('barrel arbor', 'drive', 'buy', cyl((X0 - 17.1, yb, zb), (CHAIN['hub'][1] + 2.0, yb, zb), 5.0, 24), COL['steel'],
                      'rod10x90', 'сталь', 'вал 10 мм — ось переднего барабана; её вращает цепь от заднего (ред. 0.19)'))
    clock_bores(parts, 'barrel', 'spring barrel', 'barrel arbor', X0 + 3.0, X1 - 3.0, yb, zb, R - 2.5, 9.0)
    parts += rear_barrel()
    # stage 1 (m 1.5) and stage 2 (m 1)
    y1, z1 = ax['int1']; y2, z2 = ax['int2']
    gx = X0 - 10.0
    # rev. 0.14: the wound machine holds the spring's full torque on every stage to the cycle stop, so the stages are
    # sized for it: the pinions bought, steel; the printed wheels wider (stage 1: 8 -> 9.8 mm toward the barrel (the motor
    # cheek is on the other side), 18 MPa; stage 2: 5 -> 8 mm,
    # 15 MPa at 6.8 N m on the barrel; PETG creeps under a standing load)
    parts.append(Part('barrel gear', 'drive', 'print', gear_x(ZG['barrel'], ZG['m1'], yb, zb, gx, 10.0), (150, 120, 90), 'gear_barrel', 'PETG',
                      note='m = 1,5; ширина 10 мм, вплотную к дну барабана, шесть винтов М3 из барабана (ред. 0.18g)'))
    parts.append(Part('int1 shaft', 'drive', 'buy', cyl((gx - 22, y1, z1), (P.FRAME_X - 18, y1, z1), 3.0, 16), COL['steel'], 'rod6x60', 'сталь'))
    parts.append(Part('int1 pinion', 'drive', 'buy', gear_x(ZG['pin'], ZG['m1'], y1, z1, gx, 9.8, mesh_phase(ZG['barrel'], 0.0, (yb, zb), ZG['pin'], (y1, z1))), COL['steel'], 'pinion12_m15_steel',
                      'сталь', 'шестерня 12 зубьев m 1,5, ширина 10 мм, сталь, покупная (ред. 0.14)'))
    parts.append(Part('int1 gear', 'drive', 'print', gear_x(ZG['int1'], 1.0, y1, z1, gx - 17, 8), (150, 120, 90), 'gear_int1', 'PETG',
                      note='m = 1; ширина 8 мм (ред. 0.14; было 5)'))
    parts.append(Part('int2 shaft', 'drive', 'buy', cyl((gx - 20, y2, z2), (X_LAY - 4, y2, z2), 2.0, 16), COL['steel'], 'rod4x60', 'сталь'))
    parts.append(Part('int2 pinion', 'drive', 'buy', gear_x(ZG['pin'], 1.0, y2, z2, gx - 17, 8, mesh_phase(ZG['int1'], 0.0, (y1, z1), ZG['pin'], (y2, z2))), COL['steel'], 'pinion12_m1_steel', 'сталь',
                      'шестерня 12 зубьев m 1, ширина 8 мм, сталь, покупная (ред. 0.14)'))
    # bevel int2 -> lay shaft, lay shaft along Y, bevel lay -> cycle shaft
    # rev. 0.16j: real straight bevel gears, m 1, on pitch cones with the apex where the shafts cross (they were blank
    # frustums off their cones, 3 mm apart and without teeth): 24 on int2 (pitch angle 63.4 deg), 12 on the lay shaft
    # (26.6 deg); 20 and 20 at 45 deg from the lay shaft to the cycle shaft
    rb, rp = ZG['bevel'] / 2, ZG['bevpin'] / 2
    dg = math.degrees(math.atan2(ZG['bevel'], ZG['bevpin']))
    apx1 = (X_LAY, y2, z2)
    parts.append(Part('bevel gear 24', 'drive', 'print', geo.bevel_gear(ZG['bevel'], 1.0, apx1, (-1, 0, 0), (0, 1, 0), dg, 4.5, 3.0, 6.0, 5.0),
                      (150, 120, 90), 'bevel24', 'PETG', note='коническая z 24, m 1, угол конуса 63,4° (ред. 0.16j)'))
    parts.append(Part('bevel pinion 12', 'drive', 'print', geo.bevel_gear(ZG['bevpin'], 1.0, apx1, (0, 1, 0), (-1, 0, 0), 90.0 - dg, 4.5, 3.0, 4.0, 3.0,
                                                                             math.pi / ZG['bevpin']),
                      (150, 120, 90), 'bevel12', 'PETG', note='коническая z 12, m 1, угол конуса 26,6° (ред. 0.16j)'))
    parts.append(Part('lay shaft', 'drive', 'buy', cyl((X_LAY, y2 + rb - 2, z2), (X_LAY, CYC[0] - 8, z2), 2.0, 16), COL['steel'], 'rod4x200', 'сталь',
                      'пруток 4 мм, 162 мм'))
    apx2 = (X_LAY, CYC[0], z2)
    parts.append(Part('bevel lay 1:1', 'drive', 'print', geo.bevel_gear(20, 1.0, apx2, (0, -1, 0), (-1, 0, 0), 45.0, 4.5, 3.0, 5.0, 3.0),
                      (150, 120, 90), 'bevel20', 'PETG', note='коническая z 20, m 1, 45° (ред. 0.16j)'))
    parts.append(Part('bevel cycle 1:1', 'drive', 'print', geo.bevel_gear(20, 1.0, apx2, (-1, 0, 0), (0, -1, 0), 45.0, 4.5, 3.0, 5.0, 3.0, math.pi / 20),
                      (150, 120, 90), 'bevel20', 'PETG', note='коническая z 20, m 1, 45° (ред. 0.16j)'))
    # governor on the cycle shaft 4:1, with a small flywheel
    yC, zC = CYC
    gxg = 184.0
    yD = yC + (ZG['gov'] + ZG['govpin']) / 2
    parts.append(Part('governor gear', 'drive', 'print', gear_x(ZG['gov'], 1.0, yC, zC, gxg), (150, 120, 90), 'gear_gov', 'PETG'))
    parts.append(Part('governor pinion', 'drive', 'print', gear_x(ZG['govpin'], 1.0, yD, zC, gxg, 4, mesh_phase(ZG['gov'], 0.0, (yC, zC), ZG['govpin'], (yD, zC))), (150, 120, 90), 'pinion8', 'PETG'))
    fan = union([box(gxg + 6, gxg + 7.5, yD - 1, yD + 1, zC - 15, zC + 15), box(gxg + 6, gxg + 7.5, yD - 15, yD + 15, zC - 1, zC + 1),
                 cyl((gxg + 5, yD, zC), (gxg + 9, yD, zC), 4, 16)])
    parts.append(Part('governor fan', 'drive', 'print', fan, (180, 160, 120), 'governor', 'PETG',
                      note='воздушный регулятор: 4 лопасти 30 мм, раствор подгоняется'))
    parts.append(Part('governor arbor', 'drive', 'buy', cyl((GB_X0 + 0.1, yD, zC), (gxg + 13.6, yD, zC), 1.5, 16), COL['steel'], 'rod3x30', 'сталь',
                      'ось регулятора 3 мм, 29,9 мм (ред. 0.14, ступень 2б: левым концом — в тормозной шайбе)'))
    parts += governor_brake(yD, zC)
    # rev. 0.14 (physics checks, node E): the flywheel the comment above promised. The cycle shaft with its cams is light
    # (4.8e-6 kg m2 by the meshes), and the reading's retraction (up to 23 mJ in some 20 deg) would stall it; motor.py
    # had taken 4e-5. A steel disc 31 x 3.2 mm on the governor arbor (x 16 through the 32/8 pair) gives 3.6e-5.
    parts.append(Part('governor flywheel', 'drive', 'buy', cyl((gxg + 9.6, yD, zC), (gxg + 12.8, yD, zC), 15.5, 48) -
                      cyl((gxg + 9, yD, zC), (gxg + 13.4, yD, zC), 1.5, 16), COL['steel'], 'disc31x3', 'сталь',
                      'маховик регулятора: стальной диск 31×3,2 мм на оси регулятора (ред. 0.14)'))
    parts.append(Part('cycle shaft', 'drive', 'buy', cyl((-160, yC, zC), (X_LAY - 8, yC, zC), 4.0, 24), COL['steel'], 'rod8x380', 'сталь',
                      'вал 8 мм, 366 мм — цикловой вал'))
    rot = st.cycle
    for kind, x in CAM_X.items():
        cm = rotx(cam_mesh(kind, x, lift=CAM_LIFT[kind]), rot, yC, zC)
        if kind in RET:     # rev. 0.14 (node B): roller loads 21..85 N -- 43..113 MPa on PETG; hardened steel
            parts.append(Part(f'cam {kind}', 'drive', 'cut', cm, COL['steel'], f'cam_{kind}', 'сталь',
                              note='кулачок: сталь 45 5 мм, закалка; ролик закалённый (ред. 0.14)', mov='cycle'))
        else:
            parts.append(Part(f'cam {kind}', 'drive', 'print', cm, (200, 120, 60), f'cam_{kind}', 'PETG', mov='cycle'))
    for kind in RET:                    # rev. 0.14: return cams of the rotate and lift push rods
        cm = rotx(cached(f'retcam_{kind}', lambda kind=kind: ret_cam_mesh(kind, RET[kind]['xr'])), rot, yC, zC)
        parts.append(Part(f'cam {kind} return', 'drive', 'cut', cm, COL['steel'], f'cam_{kind}_return', 'сталь',
                          note='обратный кулачок: сталь 45 5 мм, закалка; профиль — основной через коромысло, в выстое отступ 0,5 мм (ред. 0.14)', mov='cycle'))
    parts += TR.parts(st, Part, COL)               # rev. 0.27: the trip, the stop, the lock's cam, all on the shaft's free length
    for kind, x in CAM_X.items():
        lift = CAM_LIFT[kind] * cam_lift(CAM_PROFILE[kind], st.cycle % 360.0)
        h = 9.0 + lift
        # rev. 0.8: a rigid push rod with a finger at the top that reaches its own bellcrank or link (one Y lane each)
        top = CAM_TOP[kind] + lift
        yf = CAM_FINGER_Y[kind]
        fx = CAM_FINGER_X[kind]
        if kind in ('rotate', 'lift'):
            # rev. 0.9b: the finger carries a pin in the bellcrank's slot (long in X: the unit slides 9 mm over it)
            g = drive_bc_geom(kind)
            yf = g['ytip']
            zpin = g['zp'] + lift
            top = zpin - 2.8
            # rev. 0.9c: the finger runs low (under the bail and the arms' sweep) in a lane beside the input arm on +X,
            # then rises to the pin; the slide moves the bellcrank toward -X, away from that lane
            top = zpin - 11.5                 # over the U-frame rail (z 98) at rest, under the bail (118.6) at full lift
            xr0, xr1 = x + 3.7, x + 5.0         # rev. 0.21: 1.1 mm further +X (the rising rod went 0.9 mm into the end of the bellcrank's axle)
            rod = zcyl(x, yC, zC + h + 0.3, top, 1.5, 12) + box(x - 1.5, xr1, yC - 1.5, yC + 1.5, top - 2.0, top)
            rod = rod + box(xr0, xr1, min(yC, yf) - 1.5, max(yC, yf) + 1.5, top - 2.0, top)
            rod = rod + box(xr0, xr1, yf - 1.5, yf + 1.5, top - 2.0, zpin + 1.5) + \
                cyl((x - 3.0 - P.SLIDE_MAX, yf, zpin), (xr1, yf, zpin), 1.2, 12)
        else:
            rod = zcyl(x, yC, zC + h + 0.3, top, 1.5, 12)
            rod = rod + box(x + fx[0], x + fx[1], min(yC, yf) - 1.5, max(yC, yf) + 1.5, top - 2.0, top)
        roller = cyl((x - 2.5, yC, zC + h + 2.0), (x + 2.5, yC, zC + h + 2.0), 2.0, 16)
        if kind in RET:                 # rev. 0.14: the pin for the return rocker's slot, in front of the rod
            roller = roller + cyl((x, RET_Y[0] - 0.6, zC + h + 2.0 + RET_PIN_DZ), (x, yC, zC + h + 2.0 + RET_PIN_DZ), 1.235, 16)
        parts.append(Part(f'cam rod {kind}', 'drive', 'buy', rod + roller, COL['steel'], 'rod3x80', 'сталь',
                          'толкатель с роликом', mov='cycle'))
    for kind in RET:
        parts += ret_rocker_parts(kind, st)
    # rev. 0.16b (check of what holds each part): the detent, hammer and ribbon cam rods stood on their cams' rollers
    # with nothing round them (rotate and lift run in their return rockers and bellcranks): a guide bar with three bores
    # over the rotate return rocker, on a leg on the right cycle bearing block (one M3)
    # (the rods have their rollers below and their fingers above: the bores are slots open to the front, slid onto the
    # rods, and a cap with a tongue into each slot closes them; two M2)
    gk = ('detent', 'hammer', 'ribbon')
    grd = box(143.5, 174.0, yC - 3.0, yC + 3.0, 44.0, 48.0) + box(168.0, 174.0, yC - 3.0, yC + 3.0, zC + 8.0, 44.0)
    # rev. 0.21: a wall left of the detent's rod (its bore broke through the bar's end), behind the sweep of the rotate
    # rocker's end (y 0.8); the bar over the ribbon's roller 1.7 mm higher (the roller rises to z 45.5)
    grd = grd + box(142.65, 143.6, 1.1, yC + 3.0, 44.0, 48.0) + box(156.4, 163.6, yC - 3.0, yC + 3.0, 47.9, 49.7) - box(157.2, 162.8, yC - 4.0, yC + 4.0, 43.0, 45.7)
    grd = grd - union([zcyl(CAM_X[k], yC, 43.0, 50.0, 1.65, 12) + box(CAM_X[k] - 1.65, CAM_X[k] + 1.65, yC - 4.0, yC, 43.0, 50.0) for k in gk])
    parts.append(Part('cam rod guide', 'drive', 'print', grd, (110, 112, 120), 'camrod_guide', 'PETG',
                      note='направляющая толкателей кулачков фиксатора, молотка и ленты на правом подшипнике цикла; пазы открыты вперёд (ред. 0.16b)'))
    cap = box(143.5, 167.5, yC - 5.0, yC - 3.0, 44.0, 48.0) + union([box(CAM_X[k] - 1.6, CAM_X[k] + 1.6, yC - 3.0, yC - 1.65, 44.0, 48.0) for k in gk])
    cap = cap - box(143.0, 145.5, yC - 6.0, yC, 43.0, 49.0) - box(157.2, 162.8, yC - 6.0, yC, 43.0, 45.7)      # rev. 0.21: off the rotate rocker's end and the ribbon's roller
    parts.append(Part('cam rod guide cap', 'drive', 'print', cap, (110, 112, 120), 'camrod_guide_cap', 'PETG',
                      note='крышка пазов направляющей толкателей, два винта М2 (ред. 0.16b)'))
    # bearing blocks and motor cheeks
    for x in (-153.0, 120.0, 171.0):
        parts.append(Part(f'cycle bearing block {x:.0f}', 'drive', 'print',
                          box(x - 3, x + 3, yC - 8, yC + 8, 0, zC + 8) - cyl((x - 4, yC, zC), (x + 4, yC, zC), 4.1, 24),
                          (110, 112, 120), 'cycle_bearing', 'PETG'))
    for xp in (175.0, X1 + 2):
        plate = box(xp - 2, xp + 2, yb - 63, y2 + 9, 0, zb + 64)
        plate = plate - cyl((xp - 3, yb, zb), (xp + 3, yb, zb), 5.1, 24) - cyl((xp - 3, y1, z1), (xp + 3, y1, z1), 3.1, 16)
        plate = plate - cyl((xp - 3, y2, z2), (xp + 3, y2, z2), 2.1, 16)
        if xp > 200.0:                  # rev. 0.19: the chain's pull on the arbor beyond it: a longer bearing
            plate = plate + cyl((xp + 1, yb, zb), (xp + 6, yb, zb), 9.0, 32) - cyl((xp - 3, yb, zb), (xp + 7, yb, zb), 5.1, 24)
        if 170 < xp < 200:      # rev. 0.27: the seat of the N lever's spring
            plate = plate + cyl((NSPR['x1'] - 2.2, NSPR['y'], NSPR['z']), (NSPR['x1'] + 0.5, NSPR['y'], NSPR['z']), 1.3, 16)
        parts.append(Part(f'motor cheek {xp:.0f}', 'drive', 'print', plate, (110, 112, 120), 'motor_cheek', 'PETG',
                          note='щёка двигателя; печатается плашмя целиком (ред. 0.16b: была из двух частей встык)'))
    # rev. 0.16b: the bearing stood in the cross profile (y -80..-60): the model cut a pocket 10 x 10 x 20 for it in the
    # aluminium. It stands now in front of the profile, against its face, on the base plate
    parts.append(Part('lay shaft bearing', 'drive', 'print', box(X_LAY - 5, X_LAY + 5, -90, -80, 0, zC + 6) -
                      cyl((X_LAY, -91, zC), (X_LAY, -79, zC), 2.1, 16), (110, 112, 120), 'lay_bearing', 'PETG',
                      note='опора промежуточного вала перед поперечным профилем (ред. 0.16b: стояла в профиле)'))
    return parts


READ_CAM_X = 60.0           # rev. 0.10: the read cam on the cycle shaft (under the levers, between the bearings)
READ_CAM_LIFT = 4.5         # x 3 at the rocker: 13.5 mm of the retract wire
READ_PIV = (-8.0, 35.75)    # rocker pivot (y, z), axis along X; input arm 11 mm to the roller, output arm 33 mm down


def read_rocker_angle(st):
    """Rocker turn (deg from its middle position, + = roller up): the roller's centre, on its arc about the pivot, sits
    on the cam's pitch curve r = 9 + 2 + lift (the cam turned by st.cycle)."""
    if st.lock_read > 0.5 and st.cycle != 0.0:     # rev. 0.11: the lock pin holds the rocker where the cam leaves it at rest
        return read_rocker_angle(State())
    yC, zC = CYC
    py, pz = READ_PIV
    zr0 = zC + 9.0 + 2.0 + READ_CAM_LIFT * 0.5
    a0 = math.asin((zr0 - pz) / 11.0)

    def f(d):
        a = a0 + math.radians(d)
        cy, cz = py + 11.0 * math.cos(a), pz + 11.0 * math.sin(a)
        ag = math.degrees(math.atan2(cz - zC, cy - yC))          # from +Y toward +Z
        rp = 9.0 + 2.0 + READ_CAM_LIFT * cam_lift('read', (st.cycle + 90.0 - ag) % 360.0)
        return math.hypot(cy - yC, cz - zC) - rp
    lo, hi = -25.0, 25.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if f(lo) * f(mid) <= 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def reading(st):
    """rev. 0.10: code combs on the shuttle, the reading head on the U-frame, receivers, the read cam (reader.py)."""
    parts = RD.reader_parts(st, Part, COL) + RD.receivers(st, Part, COL)    # rev. 0.17a: no ends on the post's foot (the housings run from the arm)
    yC, zC = CYC
    cm = rotx(cam_mesh('read', READ_CAM_X, lift=READ_CAM_LIFT), st.cycle, yC, zC)
    parts.append(Part('cam read', 'drive', 'print', cm, (200, 120, 60), 'cam_read', 'PETG', mov='cycle'))
    py, pz = READ_PIV
    x0 = READ_CAM_X + 3.5
    zr0 = CYC[1] + 9.0 + 2.0 + READ_CAM_LIFT * 0.5
    a0 = math.asin((zr0 - pz) / 11.0)
    ry, rz = py + 11.0 * math.cos(a0), pz + 11.0 * math.sin(a0)
    rk = cyl((x0, py, pz), (x0 + 3.0, py, pz), 3.0, 16) + cyl((x0, py, pz), (x0 + 3.0, ry, rz), 1.5, 12) + \
        box(x0, x0 + 3.0, py - 1.5, py + 1.5, pz - 33.0, pz) + cyl((READ_CAM_X - 2.5, ry, rz), (x0 + 3.0, ry, rz), 0.8, 12)
    rk = rk + cyl((READ_CAM_X - 2.5, ry, rz), (READ_CAM_X + 2.5, ry, rz), 2.0, 16).translate((0, 0, 0))
    rk = rk - cyl((x0 - 1, py, pz), (x0 + 4, py, pz), 1.05, 12)
    parts.append(Part('read rocker', 'drive', 'print', rotx(rk, read_rocker_angle(st), py, pz), (200, 120, 60), 'read_rocker', 'PETG',
                      note='коромысло чтения 11/33 мм: ролик на кулачке, нижнее плечо тянет трос отвода щупов', mov='readrocker'))
    brk = box(x0 + 3.5, x0 + 6.5, py - 4.0, py + 4.0, 0.0, pz + 4.0) - cyl((x0 + 3, py, pz), (x0 + 7, py, pz), 1.05, 12)
    brk = brk - cyl((x0 + 3, READ_LOCK['y'], READ_LOCK['z']), (x0 + 7, READ_LOCK['y'], READ_LOCK['z']), 1.6, 16)   # rev. 0.11: bore of the read lock
    # rev. 0.18i: the bore of the cord (none until now, and the M3 stood across it: the screw is 4 mm to the right)
    brk = brk + box(x0 - 2.0, x0 + 8.9, py - 36.0, py - 28.0, 0.0, 6.0) - cyl((x0 + 1.5, py - 37.0, pz - 32.25), (x0 + 1.5, py - 27.0, pz - 32.25), 0.5, 12) + box(x0 + 3.5, x0 + 6.5, py - 30.0, py - 3.0, 0.0, 6.0)
    _GUIDE.clear()
    lock = read_lock(st)
    brk = brk + _GUIDE[0]
    parts.append(Part('read rocker bracket', 'drive', 'print', brk, (110, 112, 120), 'read_rocker_bracket', 'PETG',
                      note='стойка коромысла чтения и упор оболочки троса отвода; с ней одной деталью — направляющая запора чтения (ред. 0.16b)'))
    parts.append(Part('read rocker axle', 'drive', 'buy', cyl((x0 - 0.5, py, pz), (x0 + 7.0, py, pz), 1.0, 12), COL['steel'], 'rod2x10',
                      'сталь', 'ось коромысла 2 мм'))
    parts += lock
    parts.append(wire_cord('wire cord R', 'drive', (x0 + 1.5, py - 36.0, pz - 32.25), turn_yz((x0 + 1.5, py - 1.5, pz - 32.25), read_rocker_angle(st), py, pz),
                           'от оболочки троса R к нижнему плечу коромысла чтения', 'readrocker', 'read rocker bracket', 'read rocker', st))
    parts += pointer(st)
    return parts


# ------------------------------------------------------------------ rev. 0.11: the idle cycle (read lock, hammer lock)
# A space must not read (it would read the cell its cycle sends the shuttle to) and must not strike. Two lock pins do
# it, each pushed in by a small lever that a Bowden wire from the follower of frame W pulls. Until 0.16 a dead mark
# was locked out of the reading too (its cell had no tabs); since 0.16 its cell has zero tabs (H at k_bar for a nasal
# bar), it reads, and the O wire to the read lock is gone.
#  * read lock: a steel pin 3 mm along X in a guide on the read rocker's bracket; in, it stands 0.2 mm in front of
#    the rocker's lower arm while the cam keeps the rocker up (at rest), so when the cam drops at 118 deg the rocker
#    stays and the feelers stay in. Wire from W (rev. 0.16; until then O too).
#  * hammer lock: a pin 3 mm along X in a guide on the U-frame post, 0.3 mm in front of the hammer's arm at rest;
#    at the release (160 deg) the cocking lever's lip strikes the hammer's tail, the hammer cannot go, and the spring's
#    energy goes into the pin's rubber sleeve. The ribbon still lifts (no blow, no ink). Wire from W only.
# rev. 0.16e (springs): each pin is 4 mm longer (spr) and its guide stays: a compression spring on the pin between the
# guide's end and the head pushes it out (the levers moved 4 mm along)
READ_LOCK = dict(y=-6.06, z=10.75, x_in=63.0, L=16.5, travel=5.0, head=(7.0, 1.5), spr=4.0)
HAM_LOCK = dict(y=55.2, z=220.4, x_in=-1.0, L=22.0, travel=6.2, head=(7.0, 1.5), spr=4.0)
LOCK_LEVER_R = 9.0          # both levers: arms 9 mm (1:1), the wire pulls 1 mm per mm of pin travel


def lock_pin(x0, x1, y, z, head_left, head):
    d, t = head
    p = cyl((x0, y, z), (x1, y, z), 1.5, 16)
    hx = (x0, x0 + t) if head_left else (x1 - t, x1)
    return p + cyl((hx[0], y, z), (hx[1], y, z), d / 2, 24)


_GUIDE = []


def read_lock(st):
    parts = []
    g = READ_LOCK; y, z = g['y'], g['z']
    t = g['travel'] * (1.0 - st.lock_read)                      # the pin moves -X to go in
    x0 = g['x_in'] + t; x1 = x0 + g['L']
    parts.append(Part('read lock pin', 'drive', 'buy', lock_pin(x0, x1, y, z, False, g['head']), COL['steel'], 'pin3x16_5', 'сталь',
                      'штырь запора чтения Ø3×16,5 с головкой Ø7; входит на 5 мм перед нижним плечом коромысла', mov='readlock'))
    # guide: a block on the rocker bracket's stand (x 67..70), bored for the pin, with a pad for the lever's axle
    gx1 = g['x_in'] + g['L'] - 1.5 - 0.5 - g['spr']             # 0.5 + spr mm short of the head when the pin is in
    parts.append(spring('read lock spring', 'drive', (gx1 + 0.1, y, z), (x1 - g['head'][1] - 0.1, y, z), 2.2, 'spring_c_4_4x12',
                        'пружина сжатия 4,4×0,3 мм на штыре запора между направляющей и головкой: выводит штырь, 0,15 Н (ред. 0.16e)',
                        'readlock', a='read rocker bracket', b='read lock pin', st=st, wire=0.3))
    ax, ay = x1 - t + g['travel'] + 1.2, y + 1.0 - LOCK_LEVER_R     # lever axle: its arm's -X face on the head (pin out)
    ax = g['x_in'] + g['travel'] + g['L'] + 1.2
    gd = box(70.0, gx1, y - 3.5, y + 3.0, z - 4.0, z + 3.5) + box(70.0, gx1, y - 3.5, y + 3.0, 0.0, z - 4.0)
    gd = gd - cyl((66.0, y, z), (gx1 + 1.0, y, z), 1.6, 16)
    gd = gd + box(gx1 - 2.0, ax + 3.0, ay - 3.0, y - 3.0, 0.0, 4.0) + zcyl(ax, ay, 4.0, 6.0, 2.5, 16)
    gd = gd - zcyl(ax, ay, 0.0, 7.0, 1.05, 12)
    # rev. 0.16b: the guide is printed with the rocker's bracket (reading(), below): it stood beside it on the plate
    # with no room for a screw of its own
    _GUIDE.append(gd)
    phi = lock_phi(g['travel'] * st.lock_read)
    zl = (z - 1.2, z + 1.2)
    lev = zcyl(ax, ay, 6.2, zl[1], 2.5, 16) + box(ax - 1.2, ax + 1.2, ay - LOCK_LEVER_R - 1.0, ay + LOCK_LEVER_R + 1.0, *zl)
    lev = lev + box(ax - 1.2, ax + 1.2, ay - 1.5, ay + 1.5, 6.2, zl[0])
    lev = lev - zcyl(ax, ay, 6.0, zl[1] + 0.5, 1.05, 12)
    # rev. 0.27: the wire's arm toward -X (it stood in line with the pin's): it goes -Y, straight toward the spaces' shaft
    xw, yw = ax - LOCK_LEVER_R, ay; zw = z
    lev = lev - box(ax - 3.0, ax + 3.0, ay - 20.0, ay - 2.4, 6.0, zl[1] + 1.0) + box(xw - 1.6, ax, ay - 1.4, ay + 1.4, *zl) + zcyl(xw, ay, *zl, 1.7, 20)
    lev = lev - zcyl(xw, ay, 0.0, 20.0, 0.62, 16) - box(xw - 0.4, xw + 0.4, ay - 4.0, ay, zw - 0.5, zw + 0.5)
    blk = box(xw - 3.0, xw + 3.0, ay - 18.0, ay - 14.0, 0.0, zw + 3.0) + box(xw - 3.0, ax + 3.0, ay - 18.0, ay - 2.5, 0.0, 4.0)
    _GUIDE[-1] = _GUIDE[-1] + blk - cyl((xw, ay - 19.0, zw), (xw, ay - 13.0, zw), 1.58, 20)
    c_, s_ = math.cos(math.radians(phi)), math.sin(math.radians(phi)); wx, wy = ax - LOCK_LEVER_R * c_, ay - LOCK_LEVER_R * s_
    parts.append(Part('read lock wire end', 'drive', 'buy', zcyl(wx, wy, zw - 1.2, zw + 1.2, 0.6, 12) + cyl((wx, wy, zw), (xw, ay - 14.2, zw), 0.3, 8), COL['steel'], 'cable_end', 'сталь',
                      'наконечник троса в рычажке запора чтения (ред. 0.27)', mov='readlock'))
    parts.append(Part('read lock sheath stop', 'drive', 'buy', cyl((xw, ay - 20.0, zw), (xw, ay - 14.0, zw), 1.6, 20) - cyl((xw, ay - 21.0, zw), (xw, ay - 13.0, zw), 0.55, 12),
                      COL['steel'], 'sheath_ferrule', 'сталь', 'упор оболочки троса запора чтения на стойке коромысла (ред. 0.27)'))
    parts.append(Part('read lock lever', 'drive', 'print', rotz(lev, phi, ax, ay), (200, 120, 60), 'lock_lever', 'PETG',
                      note='рычажок запора 9/9 мм на вертикальной оси: плечо на головке штыря, плечо под трос от пробелов', mov='readlock'))
    parts.append(Part('read lock axle', 'drive', 'buy', zcyl(ax, ay, 4.0, zl[1] + 1.1, 1.0, 12), COL['steel'], 'rod2x10', 'сталь', 'ось с канавкой под кольцо (ред. 0.14)'))
    return parts


def hammer_lock(st, dx):
    parts = []
    g = HAM_LOCK; y, z = g['y'], g['z']
    t = g['travel'] * (1.0 - st.lock_hammer)                    # the pin moves -X to go in (it sits right of the hammer:
    x0 = g['x_in'] + t; x1 = x0 + g['L']                        # left of x -17 the carriage's end plate passes)
    parts.append(Part('hammer lock pin', 'uframe', 'buy', lock_pin(x0, x1, y, z, False, g['head']).translate((dx, 0, 0)), COL['steel'],
                      'pin3x22', 'сталь', 'штырь запора удара Ø3×22 с головкой Ø7 и резиновой втулкой; входит на 6,2 мм перед плечом молотка',
                      mov='hammerlock'))
    gx0, gx1 = 9.0, g['x_in'] + g['L'] - 1.5 - 0.5 - g['spr']    # 0.5 + spr mm short of the head when the pin is in
    parts.append(spring('hammer lock spring', 'uframe', (gx1 + 0.1 + dx, y, z), (x1 - g['head'][1] - 0.1 + dx, y, z), 2.2, 'spring_c_4_4x14',
                        'пружина сжатия 4,4×0,3 мм на штыре запора между направляющей и головкой: выводит штырь, 0,25 Н (ред. 0.16e)',
                        'hammerlock', a='hammer lock guide', b='hammer lock pin', st=st, wire=0.3))
    ax = g['x_in'] + g['travel'] + g['L'] + 1.2
    az = z - 1.0 - LOCK_LEVER_R
    # guide on a bar from the post's back plate (y 70..71, x -8..8), under the cocking lever's hub (y >= 71)
    gd = box(gx0, gx1, y - 4.0, y + 4.3, z - 4.0, z + 4.0) - cyl((gx0 - 1.0, y, z), (gx1 + 1.0, y, z), 1.6, 16)
    gd = gd + box(7.0, 10.5, y + 4.3, 70.6, z - 4.0, z + 2.0) + box(7.0, 8.5, 69.0, 70.6, 214.0, z + 2.0)
    # two cheeks down to the lever's axle (along Y), either side of the lever
    for y0, y1 in ((y - 4.2, y - 2.2), (y + 2.2, y + 4.2)):
        gd = gd + box(gx1 - 1.0, ax + 2.5, y0, y1, az - 2.5, z - 4.0 + 0.01)
    gd = gd - cyl((ax, y - 5.0, az), (ax, y + 5.0, az), 0.98, 12)          # rev. 0.18: the axle pressed in (it was loose along Y)
    # rev. 0.27: the wire pulls the lever's arm toward -X straight down; its stop hangs on the front cheek (on the other side the
    # carriage's right end plate comes past at the line's end)
    xw, zf = ax - LOCK_LEVER_R, az - 10.0
    gd = gd + box(xw - 3.0, xw + 3.0, y - 4.2, y - 2.2, zf - 4.0, az) + box(xw - 3.0, xw + 3.0, y - 4.2, y + 2.8, zf - 4.0, zf) - \
        zcyl(xw, y, zf - 5.0, zf + 1.0, 1.58, 20)
    parts.append(Part('hammer lock guide', 'uframe', 'print', gd.translate((dx, 0, 0)), (110, 112, 120), 'hammer_lock_guide', 'PETG',
                      note='направляющая запора удара на стойке молотка', mov='uframe'))
    phi = lock_phi(g['travel'] * st.lock_hammer)
    lev = cyl((ax, y - 1.8, az), (ax, y + 1.8, az), 2.5, 16) + box(ax - 1.2, ax + 1.2, y - 1.8, y + 1.8, az, az + LOCK_LEVER_R + 1.0)
    lev = lev + box(xw - 1.6, ax, y - 1.8, y + 1.8, az - 1.2, az + 1.2) + cyl((xw, y - 1.8, az), (xw, y + 1.8, az), 1.7, 20)
    lev = lev - cyl((ax, y - 3, az), (ax, y + 3, az), 1.05, 12)
    lev = lev - cyl((xw, y - 3, az), (xw, y + 3, az), 0.62, 16) - box(xw - 0.5, xw + 0.5, y - 0.4, y + 0.4, az - 3.0, az)      # rev. 0.27: the wire
    c_, s_ = math.cos(math.radians(phi)), math.sin(math.radians(phi)); wx, wz = ax - LOCK_LEVER_R * c_, az - LOCK_LEVER_R * s_
    parts.append(Part('hammer lock wire end', 'uframe', 'buy', (cyl((wx, y - 1.6, wz), (wx, y + 1.6, wz), 0.6, 12) + cyl((wx, y, wz), (xw, y, zf - 0.2), 0.3, 8)).translate((dx, 0, 0)),
                      COL['steel'], 'cable_end', 'сталь', 'наконечник троса в рычажке запора удара (ред. 0.27)', mov='hammerlock'))
    parts.append(Part('hammer lock sheath stop', 'uframe', 'buy', (zcyl(xw, y, zf - 6.0, zf, 1.6, 20) - zcyl(xw, y, zf - 7.0, zf + 1.0, 0.55, 12)).translate((dx, 0, 0)),
                      COL['steel'], 'sheath_ferrule', 'сталь', 'упор оболочки троса запора удара на его направляющей (ред. 0.27)', mov='uframe'))
    parts.append(Part('hammer lock lever', 'uframe', 'print', geo.roty(lev, -phi, ax, az).translate((dx, 0, 0)), (200, 120, 60), 'lock_lever', 'PETG',
                      note='рычажок запора удара 9/9 мм: верхнее плечо на головке штыря, боковое под трос от пробелов', mov='hammerlock'))
    parts.append(Part('hammer lock axle', 'uframe', 'buy', cyl((ax, y - 4.5, az), (ax, y + 4.5, az), 1.0, 12).translate((dx, 0, 0)),
                      COL['steel'], 'rod2x10', 'сталь', mov='uframe'))
    return parts


def lock_phi(push):
    """Turn of a lock lever (deg) that moves the pin's head by push mm: the arm's face corner (radius R + 1, 1.2 off the
    centre line) is what touches the head, so R sin(phi) is not quite it; 0.05 mm of clearance kept."""
    if push <= 0:
        return 0.0
    R = LOCK_LEVER_R + 1.0
    lo, hi = 0.0, 80.0
    for _ in range(40):
        m = 0.5 * (lo + hi); a = math.radians(m)
        if R * math.sin(a) - 1.2 * (1 - math.cos(a)) > push - 0.05:
            hi = m
        else:
            lo = m
    return lo


# rev. 0.16a: the builders' parts are remembered within a run. Each builder reads a few fields of the State; the first
# call records which (State.__getattribute__ below), and a later state with the same values of those fields gets the
# same parts back (copies of the Part records over the same, already evaluated, meshes) instead of building them anew.
# A builder is a function of the State and of constants only (no builder writes the State or module globals), so a
# state that agrees on the fields a run has read takes the same path through the builder and gets the same parts.
# TPM_NO_MEMO=1 turns it off (the check: the same reports with and without). Only the latest _MEMO_CAP values
# per builder are kept: the scenarios' loops ask the same values in a row.
_MEMO_ON = os.environ.get('TPM_NO_MEMO') != '1'
_MEMO = {}
_READS = []


def _freeze(v):
    if isinstance(v, dict):
        return tuple(sorted((k, _freeze(x)) for k, x in v.items()))
    if isinstance(v, (list, tuple)):
        return tuple(_freeze(x) for x in v)
    return v


def _state_get(self, name):
    if _READS and name in _STATE_FIELDS:
        _READS[-1].add(name)
    return object.__getattribute__(self, name)


_MEMO_CAP = 5                      # remembered field values per builder (the latest; rev. 0.18: 5 -- with the housings a run of 8 GB held no more)


def _memo_call(fn, st):
    if not _MEMO_ON:
        return fn(st)
    import copy
    from collections import OrderedDict
    fsets, table = _MEMO.setdefault(fn, ([], OrderedDict()))
    for fields in fsets:
        k = (fields, tuple(_freeze(object.__getattribute__(st, f)) for f in fields))
        hit = table.get(k)
        if hit is not None:
            table.move_to_end(k)
            if _READS:
                _READS[-1].update(fields)
            return [copy.copy(p) for p in hit]
    # rev. 0.18d: what the builder made in an earlier run, if its code and constants are the same (tools/model/bmemo.py)
    import bmemo as BM
    if BM.ON:
        BM.prime(_BUILDERS())
        for fields in BM.known_fields(fn):
            vals = tuple(_freeze(object.__getattribute__(st, f)) for f in fields)
            dk = BM.entry_key(fn, fields, vals)
            if dk is None:
                break
            got = BM.load(fn, dk, st, fields, Part)
            if got is not None:
                out = got[0]
                BM.STATS['hits'] += 1
                if fields not in fsets:
                    fsets.append(fields)
                table[(fields, vals)] = out
                while len(table) > _MEMO_CAP:
                    table.popitem(last=False)
                if _READS:
                    _READS[-1].update(fields)
                return [copy.copy(p) for p in out]
    rec = set()
    _READS.append(rec)
    files = ()
    try:
        if BM.ON:
            out, files = BM.run_recorded(fn, st)
        else:
            out = fn(st)
    finally:
        _READS.pop()
    if _READS:                         # a builder inside a builder: the outer one has read what the inner one read
        _READS[-1].update(rec)
    BM.canon_parts(out)                # rev. 0.18d: the meshes as they come back from the store (bmemo.canon)
    fields = tuple(sorted(rec))
    if fields not in fsets:
        fsets.append(fields)
    vals = tuple(_freeze(object.__getattribute__(st, f)) for f in fields)
    table[(fields, vals)] = out
    while len(table) > _MEMO_CAP:
        table.popitem(last=False)
    if BM.ON:
        if BM.fingerprint(fn) is None:
            BM.STATS['uncacheable'] += 1
        else:
            BM.STATS['miss'] += 1
            dk = BM.entry_key(fn, fields, vals)
            if dk is not None and BM.save(dk, out, fields, files, list(BM._LASTOPS)):
                BM.add_fields(fn, fields)
    return [copy.copy(p) for p in out]


def _BUILDERS():
    return (frame, keyboard, levers, key_return, plates, bails, frame_springs, sectors, mark_stops, selectors, uframe, shuttle,
            reading, carriage, escapement, esc_cams, carriage_release, ribbon, drive, height, carriage_motor, shift_drives)


def shift_drives(st):
    """rev. 0.27: the shafts the shift key and the spaces turn (shiftdrive.py)"""
    return SD.parts(st, Part, COL)


def copy_part(p):
    import copy
    return copy.copy(p)


def esc_cams(st):
    """rev. 0.17: the escapement switches' cams and their followers on the cycle shaft (escsw.py)"""
    import escsw
    return escsw.cam_parts(st, Part, COL)


def build(st):
    import rcache as _RC
    _RC.EPOCH[0] += 1                  # rev. 0.18d: a new build: what the memos of meshes saw before is another state
    out = []
    for fn in (frame, keyboard, levers, key_return, plates, bails, frame_springs, sectors, mark_stops, selectors, uframe, shuttle, reading, carriage,
               escapement, esc_cams, carriage_release, ribbon, drive, height, carriage_motor, shift_drives):
        out += _memo_call(fn, st)
    import supports as SUP
    out += SUP.parts(st, Part, COL)                 # rev. 0.14: base plate, comb bridge, E-clips (physics checks)
    # rev. 0.16b: the wires' eyelets are printed with their parts (were separate parts 1-2 mm across, on nothing)
    by_ = {p.name: p for p in out}
    for host, eye, txt in (('memory pawl lifter', 'reset wire eyelet', 'ушко троса сброса на передней планке'),
                           ('stop selector lever', 'N wire eyelet', 'ушко троса N на верхней планке'),
                           # rev. 0.16d: brackets with no room for a fastener, printed with the part they stand on
                           ('motor cheek 175', 'stop bellcrank bracket', 'кронштейн оси коромысла упоров (ред. 0.16d)'),
                           ('motor cheek 175', 'stop selector bracket', 'кронштейн оси рычага выбора упора (ред. 0.16d)'),
                           ('carriage end plate -1', 'line space shield', 'щиток собачки перевода строки (ред. 0.16d)'),
                           ('carriage end plate -1', 'paper deflector cheek -1', 'щёчка отклонителя бумаги (ред. 0.16d)'),
                           ('carriage end plate +1', 'paper deflector cheek +1', 'щёчка отклонителя бумаги (ред. 0.16d)'),
                           ('line space guide', 'return lever bracket', 'кронштейн оси рычага возврата (ред. 0.16d)'),
                           ('U-frame arm and hammer post', 'hammer sear bracket', 'кронштейн шептала молотка (ред. 0.16d)')):
        if host in by_ and eye in by_:
            h_ = copy_part(by_[host])
            h_.mesh = h_.mesh + by_[eye].mesh
            rev_ = '0.16d' if txt.endswith('(ред. 0.16d)') else '0.16b'
            txt = txt.replace(' (ред. 0.16d)', '')
            h_.note = (h_.note + '; ' if h_.note else '') + txt + f' печатается вместе с деталью (ред. {rev_})'
            out = [h_ if p is by_[host] else p for p in out if p is not by_[eye]]
            by_[host] = h_                      # rev. 0.16d: a host may take two parts (the left end plate, cheek 175)
    for i_, p_ in enumerate(out):                    # rev. 0.18: the groove of the margin lock's housing
        if p_.name == 'escapement bracket':
            h_ = copy_part(p_)
            h_.mesh = h_.mesh - mlock_groove()
            out[i_] = h_
    import feet as FEET
    out = FEET.apply(out)                           # rev. 0.16b: the parts on the base plate screwed to it (data/feet.json)
    if st.case:
        import case as CASE
        out += CASE.parts()
    import fasteners as FAST
    out = FAST.apply(press_all(drive_motion(out, st), st), st)      # rev. 0.16b: every screw, nut and insert (data/fasteners.json)
    import sheaths as SH
    import springlegs as SLEG
    import springhooks as SHOOK
    import stock                                                     # rev. 0.21a: the names of the rods and pins by their real sizes
    return stock.apply(SHOOK.apply(SLEG.apply(out + SH.parts(st, out, Part, COL))))           # rev. 0.17a: the Bowden housings (data/sheaths.json); 0.19: the torsion springs' legs


def height(st):
    """rev. 0.15: the height of the tehta -- the H block, the bar pad, the rocker on the feed roller, the wires' ends
    (heightblock.py)."""
    import heightblock as HB
    return HB.h_block(st, Part, COL) + _at_car(lambda s_: HB.rocker_parts(s_, Part, COL))(st) + HB.wire_ends(st, Part, COL)


# rev. 0.14: the drive turns in the model as on the page (webexport.TRAIN): the cycle shaft with its gears, the governor
# with its brake, the train back to the barrel -- angles from the cycle shaft's angle (the winding side stays). Before,
# the model drew the shaft and the gears still and turned only the cams, and the joint registry put every cam on an
# axle of its own and screwed the shaft to its blocks.
def drive_axes():
    ax = train_axes()
    k2 = ZG['bevpin'] / ZG['bevel']
    k1 = k2 * ZG['pin'] / ZG['int1']
    kb = k1 * ZG['pin'] / ZG['barrel']
    zlay = ax['int2'][1]
    rot = {}
    for n in ('cycle shaft', 'governor gear', 'bevel cycle 1:1'):
        rot[n] = ('x', CYC, -1.0, 'cycle')
    for n in ('bevel lay 1:1', 'lay shaft', 'bevel pinion 12'):
        rot[n] = ('y', (X_LAY, zlay), 1.0, 'train')
    for n in ('bevel gear 24', 'int2 shaft', 'int2 pinion'):
        rot[n] = ('x', tuple(ax['int2']), k2, 'train')
    for n in ('int1 gear', 'int1 shaft', 'int1 pinion'):
        rot[n] = ('x', tuple(ax['int1']), -k1, 'train')
    for n in ('barrel gear', 'spring barrel', 'spring barrel lid', 'barrel wall hook pin 1', 'barrel wall hook pin 2'):
        rot[n] = ('x', tuple(ax['barrel']), kb, 'train')
    gov = ZG['gov'] / ZG['govpin']
    yd = CYC[0] + (ZG['gov'] + ZG['govpin']) / 2
    for n in ('governor pinion', 'governor fan', 'governor arbor', 'governor flywheel', 'governor sliding collar', 'governor fixed collar',
              'governor leaf spring 1', 'governor leaf spring 2', 'governor leaf spring 3', 'governor weight 1', 'governor weight 2',
              'governor weight 3'):
        rot[n] = ('x', (yd, CYC[1]), gov, 'gov')       # rev. 0.21a: against its gear (it turned with it: the teeth ran through)
    return rot


def drive_motion(out, st):
    rot = drive_axes()
    for p in out:
        r = rot.get(p.name)
        if r is None:
            continue
        a, (u, v), k, mov = r
        p.mov = mov
        ang = -(st.cycle or 0.0) * k
        if abs(ang) > 1e-9:
            p.mesh = rotx(p.mesh, ang, u, v) if a == "x" else geo.roty(p.mesh, ang, u, v)
    return out


def press_all(out, st):
    """rev. 0.9.2: at the blow the hammer carries the sheet, and the sheet the ribbon, onto the type face."""
    by = {p.name: p for p in out}
    # rev. 0.14: the hammer now lies on the sheet and leaves it slowly (the lever's lip lifts it): press from 0.8
    if st.hammer > 0.8 and all(n in by for n in ('hammer', 'paper', 'ribbon')):
        by['paper'].mesh, push = pressed(by['paper'].mesh, by['hammer'].mesh, PAPER_T, PAPER_BACK)
        if push is not by['hammer'].mesh:
            by['ribbon'].mesh, _ = pressed(by['ribbon'].mesh, push, RIBBON_T, P.RIBBON_Y + RIBBON_T / 2)
    return out


# ------------------------------------------------------------------------- rev. 0.8b: the stops of the print unit
# The slide (U-frame) rests on a zero stop; for a dead mark the O frame pushes it back through a compliant link until
# the feeler finger meets the step of sector B (or C, chosen by N) for the remembered value: retraction (8 + k) u.
FIN_X = {'B': 160.5, 'C': 155.5}           # planes of the sectors (SECTOR_X)
SBC = (154.0, -262.0)                       # sine bellcrank feeler -> carrier (vertical axis)
# rev. 0.27: the N beam goes down from under the lever's roller: a compression spring on the cheek drives the lever after it
NSPR = dict(y=-282.0, z=66.0, x0=166.5, x1=173.0)
NSEL = (165.5, -282.0, 44.0)                # N lever pivot (axis along Y): x, y, z
OBC = (-135.0, -166.0)                      # bellcrank rod B -> post on the slide
OROCK = (-200.0, 60.0)                      # rocker behind the keys: y, z (axis along X)
O_X = -122.5                                # lane of the O link on the left


def mark_stops(st):
    parts = []
    d = st.slide()                                           # retraction, mm (the unit moves -X)
    ys, zs = SECT_SHAFT
    ret = P.SLIDE_MAX + 0.0
    # zero stop with an adjusting screw on the front beam, return spring
    blk = box(151, 160, -158, -142, 99, 112) + box(152, 160, -158, -142, 90, 99)
    blk = blk + HK.eye_lug((149.0, -146.0, 101.0), (151.5, -146.0, 101.0), (0, 1, 0), 1.6, 0.3, 3.0)      # rev. 0.24: the eye of the spring
    parts.append(Part('zero stop', 'frame', 'print', blk - cyl((150, -150, 106), (161, -150, 106), 1.3, 12), (110, 112, 120), 'zero_stop', 'PETG',
                      note='нулевой упор узла: колодка на переднем брусе'))
    parts.append(Part('zero stop screw', 'frame', 'buy', cyl((140.05, -150, 106), (158, -150, 106), 1.5, 12), COL['steel'], 'grubM3x20', 'сталь'))
    # rev. 0.18i: its other end hung in the air under the plate: a pin pressed into the plate takes it (and moves with it)
    px = 138.0
    parts.append(Part('slide return spring pin', 'uframe', 'buy', zcyl(px - d, -146, 99.3, P.UF_Z + P.UF_T, 1.0, 12) -
                      (zcyl(px - d, -146, 100.7, 101.3, 2.0, 12) - zcyl(px - d, -146, 100.0, 102.0, 0.8, 12)), COL['steel'], 'pin2x10', 'сталь',
                      'штифт 2×9,7 в плите узла: зацеп пружины возврата узла (ред. 0.18i)', mov='uframe'))
    parts.append(HK.hooked('slide return spring', 'frame', HK.round_pin((px - d, -146, 101), (1, 0, 0), 0.8, 0.3), HK.turn_at((149.0, -146.0, 101.0), (-1, 0, 0), 1.6, 0.3, 3.0),
                           3.0, 0.3, (HK.pin(0.8, (0, 1, 0), 0.3, 3.0), HK.eye(1.6, (0, 1, 0), 0.3, 3.0)), 'spring_ret',
                           'пружина растяжения возврата узла 3×0,3 мм, около 1 Н: петля на штифте в плите, петля в ушке нулевого упора', 'uframe',
                           a='slide return spring pin', b='zero stop', st=st))
    # feeler: a steel strip under the base, along the right side to the bellcrank (moves with the unit)
    fe = box(136, 140, -165, -161, 92, 103) + box(136, 160, -165, -161, 92, 96) + box(156, 160, -284, -161, 92, 96)
    parts.append(Part('stop feeler', 'uframe', 'cut', fe.translate((-d, 0, 0)), COL['steel'], 'strip4x4', 'сталь',
                      'щуп упоров: полоса 4×4 мм на плите узла', mov='uframe'))
    # sine bellcrank: input roller on the feeler's flat, output roller on the carrier's flat; exact 1:1
    r = LK.BC_R
    phi = math.degrees(math.asin(min(1.0, d / r)))
    bx, by = SBC
    bc = zcyl(bx, by, 97, 103, 3.5, 20) + box(bx - 1.5, bx + 1.5, by - r, by, 97, 101) + zcyl(bx, by - r, 92, 101, 2.0, 12) + \
        box(bx, bx + r, by - 1.5, by + 1.5, 97, 101) + zcyl(bx + r, by, 97, 101, 2.0, 12)
    bc = bc - zcyl(bx, by, 96, 104, 1.55, 12)
    parts.append(Part('stop bellcrank', 'sectors', 'print', rotz(bc, -phi, bx, by), COL['pin'], 'stop_bc', 'PETG',
                      note='синусный угловой рычаг 1:1 с роликами', mov='stopbc'))
    # rev. 0.18f: a lug round the pin toward -Y (the pin's bore touched the plate's edge: no wall at all); it ends 1.5 mm
    # short of the carrier
    br = box(150, 173, -263.5, -258, 103.2, 106.2) + box(172, 173, -263.5, -256, 92, 106.2) + box(151, 157, -265.5, -263, 103.2, 106.2)
    parts.append(Part('stop bellcrank bracket', 'sectors', 'print', br, (110, 112, 120), 'stop_bc_br', 'PETG'))
    parts.append(Part('stop bellcrank pin', 'sectors', 'buy', zcyl(bx, by, 97, 106.2, 1.5, 12), COL['steel'], 'rod3x20', 'сталь'))
    # carrier: slides along -Y on a rod; carries the finger slider
    car = box(152, 164, -292, -267, 101.5, 104.5) - box(154, 162, -289.5, -284.5, 100, 106) - box(157.5, 165, -284, -271, 100, 106)
    # rev. 0.16e (springs): the bore's boss ends at y -286 (was -292) and the rod goes on to -265.5: a compression spring
    # on the rod from its clip to the boss holds the carrier on the bellcrank's roller
    car = car + box(164, 171.5, -270, -264, 97, 104.5) + box(167.5, 171.5, -286, -264, 97, 104.5)
    car = car - cyl((169.5, -300, 99), (169.5, -260, 99), 1.6, 12)
    parts.append(Part('stop carrier', 'sectors', 'print', car.translate((0, -d, 0)), COL['sector'], 'stop_carrier', 'PETG',
                      note='каретка щупа: ход до 9 мм по Y, пружина к ролику', mov='stopcar'))
    parts.append(Part('stop carrier rod', 'sectors', 'buy', cyl((169.5, -307.8, 99), (169.5, -275.8, 99), 1.5, 12), COL['steel'], 'rod3x32', 'сталь',
                      'направляющая каретки щупа, 32 мм: конец не доходит до ролика углового рычага на полном отводе (ред. 0.21; было 42 мм)'))
    parts.append(spring('stop carrier spring', 'sectors', (169.5, -302.2, 99), (169.5, -286.1 - d, 99), 2.1, 'spring_c_4_2x18',
                        'пружина сжатия 4,2×0,3 мм на направляющей: от шплинта к бобышке каретки, держит её на ролике, 0,3 Н (ред. 0.16e)',
                        'stopcar', a='stop carrier rod clip 0', b='stop carrier', st=st, wire=0.3))
    parts.append(Part('stop carrier rod bracket', 'sectors', 'print',
                      box(167.5, 173, -308, -303, 92, 104) - cyl((169.5, -309, 99), (169.5, -302, 99), 1.55, 12), (110, 112, 120), 'stop_rod_br', 'PETG'))
    # finger slider: B plane by default, the N lever moves it 5 mm to the C plane
    nsh = LK.n_shift(st.frames.get('N', 0.0))
    xf = FIN_X['B']
    yf = ys + LK.FINGER_R0
    fin = box(xf - 3, xf + 3, -292, -280, 104.5, 108.5) + box(xf - 1, xf + 1, yf + 2, yf + 4, 47.7, 104.5) + \
        box(xf - 1, xf + 1, yf, yf + 4, 46.3, 47.7)
    fin = fin + box(xf - 1, xf + 1, -289.2, -284.8, 101.0, 104.6)              # rev. 0.27: fills the carrier's slot, which lets the nose through
    # rev. 0.27: a lip behind the lever's top bar: the lever brings the finger back too (until 0.27 it only pushed it away)
    fin = fin + box(xf + 2.5, xf + 6.9, -287.5, -284.5, 108.3, 109.8) + box(xf + 5.3, xf + 6.9, -287.5, -284.5, 105.2, 109.8) + box(xf + 1.0, xf + 3.0, -287.5, -284.5, 107.0, 109.8)
    parts.append(Part('stop finger', 'sectors', 'print', fin.translate((-nsh, -d, 0)), COL['pin'], 'stop_finger', 'PETG',
                      note='щуп: торец 2 мм на высоте оси секторов; ступень памяти останавливает его', mov='stopfin'))
    # N lever: roller on the N beam, upright arm, top bar pushing the slider
    nx, ny, nz = NSEL
    a = -math.degrees(math.asin(nsh / LK.N_OUT))
    lev = box(nx - LK.N_IN, nx, ny - 1, ny + 1, nz - 1, nz + 1) + cyl((nx - LK.N_IN, ny - 1.5, nz), (nx - LK.N_IN, ny + 1.5, nz), 2.0, 12) + \
        box(nx - 1, nx + 1, ny - 1, ny + 1, nz, nz + LK.N_OUT + 1.5) + box(165.0, nx + 1, ny - 1, ny + 1, nz + LK.N_OUT - 1.5, nz + LK.N_OUT + 1.5) + \
        (cyl((165.0, -301, nz + LK.N_OUT), (165.0, ny, nz + LK.N_OUT), 1.5, 48) ^ box(163.0, 165.5, -302, ny + 1, nz + LK.N_OUT - 2, nz + LK.N_OUT + 2)) + cyl((nx, ny - 3, nz), (nx, ny + 3, nz), 3.0, 16)
    lev = lev - cyl((nx, ny - 4, nz), (nx, ny + 4, nz), 1.55, 12)
    lev = lev + cyl((NSPR['x0'] - 0.5, NSPR['y'], NSPR['z']), (NSPR['x0'] + 2.0, NSPR['y'], NSPR['z']), 1.3, 16)
    parts.append(Part('stop selector lever', 'sectors', 'print', geo.roty(lev, a, nx, nz), COL['pin'], 'nsel_lever', 'PETG',
                      note='рычаг N: ролик на балке N, ход щупа 5 мм за первые 1,5 мм рамки', mov='nsel'))
    q = (nx + (NSPR['x0'] + 0.05 - nx) * math.cos(math.radians(a)) + (NSPR['z'] - nz) * math.sin(math.radians(a)), NSPR['y'],
         nz - (NSPR['x0'] - nx) * math.sin(math.radians(a)) + (NSPR['z'] - nz) * math.cos(math.radians(a)))
    parts.append(spring('stop selector spring', 'sectors', (NSPR['x1'] - 0.05, NSPR['y'], NSPR['z']), q, 2.0, 'spring_c_4x0_22x20',
                        'пружина сжатия 4×0,22 мм, 10 витков, 20 мм в свободном виде, между щекой двигателя и рычагом N: ведёт рычаг вслед за балкой рамки N, '
                        '0,55 Н (ред. 0.27)', 'nsel', a='motor cheek 175', b='stop selector lever', st=st, wire=0.22))
    nb = box(167.5, 173, -290, -286, 38, 50) + box(167.5, 173, -278, -274, 38, 50) + box(171, 173, -290, -274, 38, 50)
    # rev. 0.18: the pin pressed into the bracket's cheeks (it lay loose in them: nothing kept it along Y)
    parts.append(Part('stop selector bracket', 'sectors', 'print', nb - cyl((nx, -292, nz), (nx, -272, nz), 1.48, 12) +
                      cyl((nx, -290, nz), (nx, -286, nz), 2.5, 12) + cyl((nx, -278, nz), (nx, -274, nz), 2.5, 12)
                      - cyl((nx, -292, nz), (nx, -272, nz), 1.48, 12), (110, 112, 120), 'nsel_br', 'PETG',
                      note='кронштейн рычага N: ось запрессована в щёки (ред. 0.18)'))
    parts.append(Part('stop selector pin', 'sectors', 'buy', cyl((nx, -290, nz), (nx, -274, nz), 1.5, 12), COL['steel'], 'rod3x20', 'сталь'))
    parts += o_link(st)
    return parts


# rev. 0.16i: rod A is one link on two pins with a spring cartridge in the middle (see o_link)
OA_SPR = (-270.0, -253.0)        # the spring between the rear half's end and the seat of the front half, at rest
OA_CH = (-290.0, -249.0)         # the channel of the front half
OA_RIV = -282.0                  # the rivet in the rear half (rides in the web's slot)
OA_TRAVEL = 10.6                 # the slot: the spring's compression (6.35 mm in work, 9.7 if the unit stuck at zero)


def oA_pose(st):
    """rod A between the arm's pin (rear) and the rocker's lower pin (front): the tilt t (rad, about X, rotx sense) and
    the cartridge's stretch s (mm, < 0 compressed); hr, hf -- the pins' rise"""
    ys, zs = SECT_SHAFT
    ry, rz = OROCK
    za, zl = zs - LK.O_ARM, rz - LK.ROCKER[0]
    s_o = st.frames.get('O', 0.0)
    dO = math.radians(LK.o_turn(s_o))
    q = st.slide() * LK.ROCKER[0] / LK.ROCKER[1]
    psi = math.asin(min(1.0, q / LK.ROCKER[0]))
    p, hr = LK.O_ARM * math.sin(dO), LK.O_ARM * (1 - math.cos(dO))
    hf = LK.ROCKER[0] * (1 - math.cos(psi))
    Ly, Lz = ry - ys, zl - za
    Dy, Dz = (ry + q) - (ys + p), (zl + hf) - (za + hr)
    s = math.sqrt(Dy * Dy + Dz * Dz - Lz * Lz) - Ly
    t = math.atan2(Dz, Dy) - math.atan2(Lz, Ly + s)
    return dict(t=t, s=s, hr=hr, hf=hf, p=p, q=q)


def o_link(st):
    """O frame -> slide: left follower (on the W follower axis), rod A with a spring section, rocker behind the keys,
    rod B, bellcrank, post on the slide."""
    parts = []
    ys, zs = SECT_SHAFT
    d = st.slide()
    s_o = st.frames.get('O', 0.0)
    dO = LK.o_turn(s_o)
    p = LK.o_push(s_o)                                   # push of the arm pin, +Y
    q = d * LK.ROCKER[0] / LK.ROCKER[1]                  # the rocker follows the slide (rod B and the bellcrank 1:1)
    x = O_X
    # rev. 0.15: the rods lay in the plane of the arms they drive and ran through them; now each rod ends short of its
    # arm and a tab riveted on its side (1.5 mm steel) takes the arm's pin, which is long enough to go through it; the
    # tab's hole is a slot for the pin's arc (the rod moves straight)
    XT = (x + 1.5, x + 3.0)
    PIN_X1 = x + 3.3
    def slot_x(yc, zc, z_lo, z_hi, r=1.3):        # hole through a tab (along X) for a pin that moves in Z only
        return geo.Manifold.batch_hull([cyl((XT[0] - 1, yc, z), (XT[1] + 1, yc, z), r, 12) for z in (z_lo, z_hi)])
    tube = cyl((-128, ys, zs), (-113, ys, zs), 3.0, 24) - cyl((-129, ys, zs), (-112, ys, zs), 2.05, 16)
    m = tube + follower_mesh(-LK.LANES['O'], ys, zs, half=True, r=LK.O_FOL['r'], th0=LK.O_THETA0) + box(x - 1.5, x + 1.5, ys - 1.5, ys + 1.5, zs - LK.O_ARM - 2, zs) + \
        cyl((x - 1.5, ys, zs - LK.O_ARM), (PIN_X1, ys, zs - LK.O_ARM), 1.2, 12)
    # rev. 0.15: second arm, 13 mm up, at the tube's right end: pulls the O wire of the H block (heightblock.py)
    import heightblock as HB
    # rev. 0.18i: in line with its housing's stop (x -126); it stood 11.5 mm to the right of it, at the tube's other end
    xa = -126.0
    m = m + box(xa - 1.5, xa + 1.5, ys - 1.5, ys + 1.5, zs, zs + HB.O_ARM2 - 3.0) + \
        box(xa - 1.5, xa + 1.5, ys - 1.5, ys + HB.O_ARM2_F, zs + HB.O_ARM2 - 3.1, zs + HB.O_ARM2 + 1.5)       # thinner at the housing's end
    m = m - cyl((xa, ys - 2.0, zs + HB.O_ARM2), (xa, ys + 2.0, zs + HB.O_ARM2), 0.45, 12)                      # the cord's hole
    m = m - cyl((-129, ys, zs), (-112, ys, zs), 2.05, 16)        # rev. 0.15: the arms reached the axis
    parts.append(Part('O follower', 'sectors', 'print', rotx(m, dO, ys, zs), COL['sector'], 'o_follower', 'PETG',
                      note='повторитель O: ролик на балке O, плечо 12 мм вниз к тяге A', mov='followO'))
    ry, rz = OROCK
    d_max = math.radians(LK.o_turn(LK.O_CLAMP))
    za = zs - LK.O_ARM
    zl, zu = rz - LK.ROCKER[0], rz + LK.ROCKER[1]
    psi_max = math.asin(min(1.0, P.SLIDE_MAX / LK.ROCKER[1]))
    # rev. 0.16i: the two halves of rod A slid in a vertical slot on each pin and nothing held them up (they hung on
    # the pins by friction). Now rod A is one link with a spring cartridge: the front half ends behind in a channel
    # (a web on -X, flanges over and under, lips on the +X corners) in which the rear half slides; the compression
    # spring sits in the channel between the rear half's end and the seat; a rivet in the rear half rides in a slot of
    # the web and keeps the preload. Both tabs have round holes: the link hangs on the arm's pin and on the rocker's
    # lower pin and tilts a little as they rise (the arm's pin rises up to 5.8 mm, the rocker's 1.2 mm)
    pose = oA_pose(st)
    t_deg, hr, hf = math.degrees(pose['t']), pose['hr'], pose['hf']
    # (the arm leans by up to d_max: its foot, 2 mm under the rod's middle, comes 2 sin d_max forward)
    rodA = box(x - 1.5, x + 1.5, ys + 1.8 + 2.0 * math.sin(d_max) + 0.3, OA_SPR[0], za - 2, za + 2) + \
        box(*XT, ys - 2.5, ys + 6.0, za - 2.5, za + 2.5)
    rodA = rodA - cyl((XT[0] - 1, ys, za), (XT[1] + 1, ys, za), 1.3, 16) - cyl((x - 2, OA_RIV, za), (x + 2, OA_RIV, za), 0.9, 12)
    parts.append(Part('O rod A rear', 'sectors', 'buy', rotx(rodA, t_deg, ys, za).translate((0, p, hr)),
                      COL['steel'], 'strip3x4', 'сталь', 'тяга A, задняя часть: накладка с отверстием на палец повторителя, '
                      'передний конец ходит в швеллере передней части, заклёпка — в пазу стенки (ред. 0.16i)', mov='orodA'))
    parts.append(Part('O rod A pin', 'sectors', 'buy', rotx(cyl((x - 2.85, OA_RIV, za), (x + 1.5, OA_RIV, za), 0.9, 12), t_deg, ys, za).translate((0, p, hr)),
                      COL['steel'], 'pin1_8x4_5', 'сталь', 'штифт Ø1,8 в задней половине тяги A: ходит в пазу стенки швеллера, держит поджатие пружины; '
                      'запрессовывается сквозь паз, когда задняя половина в швеллере (ред. 0.16i)', mov='orodA'))
    e0 = (ys + p + math.cos(pose['t']) * (OA_SPR[0] - ys), za + hr + math.sin(pose['t']) * (OA_SPR[0] - ys))
    e1 = (ry + q + math.cos(pose['t']) * (OA_SPR[1] - ry) - math.sin(pose['t']) * (za - zl),
          zl + hf + math.sin(pose['t']) * (OA_SPR[1] - ry) + math.cos(pose['t']) * (za - zl))
    parts.append(Part('O rod A spring', 'sectors', 'buy', cyl((x, e0[0], e0[1]), (x, e1[0], e1[1]), 1.95, 12),
                      COL['steel'], 'spring_oA', 'сталь', 'пружина сжатия в швеллере тяги A: Ø3,9, проволока 0,3, 14 рабочих витков, свободная 29,5 мм, '
                      'в гнезде 17 мм; поджатие 1,5 Н, в работе до 2,3 Н (ред. 0.16i)', mov='orodS'))
    psi = math.degrees(math.asin(min(1.0, q / LK.ROCKER[0])))
    # rod A front: along Y at z = za up to the rocker's arm, the tab down to the lower pin (zl)
    # (the arm at the rod's height lags the pin: (za - zl) / ROCKER[0] of q behind it)
    lag = P.SLIDE_MAX * LK.ROCKER[0] / LK.ROCKER[1] * (za + 2 - zl) / LK.ROCKER[0]
    c0, c1 = OA_CH
    rodAf = box(x - 1.5, x + 1.5, OA_SPR[1], ry - 1.5 - 0.8 - lag, za - 2, za + 2) + \
        box(*XT, ry - 4.0 - lag, ry + 2.5, zl - 2.5, za + 2)
    rodAf = rodAf - cyl((XT[0] - 1, ry, zl), (XT[1] + 1, ry, zl), 1.3, 16)
    # (the channel is bent from steel sheet 0.8 mm: on -X the shift key's lever comes down 0.1 mm past it)
    ch = box(x - 2.9, x + 1.5, OA_SPR[1] - 0.01, c1, za - 3.1, za + 3.1) + \
        box(x - 2.9, x - 2.1, c0, c1, za - 3.1, za + 3.1) + \
        box(x - 2.9, x + 2.1, c0, c1, za + 2.1, za + 2.9) + box(x - 2.9, x + 2.1, c0, c1, za - 2.9, za - 2.1) + \
        box(x + 1.6, x + 2.1, c0, OA_SPR[1], za + 1.6, za + 2.9) + box(x + 1.6, x + 2.1, c0, OA_SPR[1], za - 2.9, za - 1.6)
    ch = ch - geo.Manifold.batch_hull([cyl((x - 4, yy, za), (x - 1.9, yy, za), 1.0, 12) for yy in (OA_RIV, OA_RIV + OA_TRAVEL)])
    rodAf = rodAf + ch
    parts.append(Part('O rod A front', 'sectors', 'buy', rotx(rodAf, t_deg, ry, zl).translate((0, q, hf)),
                      COL['steel'], 'strip3x4', 'сталь', 'тяга A, передняя часть: накладка с отверстием на нижний палец качалки, '
                      'сзади швеллер с гнездом пружины (ред. 0.16i)', mov='orodAf'))
    rk = cyl((x - 1.5, ry, rz), (-119.2, ry, rz), 3.5, 16) + box(x - 1.5, x + 1.5, ry - 1.5, ry + 1.5, zl, zu) + \
        cyl((x - 1.5, ry, zl), (PIN_X1, ry, zl), 1.2, 12) + cyl((x - 1.5, ry, zu), (PIN_X1, ry, zu), 1.2, 12)
    rk = rk - cyl((x - 5, ry, rz), (x + 5, ry, rz), 1.55, 12)
    parts.append(Part('O rocker', 'sectors', 'print', rotx(rk, psi, ry, rz), COL['sector'], 'o_rocker', 'PETG',
                      note='качалка за клавишами: 33/34 мм; пальцы на концах плеч', mov='orock'))
    parts.append(Part('O rocker pin', 'sectors', 'buy', cyl((x - 1.5, ry, rz), (-116.0, ry, rz), 1.5, 12), COL['steel'], 'rod3x20', 'сталь',
                      'ось качалки, в стойке запорной гребёнки'))
    bxo, byo = OBC
    r = LK.O_BC_R
    phi_max = math.asin(min(1.0, P.SLIDE_MAX / r))
    # rod B: tab on the upper pin, body along Y at the bellcrank's height up to its arm, a top tab over the bellcrank's
    # pin (a slot along X: the pin's arc)
    zt0 = 96.2
    rB = box(*XT, ry - 2.5, ry + 6.0, zu - 2.5, zu + 2.5) + box(x - 1.5, x + 1.5, ry + 1.8, byo - 1.5 - 0.3, zu - 2, zu + 2)
    rB = rB - slot_x(ry, zu, zu - LK.ROCKER[1] * (1 - math.cos(psi_max)), zu)
    xp0, xp1 = bxo + r * math.cos(phi_max), bxo + r
    rB = rB + box(min(x - 1.5, xp0 - 2.6), max(x + 1.5, xp1 + 2.6), byo - 6.0, byo + 2.6, zt0, zt0 + 1.5) + \
        box(x - 1.5, x + 1.5, byo - 6.0, byo - 1.8, zu + 2, zt0 + 0.1)
    rB = rB - geo.Manifold.batch_hull([zcyl(xx, byo, zt0 - 1, zt0 + 2.5, 1.6, 12) for xx in (xp0, xp1)])
    rB = rB.translate((0, -d, 0))
    parts.append(Part('O rod B', 'sectors', 'buy', rB, COL['steel'], 'strip3x4', 'сталь',
                      'тяга B: работает на растяжение; накладки на палец качалки и на палец углового рычага', mov='orodB'))
    phi = math.degrees(math.asin(min(1.0, d / r)))
    ob = zcyl(bxo, byo, 92, 96, 3.0, 16) + box(bxo, bxo + r, byo - 1.5, byo + 1.5, 92, 96) + zcyl(bxo + r, byo, 92, zt0 + 2.0, 1.5, 12) + \
        box(bxo - 1.5, bxo + 1.5, byo - r, byo, 92, 96) + zcyl(bxo, byo - r, 92, 96, 2.0, 12)
    ob = ob - zcyl(bxo, byo, 91, 97, 1.55, 12)
    parts.append(Part('O bellcrank', 'sectors', 'print', rotz(ob, -phi, bxo, byo), COL['sector'], 'o_bc', 'PETG',
                      note='угловой рычаг 12/12 мм с роликом', mov='obc'))
    parts.append(Part('O bellcrank bracket', 'frame', 'print', box(bxo - 4, bxo + 4, byo - 4, P.RAIL_Y[0] - 10, 86, 90) +
                      zcyl(bxo, byo, 90, 91.8, 3.0, 16), (110, 112, 120), 'o_bc_br', 'PETG', note='кронштейн на переднем брусе'))
    parts.append(Part('O bellcrank pin', 'frame', 'buy', zcyl(bxo, byo, 86, 97, 1.5, 12), COL['steel'], 'rod3x20', 'сталь'))
    post = box(-143, -126, -181, -157, 99, P.UF_Z) + box(-143, -137, -181, -172, 92, 99)   # rev. 0.14: 8 mm under the plate (was its edge)
    parts.append(Part('O post', 'uframe', 'print', post.translate((-d, 0, 0)), COL['uframe'], 'o_post', 'PETG',
                      note='упор на плите узла под рычагом отвода', mov='uframe'))
    return parts


def frame_springs(st):
    """rev. 0.8b: each frame stands on two compression springs around its rear guide rods (under the rear sleeves)."""
    parts = []
    dy = P.TIER_SHIFT * st.tier
    for name in FRAMES:
        yf, yr = guide_y(name)
        for sx in (-1, 1):
            xx = sx * LANES[name]
            sp = geo.tube(xx, yr, TIER_BOT_Z[1], SLEEVE_Z[0] - st.frames.get(name, 0.0), 2.6, 1.65)
            parts.append(Part(f'bail {name} spring {sx:+d}', 'bails', 'buy', sp.translate((0, dy, 0)), COL['steel'], 'spring_frame',
                              'сталь', 'пружина сжатия 5,2×0,5 мм на направляющей', mov=f'spring{name}'))
    return parts
