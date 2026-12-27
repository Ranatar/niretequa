"""All dimensions of the TPM-2 layout model, mm. Coordinates: X along the line (right), Y away from the
typist (back), Z up. The paper plane is y = 0, the print point is (0, 0, ZP) with the slide at zero."""
import math, json, os

INCH = 25.4
EM = INCH / 3
U = EM / 16
PITCH_U = 19                     # u per shuttle position
NPOS = 11                        # rev. 0.6: 8 rows x 11 positions (one position per keyboard column)
RH = 1.35 * EM                   # shuttle row pitch
NROWS = 8
HOME_ROW = 3.5                   # geometric reference: the shuttle drawing has rows 4-5 (index 3.5) at the print line
# rev. 0.8: the shuttle rests BELOW the line, so the typist sees the line being typed: one row pitch under the top row.
# Every stroke lifts it (rows are counted from 0 at the top); row 0 is printed with a lift of one pitch.
REST_ROW = -1.0
import sys as _sys
_sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from layout import ROW_CODE      # keyboard row -> shuttle row code (rev. 0.8, by frequency)
RIBBON_DROP = 10.0               # rev. 0.8: the ribbon rests 10 mm under the print line and is raised for the blow
MARK_REF_U = 8                   # dead marks: anchor sits 8u right of the hammer axis on the type block
SLIDE_MAX_U = 9 + MARK_REF_U     # largest retraction of the print unit, u
SLIDE_MAX = SLIDE_MAX_U * U

# shuttle
R_FACE = 60.0                    # type face radius
STEP = PITCH_U * U / R_FACE      # rad per position
STEP_DEG = math.degrees(STEP)
ARC_DEG = STEP_DEG * NPOS
GAP_PAPER = 0.6                  # type face to paper (rev. 0.9.2: was 1.5 -- the hammer could not carry the sheet that far)
RIBBON_Y = -GAP_PAPER / 2        # ribbon mid-plane: 0.25 mm from the face and from the sheet
AXIS_Y = -(R_FACE + GAP_PAPER)   # shuttle axis
RELIEF, BLOCK_DEPTH = 1.2, 4.0
BLOCK_U0, BLOCK_U1 = -1.0, 17.0  # block extent along the line, u from the hammer axis
RING_R1 = R_FACE - RELIEF - BLOCK_DEPTH + 2.0   # ring band (blocks sit 2 mm into it)
RING_R0 = RING_R1 - 6.0
ZP = 234.0                       # print line height above the table (rev. 0.8: +9 mm, room for the shuttle resting under the line)
BASE1 = ZP - 0.18 * EM + HOME_ROW * RH   # baseline of shuttle row 1 (index 0) at home
BLOCK_TOP = BASE1 + 0.85 * EM
BLOCK_BOT = BLOCK_TOP - NROWS * RH
SHAFT_R = 4.0                    # 8 mm steel shaft
HUB_R = 13.0

# position selection (rev. 0.6): cycle-driven whiffletrees, tape pulley and detent wheel on the shaft
LEVER_PITCH = 19 / 4             # 4.75 mm
X0_KEYS = -LEVER_PITCH * 43 / 2  # x of lever 0
PULLEY_R = 30.0                  # rotate tape pulley on the shuttle shaft
Z_PULLEY = (111.0, 117.0)
DETENT_R = 40.0
Z_DETENT = (119.0, 124.0)
GUIDE_R = 30.0                   # anti-rotation rod radius
GUIDE_ANG = 180.0                # rev. 0.10: the rod stands behind the shaft (CCW from +Y in the shuttle frame); the
                                 # reading head works inside the ring in front of the shaft, where the rod used to be

# rev. 0.10: the code is read from the shuttle. Each shuttle position carries a code comb on the ring's inner face:
# for every row three tabs (W, B, C) whose faces stand at r = READ_R0 + READ_C0 + READ_K v from the shuttle axis.
# Three feelers on the U-frame go out along the strike ray until they meet the tabs of the cell being printed.
READ_K = 1.0                     # mm of feeler travel per unit (as the old gauge frames)
READ_R0 = 35.5                   # feeler tips at rest, radius from the shuttle axis
READ_C0 = 1.0                    # free travel before the tab of value 0 (the lost motion of the wire)
READ_TRAVEL = READ_C0 + READ_K * 12 + 0.5   # full feeler stroke: v = 12 (W of the widest glyph) and 0.5 mm overtravel
COMB_T = 1.6                     # comb spine (radial), against the ring's inner face
COMB_W = 6.0                     # spine width along the ring, mm
TAB_W = 3.0                      # tab width along the ring (the feeler is 1.6 mm wide)
TAB_H = 2.2                      # tab height (z); rev. 0.15: 2.2 (was 2.6) for the fourth tab H
READ_DZ = {'W': 3.9, 'B': 1.3, 'C': -1.3, 'H': -3.9}   # tab rows of a cell, mm above the centre of the row (rev. 0.15: four, 2.6 apart)
READ_CH = ('W', 'B', 'C', 'H')   # rev. 0.15: H -- the height of the tehta over this letter (heights.py)
READ_F_SPRING = {'W': 0.95, 'B': 0.73, 'C': 0.82, 'H': 0.86}  # rev. 0.16g (were 1.00 / 0.75 / 0.78 from rev. 0.14 stage 2b): the pairs of 0.16f push hardest
# at rest, where the read cam ends their retraction -- the least torque on the shaft rose 4 %, the margin to the spring's
# low point shrank to 3 %; lighter, it is 11 % (35.0 of 39.4 mN m), node F still has 12-14 % over its need for W and C
# (0.83 / 0.64 N), the feelers arrive by 143.6 deg at worst in the spread of stage 2b (145 needed)
# rev. 0.21: B, C, H +0.08 N (were 0.65 / 0.74 / 0.78): the slides got return springs, the margin over the load stays
# rev. 0.16f: the feeler springs are two compression springs either side of each feeler (reader.py); READ_F_SPRING is
# their force on the average over the full stroke (so the work along it is the old constant spring's: the same speed
# at the far tab, the same pull on the read cam); at rest READ_F_RATIO times their force at the full stroke (read_f)
READ_F_RATIO = {'W': 1.52, 'B': 1.45, 'C': 1.45, 'H': 1.45}    # 27.5 mm of room behind the yoke at rest: W's pair is the stiffest


def read_f(ch, x_mm):
    """the springs' push on feeler ch, x_mm out of rest (N)"""
    r = READ_F_RATIO[ch]
    return READ_F_SPRING[ch] * 2.0 / (1.0 + r) * (r - (r - 1.0) * min(max(x_mm, 0.0), READ_TRAVEL) / READ_TRAVEL)


READ_TIP_E = 0.15             # rev. 0.14 stage 2b: elastomer tip on each feeler (restitution on its tab; bare steel 0.5)
_OLD_READ_F_SPRING = {'W': 0.82, 'B': 0.62, 'C': 0.66}  # N, feeler springs (long, nearly constant over the stroke); rev. 0.14: node F with the carbon rods and the flywheel (a light cycle 0.27 s)
                                                 # (physics checks, node F): 0.6/0.45/0.45 N did not bring the feelers
                                                 # to their tabs in the window; with the carbon rods Y and X they do
READ_F_LOAD = {'W': 0.35, 'B': 0.38, 'C': 0.38, 'H': 0.38}     # rev. 0.21: +0.08 on B, C, H: the slides' return springs (0.04..0.12 N)
                                                 # N, what each feeler drags out: the escapement return spring (0.2 N
                                                 # in rev. 0.10); on B and C the follower and its pawl (as the old
                                                 # frames: 0.3 N); the wire's friction in its housing
READ_RAMP = (22.0, 47.0)                          # cam ramps: release before 'read'[0], return after 'read'[1]
TAPE_PER_POS = PULLEY_R * STEP   # tape travel per shuttle position, mm

# cycle and spring motor
CYCLE_T = 0.40                   # s per character on average (2.5 characters per second)
CYCLE = dict(out=(10, 120), detent=(120, 185), ribbon=(155, 175), strike=158, back=(200, 310), feed=(200, 340),
             read=(140, 150), wlatch=345, dog=325, u_in=(190, 350), m_reset=(95, 150))   # degrees of the cycle shaft
# rev. 0.10: 'read' -- the feelers are out: the cam lets them go over 118..140 and takes them back over 150..197, before the
# shuttle moves back at 200 (a long return keeps the cam's torque low);
# 'wlatch' -- the latch that holds frame W from the reading to the feed lets it go
# rev. 0.14 (physics checks, node D): the feed starts right after the blow, at 200 deg, not at 310: the carriage spring
# then needs about 1 N instead of 27 and the carriage meets U's finger with 1/20 of the energy; the holding dog D stays
# out until 'dog' (325 deg), when the carriage has settled on the finger (rebounds die out), and drops in before U
# is drawn out at 350; 'u_in': U's finger is in the teeth from 190 deg (after the reading, before the feed)
# rev. 0.17: 'm_reset': M's holding pawl is let go (95..150 deg; its cam rises from 60), M goes back on its zero stop;
# its wedge then goes in with U's finger (cam rise 155..190), and the holding dog is drawn out 200..325 by its own cam

# keyboard and levers
KEY_ROW_Y = [-250.0 - 19 * r for r in range(4)]
SPACE_Y = -330.0
KEY_TRAVEL = 16.0                # = plate travel (lever ratio 1 at the key)
LEVER_PIVOT_Y = -70.0
LEVER_TAIL_Y = 24.0             # tails lift the pin pushers behind the pivot
LEVER_Z0, LEVER_Z1 = 48.0, 60.0
COMB_Z = (62.0, 65.0)
LEVER_T = 3.0
KEYTOP_Z = [96.0 - 2 * r for r in range(4)]
KEYCAP = 17.0

# code plates and bails
TP = KEY_TRAVEL
K_STEP = 1.0
W_OFFSET = 4
BAIL_PITCH = 9.0
TIER_SHIFT = 4.5
ZONE_A = (-308.0, -246.0)        # deck A (keyboard rows 0, 2) bail zone
ZONE_B = (-374.0, -312.0)        # deck B (rows 1, 3)
BAIL_Z = 22.0                    # top of the bail bars
BOSS_Z = (40.0, 48.0)
BAIL_ORDER = ['R', 'W', 'B', 'C', 'O', 'N']
PLATE_T, BOSS_W = 3.0, 6.0
STRAP_T = 2.0

# frame (2020 profiles)
EXT = 20.0
FRAME_X = 250.0
FRAME_Y0, FRAME_Y1 = -395.0, 130.0

# slide / U-frame
RAIL_Y = [-150.0, -20.0]
RAIL_Z = 90.0                    # top of the fixed beams
UF_Z = 103.0                     # underside of the U-frame base (on MGN12 carriages)
UF_T = 6.0
ARM_Z0, ARM_Z1 = 72.0, 82.0
POST_Y = (70.0, 80.0)
HAMMER_PIVOT = (75.0, ZP - 22.0)  # (y, z)

# carriage
PAPER_W = 216.0
LINE_LEN = 170.0
CAR_RAIL_LO = (58.0, 92.0)       # (y, z) of the lower rod
CAR_RAIL_HI = (98.0, ZP + 28.0)
TUBE = (37.0, ZP - 84.5, 15.0)   # (y, z, r); rev. 0.17: under the guide's lower end (was at ZP - 52, 30 mm over it, its slot facing nothing)
TUBE_SLOT = 214.0                # rev. 0.17: the slot's direction (deg from +Y toward +Z about the tube's axis): the guide's lower end
CAR_X_START, CAR_X_END = 88.0, -82.0
CAR_HALF = 118.0
ROLLER = (7.0, ZP + 95.0, 7.0)   # rear feed roller (y, z, r); pinch rollers in front
SPRING_SIG = 2000.0              # rev. 0.14: the mainspring's allowed bending stress, MPa (a better spring steel; was 1500)
PINCH_N = 1.5                    # rev. 0.14: each spring of the pinch rollers' shaft, N (feed: about 1.2 N of grip per roller at mu 0.8)

def info():
    return {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, list, tuple))}

if __name__ == '__main__':
    for k, v in info().items():
        print(k, v)

# rev. 0.14 (physics checks): carriage drive spring (constant-force spring motor), N -- sized by node D for the feed
# window 200..325 deg at the governor's free speed; key return springs on the stems, N (node A)
CAR_SPRING_N = 8.0            # rev. 0.16g (was 7.0): with the carriage motor's inertia (0.16f) the widest letters did not
# settle on U before D in the spread of stage 2b (24 of 351); 8 N and the pad's rebound held to CAR_STOP_E settle them all
# (the motor's preload 0.7 turn more); rev. 0.14 stage 2b (was 4.0): the carriage settles on U before D on the real law;            # rev. 0.14 (node D): constant-force carriage motor; settled on U (elastomer pad) by 315 deg
CAR_STOP_E = (0.10, 0.25)     # rev. 0.16g: the restitution of U's finger pad on the carriage's tooth, the spread (stage 2b,
# node D): a low-rebound polyurethane (rebound resilience <= 6 %, e = sqrt of it); was 0.10..0.35 -- an ordinary PU, whose
# rebounds above 0.25 kept the widest letters from settling before D
KEY_RETURN_N = 0.2            # rev. 0.14 (node A): return spring on each key stem (0.09 N was short)
# rev. 0.14b: the return spring is under the lever (a stem has no room for it), on a bar at y = KRS_Y; one spring for all
# keys: KRS_PRE at rest gives KEY_RETURN_N at the key of the longest lever (spaces), more on the shorter ones
KRS_Y = -222.0
KRS_K = 0.01                  # N/mm
KRS_PRE = round(KEY_RETURN_N * (LEVER_PIVOT_Y - SPACE_Y) / (LEVER_PIVOT_Y - KRS_Y), 2)    # 0.34 N

# rev. 0.14, stage 2b of the physics checks (docs/physics/physics_checks_log.md, run 6): the drive as the author accepted it
TAPE_PRELOAD_N = 16.0         # closed rotate tape's tensioner (was 10)
COCK_ROD_N = 3.0              # cocking rod's return spring (was 2.5)
GOV_T_FREE = 0.25             # s per free turn where the governor's centrifugal brake grips (speed cap)
GOV_K_BRAKE = 0.08            # N m per rad/s above the cap (the brake's slope at the cycle shaft); rev. 0.14: 0.08 (was 0.05) -- with the 2000 MPa spring the shaft ran faster at the top of the wind
TAU_END = 0.0410              # N m at the cycle shaft at the end of the wind: the least that turns every character (+5 %); rev. 0.21: 0.0410 (was 0.0394; +8 %): the shuttle's weight, less its balance spring, is in the balance now
