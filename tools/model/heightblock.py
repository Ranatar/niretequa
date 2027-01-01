"""rev. 0.15: the height of the tehta -- the H block, the bar pad, the wires, the shift of the sheet.

How it works (main.tex, sec. "Высота техты"):
  * every advancing letter's cell on the comb has a fourth tab H (heights.py: h steps of HU = u/2); feeler H reads it
    with W, B and C and its wire draws slide H down h mm. The follower H of sector H rides slide H, the sector turns,
    its pawl holds it (like B and C). The R frame of the next advancing letter lifts the pawl (a wire from the pawl
    lifter of B and C), and the sector goes back to zero.
  * rev. 0.16: a nasal bar's cell on the comb has its H tab at k_bar (reader.code_v); the bar's own cycle reads it
    (dead marks read since 0.16: their W, B and C tabs are at zero) and the sector goes to the larger of h and k_bar,
    the ratchet keeps it for the tehta that follows. Until 0.16 the bar key drew a slide T onto a screw set to k_bar
    by hand for each font set (a bar pad under the key, a wire, follower T); all of it is gone: the font set carries
    k_bar on its combs.
  * a dead mark above: frame O turns the O follower; its second arm draws the O wire, which pulls the shift carrier
    forward through a spring (in the carrier) until the carrier's finger meets the step of sector H for the value it holds: s0 + k mm.
    A mark below (N): the N lever's wire has already moved the finger 5 mm aside, to the zero stop (s0, no shift).
  * the carrier's wire turns the shift rocker on the feed roller (left end plate of the carriage), which holds the
    roller by a detent (rev. 0.16; was a friction clamp); the roller lets the sheet down by k HU (after the free travel s0 in the anchor's slot). After the blow the
    key comes back, frame O and the carrier return, the rocker's spring takes the roller (and the sheet) back.
So the mark lands k HU higher on the sheet than over an ordinary letter; the type does not move and the hammer's window
over the shuttle does not change.

The H block stands in the left tower of the case, on the base plate, free of everything else; the wires (Bowden) run
to it from the reading post (H), the O follower (drive), the N lever (gate) and the pawl lifter of B and C (reset),
and from it to the carriage (shift). As for B and C the housings are not drawn, only their ends."""
import math
import numpy as np
import springhooks as HK
from manifold3d import CrossSection
import params as P
import links as LK
import geo
from geo import box, cyl, zcyl, rotx, roty, union
import heights as HT

# ------------------------------------------------------------------------------------------------ geometry
XB = (-218.0, -214.0)            # bracket plate (YZ), on the base plate
Y_H, Z_H = -318.0, 94.0          # sector H axis (along X); the tower's ledge is at 135.8
AX_X = (-218.0, -185.0)          # axle 4 mm: through the bracket
SLV_X = (-213.5, -188.0)         # sleeve (tube 7 mm)
SLV_R = 3.5
X_FH = -211.5                    # follower H (arm 3 mm); rev. 0.16: follower T at -205.5 is gone
X_SEC = -198.5                   # sector plate (3 mm)
R_TEETH = 26.0
FOLLOW_R, H0 = LK.FOLLOW_R, LK.H0
THETA0 = math.degrees(math.asin(H0 / FOLLOW_R))
F0 = 30.0                        # finger tip at rest: radius from the axis on the +Y side, at the axis height
S0 = 0.5                         # free travel of the finger before step 0 (and the slot in the rocker's anchor)
DS = 1.0                         # finger travel per step
N_GATE = 5.0                     # the N wire moves the finger 5 mm toward -X onto the zero stop
SL_W = 4.0
SL_Y = (Y_H - FOLLOW_R * math.cos(math.radians(THETA0)) - 6.0, Y_H - FOLLOW_R * math.cos(math.radians(THETA0)) + 6.0)
SL_TOP = Z_H - H0 - LK.ROLLER_R  # slide top at rest (95)
SL_H = 20.0
SL_RODS_DY = 3.8
# rev. 0.21: the slide's window (body top, stem, lip) and its rods: the front one through the body, the rear one through the stem
SL_BODY_TOP = SL_TOP - HT.H_MAX - 0.7
SL_BODY_Y0 = SL_Y[0] + 3.1
SL_STEM_Y = (SL_Y[0] - 0.8, Y_H - FOLLOW_R * math.cos(math.radians(THETA0)) - LK.ROLLER_R - 0.4)
SL_STEM_Z0 = SL_BODY_TOP - 3.3
SL_LIP_Y1 = Y_H - 8.2
SL_RODS_Y = (sum(SL_STEM_Y) / 2, SL_Y[1] - 2.2)
SHELF_Z = (52.0, 56.0)           # shelf from the bracket: guide rods, the housing end
CAR_ROD = (-190.0, Z_H + 23.0)   # carrier rod (along Y): x, z -- out of the reach of the steps (radius > 30) and under the pawl
# rev. 0.24a: the O wire's drive spring is a compression spring inside the carrier, in a barrel beside the rod: the wire comes in
# through the barrel's front wall, goes through the spring and draws a cup behind it. Past the carrier's stop the wire goes on
# alone and squeezes the spring; at rest the spring holds the cup on a clip, so its preload is locked in the carrier. (Until
# 0.24a an extension spring in the wire: in the 8 mm there was for it, 3 N/mm where 0.1 is wanted.)
DRV = dict(dx=5.5, R=2.8, rx=3.8, rz=4.6, nose=4.0, wall=2.0, L=23.8, cup=5.5, clip=1.5, end=1.5,
           D=5.0, d=0.4, n=26, F0=2.0)
_Y = Y_H + F0 + 5.0 - DRV['nose'] + DRV['wall']
DRV.update(y0=_Y - DRV['wall'], yf=_Y, yc=_Y + DRV['L'], yk=_Y + DRV['L'] + DRV['cup'])        # barrel's front, spring's front, cup, clip
CAR_Y = (Y_H + F0 + 5.0, DRV['yk'] + DRV['clip'] + DRV['end'])   # carrier at rest (finger at its front)
ROD_Y = (Y_H + 16.0, CAR_Y[1] + 4.0)       # the rear block's face is the carrier's rest stop
# the carrier's return spring: 3 x 0.2 mm, 30 turns, 0.02 N/mm (until 0.24a 2 x 0.2, 0.08 N/mm: 1.3 N at the last step)
HCS = dict(D=3.0, d=0.2, n=30, F0=0.3, post=CAR_Y[1] + 1.1 + 20.4)
RCK_S = dict(D=3.6, d=0.2, n=9, F0=0.25)     # the rocker's: until 0.24a 2.4 x 0.2 -- solid before the last step


def drive_rate():
    return 79300.0 * DRV['d'] ** 4 / (8 * (DRV['D'] - DRV['d']) ** 3 * DRV['n'])


def hcs_rate():
    return 79300.0 * HCS['d'] ** 4 / (8 * (HCS['D'] - HCS['d']) ** 3 * HCS['n'])


def rocker_rate():
    return 79300.0 * RCK_S['d'] ** 4 / (8 * (RCK_S['D'] - RCK_S['d']) ** 3 * RCK_S['n'])


PAWL_X = X_SEC
PZ = Z_H + R_TEETH + 3.0
PAX = (Y_H + 9.0, PZ + 3.0)
# rev. 0.17a: the ends of the N and reset housings at this block (before, only their other ends were in the model)
N_WIRE = (Y_H + F0 + 7.5, CAR_ROD[1])         # the N wire's line (along X): the finger head's middle
N_LUG = (X_SEC - N_GATE - 2.6 - 2.0 - 3.5, X_SEC - N_GATE - 2.6 - 2.0)   # the lug, -X of the channel's open end
N_SLOT_C = 12.0                               # the carrier's travel the slot in the plate takes
RESET_WIRE = (PAWL_X + 3.0, PAX[0] - 8.0)     # the reset wire's line (along Z). rev. 0.27: over the lifter's bar, which it lifts (it stood over
                                              # the lifter's tail on the pawl shaft's other side: lifting that lets the bar down)
NOODLE = dict(z0=129.5, r=4.0, ro=1.0)        # a bent steel tube (a "noodle"): up from the guide, then along -Y
N_BLOCK_X0 = 168.5                            # the N housing's block on the motor cheek: its -X face


def follower_angle(s):
    return math.degrees(math.asin(min(1.0, (H0 + s) / FOLLOW_R)))


def theta(k):
    """Sector turn (deg) for value k."""
    return follower_angle(DS * k) - THETA0


def step_r(k):
    return F0 - S0 - DS * k


def sector_turn(st):
    """Turn of sector H (deg): the larger of what slide H asks (feeler H: h of a letter, k_bar of a bar) and what the
    pawl holds."""
    s = max(st.frames.get('H', 0.0), st.mem.get('H', 0.0) * DS)
    return follower_angle(min(s, DS * HT.H_MAX)) - THETA0


def held(st):
    """The value sector H holds (steps)."""
    return max(st.mem.get('H', 0.0), round(st.frames.get('H', 0.0) / DS))


def o_pull(s_o):
    """Pull of the O wire (mm) when frame O is down s_o mm: the second arm of the O follower, 13 mm, up."""
    d = LK.o_turn(s_o)
    return O_ARM2 * math.sin(math.radians(d))


O_ARM2 = 15.0                  # rev. 0.27: 15 (13): the follower turns 47 deg (59)
O_STOP = 2.9                   # rev. 0.27: the housing's end behind the shoulder of its clip, from the axis
O_OUT = (6.3, 7.9)             # and where it goes through the clip's strap (y, z from the axis)
O_ARM2_F = 0.3                  # rev. 0.18i: the arm's front face at the cord (y from its axis)


def n_gate(st):
    return N_GATE * min(1.0, LK.n_shift(st.frames.get('N', 0.0)) / LK.N_SHIFT)


def carrier_travel(st):
    """Carrier travel (mm, -Y): the O wire pulls through its spring until the finger meets the step (or the zero stop)."""
    pull = o_pull(st.frames.get('O', 0.0))
    if pull <= 0:
        return 0.0
    gated = n_gate(st) >= N_GATE - 1e-6
    stop = S0 if gated else S0 + DS * held(st)
    return min(pull, stop)


def sheet_shift(st):
    """How far the sheet is let down (mm) in this state: (carrier travel - s0) steps of HU."""
    return max(0.0, carrier_travel(st) - S0) / DS * HT.HU


# rocker on the feed roller: the wire's pull p (mm, after s0) turns the roller p / L_ROCK rad, the sheet goes p * r / L
L_ROCK = P.ROLLER[2] * DS / HT.HU       # 26.5 mm: 1 mm of wire per step of HU


def rocker_deg(st):
    return math.degrees(sheet_shift(st) / P.ROLLER[2])


# ------------------------------------------------------------------------------------------------ meshes
def sector_plate():
    """Sector H in the YZ plane at X_SEC, at rest: saw teeth on top (the pawl straight above), steps toward +Y."""
    ys, zs = Y_H, Z_H
    th = [theta(k) for k in range(HT.H_MAX + 1)]
    pol = lambda r, a: (ys + r * math.cos(math.radians(a)), zs + r * math.sin(math.radians(a)))
    pts = []
    a_lo, a_hi = 90.0 - th[-1] - 4.0, 90.0 + 4.0
    pts.append(pol(6.0, a_lo))
    for t in reversed(th):
        a = 90.0 - t
        for da, rr in ((-1.2, R_TEETH - 1.6), (0.0, R_TEETH)):
            pts.append(pol(rr, a + da))
    pts.append(pol(R_TEETH, a_hi)); pts.append(pol(6.0, a_hi))
    mids = [2.0] + [-(th[k] + th[k + 1]) / 2 for k in range(len(th) - 1)] + [-th[-1] - 2.0]
    st = [pol(5.5, mids[0])]
    for k in range(len(th)):
        for t in np.linspace(mids[k], mids[k + 1], 4):
            st.append(pol(step_r(k), t))
    st.append(pol(5.5, mids[-1]))
    prof = CrossSection([geo._ccw(pts)]) + CrossSection([geo._ccw(st)])
    m = prof.extrude(3.0).transform(np.array([[0, 0, 1, X_SEC - 1.5], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    return m


def follower(x):
    r = FOLLOW_R
    arm = box(x + LK.HALF, x + 1.5, Y_H - r, Y_H, Z_H - 1.5, Z_H + 1.5) + cyl((x - 1.5, Y_H - r, Z_H), (x + 1.5, Y_H - r, Z_H), LK.ROLLER_R, 16)
    return rotx(arm, THETA0, Y_H, Z_H)


def sleeve_mesh():
    m = cyl((SLV_X[0], Y_H, Z_H), (SLV_X[1], Y_H, Z_H), SLV_R, 24)
    m = m + follower(X_FH) + sector_plate()
    m = m + cyl((X_SEC - 1.5, Y_H, Z_H), (X_SEC + 1.5, Y_H, Z_H), 6.0, 24)
    return m - cyl((SLV_X[0] - 1, Y_H, Z_H), (SLV_X[1] + 1, Y_H, Z_H), 2.05, 16)


def slide_mesh(x):
    """rev. 0.21: a body under the roller (low enough for the roller of a held value), a stem behind it on the rear rod and a
    lip over the roller's -X half, which draws it down (links.HALF)"""
    x0, x1 = x - SL_W / 2, x + SL_W / 2
    zl = SL_TOP + 2 * LK.ROLLER_R
    m = box(x0, x1, SL_BODY_Y0, SL_Y[1], SL_TOP - SL_H, SL_BODY_TOP) + box(x0, x1, *SL_STEM_Y, SL_STEM_Z0, zl + 3.0)
    m = m + box(x0, x1, SL_STEM_Y[0], SL_BODY_Y0 + 0.01, SL_STEM_Z0, SL_BODY_TOP) + box(x0, x - LK.HALF, SL_STEM_Y[0], SL_LIP_Y1, zl, zl + 3.0)
    for y in SL_RODS_Y:
        m = m - zcyl(x, y, SL_TOP - SL_H - 1, zl + 4.0, 1.05, 12)
    return m


def bracket_mesh():
    yc = (SL_Y[0] + SL_Y[1]) / 2
    y0, y1 = SL_Y[0] - 8.0, Y_H + F0 + 27.0
    zt = PAX[1] + 5.0
    m = box(*XB, y0, y1, 0.0, zt)
    # rev. 0.24a: back to the rear rod block above, clear of the housings that pass behind the plate below
    m = m + geo.Manifold.batch_hull([box(*XB, y1 - 1.0, y1, 84.0, zt), box(*XB, y1 - 1.0, ROD_Y[1] + 1.0, 106.0, zt)])
    m = m + box(XB[0] - 8.0, XB[1] + 8.0, y0, y1, 0.0, 4.0)                     # foot on the base plate (4 screws)
    m = m - box(XB[1] + 1.0, XB[1] + 9.0, Y_H + F0 + 3.5, Y_H + F0 + 11.5, -1.0, 5.0)    # rev. 0.24a: the carrier, with its drive in it, goes in from below past the foot
    m = m - box(XB[0] - 9.0, XB[1] + 9.0, -330.0, -314.0, 18.0, 54.0)            # notch round the W follower's bracket
    m = m + box(XB[1], X_FH + 4.0, SL_Y[0] - 3.0, SL_Y[1] + 3.0, *SHELF_Z)      # shelf under the slide
    m = m + box(XB[1], XB[1] + 6.0, SL_Y[0] - 3.0, -331.0, 4.0, SHELF_Z[0])      # its web (in front of the W follower's bracket)
    # rod blocks for the carrier, right of the sector, hung from arms at radius > 28 from the axis
    x, z = CAR_ROD
    for ya, yb in ((ROD_Y[0] - 1.0, ROD_Y[0] + 4.0), (ROD_Y[1] - 4.0, ROD_Y[1] + 1.0)):
        xo = x + DRV['dx'] + 2.9                                             # rev. 0.24a: the wires' line within the blocks
        m = m + box(x - 3.0, xo, ya, yb, z - 4.0, z + 4.0)
        m = m + box(XB[1], xo, ya, yb, Z_H + 25.0, Z_H + 29.0) + box(x - 3.0, xo, ya, yb, z + 4.0, Z_H + 29.0)
        out = ya < Y_H + F0; ye = (ya - 4.0, ya) if out else (yb, yb + 4.0)      # the socket of the housing's end
        m = m + cyl((x + DRV['dx'], ye[0], z), (x + DRV['dx'], ye[1], z), 2.9, 24) - cyl((x + DRV['dx'], ye[0] - 1.0, z), (x + DRV['dx'], ye[1], z), 1.78, 24)
        m = m - cyl((x + DRV['dx'], ya - 1.0, z), (x + DRV['dx'], yb + 1.0, z), 0.6, 12)
    yp = HCS['post']                                                          # the post of the carrier's return spring
    m = m + box(x - 6.5, x - 2.5, yp + 1.1, yp + 4.1, z - 2.0, z + 2.0) + HK.eye_lug((x - 4.5, yp, z), (x - 4.5, yp + 2.1, z), (1, 0, 0), 1.2, HCS['d'], HCS['D'])
    m = m + box(x - 6.5, x - 2.5, ROD_Y[1] + 1.0, yp + 4.1, z + 2.0, Z_H + 29.0)
    # zero stop: the finger, moved aside by N, stops on it at s0 (no shift)
    xz = X_SEC - N_GATE
    m = m + box(XB[1], xz + 1.5, Y_H + F0 - S0 - 4.0, Y_H + F0 - S0, Z_H - 3.0, Z_H + 3.0)
    for y in SL_RODS_Y:
        m = m - zcyl(X_FH, y, SHELF_Z[0] + 0.4, SHELF_Z[1] + 1, 0.98, 12)       # rev. 0.21: the rods stood on the shelf, not in it
    # rev. 0.17a: the H wire cannot go down out of the web (it is solid to the base plate) -- a cord from the slide goes
    # through the shelf to a pulley in the web and on along -Y to its housing's stop in the web's front face (until
    # 0.17a a housing end in a pocket under the shelf, its housing to go nowhere)
    cx, cy, cz = h_pulley_c()
    m = m - zcyl(X_FH, yc, cz, SHELF_Z[1] + 1.0, 0.5, 12)               # rev. 0.18i: down to the pulley (it stopped 4.4 mm over it)
    m = m - box(X_FH - 0.9, X_FH + 0.9, cy - 2.5, cy + 2.5, cz - 2.6, cz + 2.6)
    m = m - box(X_FH - 0.4, X_FH + 0.4, H_STOP_Y[1] - 0.5, cy, cz - 2.0, cz - 1.0)
    m = m - cyl((X_FH, H_STOP_Y[0] - 1, cz - 1.5), (X_FH, H_STOP_Y[1], cz - 1.5), 1.23, 12)
    # rev. 0.18a: the pulley's pocket was closed on all sides (neither the pulley nor its pin could go in): it opens
    # through the +X wall; the pin, with a head that keeps the pulley on it, is pressed into a blind hole in the -X wall
    m = m - box(X_FH + 0.85, X_FH + 6.0, cy - 2.5, cy + 2.5, cz - 2.6, cz + 2.6)
    m = m - cyl((X_FH - 4.9, cy, cz), (X_FH + 1.0, cy, cz), 0.48, 10)
    m = m - cyl((XB[0] - 1, Y_H, Z_H), (XB[1] + 1, Y_H, Z_H), 2.05, 16)
    m = m - cyl((XB[0] - 1, *PAX), (XB[1] + 1, *PAX), 1.55, 12)
    m = m - cyl((x, ROD_Y[0] - 2, z), (x, ROD_Y[1] + 2, z), 1.55, 12)
    # rev. 0.17a: the slot for the N housing (it rides the carrier) and the guide of the reset wire's noodle on the rod
    # block's arm, over the lifter's tail
    ny, nz = N_WIRE
    m = m - box(XB[0] - 1, XB[1] + 1, ny - N_SLOT_C - 1.6, ny + 1.6, nz - 1.6, nz + 1.6)
    rx, ry = RESET_WIRE
    g = box(rx + 2.0, rx + 4.0, ROD_Y[0] - 1.0, ROD_Y[0] + 3.0, Z_H + 29.0, NOODLE['z0'] + 3.0)
    g = g + box(rx - 2.0, rx + 4.0, ry - 2.5, ROD_Y[0] + 3.0, NOODLE['z0'], NOODLE['z0'] + 2.5)
    m = m + g - noodle_mesh(-0.03)               # (pressed in)
    m = m - box(-216.2, -213.9, -285.6, -279.6, 118.3, 122.1)          # rev. 0.27: room for the housing N where it comes down to the slot
    return m


H_PZ = 44.0                    # rev. 0.17a: the H cord's pulley in the web (centre z)
H_STOP_Y = (SL_Y[0] - 3.0, SL_Y[0])


def h_pulley_c():
    yc = (SL_Y[0] + SL_Y[1]) / 2
    return X_FH, yc - 1.5, H_PZ


def h_sheath_end():
    return (X_FH, H_STOP_Y[0], H_PZ - 1.5), (0.0, -1.0, 0.0)


def noodle_pts():
    rx, ry = RESET_WIRE
    z0, r = NOODLE['z0'], NOODLE['r']
    zc = z0 + 1.0
    pts = [(rx, ry, z0 - 0.5), (rx, ry, zc)]
    for i in range(1, 10):
        t = math.radians(90.0 * i / 9)
        pts.append((rx, ry - (r - r * math.cos(t)), zc + r * math.sin(t)))      # (rev. 0.18: toward -Y, the clip's way)
    return pts


def noodle_mesh(grow=0.0):
    pts = noodle_pts()
    return geo.sweep_tube(pts, NOODLE['ro'] + grow, 16)          # rev. 0.18i: one tube (was a union of short cylinders, and so its seat)


def n_sheath_end():
    ny, nz = N_WIRE
    return (N_LUG[0], ny, nz), (-1.0, 0.0, 0.0)


def reset_sheath_end():
    p = noodle_pts()[-1]
    return tuple(p), (0.0, -1.0, 0.0)


def carrier_mesh():
    x, z = CAR_ROD
    m = box(x - 3.0, x + 3.0, *CAR_Y, z - 3.0, z + 3.0)
    xd, d = x + DRV['dx'], DRV                                                # rev. 0.24a: the barrel of the drive spring
    m = m + box(xd - d['rx'], xd + d['rx'], d['y0'], CAR_Y[1], z - d['rz'], z + d['rz'])
    m = m - cyl((xd, d['yf'], z), (xd, CAR_Y[1] + 1.0, z), d['R'], 32) - cyl((xd, d['y0'] - 1.0, z), (xd, d['yf'] + 1.0, z), 0.6, 12)
    # the clip's slot, open toward +X and going on round the rod's bore: the rod, once in, goes through the clip and locks it
    m = m + box(x - 4.0, xd, d['yk'] - 1.5, CAR_Y[1], z - d['rz'], z + d['rz']) - cyl((x, CAR_Y[0] - 1, z), (x, CAR_Y[1] + 1, z), 1.65, 12) - \
        cyl((xd, d['yk'] - 2.0, z), (xd, CAR_Y[1] + 1.0, z), d['R'], 32)
    m = m - box(xd - 3.2, xd + 9.0, d['yk'] - 0.05, d['yk'] + d['clip'] + 0.05, z - 3.55, z + 3.55) - \
        box(x - 2.85, xd, d['yk'] - 0.05, d['yk'] + d['clip'] + 0.05, z - 2.8, z + 2.8)
    m = m - cyl((x, CAR_Y[0] - 1, z), (x, CAR_Y[1] + 1, z), 1.65, 12)
    m = m + box(X_SEC - 3.0, x - 3.0, CAR_Y[0], CAR_Y[0] + 6.0, z - 3.0, z + 3.0)        # arm to the finger guide
    # rev. 0.15: the finger's head slides in a channel of the arm (open toward -X: the N wire moves it N_GATE that way)
    yt = Y_H + F0
    m = m - box(X_SEC - 2.6 - N_GATE - 2.0, X_SEC + 2.6, yt + 4.9, yt + 10.1, z - 1.6, z + 1.6)
    m = m - box(X_SEC - 1.1 - N_GATE - 0.2, X_SEC + 1.1, yt + 4.9, yt + 7.1, z - 3.1, z - 1.5)     # the upright's slot
    m = m + box(x - 6.0, x - 3.0, CAR_Y[1] - 4.0, CAR_Y[1], z - 2.0, z + 2.0)            # the spring's hook
    # rev. 0.24: the eye of its return spring behind the lug
    m = m + HK.eye_lug((x - 4.5, CAR_Y[1] + 1.1, z), (x - 4.5, CAR_Y[1] - 1.0, z), (1, 0, 0), 1.2, HCS['d'], HCS['D'])
    # rev. 0.17a: the N housing's stop -- a lug at the channel's open end, past the finger's head moved aside: the wire
    # pulls the head toward -X; the housing goes on -X through a slot in the bracket's plate (it rides the carrier)
    ny, nz = N_WIRE
    m = m + box(N_LUG[0], N_LUG[1], yt + 4.9, yt + 10.1, z - 3.0, z + 3.0)
    m = m + box(N_LUG[1] - 0.5, X_SEC - 2.9, yt + 4.9, yt + 10.1, z + 1.6, z + 3.0)       # over the channel, to the arm
    m = m - cyl((N_LUG[0] - 1, ny, nz), (N_LUG[1] + 1, ny, nz), 0.5, 10) - cyl((N_LUG[0] - 1, ny, nz), (N_LUG[0] + 3.0, ny, nz), 1.23, 12)
    return m


def cup_mesh():
    """the drive spring's cup: the wire's ferrule behind its front wall, the shift wire's one behind that"""
    x, z = CAR_ROD[0] + DRV['dx'], CAR_ROD[1]; a, b = DRV['yc'], DRV['yk']
    return cyl((x, a, z), (x, b, z), DRV['R'] - 0.15, 32) - cyl((x, a + 1.0, z), (x, b + 1.0, z), 1.6, 24) - cyl((x, a - 1.0, z), (x, a + 2.0, z), 0.5, 12)


def clip_mesh():
    """the plate behind the cup: put in from the side, over the shift wire, before the rod, which then goes through it"""
    x, z = CAR_ROD[0] + DRV['dx'], CAR_ROD[1]; a, b = DRV['yk'], DRV['yk'] + DRV['clip']
    xr = CAR_ROD[0]
    m = box(x - 3.1, x + 3.6, a, b, z - 3.45, z + 3.45) + box(xr - 2.7, x, a, b, z - 2.7, z + 2.7)
    return m - cyl((xr, a - 1, z), (xr, b + 1, z), 1.65, 12) - box(xr - 4.0, x, a - 1, b + 1, z - 0.45, z + 0.45) - cyl((x, a - 1, z), (x, b + 1, z), 0.45, 12)


def finger_mesh():
    """Finger: a strip down from the carrier's arm to the axis height, its tip at F0 on the +Y side."""
    # as the stop finger of B and C: a short nose at the axis height (+-0.7 mm) and the upright 5 mm behind its face, so
    # that the steps of smaller values, turned above the axis, pass in front of the upright
    yt = Y_H + F0
    m = box(X_SEC - 1.0, X_SEC + 1.0, yt, yt + 7.0, Z_H - 0.7, Z_H + 0.7)
    m = m + box(X_SEC - 1.0, X_SEC + 1.0, yt + 5.0, yt + 7.0, Z_H - 0.7, CAR_ROD[1] - 1.5)
    m = m + box(X_SEC - 2.5, X_SEC + 2.5, yt + 5.0, yt + 10.0, CAR_ROD[1] - 1.5, CAR_ROD[1] + 1.5)
    return m


def pawl_mesh():
    x = PAWL_X; ys, zs = Y_H, Z_H
    paw = box(x - 1.5, x + 1.5, ys - 1.0, PAX[0], PZ - 1.0, PZ + 1.0) + box(x - 1.5, x + 1.5, ys - 1.0, ys + 1.0, PZ - 3.0, PZ) + \
        cyl((x - 1.5, *PAX), (x + 1.5, *PAX), 2.8, 16)
    return paw - cyl((x - 2, *PAX), (x + 2, *PAX), 1.55, 12)


RESET_RATIO = 1.25                             # rev. 0.27: H's lifter turns by this much of B and C's (the wire's arms 10 and 8 mm)


def PT_spring_free(name, q, st):
    """the bare end of the reset wire: from the bent tube down through the bar to its nipple"""
    import parts as PT
    return PT.wire_cord(name, 'height', (RESET_WIRE[0], RESET_WIRE[1], NOODLE['z0'] - 0.4), tuple(q), 'от гнутой трубки к подъёмнику собачки H (ред. 0.27)',
                        'hlift', 'reset wire noodle', 'H pawl lifter', st)


def lifter_mesh():
    x = PAWL_X
    lif = box(x - 4.0, x + 4.0, Y_H + 2.0, Y_H + 4.0, PZ - 2.7, PZ - 1.3) + box(x + 2.0, x + 4.0, Y_H + 2.0, PAX[0], PZ - 2.7, PZ + 3.0)
    lif = lif + cyl((x + 2.0, *PAX), (x + 4.0, *PAX), 2.8, 16) + box(x + 2.0, x + 4.0, RESET_WIRE[1] - 1.5, Y_H + 2.1, PZ - 2.7, PZ - 1.1)      # rev. 0.27: on to the wire's nipple
    lif = lif - zcyl(RESET_WIRE[0], RESET_WIRE[1], PZ - 4.0, PZ + 1.0, 0.5, 10)
    return lif - cyl((x + 1.5, *PAX), (x + 4.5, *PAX), 1.55, 12)


# ------------------------------------------------------------------------------------------------ parts
def h_block(st, Part, COL):
    import typeblocks as TB
    TB.heights()
    parts = []
    grey = (110, 112, 120)
    parts.append(Part('H bracket', 'height', 'print', bracket_mesh(), grey, 'h_bracket', 'PETG',
                      note='кронштейн блока высоты на основании (левая башня): ось сектора, полка ползунков, направляющая каретки сдвига, нулевой упор'))
    parts.append(Part('H axle', 'height', 'buy', cyl((AX_X[0], Y_H, Z_H), (AX_X[1], Y_H, Z_H), 2.0, 16), COL['steel'], 'rod4x35', 'сталь',
                      'ось сектора H, 4 мм, консоль в кронштейне'))
    d = sector_turn(st)
    parts.append(Part('H sleeve', 'height', 'print', rotx(sleeve_mesh(), d, Y_H, Z_H), COL['sector'], 'h_sleeve', 'PETG',
                      note='втулка сектора H: повторитель H, сектор с храповиком и ступенями сдвига; пружина к нулю 0,15 Н·мм', mov='followH'))
    from parts import spring as PT_spring
    # slide H with its guides (rev. 0.16: slide T, its screw and its wire are gone -- k_bar is on the comb)
    yc = (SL_Y[0] + SL_Y[1]) / 2
    x = X_FH
    parts.append(Part('H slide H', 'height', 'print', slide_mesh(x).translate((0, 0, -st.frames.get('H', 0.0))), (120, 140, 190), 'h_slide_H', 'PETG',
                      note='ползунок H: губой над роликом повторителя H тянет его вниз (ред. 0.21), сам тянется тросом щупа H (h литеры, k_bar черты)', mov='hslideH'))
    rods = union([zcyl(x, y, SHELF_Z[0] + 0.5, zt, 1.0, 12) for y, zt in zip(SL_RODS_Y, (SL_TOP + 2 * LK.ROLLER_R - 2.0, SL_BODY_TOP - 0.3))])
    parts.append(Part('H slide H guides', 'height', 'buy', rods, COL['steel'], 'rods2_h', 'сталь',
                      'направляющие ползунка 2 мм: передняя 25 мм в теле, задняя 38 мм в стойке (ред. 0.21)'))
    parts.append(PT_spring('H slide return spring', 'height', (x, SL_RODS_Y[0], SHELF_Z[1]), (x, SL_RODS_Y[0], SL_STEM_Z0 - st.frames.get('H', 0.0)), 1.5,
                           'spring_c_3x20', 'пружина сжатия 3×0,15 мм на задней направляющей: от полки под стойку ползунка, 0,04–0,12 Н (ред. 0.21)',
                           'hslideH', a='H bracket', b='H slide H', st=st, wire=0.15))
    import readcords as RC, parts as PT_                # rev. 0.17a: the pulley and the stop in the web
    cx, cy, cz = h_pulley_c()
    parts.append(Part('H slide pulley', 'height', 'buy', RC.sheave_mesh(dict(c=np.array([cx, cy, cz]), ax=np.array([1.0, 0, 0]))), COL['steel'],
                      'sheave_3x8', 'сталь', 'ролик троса H в стенке полки: шкив с канавкой Ø3 (ред. 0.17a)'))
    parts.append(Part('H slide pulley pin', 'height', 'buy', cyl((cx - 4.7, cy, cz), (cx + 0.5, cy, cz), 0.5, 10) +
                      cyl((cx + 0.5, cy, cz), (cx + 0.85, cy, cz), 1.0, 12), COL['steel'], 'pin1x5_head', 'сталь',
                      'ось ролика Ø1 с головкой Ø2: сквозь ролик в натяг в глухое отверстие стенки, головка держит ролик (ред. 0.18a)'))
    arc = [(cx, cy + 1.5 * math.cos(math.radians(a)), cz - 1.5 * math.sin(math.radians(a))) for a in range(0, 91, 10)]
    parts.append(Part('H slide cord', 'height', 'buy', RC.tube(arc + [(cx, H_STOP_Y[1] + 0.5, cz - 1.5)]), (235, 235, 225), 'cord_dyneema_0_5',
                      'СВМПЭ', 'трос H у ползунка: шнур Dyneema 0,5 мм через ролик в упор оболочки (ред. 0.17a)'))
    top = (cx, yc, SL_TOP - SL_H - st.frames.get('H', 0.0))
    if st == PT_.State():
        PT_.SPRING_ENDS['H slide cord tail'] = ('H slide pulley', 'H slide H', [cx, yc, cz], list(top))
    parts.append(Part('H slide cord tail', 'height', 'buy', RC.tube([(cx, yc, cz), top]), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                      'трос H: от низа ползунка сквозь полку к ролику (ред. 0.17a)', mov='hslideH'))
    parts.append(Part('H slide sheath stop', 'height', 'buy', cyl((cx, H_STOP_Y[0], cz - 1.5), (cx, H_STOP_Y[1], cz - 1.5), 1.25, 12) -
                      cyl((cx, H_STOP_Y[0] - 1, cz - 1.5), (cx, H_STOP_Y[1] + 1, cz - 1.5), 0.45, 8), COL['buy'], 'bowden_end', 'латунь',
                      'упор оболочки троса H в стенке полки (ред. 0.17a)'))
    # pawl, its axle, lifter (reset wire)
    parts.append(Part('H pawl axle', 'height', 'buy', cyl((XB[0], *PAX), (PAWL_X + 5.5, *PAX), 1.5, 12), COL['steel'], 'rod3x30', 'сталь'))
    xk = PAWL_X + 4.1                                 # rev. 0.27: nothing kept the lifter from going off the axle's end
    parts.append(Part('H pawl axle clip', 'height', 'buy', cyl((xk, *PAX), (xk + 0.6, *PAX), 3.0, 24) - cyl((xk - 1, *PAX), (xk + 2, *PAX), 1.15, 16), COL['steel'], 'eclip2_3',
                      'сталь', 'стопорное кольцо DIN 6799 на оси собачки H: держит подъёмник (ред. 0.27)'))
    # rev. 0.16e (springs): the sector's return spring -- a torsion coil on the axle's free end beside the sleeve; the
    # pawl's spring -- a torsion coil on the pawl's axle left of the lifter, its leg along the lifter onto the pawl
    import parts as PT
    parts.append(PT.spring('sector return spring H', 'height', (AX_X[1] - 2.8, Y_H, Z_H), (AX_X[1] - 0.2, Y_H, Z_H), 2.7, 'spring_t_5_4',
                           'пружина кручения 5,4×0,4 мм на свободном конце оси сектора H, ножки на втулке и кронштейне, 0,15 Н·мм (ред. 0.16e)',
                           'followH', wire=0.4))
    parts.append(PT.spring('memory pawl spring H', 'height', (-205.0, *PAX), (-202.8, *PAX), 2.4, 'spring_t_5',
                           'пружина кручения 5×0,4 мм на оси собачки H слева от подъёмника, ножка на собачке, 0,15 Н (ред. 0.16e)',
                           'fixed', wire=0.4))
    up = PT.reset_lift(st) * RESET_RATIO; upp = PT.pawl_lift(up)                # rev. 0.27: with the lifter of B and C, by the wire
    q0 = PT.turn_yz((RESET_WIRE[0], RESET_WIRE[1], PZ - 2.7), -up, *PAX)
    parts.append(Part('H reset nipple', 'height', 'buy', rotx(zcyl(RESET_WIRE[0], RESET_WIRE[1], PZ - 4.4, PZ - 2.7, 1.0, 12), -up, *PAX), COL['steel'], 'cable_end', 'сталь',
                      'наконечник троса сброса под планкой подъёмника собачки H (ред. 0.27)', mov='hlift'))
    parts.append(PT_spring_free('wire cord H reset', q0, st))
    parts.append(Part('H pawl', 'height', 'print', rotx(pawl_mesh(), -upp, *PAX), COL['sector'], 'memory_pawl', 'PETG',
                      note='собачка храповика сектора H, пружина 0,15 Н', mov='hpawl'))
    parts.append(Part('H pawl lifter', 'height', 'print', rotx(lifter_mesh(), -up, *PAX), COL['sector'], 'h_lifter', 'PETG',
                      note='подъёмник собачки H: трос сброса от подъёмника собачек B и C поднимает его планку (ред. 0.27)', mov='hlift'))
    # carrier, rod, finger (moved aside by N), springs, wire anchors
    c = carrier_travel(st); g = n_gate(st)
    parts.append(Part('H carrier rod', 'height', 'buy', cyl((CAR_ROD[0], ROD_Y[0] - 1.0, CAR_ROD[1]), (CAR_ROD[0], ROD_Y[1] + 1.0, CAR_ROD[1]), 1.5, 12),
                      COL['steel'], 'rod3x50', 'сталь', 'направляющая каретки сдвига'))
    parts.append(Part('H carrier', 'height', 'print', carrier_mesh().translate((0, -c, 0)), COL['pin'], 'h_carrier', 'PETG',
                      note='каретка сдвига: трос O тянет её через пружину в её стволе, палец останавливает её на ступени сектора H', mov='hcar'))
    parts.append(Part('H finger', 'height', 'print', finger_mesh().translate((-g, -c, 0)), COL['pin'], 'h_finger', 'PETG',
                      note='палец сдвига в пазу каретки: трос N отводит его на нулевой упор', mov='hfin'))
    x, z = CAR_ROD
    xs = x - 4.5
    parts.append(HK.hooked('H carrier spring', 'height', HK.turn_at((xs, CAR_Y[1] + 1.1 - c, z), (0, 1, 0), 1.2, HCS['d'], HCS['D']), HK.turn_at((xs, HCS['post'], z), (0, -1, 0), 1.2, HCS['d'], HCS['D']),
                           HCS['D'], HCS['d'], (HK.eye(1.2, (1, 0, 0), HCS['d'], HCS['D']), HK.eye(1.2, (1, 0, 0), HCS['d'], HCS['D'])), 'spring_hc',
                           'пружина растяжения 3×0,2 мм, 30 витков: возврат каретки сдвига на упор, петли в ушках каретки и блока; 0,3 Н, на верхней ступени 0,55 (ред. 0.24a)', 'hcarS'))
    parts.append(Part('H cable end O', 'height', 'buy', cyl((x + DRV['dx'], ROD_Y[0] - 6.0, z), (x + DRV['dx'], ROD_Y[0] - 1.0, z), 1.8, 24), COL['buy'], 'bowden_end',
                      'сталь', 'оболочка троса O (привод сдвига) в переднем блоке'))
    pull = o_pull(st.frames.get('O', 0.0)); xd = x + DRV['dx']
    ny, nz = N_WIRE                                  # rev. 0.17a
    parts.append(Part('H cable end N', 'height', 'buy', cyl((N_LUG[0], ny, nz), (N_LUG[0] + 3.0, ny, nz), 1.25, 12).translate((0, -c, 0)),
                      COL['buy'], 'bowden_end', 'сталь', 'упор оболочки троса N в ушке каретки сдвига: трос тянет палец к −X (ред. 0.17a)', mov='hcar'))
    parts.append(Part('reset wire noodle', 'height', 'buy', noodle_mesh(), COL['steel'], 'noodle_2x12', 'сталь',
                      'гнутая трубка 2×1 мм над хвостом подъёмника собачки H: трос сброса из неё вверх, оболочка — от её конца вдоль −Y (ред. 0.18)'))
    # rev. 0.24a: the drive in the carrier's barrel: spring, cup (it goes with the wire), clip, the two wires' ferrules
    parts.append(PT_spring('shift drive spring', 'height', (xd, DRV['yf'] - c, z), (xd, DRV['yc'] - pull, z), DRV['D'] / 2, 'spring_c_5x0_4x44',
                           'пружина сжатия 5×0,4 мм, 26 рабочих витков, 44 мм в свободном виде: привод каретки сдвига, внутри неё трос O; 2 Н + 0,1 Н/мм (ред. 0.24a)',
                           'hdrvS', a='H carrier', b='H drive cup', st=st, wire=DRV['d']))
    parts.append(Part('H drive cup', 'height', 'print', cup_mesh().translate((0, -pull, 0)), COL['pin'], 'h_drive_cup', 'PETG',
                      note='стакан пружины привода: трос O тянет его, он сжимает пружину и везёт каретку сдвига (ред. 0.24a)', mov='hdrv'))
    parts.append(Part('H drive clip', 'height', 'print', clip_mesh().translate((0, -c, 0)), COL['pin'], 'h_drive_clip', 'PETG',
                      note='скоба за стаканом: держит поджатие пружины и наконечник троса сдвига; вставляется сбоку, прут каретки проходит сквозь неё и запирает (ред. 0.24a)', mov='hcar'))
    fer = lambda y: cyl((xd, y, z), (xd, y + 2.0, z), 1.2, 16) - cyl((xd, y - 1.0, z), (xd, y + 3.0, z), 0.3, 8)
    parts.append(Part('H wire ferrule O', 'height', 'buy', fer(DRV['yc'] + 1.0 - pull), COL['steel'], 'ferrule_2_4x2', 'сталь',
                      'обжимной наконечник троса O в стакане пружины привода (ред. 0.24a)', mov='hdrv'))
    parts.append(Part('H wire ferrule S', 'height', 'buy', fer(DRV['yk'] - 2.0 - c), COL['steel'], 'ferrule_2_4x2', 'сталь',
                      'обжимной наконечник троса сдвига листа перед скобой (ред. 0.24a)', mov='hcar'))
    parts.append(PT.wire_cord('wire cord O block', 'height', (xd, ROD_Y[0] - 1.0, z), (xd, DRV['yc'] + 2.8 - pull, z),
                              'от оболочки троса O сквозь пружину в стакан', 'hdrv', 'H cable end O', 'H drive cup', st))
    parts.append(PT.wire_cord('wire cord S block', 'height', (xd, ROD_Y[1] + 1.0, z), (xd, DRV['yk'] - 1.8 - c, z),
                              'от каретки сдвига к оболочке троса сдвига листа', 'hcar', 'H cable end S', 'H carrier', st))
    parts.append(PT.wire_cord('wire cord N block', 'height', (N_LUG[0] + 3.0, ny - c, nz), (X_SEC - 2.5 - g, ny - c, nz),
                              'от оболочки троса N к пальцу сдвига', 'hfin', 'H cable end N', 'H finger', st))
    parts.append(PT.spring('H finger spring', 'height', (N_LUG[1] + 0.02, ny - c, nz), (X_SEC - 2.5 - g, ny - c, nz), 1.5, 'spring_c_3x0_15x8_5',
                           'пружина сжатия 3×0,15 мм, 12 витков, 8,5 мм в свободном виде, на шнуре троса N: возвращает палец сдвига, 0,02–0,1 Н (ред. 0.27)',
                           'hfin', a='H carrier', b='H finger', st=st, wire=0.15))
    parts.append(Part('H cable end S', 'height', 'buy', cyl((x + DRV['dx'], ROD_Y[1] + 1.0, z), (x + DRV['dx'], ROD_Y[1] + 6.0, z), 1.8, 24), COL['buy'], 'bowden_end',
                      'сталь', 'оболочка троса сдвига к каретке в заднем блоке'))
    return parts


# ------------------------------------------------------------------------------- the rocker on the feed roller
ROCK_X = (-114.6, -110.4)       # drum and rocker on the roller's shaft, inside the left end plate (x - xc)
ROLL_X0 = -110.0                 # the rubber of the feed roller starts here (the sheet is 216 mm: |x - xc| <= 108)


LF_TEETH, LF_STEP = 13, 4      # rev. 0.16: detent wheel on the roller's shaft; a line is 4 of its 13 notches
LF_DEG = 360.0 * LF_STEP / LF_TEETH          # 110.8 deg: 7 mm x 1.933 rad = 13.53 mm (1.6 em = 13.55)
LF_ROOT = 5.8                                  # the notches' bottom (outer radius 7)


LS_R = 9.0                      # line space pinion: m 1, 18 teeth, free on the roller's shaft; its pawl drives a ratchet
LS_RATCHET = 3 * LF_TEETH       # 39 teeth: at every notch of the detent wheel the ratchet stands the same to the pawl
LS_PICK = 3.0                   # deg the pinion turns before its pawl, off the shield, catches a ratchet tooth
LS_ENG = LS_R * math.radians(LS_PICK)
LS_FEED = LS_R * math.radians(LF_DEG)          # 17.4 mm of rack for a line
# rev. 0.17a: the line spacing selector (0, 1, 1 1/2, 2 lines): a stop on the guide sets where the rack's pin stops; the
# guide's slot, the rack's teeth and the lever are made for 2 lines. 0: the rack stops before the pawl catches -- the
# lever takes the carriage at once (to type over a line or to set a heading's start)
LS_LINES = (0.0, 1.0, 1.5, 2.0)
LS_STROKE = LS_ENG + max(LS_LINES) * LS_FEED


def ls_stroke_n(n):
    """the rack's stroke for n lines (the selector's stop)"""
    return LS_ENG + n * LS_FEED if n > 0 else 0.5 * LS_ENG


def lf_frac(st):
    """rev. 0.16: how far the line feed has gone (in lines: 0..n) at the return lever's travel st.ret_lever (0..1 of the
    rack's stroke to the selector's stop, rev. 0.17a)"""
    s = min(1.0, max(0.0, getattr(st, 'ret_lever', 0.0))) * ls_stroke_n(getattr(st, 'line_space', 1.0))
    return max(0.0, s - LS_ENG) / LS_FEED


def lf_deg(st):
    """rev. 0.16: the roller's turn by the return lever (line feed), deg (negative: the sheet goes up)."""
    return -LF_DEG * lf_frac(st)


def detent_wheel(x0, ry, rz):
    pts = []
    for k in range(LF_TEETH):
        a0 = 2 * math.pi * k / LF_TEETH - math.pi / 2          # a notch straight down at rest (the detent's tip)
        d = (-LF_ROOT + math.sqrt(LF_ROOT ** 2 + 2 * (49.0 - LF_ROOT ** 2))) / 2      # V notch, 90 deg: flank at 45 deg
        h = 7.0 * math.asin(d / 7.0)
        for da, r in ((-h / 7.0, 7.0), (0.0, LF_ROOT), (h / 7.0, 7.0)):
            pts.append((ry + r * math.cos(a0 + da), rz + r * math.sin(a0 + da)))
        for j in range(1, 4):
            a = a0 + h / 7.0 + j * (2 * math.pi / LF_TEETH - 2 * h / 7.0) / 4
            pts.append((ry + 7.0 * math.cos(a), rz + 7.0 * math.sin(a)))
    cs = geo.CrossSection([geo._ccw(pts)])
    m = cs.extrude(1.6).transform(np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]], float))
    return m - cyl((x0 - 1, ry, rz), (x0 + 3, ry, rz), 3.05, 16)


def rocker_parts(st, Part, COL):
    """At the left end of the feed roller, inside the left end plate: a detent wheel on the roller's shaft and the rocker
    free on the shaft beside it; a leaf spring on the rocker's arm puts its tip into a notch of the wheel, so the roller
    turns with the rocker (rev. 0.16: was a friction clamp on a drum). The shift wire pulls the arm's end back (+Y), the
    roller turns and lets the sheet down; a spring takes the rocker back to its stop. The return lever turns the roller
    by four notches against the leaf (a line), the rocker stays."""
    parts = []
    xc = st.car
    ry, rz, rr = P.ROLLER
    x0, x1 = xc + ROCK_X[0], xc + ROCK_X[1]
    phi = rocker_deg(st)
    psi = phi + lf_deg(st)                                   # the roller: the rocker's turn and the line feed
    xi = xc - P.CAR_HALF + 3.0                               # inner face of the left end plate
    import parts as PT
    shaft = cyl((xc + PT.KNOB_X[0] + 1.0, ry, rz), (xc + ROLL_X0 + 2.0, ry, rz), 3.0, 20)
    parts.append(Part('feed roller shaft end', 'carriage', 'buy', rotx(shaft, psi, ry, rz), COL['steel'], 'rod6x41', 'сталь',
                      'вал валика от ручки до резины: через стенку, муфту шестерни перевода строки (ред. 0.16)', mov='roller'))
    parts.append(Part('shift detent wheel', 'carriage', 'print', rotx(detent_wheel(x0, ry, rz), psi, ry, rz), COL['carriage'], 'shift_detent', 'PETG',
                      note=f'фиксаторное колесо на валу валика (на лыске, D-образным отверстием с натягом): {LF_TEETH} вырезов, строка — {LF_STEP} выреза (ред. 0.16)', mov='roller'))
    hub = cyl((x0 + 1.6, ry, rz), (x1, ry, rz), 6.0, 32) - cyl((x0 + 1.0, ry, rz), (x1 + 1.0, ry, rz), 3.1, 16)
    arm = box(x0 + 1.6, x1, ry - 2.0, ry + 2.0, rz - L_ROCK - 3.0, rz - 5.0)
    slot = cyl(((x0 + x1) / 2, ry - 2.5, rz - L_ROCK), ((x0 + x1) / 2, ry + 2.5, rz - L_ROCK), 0.6, 10)   # the wire's hole
    rock = hub + arm - slot
    parts.append(Part('shift rocker', 'carriage', 'print', rotx(rock, phi, ry, rz), COL['pin'], 'shift_rocker', 'PETG',
                      note=f'качалка сдвига листа: свободно на валу, держит валик фиксатором, плечо {L_ROCK:.1f} мм вниз (ред. 0.16)', mov='rocker'))
    # the leaf: a blade along the arm's face from a foot under the wheel up to a round tip in the bottom notch
    zt = rz - (LF_ROOT + 0.8 / math.sin(math.radians(45.0)))     # the tip (r 0.8) on both flanks of the notch
    leaf = box(x0 + 0.2, x0 + 1.4, ry - 1.0, ry + 1.0, rz - 17.0, zt) + cyl((x0 + 0.2, ry, zt), (x0 + 1.4, ry, zt), 0.8, 12) + \
        box(x0 + 0.2, x0 + 1.6, ry - 2.0, ry + 2.0, rz - 17.0, rz - 13.0)
    parts.append(Part('shift detent spring', 'carriage', 'buy', rotx(leaf, phi, ry, rz), COL['steel'], 'leaf_detent', 'сталь',
                      'фиксатор: лента 65Г 0,3 мм с наконечником, на винте М2 к плечу качалки (ред. 0.16)', mov='rocker'))
    za = rz - L_ROCK
    yb0 = ry + 2.0 + L_ROCK * math.sin(math.radians(25.0)) + 1.0     # behind the arm's end at its largest turn
    br = box(xi, x1, yb0 + 5.0, yb0 + 9.0, za - 3.0, za + 3.0) + box(xi, xi + 2.0, yb0 + 5.0, 30.0, za - 3.0, za + 3.0)
    br = br + box(xi, x1, yb0 + 5.0, yb0 + 9.0, za + 3.0, za + 8.0)       # rev. 0.17a: up 5 mm -- its screw over the housing's bore (was through it)
    parts.append(Part('shift cable bracket', 'carriage', 'print', br - cyl(((x0 + x1) / 2, yb0 + 4.0, za), ((x0 + x1) / 2, yb0 + 10.0, za), 1.85, 12),
                      COL['carriage'], 'shift_cable_br', 'PETG', note='упор оболочки троса сдвига на левой стенке, за концом плеча', mov='carriage'))
    xm = (x0 + x1) / 2
    parts.append(Part('shift cable end', 'carriage', 'buy', cyl((xm, yb0, za), (xm, yb0 + 9.0, za), 1.85, 16), COL['buy'], 'bowden_end', 'сталь',
                      'наконечник оболочки троса сдвига', mov='carriage'))
    # return spring: a compression spring on the shift wire between the arm's end and the cable end; it pushes the arm
    # forward, and the wire holds the rocker (and the carrier on its rest stop) -- no post in front (the shuttle's room)
    ya = ry + 2.0 * math.cos(math.radians(phi)) + L_ROCK * math.sin(math.radians(phi))
    sp = cyl((xm, ya, za), (xm, yb0, za), RCK_S['D'] / 2, 16) - cyl((xm, ya - 1, za), (xm, yb0 + 1, za), RCK_S['D'] / 2 - 0.4, 12)       # rev. 0.18i: a coil, the cord goes through it
    parts.append(Part('shift rocker spring', 'carriage', 'buy', sp, COL['steel'], 'comp_spring_3_6', 'сталь',
                      'пружина сжатия 3,6×0,2 мм, 9 рабочих витков, на тросе сдвига между плечом и упором оболочки; 0,25 Н, на верхней ступени 0,7 (ред. 0.24a)', mov='rockS'))
    parts.append(PT.wire_cord('wire cord S rocker', 'carriage', (xm, yb0, za), (xm, ya - 1.5, za),
                              'от оболочки троса сдвига сквозь пружину к плечу качалки', 'rocker', 'shift cable end', 'shift rocker', st))
    return parts


# ------------------------------------------------------------------------------- the wires' ends away from the block
def wire_ends(st, Part, COL):
    """The O wire at the O follower, the N wire at the N lever, the reset wire at the pawl lifter of B and C."""
    import parts as PT
    parts = []
    ys, zs = PT.SECT_SHAFT
    # O: a clip on the fixed W follower axis between the W and O followers; the housing end behind the second arm's pin
    xa = -126.0
    clip = cyl((-131.0, ys, zs), (-129.2, ys, zs), 4.0, 24) - cyl((-132.0, ys, zs), (-128.0, ys, zs), 2.05, 16)
    # rev. 0.27: a shoulder 1 mm thick with a hole for the cord alone (the housing went through the clip: nothing took its push); behind
    # it a cradle open below: the housing's bent tube turns down at once, under the key comb, and goes out to the left through the strap
    zo = zs + O_ARM2
    clip = clip + box(-131.0, -129.2, ys + 3.0, ys + 10.0, zs - 2.0, zo + 2.0) + box(-131.0, xa + 2.5, ys + 1.9, ys + 8.0, zo - 2.0, zo + 2.0)
    clip = clip - cyl((xa, ys + 1.0, zo), (xa, ys + 4.0, zo), 0.6, 12) - box(xa - 1.4, xa + 1.4, ys + O_STOP, ys + 11.0, zo - 3.0, zo + 1.4)
    clip = clip - cyl((-132.0, ys + O_OUT[0], zs + O_OUT[1]), (-128.0, ys + O_OUT[0], zs + O_OUT[1]), 1.5, 16)
    clip = clip - box(-135.0, -118.0, ys + 4.8, ys + 11.0, 61.7, 70.0)         # rev. 0.27: the key comb's underside, z 62
    parts.append(Part('O wire clip', 'height', 'print', clip, (110, 112, 120), 'o_wire_clip', 'PETG',
                      note='хомут на оси повторителей W и O: упор оболочки троса O за пальцем второго плеча'))
    dO = LK.o_turn(st.frames.get('O', 0.0))
    parts.append(PT.wire_cord('wire cord O follower', 'height', (xa, ys + 2.7, zs + O_ARM2), PT.turn_yz((xa, ys - 1.4, zs + O_ARM2), dO, ys, zs),
                              'от второго плеча повторителя O к оболочке', 'followO', 'O wire clip', 'O follower', st))
    # N: an eyelet on the N lever's top bar (it moves -X by up to 5 mm); the housing end on the motor cheek
    nx, ny, nz = PT.NSEL
    a = -math.degrees(math.asin(LK.n_shift(st.frames.get('N', 0.0)) / LK.N_OUT))
    zt = nz + LK.N_OUT
    eye = box(nx, nx + 1.5, -301.0, -297.0, zt - 1.5, zt + 1.5) - cyl((nx - 0.5, -299.0, zt), (nx + 2.0, -299.0, zt), 0.6, 8)   # on the lever's face
    parts.append(Part('N wire eyelet', 'height', 'print', geo.roty(eye, a, nx, nz), COL['pin'], 'n_eyelet', 'PETG',
                      note='ушко троса N на верхней планке рычага N (винт М2)', mov='nsel'))
    # rev. 0.17a: 4.5 mm thick (was 1.3): the housing cannot go on +X (the cheek, the barrel's gear behind it) -- a bent
    # tube in the block turns it (sheathroute.py picks the way)
    hb = box(N_BLOCK_X0, 173.0, -301.5, -296.5, zt - 2.0, zt + 3.0) - cyl((N_BLOCK_X0 - 1.0, -299.0, zt), (174.0, -299.0, zt), 0.9, 12)   # over the stop carrier
    hb = hb + box(N_BLOCK_X0 - 0.8, N_BLOCK_X0, -301.5, -296.5, zt - 2.0, zt + 3.0) - cyl((N_BLOCK_X0 - 1.0, -299.0, zt), (N_BLOCK_X0 + 0.5, -299.0, zt), 0.6, 12)   # rev. 0.27: the shoulder that takes the housing's push
    parts.append(Part('N wire housing block', 'height', 'print', hb, (110, 112, 120), 'n_wire_block', 'PETG',
                      note='упор оболочки троса N на щеке двигателя'))
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))              # (the eyelet's face turned about Y with the lever)
    parts.append(PT.wire_cord('wire cord N lever', 'height', (N_BLOCK_X0, -299.0, zt), (nx - 0.5 * ca + LK.N_OUT * sa, -299.0, nz + 0.5 * sa + LK.N_OUT * ca),
                              'от ушка рычага N к оболочке', 'nsel', 'N wire housing block', 'stop selector lever', st))
    # reset (rev. 0.27, resets.py): the wire's nipple in front of the lifter's ear, the housing's stop behind it, in the lug of
    # the sector bracket: the ear goes forward and draws the wire (until 0.27 the wire hung from the lifter's bar, which RISES
    # toward the stop over it)
    import resets as RS
    ax_y, ax_z = ys + RS.PIV[0], zs + RS.PIV[1]; xe = PT.RS_X[0] - 1.5; lift = PT.reset_lift(st)
    wy, wz = ys + RS.WIRE[0], zs + RS.WIRE[1]
    q = PT.turn_yz((xe, ys - 2.95, wz), -lift, ax_y, ax_z)
    y1 = ys + PT.RS_LUG['y'][1]
    parts.append(PT.wire_cord('wire cord reset', 'height', (xe, ys + 3.0, wz), PT.turn_yz((xe, ys - 2.9, wz), -lift, ax_y, ax_z),
                              'от оболочки троса сброса к уху подъёмника собачек B и C', 'mlift', 'reset sheath stop', 'memory pawl lifter', st))
    parts.append(Part('reset wire nipple', 'height', 'buy', rotx(cyl((xe, ys - 4.5, wz), (xe, ys - 2.8, wz), 1.0, 12), -lift, ax_y, ax_z), COL['steel'], 'cable_end', 'сталь',
                      note='наконечник троса сброса перед ухом подъёмника собачек (ред. 0.27)', mov='mlift'))
    parts.append(Part('reset sheath stop', 'height', 'buy', cyl((xe, ys + 3.0, wz), (xe, y1 + 1.0, wz), 1.6, 20) - cyl((xe, ys, wz), (xe, y1 + 3.0, wz), 0.55, 12),
                      COL['steel'], 'sheath_ferrule', 'сталь', note='упор оболочки троса сброса в накладке секторов (ред. 0.27)'))
    return parts


# ------------------------------------------------------------------------------------------------ audit
def audit():
    """For every value k of sector H: with the sector turned to k, the finger 0.15 mm short of s0 + k is free and
    0.25 mm past it is in the step; moved aside by N, it is free of the sector at every travel and stops on the zero
    stop at s0. -> list of dicts."""
    res = []
    sl = sleeve_mesh(); br = bracket_mesh(); fg = finger_mesh()
    for k in range(HT.H_MAX + 1):
        sec = rotx(sl, theta(k), Y_H, Z_H)
        s = S0 + DS * k
        free = (sec ^ fg.translate((0, -(s - 0.15), 0))).volume()
        inn = (sec ^ fg.translate((0, -(s + 0.25), 0))).volume()
        gfree = (sec ^ fg.translate((-N_GATE, -(S0 + 0.25), 0))).volume() + (br ^ fg.translate((-N_GATE, -(S0 - 0.15), 0))).volume()
        gin = (br ^ fg.translate((-N_GATE, -(S0 + 0.25), 0))).volume()
        bfree = (br ^ fg.translate((0, -(s + 0.25), 0))).volume()
        r = dict(k=k, sheet_mm=round(k * HT.HU, 3), finger_free=round(free, 4), finger_in=round(inn, 4), n_free=round(gfree, 4),
                 n_in=round(gin, 4), bracket_clear=round(bfree, 4))
        r['ok'] = free < 1e-3 and inn > 1e-3 and gfree < 1e-3 and gin > 1e-3 and bfree < 1e-3
        res.append(r)
    return res
