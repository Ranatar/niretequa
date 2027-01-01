"""Links of the machine worked out from the layout parameters (rev. 0.8): selection whiffletrees with latches and
amplifiers, gauge frames on vertical guides, memory sectors on nested sleeves, the W link to the escapement stop,
hammer cocking, the row detent, the ribbon vibrator, the interlocks; strength checks.
Every link that sets a position is a slotted lever driven by a pin on a straight slider ("кулиса"): the output is then
exactly linear in the input, y = (b/a) x, whatever the angle; no small-angle error enters the code.
Usage: python3 -I links.py OUT_JSON"""
import sys, os, json, math, itertools
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import numpy as np
import params as P

E_STEEL = 206000.0      # MPa
E_PETG = 2000.0         # MPa
RHO_PETG = 1.27e-3      # g/mm3
RHO_STEEL = 7.85e-3

# ------------------------------------------------------------------------------------------- selection
S = 12.0                # stroke of a latched bit slider (cam lift), mm
SLIDER_W = 4.0          # width of a slider (steel strip 4 x 3 in a printed comb)
MIN_GAP = 9.0           # min distance between slider axes (pins, comb teeth)


def ladder(nbits, x_out, x_min, x_max, step=1.0, bit_gap=15.0):
    """Positions (x) of the bit sliders b_i and the nodes n_k of a slider-lever ladder: lever k joins node n_{k-1}
    (n_0 = b_0) and b_k; node n_k divides it in the ratio of the weights, n_k = n_{k-1} + (b_k - n_{k-1}) 2^k/(2^(k+1)-1).
    The last node is the tree output at x_out. Brute force over b_0..b_{n-2} (b_{n-1} follows from x_out),
    maximising the smallest distance between any two sliders."""
    g = np.arange(x_min, x_max + 1e-9, step)
    best = None
    for combo in itertools.product(g, repeat=nbits - 1):
        b = list(combo)
        n = [b[0]]
        acc = 1
        for k in range(1, nbits - 1):
            w = 2 ** k
            n.append(n[-1] + (b[k] - n[-1]) * w / (acc + w)); acc += w
        w = 2 ** (nbits - 1)
        frac = w / (acc + w)
        bl = n[-1] + (x_out - n[-1]) / frac
        if not (x_min <= bl <= x_max):
            continue
        xs = b + [bl]
        sb = sorted(xs)
        if min(q - p for p, q in zip(sb, sb[1:])) < bit_gap:      # rod fingers (13 mm along X) must not overlap
            continue
        allx = sorted(xs + n[1:] + [x_out])
        gap = min(q - p for p, q in zip(allx, allx[1:]))
        if best is None or gap > best[0]:
            best = (gap, xs, n + [x_out])
    gap, xs, nodes = best
    return dict(b=[float(v) for v in xs], n=[float(v) for v in nodes], min_gap=float(gap))


def ladder_out(x_min, x_last, S_, out_max, bit_gap=15.0, step=0.5):
    """rev. 0.26: a ladder that goes one way: b_0 < n_1 < b_1 < n_2 < b_2 < n_3 < b_3. Then a pin of a lever stands past the ends of
    the levers under it and none has to go through another's place (the brute ladder set node 3's pin through lever 1 and bit 1's
    under lever 2: the model let the levers through one another). Lever 1 turns on b_0's pin, 2 and 3 on b_2's and b_3's; its far
    end, slid out by the turn, stays 1.3 mm short of n_2's pin. -> as ladder(), the output where it comes out"""
    best = None
    for b1 in np.arange(x_min + bit_gap, x_last, step):
        n1 = (x_min + 2 * b1) / 3
        reach = x_min + math.hypot(b1 - x_min, S_) + 2.4
        for b2 in np.arange(b1 + bit_gap, x_last - bit_gap, step):
            n2 = (3 * n1 + 4 * b2) / 7; n3 = (7 * n2 + 8 * x_last) / 15
            if n2 - 1.0 - reach < 0.3 or n3 - b2 < 5.0 or n3 > out_max:
                continue
            xs = [x_min, n1, b1, n2, b2, n3, x_last]
            gap = min(q - p for p, q in zip(xs, xs[1:]))
            if best is None or gap > best[0] + 1e-9:
                best = (gap, [x_min, b1, b2, x_last], [x_min, n1, n2, n3])
    gap, b, n = best
    return dict(b=[float(v) for v in b], n=[float(v) for v in n], min_gap=float(gap))


def node_y(tree, bits, f=1.0):
    """y displacement of every node for the given bits (list of 0/1) at drive phase f (0..1)."""
    y = [S * f * b for b in bits]
    nodes = [y[0]]
    acc = 1
    for k in range(1, len(bits)):
        w = 2 ** k
        nodes.append((acc * nodes[-1] + w * y[k]) / (acc + w))
        acc += w
    return y, nodes


def amplifier(step_out, nbits, offset_steps, a):
    """Second-class lever, pins in slots: input at a from the fulcrum, output at b; the fulcrum rides on a slide
    moved by the drive through the offset lever: y_out = G y_in + (1 - G) y_F, y_F = delta * f."""
    unit = S / (2 ** nbits - 1)
    G = step_out / unit
    b = G * a
    delta = offset_steps * step_out / (1 - G)       # (1 - G) delta = offset * step
    return dict(unit=unit, G=G, a=a, b=b, delta=delta, offset_ratio=delta / S)


# rev. 0.21: the lift fork: its pivot at x -150, the lifting pins at R, the push rod's pin at D, the push rod's own x
FORK = dict(R=155.0, D=31.0, x_piv=-150.0, x_rod=-120.0)
# rev. 0.21: the shuttle is lifted by up to 91 mm (0.11 J on the top row, more than the cycle shaft gives over the lift):
# until then no torque of the cycle had its weight in it. A torsion spring on the fork's pivot carries most of it: wound
# at rest, its torque falls along the lift as the weight's does (cos of the fork's turn). T0 in N mm at rest, k in N mm/deg
LIFT_BAL = dict(d=1.3, D=12.0, n=13, T0=193.0, k=1.0)
FORK_S = 2640.0                        # g mm: the static moment of the fork (its hub, arms, comb, screws) and the push rod about the pivot
FORK_I = 8.6                           # g: the fork's inertia brought to its pins (I / R^2)


def lift_net_N(h, m_kg, balance=True):
    """the weight the drive carries at the shuttle (N, + down) at a lift of h mm: the shuttle's m_kg, the fork's own weight,
    less the balance spring"""
    th = math.asin(min(1.0, max(0.0, h / FORK['R'])))
    M = 9.81e-3 * (m_kg * 1e3 * FORK['R'] + FORK_S) * math.cos(th)
    if balance:
        M -= LIFT_BAL['T0'] - LIFT_BAL['k'] * math.degrees(th)
    return M / (FORK['R'] * math.cos(th))




def selection():
    out = {}
    # rotate: output slider (tape) at x = 40; the amplifier lies along X; fulcrum beyond the input
    # rev. 0.26: the tree first (between the tape's carriage and the cam rod's finger), the amplifier's arm from where it comes out
    x_tape = 40.0
    rot_tree = ladder_out(52.0, 125.0, S, 103.0)      # (103: the amplifier's far end stays short of the drive link)
    x_in = rot_tree['n'][-1]
    _G = amplifier(P.TAPE_PER_POS, 4, -(P.NPOS - 1) / 2, a=1.0)['G']
    rot_amp = amplifier(P.TAPE_PER_POS, 4, -(P.NPOS - 1) / 2, a=(x_in - x_tape) / (_G - 1.0))
    x_F = x_tape + rot_amp['b']
    # angles of the amplifier: worst |y_in - y_F| over codes and drive phase
    worst = 0.0
    for c in range(P.NPOS):
        bits = [(c >> i) & 1 for i in range(4)]
        for f in np.linspace(0, 1, 11):
            _, n = node_y(rot_tree, bits, f)
            worst = max(worst, abs(n[-1] - rot_amp['delta'] * f))
    rot_amp.update(x_F=x_F, x_in=x_in, x_out=x_tape, theta_max=math.degrees(math.atan(worst / rot_amp['a'])),
                   slot_out=rot_amp['b'] * (1 / math.cos(math.atan(worst / rot_amp['a'])) - 1))
    out['rotate'] = dict(tree=rot_tree, amp=rot_amp)
    # lift: rest one row under the top row; the output slider turns a 1:1 slotted bellcrank that pushes the fork
    # at d = 31 from its pivot (fork ratio 5, input stroke 18 mm); the amplifier's fulcrum is on the inner side. rev. 0.21:
    # the pins are the fork's, at fixed radii, and the slots are in the collar and in the push rod's clevis: h = r sin(theta)
    # at both ends, so the ratio stays exactly 5 and no part of the fork is ever above its pin
    FORK_R, FORK_D = FORK['R'], FORK['D']
    lift_amp = amplifier(P.RH * FORK_D / FORK_R, 3, -P.REST_ROW, a=48.0)
    x_out_l = FORK['x_rod']
    x_F_l = x_out_l + lift_amp['b']
    x_in_l = x_F_l - lift_amp['a']
    lt = ladder(3, -x_in_l, 26.0, 128.0, step=0.5)       # mirror image on the left; clear of the lift cam rod at -145
    lift_tree = dict(b=[-v for v in lt['b']], n=[-v for v in lt['n']], min_gap=lt['min_gap'])
    worst = 0.0
    for c in range(P.NROWS):
        bits = [(c >> i) & 1 for i in range(3)]
        for f in np.linspace(0, 1, 11):
            _, n = node_y(lift_tree, bits, f)
            worst = max(worst, abs(n[-1] - lift_amp['delta'] * f))
    lift_amp.update(x_F=x_F_l, x_in=x_in_l, x_out=x_out_l, theta_max=math.degrees(math.atan(worst / lift_amp['a'])),
                    fork_r=FORK_R, fork_d=FORK_D, fork_ratio=FORK_R / FORK_D, fork_stroke=(P.NROWS - 1 - P.REST_ROW) * P.RH * FORK_D / FORK_R,
                    fork_theta_max=math.degrees(math.asin((P.NROWS - 1 - P.REST_ROW) * P.RH / FORK_R)))
    out['lift'] = dict(tree=lift_tree, amp=lift_amp)
    # check: outputs equal the wanted steps exactly (linear pins in slots)
    errs = []
    for c in range(P.NPOS):
        bits = [(c >> i) & 1 for i in range(4)]
        _, n = node_y(rot_tree, bits, 1.0)
        y = rot_amp['G'] * n[-1] + (1 - rot_amp['G']) * rot_amp['delta']
        errs.append(abs(y - (c - (P.NPOS - 1) / 2) * P.TAPE_PER_POS))
    for c in range(P.NROWS):
        bits = [(c >> i) & 1 for i in range(3)]
        _, n = node_y(lift_tree, bits, 1.0)
        y = lift_amp['G'] * n[-1] + (1 - lift_amp['G']) * lift_amp['delta']
        hub = y * FORK_R / FORK_D
        errs.append(abs(hub - (c - P.REST_ROW) * P.RH))
    out['exact_error'] = max(errs)
    # latch: a pin in the bit slider, lifted 3.5 mm by its pad; the drive bail catches only a raised pin
    out['latch'] = dict(pin_d=3.0, lift=3.5, bail_edge_above_low_pin=1.5, spring_N=0.2,
                        note='pad lever over the selector rod, 18 mm long in Y: the pin stays up over the 12 mm stroke')
    # forces: slider return springs 0.4 N each, lever and pin friction 30 %; the drive bail moves all latched sliders
    F_ret = 0.4
    F_drive_rot = 4 * F_ret * 1.3 + 0.6         # all four bits latched, plus the offset slide
    F_drive_lift = 3 * F_ret * 1.3 + 0.6
    # load on the output: tape slider and the shuttle are moved by the cam through the tree: inertial force of the
    # shuttle reflected to the tape (mean, from the motor model) is carried by the bail, not by the springs
    out['forces'] = dict(F_return=F_ret, F_drive_rot=F_drive_rot, F_drive_lift=F_drive_lift)
    return out


# ------------------------------------------------------------------------------------- gauge frames
LANES = {'R': 112.0, 'O': 117.0, 'W': 136.0, 'B': 141.0, 'C': 146.0, 'N': 151.0}   # side plates, |x| (clear of x = 124, 130, -127)


def frames():
    """Each frame: two steel bars, two side plates (one per side), four vertical guide rods with sleeves.
    Travel is a pure translation; the frame weight is carried by two springs."""
    out = {}
    for i, name in enumerate(P.BAIL_ORDER):
        if name in ('B', 'C'):          # rev. 0.10: read from the shuttle; short slides under the followers instead
            continue
        xa = LANES[name]
        L = 2 * xa + 4
        m_bars = 2 * RHO_STEEL * math.pi * 2.5 ** 2 * L
        m_sides = 2 * RHO_PETG * 0.6 * (66 + 16) * 27 * 4          # two plates, about 0.6 filled
        m = m_bars + m_sides
        travel = {'R': P.TP, 'W': P.K_STEP * (6 - P.W_OFFSET), 'O': P.TP, 'N': P.TP}[name]   # rev. 0.10: W only for the spaces
        # holds the weight plus 0.3 N against the stop; rev. 0.27: and what the frame lifts on its way up -- N the spring of the N lever
        F_pre = m * 9.81e-3 + 0.3 + {'N': 0.9}.get(name, 0.0)
        k = 0.15 / travel                                             # N/mm: +0.15 N over the full travel
        out[name] = dict(lane=xa, bar_len=L, mass_g=m, travel=travel, F_pre=F_pre, F_end=F_pre + 0.15, k=k)
    out['guide'] = dict(rod_d=3.0, sleeve_d=6.0, sleeve_len=10.0, clearance=0.05,
                        tilt_mrad=1000 * 0.05 / 66.0)                  # sleeve clearance over the guide spacing
    return out


# ---------------------------------------------------------------------------- memory sectors and the W link
SLEEVE_AXIS = (-322.0, 47.0)          # (y, z) of the nested sleeves, axis along X, above the frame tops
FOLLOW_R = 16.0                        # follower arm: a roller on the flat top of its frame's beam
ROLLER_R = 2.0
# rev. 0.21: a slide that reads for a held sector (B, C, H) pushes its roller from ABOVE. The slides stood under the
# rollers, as the beams of the frames do: a slide drawn down went away from its roller and could not turn the sector, and
# the slide of a dead mark, back at rest, stood in the roller of the value held. Now a lip over the roller draws it down;
# the slide goes back up alone (its own spring) and the pawl keeps the sector. The roller is 3 mm wide, the arm beside
# the lip half of that.
HALF = 0.075                           # half the gap between the lip and the arm
BEAM_TOP = P.BAIL_Z + 20.0             # 42: top of the frame beams at rest
H0 = SLEEVE_AXIS[1] - (BEAM_TOP + ROLLER_R)   # 3 mm: the roller centre sits 3 mm under the axis at rest
THETA0 = math.degrees(math.asin(H0 / FOLLOW_R))


def follower_angle(s):
    """Arm angle below the horizontal (deg) when the frame is down s mm: the roller rides the flat beam top, so a shift of
    the frames in Y (shift key) changes nothing."""
    return math.degrees(math.asin((H0 + s) / FOLLOW_R))


def sectors():
    """Memory sectors on nested sleeves; a follower arm with a roller on the frame top turns each sleeve.
    The ratchet teeth sit at the angles the follower reaches for k units: theta_k = asin((h0 + k) / r) - theta_0."""
    out = {}
    R_TEETH = 42.0
    for name, n in (('B', 8), ('C', 9)):            # rev. 0.11: sector W removed
        th = [follower_angle(P.K_STEP * k) - THETA0 for k in range(n + 1)]
        pitch = [R_TEETH * math.radians(b - a) for a, b in zip(th, th[1:])]
        out[name] = dict(n=n, theta=th, pitch_min=min(pitch), pitch_max=max(pitch), r_teeth=R_TEETH)
    out['sleeves'] = dict(axis=SLEEVE_AXIS, follow_r=FOLLOW_R, h0=H0, theta0=THETA0,
                          tubes='латунные трубки 5/6/7 мм (телескопический набор) на оси 4 мм')
    # ratchet: the pawl falls behind tooth k when the frame stops at k units; the teeth are cut to give 0.5 unit capture
    out['ratchet'] = dict(capture=0.5 * P.K_STEP, pawl_spring_N=0.15,
                          trip='палец на втулке R поднимает собачки на первых 2 мм хода R и проходит мимо')
    return out


def escape_link():
    """W frame (live) -> the movable stop of the escapement, w teeth for w units. Sine lever: a roller on the frame top
    (input arm r) and a roller on a flat of the rod (output arm r2 at right angles): the rod moves (r2/r) s exactly.
    Escapement wheel 60 teeth, one per u; the stop arm turns about the wheel axis, 6 deg per u."""
    deg_per_u = 360.0 / 60
    r_a = P.K_STEP / math.radians(deg_per_u)      # attachment radius on the stop arm for 1 mm of rod per u
    ESC = (0.0, 116.05)
    y0 = SLEEVE_AXIS[0]
    rod_y = ESC[1] - r_a
    L1 = rod_y - y0                                # rod along Y on the left side at x = -172
    L2 = 172.0                                     # rod along X to the stop arm
    A = math.pi * 1.0 ** 2
    stretch = 0.5 * (L1 + L2) / (E_STEEL * A)
    s_max = P.K_STEP * (16 - P.W_OFFSET)
    th_max = follower_angle(s_max)
    return dict(r_a=r_a, deg_per_u=deg_per_u, base_teeth=P.W_OFFSET, rod_x=-172.0, rod_z=SLEEVE_AXIS[1] + FOLLOW_R,
                L1=L1, L2=L2, rod_d=2.0, spring_N=0.2, stretch_mm=stretch, bellcranks=1, r_in=FOLLOW_R, r_out=FOLLOW_R,
                theta_max=th_max, note='тяги только на растяжение (пружина у спуска); синусный рычаг 1:1 и угловой рычаг 1:1')


# ------------------------------------------------------------------------------------------- hammer
def hammer_geom():
    """rev. 0.14: the cocking lever turns 21.4 deg (the hammer 18), arm to the rod's pin 6 / tan 21.4 = 15.3 mm."""
    lev = math.radians(21.4)
    return dict(r_cock=6.0 / math.tan(lev), swing_deg=18.0, lever_deg=21.4, cam_stroke=6.0)


HAM_T0 = 0.015          # N m: spring preload (relative angle 0): holds the hammer's tab on the lip and the hammer home


def hammer():
    """rev. 0.14: the spring between the cocking lever and the hammer is wound against the sear over 10..160 deg; the
    lever's lug trips the sear and the hammer flies alone over its 18 deg; it reaches the sheet with the spring still
    3.4 deg wound past its preload (it is pressed there until the lip lifts it, 175..200 deg)."""
    import parts as PT, geo, trimesh
    V, F = geo.to_arrays(PT.hammer_mesh())
    tm = trimesh.Trimesh(V, F, process=False)
    tm.density = RHO_PETG * 0.8 / 1000.0
    yp, zp = P.HAMMER_PIVOT
    c = tm.center_mass
    I_c = tm.moment_inertia[0, 0]
    m = tm.mass                                     # kg
    d2 = (c[1] - yp) ** 2 + (c[2] - zp) ** 2
    I = (I_c + m * d2) * 1e-6 + 2e-7 + 0.15e-7      # kg m2 (+ rubber pad, the collar and half the spring)
    E = 0.020                                       # J delivered over the flight
    g = hammer_geom()
    swing, lev = math.radians(g['swing_deg']), math.radians(g['lever_deg'])
    rel0, rel1 = lev - swing, lev                   # spring's relative wind at the blow and at the release
    k = (E - HAM_T0 * swing) / (0.5 * (rel1 ** 2 - rel0 ** 2))   # N m / rad
    r_head = math.hypot(0 - yp, P.ZP - zp) * 1e-3  # m, pivot to the head
    w = math.sqrt(2 * E / I)
    v = w * r_head
    T_rel = HAM_T0 + k * rel1                       # at the release (the sear's load)
    T_sheet = HAM_T0 + k * rel0                     # pressing the hammer on the sheet
    t_flight = swing / (w / 2) if w else 0
    E_wind = HAM_T0 * rel1 + 0.5 * k * rel1 ** 2    # cam work per cycle
    r_cock = g['r_cock']
    F_cam = T_rel / (r_cock * 1e-3) / math.cos(lev) ** 2
    return dict(mass_g=m * 1000, I_kgmm2=I * 1e6, r_head_mm=r_head * 1000, E=E, swing_deg=18.0, lever_deg=21.4,
                v_impact=v, t_flight_ms=t_flight * 1000, T_mean_Nmm=E / swing * 1000, T0_Nmm=HAM_T0 * 1000,
                T_release_Nmm=T_rel * 1000, T_sheet_Nmm=T_sheet * 1000, k_t_Nmm_per_deg=k * 1000 * math.pi / 180,
                E_wind=E_wind, r_cock_mm=r_cock, F_cam_N=F_cam, cam_rise=(10, P.CYCLE['strike'] + 11), release=P.CYCLE['strike'],
                F_sear_N=T_rel / 6.5e-3, rod_return_N=P.COCK_ROD_N)


# ------------------------------------------------------------------------------------------- row detent
def row_detent():
    """Notches of a comb on the lift fork, at radius rd from the fork pivot; row k printed at sin(theta) = lift / FORK_R
    (rev. 0.21)."""
    rd = 60.0
    th = [math.degrees(math.asin((k - P.REST_ROW) * P.RH / FORK['R'])) for k in range(P.NROWS)]
    pitch = [rd * math.radians(b - a) for a, b in zip(th, th[1:])]
    # capture at the hub: half the smallest notch pitch referred to the hub
    cap_hub = min(FORK['R'] * math.cos(math.radians(b)) * math.radians(b - t) / 2 for t, b in zip(th, th[1:]))
    return dict(rd=rd, theta=th, pitch_min=min(pitch), pitch_max=max(pitch), capture_hub=cap_hub, wedge_deg=60.0,
                stroke=5.0, drive='от тяги фиксатора поворота: поперечная тяга перед челноком и угловой рычаг 1:1,7')


def ribbon():
    return dict(drop=P.RIBBON_DROP, ratio=P.RIBBON_DROP / 3.0, mass_g=6.0, F_N=0.6, E_mJ=0.6 * P.RIBBON_DROP * 1e-3 * 1000 / 1000)


def interlocks():
    """Ball race under the levers: one lever at a time. Lock comb (rev. 0.8): a 2 mm steel comb under the levers with
    a slot for each; while the cycle runs it shifts 1.55 mm along X, so a tooth stands under the tab of every lever that
    is up and the pressed lever, held by a 1 mm neck in its slot, cannot rise. R or O (every code key moves one of them
    the full 16 mm) trips the cycle at 15.5 mm; a pawl on each of the two frames enforces the full stroke."""
    pitch = P.LEVER_PITCH
    t = P.LEVER_T
    slot = t + 0.4
    tooth = pitch - slot
    shift = 1.55
    neck = 1.0
    # displacement of the levers at the comb (y = -200): smallest for the space bars, largest for the back row
    key_y = [P.KEY_ROW_Y[r] for r in range(4)] + [P.SPACE_Y]
    disp = [P.KEY_TRAVEL * (P.LEVER_PIVOT_Y + 200.0) / (P.LEVER_PIVOT_Y - y) for y in key_y]
    return dict(n_levers=47, fin=2.0, ball_d=4.75, race_slack=2.3, comb_y=-200.0, comb_z=(40.5, 42.5), comb_t=2.0,
                slot=slot, tooth=tooth, shift=shift, neck=neck, tab_gap=0.5, disp_min=min(disp), disp_max=max(disp),
                partial_blocked=0.5 / min(disp), lock_in=27, lock_out=345, trip_at=15.2,
                full_stroke='храповая собачка на рамках R и O: начатый ход нельзя вернуть, пока рамка не дойдёт до 16 мм')


def strength():
    # gauge frame bar: steel rod 5 mm, simply supported on the side plates, span 276 mm, 0.3 N from a lug mid-span
    d = 5.0; I = math.pi * d ** 4 / 64; L = 276.0; F = 0.3
    d_bar = F * L ** 3 / (48 * E_STEEL * I)
    # key lever: PETG cantilever 60 mm, 3 x 12 mm (height 12), 1 N at the end
    b, h, Lc, Fl = 3.0, 12.0, 60.0, 1.0
    d_lev = Fl * Lc ** 3 / (3 * E_PETG * b * h ** 3 / 12)
    sigma = 120.0 / 20.0
    return dict(d_bar=d_bar, d_lev=d_lev, sigma_type=sigma)


# ------------------------------------------------------------------------------- rev. 0.8b: the stops of the slide
FINGER_R0 = 33.0          # rest radius of the feeler finger's face from the sleeve axis (at the axis height)
O_ARM = 13.5              # O follower output arm (down from the axis): pushes rod A toward +Y
# rev. 0.27: a frame goes DOWN when a key is pressed, away from a roller that lies on it: nothing took the followers of W and O
# along. Their rollers now run between the beam and a lip over it. The O arm used to stop after 12 mm of the frame's 16; a
# lip cannot leave it behind, so its arm is 26 mm (16 at R, W) and turns 47 deg over the
# whole stroke; the output arms are longer by as much (13.5 for 12, 15 for 13)
O_FOL = dict(r=26.0, h0=7.0)
O_CLAMP = 16.0
R_FOL = dict(r=26.0, h0=4.0)                           # rev. 0.27: tube R's: its track stays over the bars of O and N
ROCKER = (33.0, 34.0)     # rocker behind the combs: lower arm (rod A), upper arm (rod B)
BC_R = 15.0               # sine bellcrank feeler -> carrier, both arms
O_BC_R = 12.0             # bellcrank rod B -> slide post, both arms
N_IN, N_OUT, N_SHIFT = 14.5, 62.5, 5.0   # N lever: roller arm, upright arm, finger shift (C plane 5 mm from B)


O_THETA0 = math.degrees(math.asin(O_FOL['h0'] / O_FOL['r']))
R_THETA0 = math.degrees(math.asin(R_FOL['h0'] / R_FOL['r']))


def r_turn(s):
    """rev. 0.27: tube R's turn (deg, from rest) with frame R s mm down"""
    return math.degrees(math.asin((R_FOL['h0'] + min(s, O_CLAMP)) / R_FOL['r'])) - R_THETA0


def o_turn(s):
    """rev. 0.27: the turn of the O follower (deg, from rest) with the frame s mm down"""
    return math.degrees(math.asin((O_FOL['h0'] + min(s, O_CLAMP)) / O_FOL['r'])) - O_THETA0


def o_push(s):
    """Push of rod A (mm, +Y) when the O frame is down s mm."""
    d = o_turn(s)
    return O_ARM * math.sin(math.radians(d))


def n_shift(s):
    """Shift of the feeler finger (mm, toward the C plane) when the N frame is down s mm; the arm stops at 5 mm."""
    return min(N_SHIFT, N_OUT * math.sin(math.asin(min(1.0, s / N_IN))))


def stops():
    """Staircases on sectors B and C read by the feeler finger: the retraction of a mark is (8 + k) u, so the step for
    memory k sits at radius R0 - (8 + k) u, at the angle -theta_k (it comes to the finger when the sector holds k)."""
    sec = sectors()
    out = {}
    for name in ('B', 'C'):
        th = sec[name]['theta']
        out[name] = dict(R=[FINGER_R0 - (P.MARK_REF_U + k) * P.U for k in range(len(th))], theta=th)
    free = FINGER_R0 - max(out['B']['R'][0], out['C']['R'][0])     # finger travel before any step: 8 u
    s_n = N_IN * math.sin(math.asin(N_SHIFT / N_OUT))                # N travel that completes the shift
    push_at_n = o_push(s_n) * ROCKER[1] / ROCKER[0]
    # forces (estimates): slide return spring, the compliant section of rod A, extra load on an O lug
    F_ret, F_pre, k_sp = 1.0, 1.5, 0.12
    comp = o_push(O_CLAMP) * ROCKER[1] / ROCKER[0] - P.MARK_REF_U * P.U
    F_max = F_pre + k_sp * comp
    ds = 0.01
    lever = (o_push(1.0 + ds) - o_push(1.0)) / ds            # rod A per mm of O travel near the start
    return dict(stairs=out, R0=FINGER_R0, free=free, n_travel=s_n, slide_at_n=push_at_n,
                timing_ok=bool(push_at_n < free - 0.5), F_return=F_ret, F_spring=[F_pre, round(F_max, 2)],
                key_load_N=round(F_max * lever, 2), o_push_max=o_push(O_CLAMP), bc_theta_max=math.degrees(math.asin(P.SLIDE_MAX / BC_R)),
                zero_screw='М3 с контргайкой: один раз выставляет нулевое положение узла')


# ------------------------------------------------------------------ rev. 0.8b: backspace and back-a-letter
ESC_TEETH = 60
B_CRANK = 13.0            # crank of the back arm (pin at +48 deg at rest)
B_CRANK0 = 48.0


def back():
    """rev. 0.9c (escape.py): back arm B under the wheel, backspace arm K that pushes it; rockers on axes along Y behind
    the levers' tails (pins in slots), links with ball ends. Travel along each link: available at full key stroke
    (rigid link, B held) and needed for the turn (backspace 1.2 teeth after 5.4 deg of free travel; back-a-letter
    6 w + play for w = 16); the excess goes into the spring in the link."""
    import numpy as np, escape as E
    out = {}
    for key in ('bksp', 'back'):
        A0 = E.rocker_ball(key, 0.0); A1 = E.rocker_ball(key, E.rocker_phi(key, 1.0))
        S0 = E.stud_world(key, 0.0)
        need_deg = E.BKSP_DEG if key == 'bksp' else E.B_CATCH + 16 * E.PITCH + E.M_PLAY
        avail = float(np.linalg.norm(S0 - A1) - np.linalg.norm(S0 - A0))
        need = float(np.linalg.norm(S0 - A0) - np.linalg.norm(E.stud_world(key, need_deg) - A0))
        if key == 'back':                  # rev. 0.17: the link's lost motion (the switches are done meanwhile)
            import escsw as SW
            need += SW.LOST
        out[key] = dict(avail=avail, need=need, deg=need_deg, crank=E.STUD[key][0], rock_in=abs(E.ROCK['xpin'][key] - E.ROCK['xa'][key]),
                        rock_out=E.ROCK['r_out'][key], rock_deg=math.degrees(E.rocker_phi(key, 1.0)))
    return dict(deg_per_u=360 / ESC_TEETH, max_deg=16 * 360 / ESC_TEETH, crank=out['back']['crank'], crank0=E.STUD['back'][1],
                pull_back=out['back']['avail'], pull_back_need=out['back']['need'], pull_bksp=out['bksp']['avail'],
                pull_bksp_need=out['bksp']['need'], rock=dict(input=out['back']['rock_in'], bksp=out['bksp']['rock_out'],
                back=out['back']['rock_out']), detail=out, b_catch=E.B_CATCH, b_drop=E.B_DROP, m_play=E.M_PLAY,
                bksp_deg=E.BKSP_DEG, m_ratchet_teeth=18,
                note='M едет с колесом на клине сцепления при спуске; держится храповой собачкой в секторе; '
                     'для «назад на литеру» клин снова сцепляет M с колесом, сектор поднят с собачки, и колесо уходит назад, '
                     'пока M не упрётся в свой ноль (ред. 0.17: клин и сектор включают тросы; тяга B выбирает 4 мм холостого хода)')


def all_links():
    return dict(selection=selection(), frames=frames(), sectors=sectors(), escape=escape_link(), hammer=hammer(),
                row_detent=row_detent(), ribbon=ribbon(), interlocks=interlocks(), strength=strength(), stops=stops(), back=back())


if __name__ == '__main__':
    res = all_links()
    json.dump(res, open(sys.argv[1], 'w'), indent=1, ensure_ascii=False)
    for k, v in res.items():
        print(k, json.dumps(v, ensure_ascii=False)[:600])
