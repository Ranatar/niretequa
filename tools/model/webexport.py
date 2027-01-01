"""Export the layout model for the browser viewer: meshes at rest with motion descriptors, key data, glyph paths.
Usage: python3 -I webexport.py OUT_JSON"""
import sys, os, json, math, base64
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from tpm_progress import Console

progress = Console("веб / модель")
import numpy as np
from fontTools.pens.svgPathPen import SVGPathPen
import params as P
import parts as PT
import data as D
import geo
import links as LK
import typeblocks as TB, heightblock as HB, heights as HT

progress.note("Построение деталей и их движений для веб-модели")
st = PT.State()
ps = PT.build(st)
# rev. 0.15: the holes of the parts that sit in others (build.py -> gen/model/bores.json): without them the page shows
# the two surfaces flickering through each other where they lie in one plane
import bores as BO, dataclasses
_bj = os.path.join(paths.MODEL, 'bores.json')
_MOTOR_JSON = os.path.join(paths.MODEL, 'motor.json')   # (`paths` below is the glyphs' outlines)
if os.path.exists(_bj):
    progress.note("Подготовка посадочных отверстий для отображения")
    _vm, _ = BO.apply(ps, json.load(open(_bj))['cuts'], 'view')
    ps = [dataclasses.replace(p, mesh=_vm[p.name]) if p.name in _vm else p for p in ps]
keys = {k['n']: k for k in PT.key_list()}
Q = 0.02    # mm per int16 step


def wtree_motion(n):
    """Descriptor of a part of the selection unit; the page recomputes the tree pose (bits, drive phase) itself."""
    for name, t in PT.TREE.items():
        if not n.startswith(name + ' ') and not n.startswith('lift '):
            continue
        if n.startswith('lift ') and name != 'lift':
            continue
        sel = t['sel']; tr = sel['tree']; amp = sel['amp']; sd = t['dir']
        y_amp = t['y_amp'] if t['y_amp'] is not None else PT.SLIDER_Y0
        yT = t['y_tree']
        rest = n[len(name) + 1:]
        if rest.startswith('bit slider'):
            return dict(t='wt', tr=name, w='bit', i=t['bits'].index(rest.split()[-1]))
        if rest.startswith('latch pin'):
            b = rest.split()[-1]
            return dict(t='wt', tr=name, w='pin', i=t['bits'].index(b), b=b)
        if rest.startswith('node slider'):
            return dict(t='wt', tr=name, w='node', i=int(rest.split()[-1]))
        ry = lambda v: round(v, 4)
        if rest.startswith('bit pin'):
            return dict(t='wt', tr=name, w='bit', i=int(rest.split()[-1]))
        if rest.startswith('lever clip'):
            k = int(rest.split()[-1])
            return dict(t='wt', tr=name, w='bit', i=0 if k == 1 else k)
        if rest.startswith('node pin'):
            return dict(t='wt', tr=name, w='node', i=int(rest.split()[-1]))
        if rest == 'input pin':
            return dict(t='wt', tr=name, w='node', i=len(t['bits']) - 1)
        if rest in ('amplifier pin', 'amplifier clip'):
            return dict(t='wt', tr=name, w='out')
        if rest.startswith('summing lever'):                 # rev. 0.26: a stiff lever turning on the pin p, its other pin at x1
            k = int(rest.split()[-1])
            if k == 1:
                return dict(t='wt', tr=name, w='rl', p=[ry(tr['b'][0]), yT], A=['y', 0], x1=ry(tr['b'][1]), B=['y', 1])
            return dict(t='wt', tr=name, w='rl', p=[ry(tr['b'][k]), yT], A=['y', k], x1=ry(tr['n'][k - 1]), B=['n', k - 1])
        if rest == 'amplifier':
            return dict(t='wt', tr=name, w='rl', p=[ry(amp['x_out']), y_amp], A=['yo'], x1=ry(amp['x_F']), B=['yF'])
        if rest in ('fulcrum slide', 'fulcrum pin'):
            return dict(t='wt', tr=name, w='fs')
        if rest == 'offset lever':                       # rev. 0.26
            g = PT.offset_geom(name)
            return dict(t='wt', tr=name, w='off', p=[round(g['xp'], 4), round(g['yp'], 4)], a=round(g['xb'] - g['xp'], 4))
        if rest == 'drive bail' or rest.startswith('bail rod'):
            return dict(t='wt', tr=name, w='bail')
        if rest == 'drive link':
            return dict(t='wt', tr=name, w='link')
        if rest == 'drive bellcrank':
            g = PT.drive_bc_geom(name)
            return dict(t='wt', tr=name, w='bc', p=[g['yp'], g['zp']], L=g['L'])
        if rest in ('output slider', 'output pin'):
            return dict(t='wt', tr=name, w='out')
        if rest == 'bellcrank':
            hb = PT.LIFT_BC_H
            return dict(t='wt', tr=name, w='obc', p=[P.AXIS_Y + hb, PT.SL_PIN_Z - hb], h=hb)
        if rest in ('push rod', 'push rod pin', 'push rod cross pin'):     # rev. 0.16e: the pins ride the rod (they stood still)
            return dict(t='wt', tr=name, w='push')
    return dict(t='unit', s='unit')


ESC_PARTS = {'escapement rod Y': 'rodY', 'escapement bellcrank': 'bc', 'escapement rod X': 'rodX', 'escapement stop': 'stop',
             'W latch rack': 'rodY'}     # rev. 0.10: the W wire's clamp and the latch strip ride rod Y (rev. 0.16d: one part)


ESC2 = {'escdog': 'dog', 'backB': 'B', 'backK': 'K', 'escM': 'M', 'rockbksp': 'rock', 'rockback': 'rock', 'pmu': 'fixed',
        'escG': 'guard'}     # rev. 0.17: U's finger guard


# rev. 0.16a: parts the model rebuilds in every state (their shape changes, not only their place); the page deforms
# their vertices by the same rule. The numbers come from the model itself: its meshes in two states.
def _axis_ends(m):
    """Ends of a straight cylinder (a spring drawn as one): mean of the vertices at the extremes of its main axis."""
    V, _ = geo.to_arrays(m)
    c = V.mean(0); u = np.linalg.svd(V - c)[2][0]
    t = (V - c) @ u
    return V[t < t.min() + 0.05].mean(0), V[t > t.max() - 0.05].mean(0)


def _deform_data():
    out = {}
    # the return run of the rotate tape: its last straight from the idler to the slider follows the slider
    out['rotate tape return'] = dict(t='yband', x=PT.SLIDER_X + 2 * PT.RET_IDLER_R - 0.01, y0=PT.RET_IDLER_Y,
                                     y1=PT.tape_y(st) - PT.TENS_DY)   # rev. 0.16e: TENS_DY (was 14)
    # the escapement tape: wound round the U drum to its anchor on the drum; the anchor turns with the drum
    import escape as E_
    cx, cy = E_.ESC
    def arc_ends(stt):
        m = [q for q in PT.build(stt) if q.name == 'escapement tape'][0].mesh
        V, _ = geo.to_arrays(m)
        r = np.hypot(V[:, 0] - cx, V[:, 1] - cy)
        A = np.degrees(np.arctan2(V[:, 1] - cy, V[:, 0] - cx))[np.abs(r - E_.R_DRUM - 0.05) < 0.08]
        return A
    a0, a4 = arc_ends(st), arc_ends(PT.State(frames={'W': 4.0}))
    # the end that moves is the anchor; unwrap round the fixed end
    lo0, hi0, lo4, hi4 = a0.min(), a0.max(), a4.min(), a4.max()
    if abs(lo4 - lo0) < abs(hi4 - hi0):
        fixed, anc0, anc4 = lo0, hi0, hi4
    else:
        fixed, anc0, anc4 = hi0, lo0, lo4
    out['escapement tape'] = dict(t='arc', c=[cx, cy], r=[E_.R_DRUM - 0.03, E_.R_DRUM + 0.13], f=float(fixed), a0=float(anc0),
                                  k=float((anc4 - anc0) / 4.0))
    # the row wedge's spring: from the wedge's tail (moves with the wedge) to the lug (fixed)
    w0 = [q for q in ps if q.name == 'row detent wedge spring'][0].mesh
    w1 = [q for q in PT.build(PT.State(detent=1.0)) if q.name == 'row detent wedge spring'][0].mesh
    e0, e1 = _axis_ends(w0), _axis_ends(w1)
    if np.linalg.norm(e0[0] - e1[0]) + np.linalg.norm(e0[1] - e1[1]) > np.linalg.norm(e0[0] - e1[1]) + np.linalg.norm(e0[1] - e1[0]):
        e1 = (e1[1], e1[0])
    out['row detent wedge spring'] = dict(t='unit', s='wspring', a0=[float(v) for v in e0[0]], b0=[float(v) for v in e0[1]],
                                          a1=[float(v) for v in e1[0]], b1=[float(v) for v in e1[1]])
    # rev. 0.20: the winding chain runs with its wheels: parts.chain_points with a running start (k, kw: see TRAIN)
    c_ = PT.CHAIN
    out['winding chain'] = dict(t='chain', a=[PT.BARREL['y'], PT.BARREL['z']], b=[PT.REAR['y'], PT.REAR['z']], R=c_['R'], z=c_['z'], n=c_['n'], x=c_['x'])
    return out


_DEFORM = _deform_data()


_BY = {q.name: q for q in ps}


# rev. 0.27: what the new shafts, the resets and the cycle's trip move: poses taken from the model itself, state by state, and
# interpolated on the page: k -- the parameter, x -- its samples, [part: 12 numbers of the 3x4 matrix per sample]
def _poses():
    import trip as TR_, shiftdrive as SD_
    arr = lambda q: geo.to_arrays(q.mesh)
    out = {}
    def follow(A, B, r0):
        from scipy.spatial import cKDTree
        tr_ = cKDTree(B); R_, t_ = (np.eye(3), np.zeros(3)) if r0 is None else r0[:2]
        for _ in range(60):
            d, j = tr_.query(A @ R_.T + t_); k = d <= max(0.02, 1.2 * float(np.median(d)))
            if k.sum() < 4:
                return None
            R_, t_ = geo._kabsch(A[k], B[j[k]])
        C = A @ R_.T + t_
        return (R_, t_, 0.0) if float(np.median(tr_.query(C)[0])) < 0.05 and np.abs(np.r_[C.min(0) - B.min(0), C.max(0) - B.max(0)]).max() < 0.15 else None
    def table(key, xs, states, movs, build):
        rec = {}; last = {}; P0 = {q.name: q for q in build(PT.State())}      # at rest, by the same builder (the legs, the cuts come after it)
        for x_, s_ in zip(xs, states):
            for q in build(s_):
                if q.mov not in movs:
                    continue
                (A, F), (B, G) = arr(P0[q.name]), arr(q)
                r = geo.rigid_pose(A, F, B, G) if A.shape != B.shape or np.abs(A - B).max() > 1e-6 else (np.eye(3), np.zeros(3), 0.0)
                if r is None:                              # cut anew at every place, its facets differ a little: from the pose before on
                    r = follow(A, B, last.get(q.name))
                if r is None:                              # a wire's end drawn anew at every place: it goes with its middle
                    a, b = (np.array(w.mesh.bounding_box()).reshape(2, 3).mean(0) for w in (P0[q.name], q))
                    r = (np.eye(3), b - a, 0.0)
                last[q.name] = r
                rec.setdefault(q.name, []).append([round(float(v), 5) for v in np.hstack((r[0], np.reshape(r[1], (3, 1)))).ravel()])
        out[key] = dict(x=[round(float(v), 4) for v in xs], m=rec)
    S = PT.State
    lin = lambda a, b, n: [a + (b - a) * i / n for i in range(n + 1)]
    sd = lambda s_: SD_.parts(s_, PT.Part, PT.COL)
    tr = lambda s_: TR_.parts(s_, PT.Part, PT.COL)
    x = lin(0, 1, 8); table('tier', x, [S(tier=v) for v in x], ('tshaft',), sd)
    table('idle', x, [S(pressed={-1: v, 44: v}) for v in x], ('ishaft',), sd)
    x = lin(0, 9.0, 45) + [16.0]
    table('R', x, [S(frames={'R': v}) for v in x], ('mlift', 'mpawl', 'mdog', 'hlift', 'hpawl'), PT.build)
    table('Rup', x, [S(frames={'R': v}, ret_key=True) for v in x], ('mlift', 'mpawl', 'mdog', 'hlift', 'hpawl'), PT.build)
    mv = ('trip', 'triplink', 'latch')
    x = [0.0, TR_.ROCK['s0']] + lin(TR_.ROCK['s0'], 16.0, 7)[1:]
    table('trip', x, [S(frames={'R': v}) for v in x], mv, tr)
    x = [0.01] + lin(1, 100, 99) + [360.0]
    table('cycD', x, [S(frames={'R': 16.0}, cycle=v if v < 360 else 100.0) for v in x], mv, tr)
    table('cycU', x, [S(cycle=v if v < 360 else 100.0) for v in x], mv, tr)
    return out


_POSES = _poses()
_POSE_OF = {n_: k_ for k_ in ('tier', 'idle', 'R', 'trip') for n_ in _POSES[k_]['m']}


# rev. 0.27: {key: how far its selector bars are raised (0..1) at the press 0, 1/16 .. 1}; {bar: the space and shift keys that raise it}
_LUG, _LUGB = {}, {}
for k_ in PT.key_list():
    r_ = [PT.bit_rises(PT.State(pressed={k_['n']: i_ / 16})) for i_ in range(17)]
    if k_['kind'] in ('char', 'space') or k_['id'] == 'shift':
        v_ = max(r_, key=lambda q: max(q.values(), default=0.0))
        if v_:
            b0_ = max(v_, key=v_.get); _LUG[k_['n']] = [round(q.get(b0_, 0.0) / PT.SEL_RISE, 4) for q in r_]
            if k_['kind'] != 'char':
                for b_ in v_:
                    _LUGB.setdefault(b_, []).append(k_['n'])


def motion(p):
    n, m = p.name, p.mov
    if n in _POSE_OF:                                # rev. 0.27
        return dict(t='pose', k=_POSE_OF[n], n=n)
    if n in PT.SPRING_ENDS:                          # rev. 0.16e: a spring between two parts that move apart
        a_, b_, p0, p1 = PT.SPRING_ENDS[n]
        if a_ in _BY and b_ in _BY:
            return dict(t='spr', a0=p0, b0=p1, ma=motion(_BY[a_]), mb=motion(_BY[b_]))
    if n == 'row detent wedge spring':               # rev. 0.16a: stretched between the wedge's tail and the lug
        return _DEFORM[n]
    # rev. 0.17: the escapement's switches -- the dog's two wire ends, the cams' followers
    if n in ('dog release wire end', 'dog cycle wire end'):
        return dict(t='esc2', s='dogwr' if 'release' in n else 'dogwc')
    if m == 'bell':                                  # rev. 0.17: the bell's lever and what rides it
        return dict(t='bell')
    if m == 'mlock':                                 # rev. 0.17: the right margin's key lock
        return dict(t='mlock', s='pin' if n == 'margin lock pin' else 'bc')
    if m == 'wlatch':                                # rev. 0.17: the W latch's pawl, held up at rest by the lock's wire
        return dict(t='wlatch', p=list(PT.WL['piv']), a=PT.WL['lift_deg'])
    if m == 'lssel':                                 # rev. 0.17a: the line spacing selector (built at 1 line)
        return dict(t='lssel')
    if m in ('mwedge', 'mlever', 'msleeve', 'mfork', 'msector', 'bsw'):     # rev. 0.17: M's switches
        return dict(t='esc2', s=m)
    if m.startswith('folesc'):
        import escsw as SW_
        return dict(t='escfol', k=m[3:], p=list(SW_.fol_pivot()))
    # rev. 0.9c: the rebuilt escapement and the service keys' rockers
    if m in ESC2:
        s_ = ESC2[m]
        if s_ == 'fixed':
            return dict(t='fixed')
        if s_ == 'M':
            return dict(t='esc2', s={'memory coupling wedge': 'wedge'}.get(n, 'M'))
        if s_ == 'B' and n == 'back pawl':
            return dict(t='esc2', s='pawl')
        if s_ == 'rock':
            key = m[4:]
            return dict(t='esc2', s='link' if n.endswith('link') else 'rock', k=key)
        return dict(t='esc2', s=s_)
    if 'tail pin' in n and m.startswith('key'):
        kn = int(m[3:]); k = keys[kn]
        return dict(t='lever', n=kn, L=P.LEVER_PIVOT_Y - k['y'])
    if n in ('escapement stop', 'escapement stop finger', 'escapement stop finger cap', 'escapement stop finger cap pin',
             'escapement stop finger pin', 'escapement stop finger spring'):
        return dict(t='esc2', s='U' if n in ('escapement stop', 'escapement stop finger spring') else 'Uf')
    if n == 'escapement tape':
        return dict(t='fixed')
    if n == 'detent link':
        return dict(t='unit', s='detlink')
    if n in ('ribbon link', 'ribbon link rivet'):
        return dict(t='ribbon', s='vib')
    if m == 'wtree':
        return wtree_motion(n)
    if m in ('stopbc', 'stopcar', 'stopfin', 'nsel', 'orodA', 'orodAf', 'orock', 'orodB', 'obc'):
        return dict(t='stops', s=m)
    if m == 'orodS':
        return dict(t='stops', s=m)
    # rev. 0.10: the reading from the shuttle
    if m.startswith('feel') and m != 'feelbar':
        return dict(t='feel', ch=m[4:])
    if m == 'feelbar':
        return dict(t='feelbar')
    if m.startswith('slide') and m[5:] in ('B', 'C'):
        return dict(t='rslide', b=m[5:])
    if m == 'readrocker':
        return dict(t='readrocker', p=list(PT.READ_PIV))
    # rev. 0.11: the idle cycle's locks (pins slide, levers turn; the hammer lock rides the U-frame)
    if m in ('readlock', 'hammerlock'):
        g = PT.READ_LOCK if m == 'readlock' else PT.HAM_LOCK
        s_ = 'read' if m == 'readlock' else 'hammer'
        if n.endswith('pin'):
            return dict(t='lockpin', s=s_, d=-g['travel'] if s_ == 'read' else -g['travel'])
        L = g['x_in'] + g['travel'] + g['L'] + 1.2
        if s_ == 'read':
            return dict(t='locklever', s=s_, a='z', p=[L, g['y'] + 1.0 - PT.LOCK_LEVER_R], ang=PT.lock_phi(g['travel']))
        return dict(t='locklever', s=s_, a='y', p=[L, g['z'] - 1.0 - PT.LOCK_LEVER_R], ang=-PT.lock_phi(g['travel']))
    # rev. 0.15: the H block (heightblock.py), the rocker on the feed roller (rev. 0.16: the bar pad is gone)
    if m == 'followH':
        return dict(t='hsect', p=[HB.Y_H, HB.Z_H])
    if m == 'hslideH':
        return dict(t='hslide', s='H')
    if m == 'cmcord':                                 # rev. 0.16f: the carriage motor's cord, from its pulley to the carriage
        return dict(t='cxs', x0=PT.CM_PULLEY[0], x1=P.CAR_X_START - P.CAR_HALF - 3.0)
    if n in ('escapement stop return tape', 'escapement stop return spring'):     # rev. 0.16f: stretched along X, 1 mm per unit of W
        import escape as E_
        return dict(t='xs', x0=0.0 if n.endswith('tape') else E_.RET_POST_X, x1=E_.RET_TAPE_X, d=1.0)
    if m in ('hcar', 'hfin', 'hdrv'):                # rev. 0.24a: hdrv -- the drive spring's cup, with the O wire
        return dict(t=m)
    if m == 'hcarS':
        y1 = HB.HCS['post'] + 1.1
        return dict(t='hcarS', y1=y1, L=y1 - HB.CAR_Y[1])
    if m == 'roller':
        return dict(t='roller', p=[P.ROLLER[0], P.ROLLER[1]], lf=1)
    if m == 'rocker':                               # rev. 0.16: the rocker and its detent leaf: the shift only, not the line feed
        return dict(t='roller', p=[P.ROLLER[0], P.ROLLER[1]], lf=0)
    if m == 'lsS':                                  # rev. 0.16b: the return spring behind the rack, against the guide's back wall
        y1 = PT.LS_RACK_Y[1] + HB.LS_STROKE + PT.LS_SPRING_SOLID
        return dict(t='lsS', y1=y1, L=y1 - PT.LS_RACK_Y[1])
    if m in ('lspin', 'lsrack', 'retlever'):        # rev. 0.16: the return lever, its rack, the pinion with the pawl (rev. 0.16b:
        # the lever turns about a vertical pin at a = (x - xc, y), the rack goes back along Y)
        return dict(t=m, p=[P.ROLLER[0], P.ROLLER[1]], a=[PT.RL_A[0], PT.RL_A[1]], d0=(PT.LS_X[0] + PT.LS_X[1]) / 2 - PT.RL_A[0])
    if n == 'paper':                                # the sheet's path (rev. 0.16a: fixed; hidden: the printed sheet replaces it)
        return dict(t='paper')
    if m == 'rockS':                                # the rocker's spring on the shift wire, between the arm and the cable end
        ry, rz = P.ROLLER[0], P.ROLLER[1]
        return dict(t='rockS', y0=ry + 2.0, y1=ry + 2.0 + HB.L_ROCK * math.sin(math.radians(25.0)) + 1.0, L=HB.L_ROCK)
    if m.startswith('kspring'):                     # rev. 0.14b: a key's return spring, compressed by its lever
        kn = int(m[7:]); k = keys[kn]
        z0 = PT.KRS_BAR_Z[1]
        return dict(t='kspring', n=kn, L=P.LEVER_PIVOT_Y - k['y'], z0=z0, L0=PT.krs_top(k, 0.0)[0] - z0,
                    dy=PT.KRS_Y - P.LEVER_PIVOT_Y, dz=P.LEVER_Z0 - (P.LEVER_Z0 + P.LEVER_Z1) / 2, zc=(P.LEVER_Z0 + P.LEVER_Z1) / 2)
    if m.startswith('spring'):
        return dict(t='fspring', b=m[6:], z0=PT.TIER_BOT_Z[1], L=PT.SLEEVE_Z[0] - PT.TIER_BOT_Z[1])
    if m.startswith('follow'):
        if n in ESC_PARTS:
            return dict(t='escl', s=ESC_PARTS[n])
        import fasteners as FA_                     # rev. 0.16d: a fastener rides the part on its head's side
        if FA_.HOST.get(n) in ESC_PARTS:
            return dict(t='escl', s=ESC_PARTS[FA_.HOST[n]])
        return dict(t='follow', b=m[6:])
    if n == 'escapement stop':
        return dict(t='escl', s='stop')
    if m == 'lock':
        return dict(t='lock')
    if m == 'tier':
        return dict(t='tier')
    if n == 'hammer sear':                                  # rev. 0.14: the sear's turn by whole degrees of the cycle
        return dict(t='sear', p=list(PT._polar(*PT.SEAR_PIV)))
    if m == 'cock':
        return dict(t='unit', s='cock_lever' if n == 'hammer cocking lever' else 'cock')
    if n.startswith('return rocker ') and n.split()[2] in PT.RET:   # rev. 0.14: balance beam and return push rod
        k = n.split()[2]
        return dict(t='retrocker', k=k, p=[PT.RET[k]['xp'], PT.RET[k]['zp']])
    if n.startswith('return rod '):
        return dict(t='retrod', k=n.split()[2])
    if n in ('row detent wedge', 'row detent roller', 'row detent roller axle'):     # rev. 0.9.3: the roller rides on the wedge
        return dict(t='unit', s='rowwedge')
    if n == 'rotate tape return':                           # rev. 0.14: the return run is drawn in place
        return dict(t='unit', s='unit')
    if n == 'rotate tape':                                  # rev. 0.9.3: the band stretches from the pulley to the clamp
        return dict(t='unit', s='tapeband')
    if n == 'detent link':
        return dict(t='unit', s='unit')
    if m.startswith('key'):
        kn = int(m[3:]); k = keys[kn]
        import fasteners as FA_
        if n.startswith('lever') or (n.startswith('screw') and str(FA_.HOST.get(n, '')).startswith(('plate', 'lever'))):      # (rev. 0.27: the plate's screw turns with the lever)
            return dict(t='lever', n=kn, L=P.LEVER_PIVOT_Y - k['y'])
        return dict(t='keyz', n=kn)
    if m == 'release':                              # rev. 0.11: the carriage release key
        import escape as E_
        g = PT.REL_KEY
        return dict(t='release', p=[g['y'], g['z']], ang=math.degrees(math.asin(E_.REL_LIFT / g['h'])))
    if n.startswith('margin stop'):                 # rev. 0.11: the margin stops ride the carriage, set by the page
        return dict(t='marg', s=n[-1])
    if m.startswith('selS'):                       # rev. 0.11: the pushers of the space levers
        return dict(t='pusherS', n=int(m[4:]))
    if m.startswith('sel'):
        return dict(t='pusher', c=int(m[3:]))
    if m.startswith('bit'):
        return dict(t='bit', b=m[3:])
    if m == 'ribbon':
        return dict(t='ribbon', s='vib' if n == 'ribbon vibrator' else 'strip')
    if m.startswith('bail'):
        if n.startswith('sector'):
            return dict(t='sector', b=m[4:])
        return dict(t='bail', b=m[4:])
    if p.group in ('uframe', 'shuttle', 'hammer') or m in ('uframe', 'detent', 'tape', 'lift', 'collar', 'hammer', 'shuttle', 'drum'):
        sub = {'shuttle': 'shuttle', 'drum': 'drum', 'tape': 'tape', 'lift': 'fork', 'collar': 'collar', 'detent': 'detent', 'hammer': 'hammer'}.get(m, 'unit')
        if n == 'hammer axle':
            sub = 'unit'
        return dict(t='unit', s=sub)
    if m == 'cycle':
        if n.startswith('cam rod'):
            kind = n.split()[-1]
            return dict(t='camrod', k=kind)
        return dict(t='cyc')
    if m == 'carriage':
        return dict(t='car')
    if m == 'esc':
        return dict(t='esc')
    if m == 'gov' or n == 'governor fan' or n == 'governor pinion' or n == 'governor arbor':   # rev. 0.14: with the brake's collars and weights
        return dict(t='gov')
    if n in TRAIN:
        return TRAIN[n]
    import fasteners as FA_
    if FA_.HOST.get(n) in TRAIN:                    # rev. 0.18g: the barrel's screws turn with it
        return TRAIN[FA_.HOST[n]]
    return dict(t='fixed')


# the motor train turns with the cycle shaft (k = turns per cycle-shaft turn, sign = sense);
# the winding side (arbor, winding gear, crank) turns only when the spring is wound
_ax = PT.train_axes()
_ZG = PT.ZG
_k2 = _ZG['bevpin'] / _ZG['bevel']                  # int2 shaft
_k1 = _k2 * _ZG['pin'] / _ZG['int1']                 # int1 shaft
_kb = _k1 * _ZG['pin'] / _ZG['barrel']               # barrel
_zlay = _ax['int2'][1]
# rev. 0.19: two springs in series: the arbors and the chain's wheels stand where the two torques are equal, between the
# front barrel (turned by the machine) and the rear one (turned by the crank): arbor = _w1 front + (1 - _w1) rear
_yw, _zw = PT.WINDG['y'], PT.WINDG['z']
_MS = json.load(open(_MOTOR_JSON))['spring']
_s1, _s2 = _MS['M_max'] / _MS['turns'], _MS['M_max2'] / _MS['turns2']
_w1 = _s1 / (_s1 + _s2)
_rear = (PT.REAR['y'], PT.REAR['z'])
TRAIN = {
    'bevel cycle 1:1': dict(t='rot', a='x', p=list(PT.CYC), k=-1.0),
    'bevel lay 1:1': dict(t='rot', a='y', p=[PT.X_LAY, _zlay], k=1.0),
    'lay shaft': dict(t='rot', a='y', p=[PT.X_LAY, _zlay], k=1.0),
    'bevel pinion 12': dict(t='rot', a='y', p=[PT.X_LAY, _zlay], k=1.0),
    'bevel gear 24': dict(t='rot', a='x', p=list(_ax['int2']), k=_k2),
    'int2 shaft': dict(t='rot', a='x', p=list(_ax['int2']), k=_k2),
    'int2 pinion': dict(t='rot', a='x', p=list(_ax['int2']), k=_k2),
    'int1 gear': dict(t='rot', a='x', p=list(_ax['int1']), k=-_k1),
    'int1 shaft': dict(t='rot', a='x', p=list(_ax['int1']), k=-_k1),
    'int1 pinion': dict(t='rot', a='x', p=list(_ax['int1']), k=-_k1),
    'barrel gear': dict(t='rot', a='x', p=list(_ax['barrel']), k=_kb),
    'spring barrel': dict(t='rot', a='x', p=list(_ax['barrel']), k=_kb),
    'barrel wall hook pin 1': dict(t='rot', a='x', p=list(_ax['barrel']), k=_kb),
    'barrel wall hook pin 2': dict(t='rot', a='x', p=list(_ax['barrel']), k=_kb),
    'spring barrel lid': dict(t='rot', a='x', p=list(_ax['barrel']), k=_kb),
    **{n: dict(t='rot', a='x', p=list(q), k=_kb * _w1, kw=1.0 - _w1)
       for q, ns in ((_ax['barrel'], ('barrel arbor', 'barrel arbor clip front', 'chain wheel front', 'chain wheel pin front', 'barrel arbor hub', 'barrel arbor hub pin 1', 'barrel arbor hub pin 2')),
                     (_rear, ('rear arbor', 'barrel arbor clip rear', 'chain wheel rear', 'chain wheel pin rear', 'rear arbor hub', 'rear arbor hub pin 1', 'rear arbor hub pin 2'))) for n in ns},
    **{n: dict(t='wind', a='x', p=list(_rear), k=1.0)
       for n in ('rear barrel', 'rear barrel lid', 'rear wall hook pin 1', 'rear wall hook pin 2', 'winding gear', 'winding ratchet', 'winding ratchet pin -1', 'winding ratchet pin +1')},
    **{n: dict(t='wind', a='x', p=[_yw, _zw], k=-PT.WINDG['ratio']) for n in ('winding pinion', 'winding crank', 'winding crank axle', 'winding crank clip')},
}


# geometry: quantised vertices (uint16 x 3, step Q from the part's own corner) and triangle indices, packed into one
# binary file; identical shapes (key caps, grub screws, bars...) are stored once and shared
# rev. 0.16e: the springs on the pages are drawn as helices (in the model, the STL and the checks they stay tubes: the
# space they take); a tube drawn plain could not be told from a rod. The coils are schematic: no more than 14, the
# pitch at least 2.2 wires (a close-wound spring would be a tube again), the wire as it is
import re as _re
_SPRING_SKIP = _re.compile(r'^(governor leaf spring|shift detent spring|memory holding pawl spring|mainspring|rear mainspring|carriage drive spring)')


def _bent(P, s):
    """rev. 0.26: a wire's middle line with every sharp corner (over 25 degrees) bent round over s mm of it on both sides"""
    P = [np.asarray(p, float) for p in P]
    P = [p for i, p in enumerate(P) if i == 0 or np.linalg.norm(p - P[i - 1]) > 1e-4]
    A = np.array(P); T = np.diff(A, axis=0); L = np.linalg.norm(T, axis=1); T = T / L[:, None]; at = np.r_[0, np.cumsum(L)]
    pt = lambda q: np.array([np.interp(q, at, A[:, k]) for k in range(3)])
    sharp = [i for i in range(1, len(A) - 1) if T[i - 1] @ T[i] < math.cos(math.radians(25))]
    lim = [0.0] + [at[i] for i in sharp] + [at[-1]]
    out = []; done = -1.0
    for j, i in enumerate(sharp):
        a = at[i] - min(s, 0.48 * (at[i] - lim[j]) if j else 0.9 * at[i]); b = at[i] + min(s, 0.48 * (lim[j + 2] - at[i]) if j < len(sharp) - 1 else 0.9 * (at[-1] - at[i]))
        out += [A[k] for k in range(len(A)) if done < at[k] < a - 1e-6]
        p, q = pt(a), pt(b)
        out += [(1 - u) ** 2 * p + 2 * u * (1 - u) * A[i] + u * u * q for u in np.linspace(0, 1, 7)]
        done = b + 1e-6
    return np.array(out + [A[k] for k in range(len(A)) if at[k] > done])


def _sprung(V, legs, axis, d):
    """rev. 0.26: a spring with legs or loops as one wire: leg, coil, leg (the loops were unions of short cylinders set on the coil's
    end at a right angle: their facets showed)"""
    h, P_ = _helix(V, [np.asarray(w[0], float) for w in legs], axis, line=True)
    ends = sorted(legs, key=lambda w: min(np.linalg.norm(np.asarray(w[0]) - P_[0]), 1e9))
    a, b = ends[0], ends[-1]
    path = _bent(list(np.asarray(a, float)[::-1]) + list(P_[1:-1]) + list(np.asarray(b, float)), 1.6 * d)
    return geo.to_arrays(geo.sweep_tube(path, d / 2, 8))


def _helix(V, legs=None, axis=None, line=False):
    """a helix mesh for a spring drawn as a tube (V: its vertices); None if V is not a tube. legs (rev. 0.19): the two
    points where a torsion spring's legs leave the coil: the wire begins at one and ends at the other. axis: along the coil,
    where it is known (an extension spring's hooks tell it)"""
    c = V.mean(0)
    best = None
    for u in np.linalg.svd(V - c, full_matrices=False)[2] if axis is None else [axis]:
        t = (V - c) @ u
        rad = np.linalg.norm((V - c) - np.outer(t, u), axis=1)
        r = rad.max()
        if r <= 0:
            continue
        # the axis: the vertices of a tube lie on its two end rings, at two places along it and on one outer radius
        sc = -len(np.unique(np.round(t, 2))) + (rad > r * 0.98 - 0.02).mean()
        if best is None or sc > best[0]:
            best = (sc, u, t, rad, r)
    sc, u, t, rad, r = best
    inner = rad[rad < r * 0.98]
    if (sc < -2.5 and axis is None) or t.max() - t.min() < 0.2:
        return None
    w = min(max(r - (inner.max() if len(inner) else r * 0.75), 0.15), r * 0.6)
    a, L = c + u * t.min(), t.max() - t.min()
    pitch = max(2.2 * w, L / 14.0)
    turns = max(1.5, L / pitch)
    per = 20 if line else 12
    nseg, nrad = int(np.ceil(turns * per)), 5
    e1 = np.cross(u, [1.0, 0, 0] if abs(u[0]) < 0.9 else [0, 1.0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    R0, rw = r - w / 2, w / 2
    ph0 = 0.0
    if legs is not None:
        q = sorted(legs, key=lambda p: (p - c) @ u)
        an = [np.arctan2((p - c) @ e2, (p - c) @ e1) for p in q]
        ph0 = an[0]; turns = max(1, round(turns - (an[1] - an[0]) / (2 * np.pi))) + (an[1] - an[0]) / (2 * np.pi)
        nseg = int(np.ceil(turns * per))
    s_ = np.linspace(0, 1, nseg + 1)
    ph = ph0 + 2 * np.pi * turns * s_
    # the wire runs from end to end (the first and last points on the ends' planes, rw inside)
    ax = rw + (L - 2 * rw) * s_
    if legs is not None:
        ax = (q[0] - a) @ u + ((q[1] - q[0]) @ u) * s_
    P_ = a + np.outer(ax, u) + R0 * (np.outer(np.cos(ph), e1) + np.outer(np.sin(ph), e2))
    Tn = np.gradient(P_, axis=0); Tn /= np.linalg.norm(Tn, axis=1)[:, None]
    N1 = np.cos(ph)[:, None] * e1 + np.sin(ph)[:, None] * e2            # radial
    N1 -= (N1 * Tn).sum(1)[:, None] * Tn; N1 /= np.linalg.norm(N1, axis=1)[:, None]
    N2 = np.cross(Tn, N1)
    ang = 2 * np.pi * np.arange(nrad) / nrad
    Vh = (P_[:, None, :] + rw * (np.cos(ang)[None, :, None] * N1[:, None, :] + np.sin(ang)[None, :, None] * N2[:, None, :])).reshape(-1, 3)
    Fh = []
    for i in range(nseg):
        for j in range(nrad):
            p00, p01 = i * nrad + j, i * nrad + (j + 1) % nrad
            p10, p11 = p00 + nrad, p01 + nrad
            Fh += [(p00, p10, p11), (p00, p11, p01)]
    k0, k1 = len(Vh), len(Vh) + 1                                       # end caps
    Vh = np.vstack([Vh, P_[0], P_[-1]])
    for j in range(nrad):
        Fh += [(k0, j, (j + 1) % nrad), (k1, nseg * nrad + (j + 1) % nrad, nseg * nrad + j)]
    h = Vh.astype(np.float32), np.asarray(Fh, np.int32)
    return (h, P_) if line else h


def _cable(name):
    """{t: 'cable', p: the route (flat), e: [[motion of the stop's part, the stop's point, 0/1 which end, fade mm, held mm]]} or None"""
    import sheaths as SH_
    r = SH_.load()[name]; spec = next(q for q in SH_.SPEC if q[0] == name); e = []
    for k_, (s_, rec_) in enumerate(((spec[1], r['a']), (spec[2], r['b']))):
        q_ = SH_._special(s_); ref = q_[1] if q_[0] == 'wire' else q_[3]
        if ref and ref in _BY and _BY[ref].mov != 'fixed':
            e.append([motion(_BY[ref]), [round(float(v), 3) for v in rec_['p']], k_, SH_.FADE, 25.0 if ref == 'shift cable end' else 0.0])
    if not e:
        return None
    P_ = np.asarray(r['pts'], float); keep = [0]
    for i in range(1, len(P_)):                                  # a point every 4 mm is enough for the weights
        if np.linalg.norm(P_[i] - P_[keep[-1]]) >= 4.0 or i == len(P_) - 1:
            keep.append(i)
    return dict(t='cable', p=[round(float(v), 1) for v in P_[keep].ravel()], e=e)


out_parts, geoms, blob, seen = [], [], bytearray(), {}
import case as CASE_
import springlegs as _SL
_LEGS = {n: e['legs'] for n, e in _SL.load().items()}
n_helix = 0
for p in progress.track("Экспорт геометрии", ps, describe=lambda p: p.name):
    V, F = geo.to_arrays(p.mesh)
    hel = None
    if p.kind == 'buy' and 'spring' in p.name and not _SPRING_SKIP.match(p.name) and (p.name not in _DEFORM or _DEFORM[p.name]['t'] == 'unit'):
        if getattr(p, 'legs', None):             # rev. 0.19: a torsion spring: the coil and its legs, one wire
            w_ = [dict(pts=q) for q in p.legpts] if getattr(p, 'legpts', None) else _LEGS[p.name]
            ax_ = (lambda h: (np.array(h['p1']) - h['p0']) / np.linalg.norm(np.array(h['p1']) - h['p0']) if h else None)(getattr(p, 'hook', None))
            d_ = p.hook['d'] if getattr(p, 'hook', None) else _SL.load()[p.name]['d']
            Vh_, Fh_ = _sprung(np.asarray(geo.to_arrays(p.coil)[0], float), [g['pts'] for g in w_], ax_, d_)
            hel = np.asarray(Vh_, np.float32), np.asarray(Fh_, np.int32)
        else:
            hel = _helix(np.asarray(V, float))
        n_helix += hel is not None
    if p.name == 'case device relief':           # rev. 0.14: the page takes the relief's lighter copy (20k triangles)
        bb = p.mesh.bounding_box()
        V, F = CASE_.device_relief(((bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2), bb[2], web=True)
    if len(F) == 0:
        continue

    def put(V, F):
        o = V.min(0)
        q = np.round((V - o) / Q).astype(np.int32)
        assert q.max() < 65535
        pos = q.astype(np.uint16).tobytes()
        idx = F.astype(np.uint16 if len(V) < 65536 else np.uint32)
        key = pos + idx.tobytes()
        if key not in seen:
            while len(blob) % 4:
                blob.append(0)
            seen[key] = len(geoms)
            geoms.append([len(blob), len(V), int(F.size), bool(idx.dtype == np.uint32)])
            blob.extend(pos)
            while len(blob) % 4:
                blob.append(0)
            blob.extend(idx.tobytes())
        return o, seen[key]
    o, g_ = put(V, F)
    rec = dict(n=p.name, g=p.group, c=[int(v) for v in p.color], k=p.kind, mt=p.mat, m=motion(p),
               o=[round(float(v), 3) for v in o], geo=g_)
    if hel is not None:          # rev. 0.16e: drawn as a helix (hg, ho); geo stays the tube (the order of assembly sweeps it)
        ho, rec['hg'] = put(*hel)
        rec['ho'] = [round(float(v), 3) for v in ho]
    if p.name in _DEFORM and _DEFORM[p.name]['t'] != 'unit':
        rec['d'] = _DEFORM[p.name]
        if rec['d']['t'] == 'chain':
            rec['d'].update({q: TRAIN['barrel arbor'][q] for q in ('k', 'kw')})
    if p.group == 'sheath':                      # rev. 0.25: a cable to a moving part bends as sheaths._moved has it
        d_ = _cable(p.name.split(' in ')[-1] if p.name.startswith('wire cord in ') else p.name.removeprefix('sheath '))
        if d_:
            rec['d'] = d_
    out_parts.append(rec)
progress.note(f"Запись геометрии · форм {len(geoms)}, {len(blob) / 1e6:.1f} МБ · подготовка раскладки и контуров")
open(os.path.splitext(sys.argv[1])[0] + '.bin', 'wb').write(bytes(blob))

# glyph outlines (font units, y up)
gs = D.GLYPHSET
names = set()
for it in D.ITEMS.values():
    names.add(it['glyph'])
    if it.get('mark'):
        names.add(it['mark'])
from fontTools.pens.boundsPen import BoundsPen
paths, bbox, cps = {}, {}, {}
for nm in sorted(names):
    pen = SVGPathPen(gs)
    gs[nm].draw(pen)
    paths[nm] = pen.getCommands()
    bp = BoundsPen(gs)
    gs[nm].draw(bp)
    bbox[nm] = [round(v) for v in (bp.bounds or (0, 0, 0, 0))]


def item_json(k):
    if k is None:
        return None
    it = D.ITEMS[k]
    d = dict(kind=it['kind'], label=it.get('label', ''), glyph=it['glyph'], ax=it['ax'], w=it.get('w', 0))
    if it['kind'] in D.ADV:
        d.update(a=it['a'], b=it['b'], c=it['c'], h=it.get('h', 0))
        if it['kind'] == 'C':
            d.update(mark=it['mark'], max=D.MARK_AX[it['mark']])
    else:
        d.update(below=bool(it.get('below')), dy=round(TB.mark_dy(k), 3), bar=TB.is_bar(k))
    return d


def _rings(g):
    # rev. 0.14: the debossed legend of a cap as polygons (model x, y, mm): the page paints exactly these
    if g is None or g.is_empty:
        return []
    g = g.simplify(0.02)
    polys = list(g.geoms) if hasattr(g, 'geoms') else [g]
    out = []
    for q in polys:
        if q.geom_type != 'Polygon' or q.is_empty:
            continue
        out.append([[[round(x, 2), round(y, 2)] for x, y in r.coords] for r in [q.exterior, *q.interiors]])
    return out


import relief as RL_
kj = []
for k in PT.key_list():
    e = dict(n=k['n'], id=k['id'], kind=k['kind'], r=k['r'], c=k['c'], label=k['label'])
    if k['kind'] == 'char':
        lo, up = D.ROWS[k['r']][k['c']]
        e.update(lo=item_json(lo), up=item_json(up))
    e['leg'] = {kk: _rings(g) for kk, g in RL_.key_legend_parts(k, k['top']).items()}
    kj.append(e)

C = dict(U=P.U, EM=P.EM, AXIS_Y=P.AXIS_Y, STEP_DEG=P.STEP_DEG, NPOS=P.NPOS, NROWS=P.NROWS, RH=P.RH, HOME_ROW=P.HOME_ROW, REST_ROW=P.REST_ROW, ROW_CODE=[P.ROW_CODE[r] for r in range(4)], RIB_DROP=P.RIBBON_DROP, VIB_X=PT.VIB_X,
         TAPE=P.TAPE_PER_POS, TAPEBAND=[P.AXIS_Y, PT.SLIDER_Y0 - 8.0], PIVOT=[P.LEVER_PIVOT_Y, (P.LEVER_Z0 + P.LEVER_Z1) / 2], KEY_TRAVEL=P.KEY_TRAVEL,
         TAIL=P.LEVER_TAIL_Y, SECT=list(PT.SECT_SHAFT), FORK=[PT.LK.FORK['x_piv'], PT.FORK_Z + 2, PT.LK.FORK['R']], HAMMER=list(P.HAMMER_PIVOT),
         CYC=list(PT.CYC), CAM_LIFT=PT.CAM_LIFT, CYCLE=P.CYCLE, ESC=list(PT.ESC), CAR0=P.CAR_X_START, ZP=P.ZP,
         TIER=P.TIER_SHIFT, TP=P.TP, K=P.K_STEP, WOFF=P.W_OFFSET, LIFT_MIN=PT.LIFT_MIN, PAPER=[-108.0, 108.0],
         ROLLER=list(P.ROLLER), LINE=P.LINE_LEN, CAREND=P.CAR_X_END, RACKP=PT.RACK_PITCH, BITS=list(PT.BIT_Y.keys()), MARKREF=P.MARK_REF_U,
         GOV=(PT.ZG['gov'] / PT.ZG['govpin']), YD=PT.CYC[0] + (PT.ZG['gov'] + PT.ZG['govpin']) / 2,
         # rev. 0.9.2: what each block carries in each row: the page prints what is under the hammer, not the key's item
         LAYOUT=[[item_json(k) for k in row] for row in D.shuttle_layout()])
TB.heights()
# rev. 0.15: the height of the tehta -- sector H, the carrier, the finger, the rocker, the sheet (mirror of heightblock.py)
C.update(HB=dict(KBAR=D.K_BAR, S0=HB.S0, DS=HB.DS, NGATE=HB.N_GATE, OARM2=HB.O_ARM2, HU=HT.HU, HMAX=HT.H_MAX, ROLL_R=P.ROLLER[2]),
         LS=dict(R=HB.LS_R, ENG=HB.LS_ENG, FEED=HB.LS_FEED, STROKE=HB.LS_STROKE, LF_DEG=HB.LF_DEG,
                 STROKES={f'{n:g}': HB.ls_stroke_n(n) for n in HB.LS_LINES}))      # rev. 0.17a: the spacing selector's strokes
def _esc2():
    """rev. 0.9c: numbers the page needs to move the escapement (machine frame; the design frame is mirrored)."""
    import escape as E, numpy as np
    pv = E.P2(25.0, 13.0)
    rock = {}
    for key, n in (('bksp', 46), ('back', 47)):
        fs = [i / 20 for i in range(21)]
        rock[key] = dict(xa=E.ROCK['xa'][key], z=E.ROCK['z'], deg=[E.rocker_rot_deg(key, E.rocker_phi(key, f)) for f in fs],
                         A=[[round(v, 3) for v in E.rocker_ball(key, E.rocker_phi(key, f))] for f in fs],
                         stud=list(E.STUD[key]), sz=E.STUD_Z[key])
    lifts = [E.dog_lift(E.PITCH * i / 24) for i in range(24)]
    return dict(c=list(E.ESC), pitch=E.PITCH, bksp=E.BKSP_DEG, catch=E.B_CATCH, drop=E.B_DROP, play=E.M_PLAY,
                lift=-E.pawl_lift_angle(), pv=[-pv[0], pv[1]], rock=rock, dog=lifts, uw=[-math.cos(math.radians(-6.0)) * 0 + math.cos(math.radians(-6.0)), math.sin(math.radians(-6.0))],
                wedge=4.6)


def _msw():
    import escape as E, escsw as SW, numpy as np
    a = math.radians(E.TH_M + SW.MLEV['a']); r = SW.MLEV['piv'][0]
    p_ = [-(E.ESC[0] + r * math.cos(a)), E.ESC[1] + r * math.sin(a), SW.MLEV['piv'][1]]
    u_ = [math.sin(a), math.cos(a), 0.0]
    ts = [i / 20 for i in range(21)]
    return dict(p=[round(v, 4) for v in p_], u=[round(v, 6) for v in u_], lt=[round(SW.lever_turn_t(t), 4) for t in ts],
                wdz=[round(SW.wedge_dz_t(t), 4) for t in ts], lift=SW.SLEEVE['lift'], gap=SW.SLEEVE['gap'], sec=SW.SECTOR['lift'],
                fsw=SW.F_SW, bsw=dict(xa=SW.BSW['xa'], za=SW.BSW['za'], th=SW.BSW_TH),
                bb=[round(E.back_beta(f), 3) for f in ts])


# rev. 0.16a: the blow -- the hammer carries the sheet, the sheet the ribbon onto the type (parts.pressed)
C.update(PRESS=dict(pb=PT.PAPER_BACK, pt=PT.PAPER_T, rb=P.RIBBON_Y + PT.RIBBON_T / 2, rt=PT.RIBBON_T))
# rev. 0.8 links: whiffletrees, followers, escapement link, hammer cocking, row wedge, lock comb
_E = LK.escape_link()
_ys, _zs = PT.SECT_SHAFT
_yroll = _ys - LK.FOLLOW_R * math.sin(math.radians(LK.THETA0))
import escsw as _SW
import escape as _E_
E_REL_LIFT = _E_.REL_LIFT
C.update(
    TREES={nm: dict(bits=t['bits'], b=t['sel']['tree']['b'], n=t['sel']['tree']['n'], G=t['sel']['amp']['G'],
                    delta=t['sel']['amp']['delta'], dir=t['dir']) for nm, t in PT.TREE.items()},
    S=PT.S_STROKE, SLIDER_Y0=PT.SLIDER_Y0,
    FOLLOW=dict(r=LK.FOLLOW_R, H0=LK.H0, TH0=LK.THETA0, AX=list(PT.SECT_SHAFT), O=dict(r=LK.O_FOL['r'], H0=LK.O_FOL['h0'], TH0=LK.O_THETA0),
                R=dict(r=LK.R_FOL['r'], H0=LK.R_FOL['h0'], TH0=LK.R_THETA0)),      # rev. 0.27: O's longer arm
    POSE=_POSES, LOCKT=[round(PT.cam_lift('lock', float(a)), 5) for a in range(361)],
    ESCL=dict(px=PT.ESC_ROD_X + 19.1, py=116.05 - _E['r_a'] - 19.1, ra=19.1, wheel=list(PT.ESC)),
    ESC2=_esc2(),
    # rev. 0.17: the switches' followers by whole degrees of the cycle (escsw.py), the guard's travel
    ESCF={k: [round(_SW.follower_angle(k, float(a)) - _SW.follower_angle(k, 0.0), 3) for a in range(361)] for k in ('escG', 'escD', 'escR')},
    ESCSW=dict(guard=_SW.GUARD['travel'], dog=E_REL_LIFT),
    # rev. 0.17: M's switches -- the wedge's lever (its axle in the machine frame at M's zero), the wedge's lift and the
    # lever's turn by the sleeve's lift (0..1), the fork's, the sleeve's and the sector's travels; the back key's switch
    # rocker and B's turn by the key's travel (the link's lost motion)
    MSW=_msw(),
    # rev. 0.17: the bell and the right margin's lock follow the right stop (its left end at the default margins: x0)
    BELLV=dict(A=list(PT.BELL['A']), H=list(PT.BELL['H']), tip=PT.BELL['tip_y'], dog=list(PT.BELL['dog']), dogy=list(PT.BELL['dog_y']),
               x0=P.CAR_X_START + PT.margin_rel(PT.State(), 'R'), ab=PT.MARGIN_AB[1], out=PT.MLOCK['out'], piv=list(PT.MLOCK['piv']),
               y=PT.MLOCK['y'], turn=[round(PT._bell_turn(round(-1.0 + 0.05 * i, 4)), 3) for i in range(321)]),
    RAMP=PT.RAMP, DET_RISE=PT.DET_RISE,
    READ=dict(C0=P.READ_C0, K=P.READ_K, TRAVEL=P.READ_TRAVEL, RAMP=list(P.READ_RAMP), CAM=PT.READ_CAM_LIFT,
              CH=list(P.READ_CH), ROCK=[round(PT.read_rocker_angle(PT.State(cycle=float(a))), 3) for a in range(361)]),
    COCK=dict(rc=LK.hammer_geom()['r_cock'], lift=PT.CAM_LIFT['hammer']),
    # rev. 0.14: hammer, cocking lever and sear by whole degrees (the lever's lip governs the hammer's return)
    HAM=dict(COCK=[round(PT.cam_lift('cock', float(a)), 5) for a in range(361)],
             STRIKE=[round(PT.cam_lift('strike', float(a)), 5) for a in range(361)],
             SEAR=[round(math.degrees(PT.sear_beta(PT.cam_lift('cock', float(a)), PT.cam_lift('strike', float(a)))), 3) for a in range(361)]),
    RET={k: dict(ANG=[round(-(1 if PT.CAM_X[k] > PT.RET[k]['xp'] else -1) * math.degrees(PT.ret_psi(k, float(a)) - PT.ret_psi(k, 0.0)), 4)
                      for a in range(361)],
                 DZ=[round(PT.ret_pin_z(k, float(a)) - PT.ret_pin_z(k, 0.0), 4) for a in range(361)]) for k in PT.RET},
    ROWDET=dict(dir=PT.ROWDET_DIR, stroke=5.0), LOCK_SHIFT=PT.LOCK_SHIFT, SEL_RISE=PT.SEL_RISE, LUG=_LUG, LUGB=_LUGB,
    STOPS=dict(SBC=list(PT.SBC), BC_R=LK.BC_R, NSEL=list(PT.NSEL), N_IN=LK.N_IN, N_OUT=LK.N_OUT, N_SHIFT=LK.N_SHIFT, OBC=list(PT.OBC),
               O_BC_R=LK.O_BC_R, OROCK=list(PT.OROCK), ROCKER=list(LK.ROCKER), O_ARM=LK.O_ARM, O_CLAMP=LK.O_CLAMP,
               OA=dict(PR=[PT.SECT_SHAFT[0], PT.SECT_SHAFT[1] - LK.O_ARM], PF=[PT.OROCK[0], PT.OROCK[1] - LK.ROCKER[0]],
                       Y0=PT.OA_SPR[0], L=PT.OA_SPR[1] - PT.OA_SPR[0])))
# demo phrases as key strokes (key n, tier)
where = {}
for r, rw in enumerate(D.ROWS):
    for c, pair in enumerate(rw):
        for tier, it in enumerate(pair):
            if it is not None and it not in where:
                n, _ = D.key_slot(r, c)
                where[it] = (n, tier)
C['WHERE'] = {str(k): list(v) for k, v in where.items()}      # rev. 0.9c: sign -> (key, register) for the transcriber
G = D.G
demo = {}
for name, words in (('Elen síla lúmenn\u2019 omentielvo', G['QUENYA']), ('pedo mellon a minno', G['SINDARIN'])):
    seq = []
    for wi, wd in enumerate(words):
        if wi:
            seq.append([44, 0])
        for it in wd:
            if it in where:
                seq.append(list(where[it]))
    demo[name] = seq
MJ = json.load(open(_MOTOR_JSON))
# rev. 0.15: the usable reserve (motor.py: the turns until the spring's torque falls to the end-of-wind torque
# TAU_END, since rev. 0.14), not the whole energy of the spring
C.update(MOTOR=dict(chars=round(MJ.get('chars_usable', min(MJ['chars_energy'], MJ['chars_turns']))), crank=MJ['crank_turns'], ratio=MJ['ratio'],
                    E_char=MJ['E_char'], U_use=MJ['spring']['U_use'], turns=MJ['turns_usable'], t_avg=MJ['pick']['avg']))
res = dict(Q=Q, C=C, demo=demo, geoms=geoms, parts=out_parts, keys=kj, paths=paths, bbox=bbox, legends=D.LEGENDS)
json.dump(res, open(sys.argv[1], 'w'), ensure_ascii=False, separators=(',', ':'))
print(len(out_parts), 'parts,', len(geoms), 'shapes,', len(blob) / 1e6, 'MB of geometry;', n_helix, 'springs as helices')
