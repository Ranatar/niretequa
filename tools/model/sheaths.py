"""rev. 0.17a: the Bowden housings as parts. Until 0.17a only their ends were in the model and the document said the
housings were "laid along the frame on paper". Their routes are found by tools/model/sheathroute.py in the space the
machine leaves free over all its motions (sheathocc.py), with a bend radius of R_BEND or more, and kept in
data/sheaths.json; here each is drawn as a tube from its stop to its stop. An end on a moving part (the carriage, the
U-frame, the reading head) moves the route with it: the end's displacement fades out along the first FADE mm of the
housing (the housing is flexible; its stops alone fix the wire's length).

Housing: PTFE-lined steel spiral, OD 2.5 mm; inner: Dyneema SK78 cord 0.5 mm (as in the reading head: it takes the
bent tubes at the stops, R 2.5..4, and the pulleys of 3 mm; at the loads here, up to a few newtons, it stretches by
microns and does not creep). Where a stop leaves no room for a straight lead (a wall, a link, a cheek right behind it),
the housing begins with a bent steel tube in the stop (a "noodle", as on a V-brake): the route picks it."""
import json, os
import math
import numpy as np
import paths
from geo import cyl

R_OUT = 1.25
R_BORE = 0.6           # rev. 0.25: of the PTFE lining; the housings were drawn solid and the cords only where they are bare
R_CORD = 0.25
KINK = 0.9             # rev. 0.27: two pieces of a way one after another turn by less than acos of this (25°), or it is a corner no housing has
R_BEND = 12.0
FADE = 120.0
FILE = os.path.join(paths.ROOT, 'data', 'sheaths.json')

# an end: ('wire', stop part, wire part) -- the exit is where the wire's line leaves the stop on the far side from the
# wire part; or ('pt', point, direction, part it rides on or None)
SPEC = [
    ('G', ('wire', 'G sheath stop', 'G wire end'), ('wire', 'G cam sheath stop', 'G wire anchor'), 'G: кулачок escG → щиток пальца U'),
    ('A', ('wire', 'A sheath stop', 'A wire end'), ('wire', 'A cam sheath stop', 'A wire anchor'), 'A: кулачок escG → вилка клина M'),
    ('escR', ('wire', 'R sheath stop', 'R wire end'), ('wire', 'R cam sheath stop', 'R wire anchor'), 'R: кулачок escR → сектор памяти спуска'),
    ('Ab', ('wire', 'Ab sheath stop', 'Ab wire end'), ('wire', 'Ab key sheath stop', 'Ab wire anchor'), 'Ab: клавиша «назад» → вилка клина'),
    ('Rb', ('wire', 'Rb sheath stop', 'Rb wire end'), ('wire', 'Rb key sheath stop', 'Rb wire anchor'), 'Rb: клавиша «назад» → сектор'),
    ('D', ('wire', 'dog release sheath stop', 'dog cycle wire end'), ('wire', 'D cam sheath stop', 'D wire anchor'), 'D: кулачок escD → собачка спуска'),
    ('release', ('wire', 'dog release sheath stop', 'dog release wire end'),
     ('pt', (-215.0, -396.4, 50.0), (0.0, -1.0, 0.0), None), 'освобождение каретки: клавиша → собачка спуска'),
    ('W latch', ('wire', 'W latch sheath stop', 'W latch wire end'), ('wire', 'W latch cam sheath stop', 'W latch wire anchor'),
     'задвижка тяги Y: запорная тяга → собачка'),
    ('margin lock', ('wire', 'margin lock sheath stop', 'margin lock wire end'), ('wire', 'margin lock cam sheath stop', 'margin lock wire anchor'),
     'запор на правом поле: запорная тяга → защёлка'),
    ('O', ('pt', (-126.0, -319.1, 62.0), (0.0, 1.0, 0.0), None), ('pt', (-185.5, -308.0, 117.0), (0.0, -1.0, 0.0), None),
     'O: повторитель рамки O → каретка сдвига'),
    ('shift', ('pt', (-185.5, -259.0, 117.0), (0.0, 1.0, 0.0), None), ('pt', (-24.5, 30.18, 302.54), (0.0, 1.0, 0.0), 'shift cable end'),
     'сдвиг: каретка сдвига → качалка на валике'),
    ('N', ('pt', (168.5, -299.0, 106.5), (1.0, 0.0, 0.0), None), 'NEND', 'N: рычаг N → палец сдвига'),
    ('reset', ('wire', 'reset sheath stop', 'wire cord reset'), 'RESETEND', 'сброс: подъёмник собачек B, C → собачка H'),
    ('read lock', ('wire', 'read lock sheath stop', 'read lock wire end'), ('wire', 'read lock key sheath stop', 'read lock wire anchor'),
     'запор чтения: вал пробелов → рычажок запора'),                                    # rev. 0.27
    ('hammer lock', ('wire', 'hammer lock sheath stop', 'hammer lock wire end'), ('wire', 'hammer lock key sheath stop', 'hammer lock wire anchor'),
     'запор удара: вал пробелов → рычажок запора'),
    ('read W', 'READ:W', ('pt', (-174.0, -358.2, 58.0), (0.0, -1.0, 0.0), None), 'W: щуп W → тяга Y'),
    ('read B', 'READ:B', 'SLIDE:B', 'B: щуп B → ползунок B'),
    ('read C', 'READ:C', 'SLIDE:C', 'C: щуп C → ползунок C'),
    ('read H', 'READ:H', 'HEND', 'H: щуп H → ползунок H'),
    ('read R', 'READ:R', ('pt', (65.0, -44.0, 3.5), (0.0, -1.0, 0.0), None), 'R: коромысло кулачка чтения → тяга отвода'),
]


# the parts a housing may touch besides its stops (the stops' hosts, a bore it passes through)
HOSTS = {
    'release': ['carriage release bracket'],
    'O': ['O wire clip', 'H cable end O'],
    'shift': ['H cable end S', 'shift cable end', 'shift cable bracket'],
    'N': ['N wire housing block', 'H cable end N', 'H bracket', 'H carrier'],      # (it goes through the bracket's slot)
    'reset': ['sector bracket', 'reset wire noodle', 'H bracket'],                 # (the noodle's guide)
    'read W': ['W wire bracket'], 'read B': ['read slide sheath stop B'], 'read C': ['read slide sheath stop C'],
    'read H': ['H slide sheath stop'], 'read R': [],
    'D': ['case bay'], 'W latch': ['W latch wire post'], 'margin lock': ['margin lock wire post', 'margin lock block'],
}


# the way a housing's bent tube turns at its stop, where it matters (two housings from one stop)
PREFER = {'O': ((0.0, 0.0, -1.0), None),                                    # rev. 0.27: down, under the key comb
          'D': ((0.0, 0.0, 1.0), None), 'release': ((0.0, 0.0, -1.0), None), 
          'Ab': (None, (0.0, 0.0, -1.0))}


def prefer(name):
    a, b = PREFER.get(name, (None, None))
    import numpy as np
    return tuple(None if v is None else np.asarray(v, float) for v in (a, b))


def hosts(name):
    out = list(HOSTS.get(name, []))
    for n_, a, b, note in SPEC:
        if n_ != name:
            continue
        for e in (a, b):
            e = _special(e)
            if e[0] == 'wire':
                out += [e[1], e[2]]
            elif e[3]:
                out.append(e[3])
            if isinstance(e, tuple) and e[0] == 'pt' and str(e[3]).startswith('read sheath stop'):
                out.append('reading stem and arm')
    return out


def all_hosts():
    return {n_: hosts(n_) for n_, a, b, note in SPEC}


def _special(tag):
    """the ends defined by other modules"""
    if not isinstance(tag, str):
        return tag
    if tag.startswith("READ:"):
        import readcords as RC
        ch = tag[5:]
        y = RC.LANE_Y[RC.LANE[ch][0]]
        return ('pt', (RC.X_D[ch], y, RC.STOP['z0']), (0.0, 0.0, -1.0), f'read sheath stop {ch}')
    if tag.startswith('SLIDE:'):
        import reader as R
        return ('pt',) + R.slide_sheath_end(tag[6:]) + (None,)
    if tag == 'NEND':
        import heightblock as HB
        return ('pt',) + HB.n_sheath_end() + ('H carrier',)
    if tag == 'HEND':
        import heightblock as HB
        return ('pt',) + HB.h_sheath_end() + (None,)
    if tag == 'RESETEND':
        import heightblock as HB
        return ('pt',) + HB.reset_sheath_end() + (None,)
    return tag


def _verts(m):
    return np.asarray(m.to_mesh().vert_properties)[:, :3]


def end_of(e, by):
    """-> (point, direction, ref part's centre or None)"""
    e = _special(e)
    if e[0] == 'wire':
        S, W = _verts(by[e[1]].mesh), _verts(by[e[2]].mesh)
        cw = W.mean(0)
        u, s, vt = np.linalg.svd(W - cw, full_matrices=False)
        d = vt[0]
        if (S.mean(0) - cw) @ d < 0:
            d = -d
        t = ((S - cw) @ d).max()
        return cw + d * t, d, None
    p, d, ref = np.asarray(e[1], float), np.asarray(e[2], float), e[3]
    c = _verts(by[ref].mesh).mean(0) if ref and ref in by else None
    return p, d / np.linalg.norm(d), c


def load():
    try:
        with open(FILE) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def tube(pts, r=R_OUT):
    import geo
    return geo.sweep_tube(pts, r, 10, bore=R_BORE)          # rev. 0.18f: one mesh, was a union of short cylinders


# rev. 0.25: what of each cable lies outside its housing, end a's side first: the cord goes on into these
BARE = {
    'G': (['G wire end'], ['G wire anchor']), 'A': (['A wire end'], ['A wire anchor']), 'escR': (['R wire end'], ['R wire anchor']),
    'Ab': (['Ab wire end'], ['Ab wire anchor']), 'Rb': (['Rb wire end'], ['Rb wire anchor']), 'D': (['dog cycle wire end'], ['D wire anchor']),
    'release': (['dog release wire end'], ['wire cord release']), 'W latch': (['W latch wire end'], ['W latch wire anchor']),
    'margin lock': (['margin lock wire end'], ['margin lock wire anchor']), 'O': (['wire cord O follower'], ['wire cord O block']),
    'shift': (['wire cord S block'], ['wire cord S rocker']), 'N': (['wire cord N lever'], ['wire cord N block']),
    'reset': (['wire cord reset'], ['wire cord H reset', 'reset wire noodle']), 
    'read lock': (['read lock wire end'], ['read lock wire anchor']), 'hammer lock': (['hammer lock wire end'], ['hammer lock wire anchor']),
    'read W': (['read cord W', 'read cord W tail'], ['wire cord W']),
    'read B': (['read cord B', 'read cord B tail'], ['read slide cord B', 'read slide cord B tail']),
    'read C': (['read cord C', 'read cord C tail'], ['read slide cord C', 'read slide cord C tail']),
    'read H': (['read cord H', 'read cord H tail'], ['H slide cord', 'H slide cord tail']),
    'read R': (['read cord R', 'read cord R tail'], ['wire cord R']),
}
KNOTS = 40.0             # mm of cord over for the two ends' knots or ferrules
_EXT = {}                # {cable: how far the cord goes on straight past the housing's ends, to the bare parts}


def _reach(p, d, parts_, most=14.0):
    """how far from the housing's end p, along d, the cable's bare part begins (0: it begins there or is not on that line)"""
    best = 0.0
    B = [np.array(q.mesh.bounding_box()).reshape(2, 3) for q in parts_]
    for t in np.arange(0.0, most, 0.25):
        q = p + d * t
        if any(((q > b[0] - 0.3) & (q < b[1] + 0.3)).all() for b in B):
            return float(t)
    return best


def _cord(name, pts, out, rest, note, Part):
    """the cord inside the housing, from bare part to bare part: a part of its own, 'wire cord in ...'"""
    P_ = np.asarray(pts, float); by = {p.name: p for p in out}
    u = lambda v: v / np.linalg.norm(v)
    da, db = u(P_[0] - P_[1]), u(P_[-1] - P_[-2])
    bare = [[by[n] for n in side if n in by] for side in BARE[name]]
    if name not in _EXT:
        _EXT[name] = (_reach(P_[0], da, bare[0]), _reach(P_[-1], db, bare[1]))
    ea, eb = _EXT[name]
    Q = np.vstack(([P_[:1] + da * ea] if ea else []) + [P_] + ([P_[-1:] + db * eb] if eb else []))
    import geo
    q = Part(f'wire cord in {name}', 'sheath', 'buy', geo.sweep_tube(Q, R_CORD, 8), (235, 235, 225), 'cord_dyneema_0_5', 'СВМПЭ',
                f'шнур троса внутри оболочки {note}: Dyneema SK78 0,5 мм (ред. 0.25)', mov='fixed')
    q.cut = geo.sweep_tube(np.vstack((Q[:1] + da, Q, Q[-1:] + db)), R_BORE, 10)       # the hole in what it goes on through (bores.py): 1 mm past the ends, or a film stays there
    return q


def cord_lengths(ps):
    """[(cable, mm in the housing, mm bare, mm to cut)]: the bare pieces by their volume over the drawn section, the knots over"""
    by = {p.name: p for p in ps}; area = 2.0 * math.sqrt(2.0) * R_CORD ** 2
    out = []; rec = load()
    for name, *_ in SPEC:
        inner = max(by[f'wire cord in {name}'].mesh.volume() / area, cut_length(rec[name]) + sum(_EXT[name]))      # (a longer housing: the head's swing)
        bare = 0.0
        for n in sum(BARE[name], []):
            q = by[n]; b = np.array(q.mesh.bounding_box()).reshape(2, 3)
            bare += q.mesh.volume() / area if q.mat == 'СВМПЭ' else float((b[1] - b[0]).max())
        out.append((name, inner, bare, 5.0 * math.ceil((inner + bare + KNOTS) / 5.0)))
    return out


_REST_F = {}       # and their faces
_REST = {}         # the rest pose of the parts the housings' ends ride on (vertices), for the moved poses


def _faces(m):
    return np.asarray(m.to_mesh().tri_verts)


def _kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0)
    H_ = (A - ca).T @ (B - cb)
    U, S, Vt = np.linalg.svd(H_)
    dd = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, dd]) @ U.T
    return R, cb - R @ ca


def _weights(P_, fa=FADE, fb=FADE):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_, axis=0), axis=1))])
    L = s[-1]
    ha, hb = (25.0 if fa > 1e8 else 0.0), (25.0 if fb > 1e8 else 0.0)        # (the carriage's: rigid for 25 mm)
    fa, fb = (FADE if fa > 1e8 else fa), (FADE if fb > 1e8 else fb)
    fa, fb = min(fa, 0.6 * L), min(fb, 0.6 * L)
    wa = np.clip(1.0 - (s - ha) / fa, 0, 1); wb = np.clip(1.0 - (L - s - hb) / fb, 0, 1)
    return wa * wa * (3 - 2 * wa), wb * wb * (3 - 2 * wb)


def _moved(pts, da, db, La=FADE, Lb=FADE):
    """da, db: each end's displacement (its stop moved with the part it rides on), or None; it fades out along La, Lb
    of the housing from that end"""
    P_ = np.asarray(pts, float)
    wa, wb = _weights(P_, La, Lb)
    out = P_.copy()
    if da is not None:
        out += wa[:, None] * da
    if db is not None:
        out += wb[:, None] * db
    return out


def _dense(pts, near=(0, 1), step=3.0, reach=60.0):
    """rev. 0.18: the route with no stretch longer than step within reach of the ends in near (0: a, 1: b), so that a
    turned stop bends it where the fade says and not at the route's next corner"""
    P_ = np.asarray(pts, float)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_, axis=0), axis=1))])
    L = s[-1]
    out = [P_[0]]
    for i_, (a_, b_) in enumerate(zip(P_[:-1], P_[1:])):
        close = (0 in near and s[i_] < reach) or (1 in near and L - s[i_ + 1] < reach)
        n = max(1, int(math.ceil(np.linalg.norm(b_ - a_) / step))) if close else 1
        out += [a_ + (b_ - a_) * (k / n) for k in range(1, n + 1)]
    return np.array(out)


TURN_HOLD, TURN_BLEND = 8.0, 10.0     # rev. 0.18: a turned end: rigid with its stop for 8 mm, blended over 10 more


def _turned_end(pts, R, t, at_b):
    """the end of a housing in a turned stop: its first TURN_HOLD mm turned and moved with the stop (R x + t), not
    only moved -- the fade alone left the end straight while the stop turned round it (0.2-0.4 mm3 in the ferrule at
    the head's swing for the ring's change); then blended into the faded route"""
    P_ = np.asarray(pts, float)
    if at_b:
        P_ = P_[::-1]
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_, axis=0), axis=1))])
    # near the end the faded route is the rest route moved by the stop's displacement: turn it about the moved end
    p0 = P_[0]
    rigid = (P_ - p0) @ R.T + p0
    w = np.clip(1.0 - (s - TURN_HOLD) / TURN_BLEND, 0, 1)
    w = w * w * (3 - 2 * w)
    out = w[:, None] * rigid + (1 - w[:, None]) * P_
    return out[::-1] if at_b else out


def parts(st, out, Part, COL):
    D = load()
    if not D:
        return []
    by = {p.name: p for p in out}
    import parts as PT
    rest = st == PT.State()
    if not rest and not _REST:
        PT.build(PT.State())                  # (it records the rest pose of the ends' parts)
    res = []
    for name, a, b, note in SPEC:
        r = D.get(name)
        if not r:
            continue
        if rest:
            T = np.diff(np.asarray(r['pts'], float), axis=0); T /= np.linalg.norm(T, axis=1)[:, None]; c = (T[:-1] * T[1:]).sum(1)
            if c.min() < KINK:
                raise SystemExit(f'sheaths: {name}: a sharp corner at {r["pts"][int(c.argmin()) + 1]}')
        fs, Ls, rots = [], [], []
        for e, rec in ((a, r['a']), (b, r['b'])):
            e_ = _special(e)
            ref = e_[1] if e_[0] == 'wire' else e_[3]
            f = None
            if ref and ref in by:
                V = _verts(by[ref].mesh)
                if rest:
                    _REST[ref] = V
                    _REST_F[ref] = _faces(by[ref].mesh)
                elif ref in _REST and (len(_REST[ref]) != len(V) or np.abs(V - _REST[ref]).max() > 1e-4):
                    import geo
                    Rt_ = geo.rigid_pose(_REST[ref], _REST_F[ref], V, _faces(by[ref].mesh))      # rev. 0.18g: in any order of vertices
                    if Rt_ is None:                    # a wire's end whose wire changed its length: its own vertices tell the way
                        Rt_ = _kabsch(_REST[ref], V) if len(_REST[ref]) == len(V) else None
                    if Rt_ is None:
                        fs.append(None); rots.append((None, None)); Ls.append(FADE)
                        continue
                    R_, t_ = Rt_[:2]
                    p0 = np.asarray(rec['p'], float)
                    f = R_ @ p0 + t_ - p0                      # the stop's own displacement
            fs.append(f)
            turned = f is not None and abs(np.trace(R_) - 3.0) > 1e-4
            rots.append((R_, t_) if turned else (None, None))
            # the carriage takes its housing's loop along; a stop turned with the reading head (a change of the font
            # ring) bends its housing right below it
            Ls.append(1e9 if ref == 'shift cable end' else 40.0 if turned else FADE)
        base = r['pts']
        sw = r.get('swing')
        if sw and getattr(st, 'head_swing', 0.0) > 0.0 and sw.get('poses'):
            # rev. 0.18: the head swung out for a change of the ring -- the housing's free part as laid by
            # sheathswing.py for the nearest pose, then its route at rest
            fk = min(sw['poses'], key=lambda k: abs(float(k) - st.head_swing))
            fp = np.asarray(sw['poses'][fk]['pts'], float)
            P_ = np.asarray(base, float)
            sr = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_, axis=0), axis=1))])
            pts = np.vstack([fp, P_[sr > sw['free'] + 0.5]])
            res += [_housing(name, pts, r, note, Part, COL), _cord(name, pts, out, rest, note, Part)]
            continue
        if any(R_k is not None for R_k, _ in rots):
            base = _dense(base, near=[k_ for k_, (R_k, _) in enumerate(rots) if R_k is not None])
        pts = _moved(base, fs[0], fs[1], *Ls) if any(f is not None for f in fs) else r['pts']
        for k_, (R_k, t_k) in enumerate(rots):
            if R_k is not None:                       # rev. 0.18: a turned stop takes its housing's end round with it
                pts = _turned_end(pts, R_k, t_k, k_ == 1)
        res += [_housing(name, pts, r, note, Part, COL), _cord(name, pts, out, rest, note, Part)]
    return res


def cut_length(r):
    """rev. 0.18: the length a housing is cut to: its route, and what the free part needs more when the reading head
    is swung out (sheathswing.py), rounded up to 5 mm -- at rest the housing lies in a gentle bow"""
    ex = max(0.0, (r.get('swing') or {}).get('extra', 0.0))
    return 5.0 * math.ceil((r['len'] + ex) / 5.0)


def _housing(name, pts, r, note, Part, COL):
    ex = max(0.0, (r.get('swing') or {}).get('extra', 0.0))
    more = f' (трасса {r["len"]:.0f} мм и {ex:.0f} мм на отвод головки)' if ex > 0.5 else ''
    return Part(f'sheath {name}', 'sheath', 'buy', tube(pts), (40, 40, 46), 'bowden_housing_2_5', 'сталь/ПТФЭ',
                f'оболочка троса {note}: Ø2,5 мм со фторопластовым вкладышем, {cut_length(r):.0f} мм{more}; внутри шнур Dyneema 0,5 мм', mov='fixed')


# rev. 0.27: a housing may go through these, drilled for it; nothing else
THROUGH = {'N': ('N wire housing block',), 'release': ('carriage release bracket',), 'reset': ('reset wire noodle',)}


def check(ps):
    """what is wrong with the housings at rest: an end with nothing to push on, a part in the way. A cord pulls only as hard as its
    housing is held at both ends"""
    bad = []
    D = load(); ps = [(p, p.mesh.bounding_box()) for p in ps]; by = {p.name: p for p, _ in ps}
    for name, r in D.items():
        m = by['sheath ' + name].mesh; P_ = np.asarray(r['pts'], float); b = m.bounding_box()
        near = [p for p, q in ps if not p.name.startswith(('sheath ' + name, 'wire cord')) and all(q[k] < b[k + 3] + 1 and q[k + 3] > b[k] - 1 for k in range(3))]
        for p in near:
            v = (p.mesh ^ m).volume()
            if v > 0.1 and p.name not in THROUGH.get(name, ()):
                bad.append(f'{name}: {p.name} in the way, {v:.2f} mm3')
        for a, c in ((P_[0], P_[1]), (P_[-1], P_[-2])):
            u = (a - c) / np.linalg.norm(a - c)
            ring = cyl(tuple(a + u * 0.02), tuple(a + u * 0.6), R_OUT, 24) - cyl(tuple(a - u), tuple(a + u * 2.0), R_BORE + 0.02, 24)
            got = max(((p.mesh ^ ring).volume() / ring.volume() for p in near if not p.name.startswith('sheath ')), default=0.0)
            if got < 0.4:
                bad.append(f'{name}: nothing holds the end at {np.round(a, 1).tolist()} ({got:.0%} of its face)')
    return bad
