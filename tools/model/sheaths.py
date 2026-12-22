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
import numpy as np
import paths
from geo import cyl

R_OUT = 1.25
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
    ('O', ('pt', (-126.0, -318.0, 60.0), (0.0, 1.0, 0.0), None), ('pt', (-185.5, -308.0, 117.0), (0.0, -1.0, 0.0), None),
     'O: повторитель рамки O → каретка сдвига'),
    ('shift', ('pt', (-185.5, -259.0, 117.0), (0.0, 1.0, 0.0), None), ('pt', (-24.5, 30.18, 302.54), (0.0, 1.0, 0.0), 'shift cable end'),
     'сдвиг: каретка сдвига → качалка на валике'),
    ('N', ('pt', (168.5, -299.0, 106.5), (1.0, 0.0, 0.0), None), 'NEND', 'N: рычаг N → палец сдвига'),
    ('reset', ('pt', (163.8, -320.0, 99.0), (0.0, 0.0, 1.0), None), 'RESETEND', 'сброс: подъёмник собачек B, C → собачка H'),
    ('read W', 'READ:W', ('pt', (-174.0, -359.2, 58.0), (0.0, -1.0, 0.0), None), 'W: щуп W → тяга Y'),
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
    'reset': ['reset wire clip', 'reset wire noodle', 'H bracket'],                 # (the noodle's guide)
    'read W': ['W wire bracket'], 'read B': ['read slide sheath stop B'], 'read C': ['read slide sheath stop C'],
    'read H': ['H slide sheath stop'], 'read R': [],
    'D': ['case bay'], 'W latch': ['W latch wire post'], 'margin lock': ['margin lock wire post', 'margin lock block'],
}


# the way a housing's bent tube turns at its stop, where it matters (two housings from one stop)
PREFER = {'D': ((0.0, 0.0, 1.0), None), 'release': ((0.0, 0.0, -1.0), None), 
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
    pts = [np.asarray(p, float) for p in pts]
    m = None
    for p, q in zip(pts[:-1], pts[1:]):
        if np.linalg.norm(q - p) < 1e-3:
            continue
        s = cyl(tuple(p), tuple(q), r, 10)
        m = s if m is None else m + s
    return m


_REST = {}         # the rest pose of the parts the housings' ends ride on (vertices), for the moved poses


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
        fs, Ls = [], []
        for e, rec in ((a, r['a']), (b, r['b'])):
            e_ = _special(e)
            ref = e_[1] if e_[0] == 'wire' else e_[3]
            f = None
            if ref and ref in by:
                V = _verts(by[ref].mesh)
                if rest:
                    _REST[ref] = V
                elif ref in _REST and len(_REST[ref]) == len(V) and np.abs(V - _REST[ref]).max() > 1e-4:
                    R_, t_ = _kabsch(_REST[ref], V)
                    p0 = np.asarray(rec['p'], float)
                    f = R_ @ p0 + t_ - p0                      # the stop's own displacement
            fs.append(f)
            turned = f is not None and abs(np.trace(R_) - 3.0) > 1e-4
            # the carriage takes its housing's loop along; a stop turned with the reading head (a change of the font
            # ring) bends its housing right below it
            Ls.append(1e9 if ref == 'shift cable end' else 40.0 if turned else FADE)
        pts = _moved(r['pts'], fs[0], fs[1], *Ls) if any(f is not None for f in fs) else r['pts']
        res.append(Part(f'sheath {name}', 'sheath', 'buy', tube(pts), (40, 40, 46), 'bowden_housing_2_5', 'сталь/ПТФЭ',
                        f'оболочка троса {note}: Ø2,5 мм со фторопластовым вкладышем, {r["len"]:.0f} мм; внутри шнур Dyneema 0,5 мм (ред. 0.17a)', mov='fixed'))
    return res
