"""Stage 1, steps B-D (spec §4.3): the relative motion of every candidate pair over the snapshot's states, its joint
type, the geometric basis of every 'rigid', axes of revolute joints and their axial retention.
Writes data/joints.json; records with source 'manual' are kept as they are, and an automatic record is not written
for a pair that has a manual one. Usage: python3 -I tools/physics/classify.py"""
import sys, os, json, re, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
import units as U
import numpy as np
import meshes as MS
import rules as RL
import fasteners as FAST

DEFORM_RES = 0.02          # mm, rigid-body residual (spec)
RESHAPE_STATES = 0.05      # parts reshaped in more than 5 % of states are 'deformable'; fewer: those states are skipped
ROD_RE = re.compile(r'(\brod\b|\bpin\b|shaft|axle|\baxis\b|arbor|\bscrew\b)')


def inlay_owner(name, names):
    """Parts that belong to another part of the same print (spec §4.3, step A; trap 11)."""
    if name.endswith(' fascia inlay') and name[:-13] in names:   # rev. 0.17: the deck and the fascia are one print
        return name[:-13]
    if name.endswith(' inlay'):
        return name[:-6] if name[:-6] in names else None
    if name == 'case top tower -1 ledge':          # rev. 0.14: the ledge under the device's opening is the deck's own
        return 'case top tower -1'
    m = re.match(r'case (pillar base|pillar capital|finial) ([+-]1)$', name)
    if m:
        return f'case pillar {m.group(2)}'
    return None


def deformable(S):
    """Parts the model deforms (springs, tapes, sheet, ribbon, wires) or rebuilds with another length (variable levers)."""
    bad = S.resid > DEFORM_RES
    frac = bad.mean(0)
    dfm = {S.names[i] for i in np.nonzero(frac > RESHAPE_STATES)[0]}
    for i, p in enumerate(S.parts):
        if (p['kind'] == 'ref' or 'spring' in p['name'] or p['name'] == 'mainspring') and not p['name'].startswith('governor leaf spring') \
                and p['name'] not in U.RIGID_NAMES:
            dfm.add(p['name'])
        if p['name'].startswith(('winding chain', 'sheath ', 'read cord ', 'read slide cord ', 'H slide cord', 'wire cord ')):     # rev. 0.17a: housings, cords
            dfm.add(p['name'])
    return dfm, bad


def rel_motion(S, i, j, skip):
    """Relative pose of j in i's frame over the states (rest world coordinates), states where either is reshaped skipped."""
    Ms = []
    for s in range(len(S.states)):
        if skip[s, i] or skip[s, j] or S.method[s, i] < 0 or S.method[s, j] < 0:
            continue
        Ms.append(np.linalg.inv(S.poses[s, i]) @ S.poses[s, j])
    return np.array(Ms)


def rot_axis(R):
    c = (np.trace(R) - 1) / 2
    ang = math.acos(max(-1.0, min(1.0, c)))
    if ang < 1e-9:
        return 0.0, np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    n = np.linalg.norm(w)
    if n < 1e-9:               # 180 deg
        e, v = np.linalg.eigh((R + np.eye(3)) / 2)
        return ang, v[:, -1]
    return ang, w / n


def classify(Ms, ang_tol=1e-4, t_tol=2e-3):
    """('rigid'|'revolute'|'prismatic'|'cylindrical'|'general', axis dict, range dict)."""
    if len(Ms) == 0:
        return 'rigid', None, {}
    angs, axes, ts = [], [], []
    for M in Ms:
        a, w = rot_axis(M[:3, :3]); angs.append(a); axes.append(w); ts.append(M[:3, 3])
    angs = np.array(angs); ts = np.array(ts)
    if angs.max() < ang_tol and np.linalg.norm(ts, axis=1).max() < t_tol:
        return 'rigid', None, {}
    if angs.max() < ang_tol:
        U_, sv, Vt = np.linalg.svd(ts, full_matrices=False)
        d = Vt[0]
        if sv[1] / max(1.0, math.sqrt(len(ts))) < 0.02 or (len(sv) > 1 and sv[1] < 0.02 * sv[0] and sv[1] < 0.05):
            proj = ts @ d
            return 'prismatic', dict(d=d.tolist()), dict(travel=[float(proj.min()), float(proj.max())])
        return 'general', None, dict(trans=float(np.linalg.norm(ts, axis=1).max()))
    big = angs > ang_tol
    W = np.array(axes)[big]
    d = W[np.argmax(angs[big])]
    W = W * np.sign(W @ d)[:, None]
    if np.max(np.linalg.norm(np.cross(W, d), axis=1)) > 0.02:
        return 'general', None, dict(ang=float(np.degrees(angs.max())))
    d = W.mean(0); d /= np.linalg.norm(d)
    pts, axial = [], []
    for M, a in zip(Ms, angs):
        t = M[:3, 3]; ta = float(t @ d); axial.append(ta)
        if a > 1e-3:
            R = M[:3, :3]
            p, *_ = np.linalg.lstsq(np.eye(3) - R, t - ta * d, rcond=None)
            pts.append(p - (p @ d) * d)
    if not pts:      # tiny rotations only: treat as revolute through the centre
        return 'general', None, dict(ang=float(np.degrees(angs.max())))
    pts = np.array(pts); p0 = np.median(pts, 0)
    spread = float(np.linalg.norm(pts - p0, axis=1).max())
    if spread > 0.3:
        return 'general', None, dict(ang=float(np.degrees(angs.max())), spread=spread)
    axial = np.array(axial)
    rng = dict(ang=[float(np.degrees(-angs.max())), float(np.degrees(angs.max()))], axis_spread=spread)
    if np.abs(axial).max() > 0.05:
        rng['axial'] = [float(axial.min()), float(axial.max())]
        return 'cylindrical', dict(p=p0.tolist(), d=d.tolist()), rng
    return 'revolute', dict(p=p0.tolist(), d=d.tolist()), rng


def is_rod(p):
    return bool(ROD_RE.search(p['name'])) or (p['bom'] or '').startswith(('rod', 'pin', 'shaft'))


def basis_rigid(pa, pb, pr, owners):
    """Geometric basis of a pair that does not move (spec §4.3, step C): (type, fastener, status, why)."""
    na, nb = pa['name'], pb['name']
    if owners.get(na) == nb or owners.get(nb) == na:
        return 'rigid', 'print', 'modeled', 'одна печать (вставка или часть корпусной детали)'
    for p in (pa, pb):
        if (p['bom'] or '').startswith(('grubM', 'screw')):
            return 'rigid', 'screw M3', 'modeled', 'винт в модели'
    if pr['overlap'] > 0.0:
        rod = pa if is_rod(pa) else pb if is_rod(pb) else None
        if rod is not None:
            return 'rigid', 'press', 'modeled', f'{rod["name"]} в отверстии с натягом (пересечение {pr["overlap"]} мм³)'
        return 'rigid', 'press', 'modeled', f'пересечение {pr["overlap"]} мм³ (запрессовка или вклейка по замыслу)'
    txt = ' '.join([pa['note'] or '', pb['note'] or '']).lower()
    for kw, f in (('винт', 'screw'), ('клей', 'glue'), ('вклеен', 'glue'), ('приклеен', 'glue'), ('запрессов', 'press'),
                  ('приверн', 'screw'), ('т-гайк', 'screw M5 + T-nut'), ('м5', 'screw M5 + T-nut'), ('м3', 'screw M3')):
        if kw in txt:
            return 'planar_rest', f, 'described', f'в примечании: «{kw}»'
    return 'planar_rest', None, 'missing', 'стоит касанием, крепления нет ни в модели, ни в примечании'


_TM = {}


def tmesh(S, i):
    import trimesh
    if i not in _TM:
        _TM[i] = trimesh.Trimesh(S.V[i], S.F[i], process=False)
    return _TM[i]


def rod_axis(V):
    c = V.mean(0)
    _, sv, Vt = np.linalg.svd(V - c, full_matrices=False)
    return c, Vt[0]


def bore_cover(S, ir, io, gap):
    """Angular coverage (deg) of the rod ir by the part io around the rod's axis: vertices of the rod within gap + 0.15 mm
    of io. A bore surrounds the rod (>= 270 deg); a rod lying on a part touches it along one side."""
    import trimesh
    V = S.V[ir]
    c, d = rod_axis(V)
    _, dist, _ = trimesh.proximity.closest_point(tmesh(S, io), V)
    near = V[dist <= gap + 0.15]
    if len(near) < 3:
        return 0.0, c, d
    e1 = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
    ang = np.sort(np.degrees(np.arctan2((near - c) @ e2, (near - c) @ e1)) % 360)
    gaps = np.diff(np.concatenate([ang, [ang[0] + 360]]))
    return float(360 - gaps.max()), c, d


def shaft_override(S, pa, pb, rec):
    """rev. 0.14: the cams and the stop arm sit on flats of the cycle shaft (set screws M3) and the shaft turns in its
    bearing blocks. The model now turns the shaft with them (parts.drive_motion), so the motion alone gives 'rigid' and
    'revolute'; this names the fastener and the axis. (Before, the shaft stood still in the model, and the registry put
    every cam on an axle of its own and screwed the shaft to its blocks.)"""
    names = {pa['name'], pb['name']}
    if 'cycle shaft' not in names:
        return
    o = pb if pa['name'] == 'cycle shaft' else pa
    if (o['name'].startswith('cam ') and not o['name'].startswith('cam rod')) or o['name'] == 'cycle stop arm':
        rec.update(type='rigid', fastener='setscrew M3', status='described', source='manual:rule', axis=None,
                   basis='на лыске вала, установочный винт М3 (ред. 0.14)', note='', doc='main.tex §«Цикловой вал» (ред. 0.14)')
        # rev. 0.18g: the two printed cams face to face with the steel one, and the stop arm
        if o['name'] in ('cam detent', 'cam hammer'):
            rec.update(fastener='screw M2', basis='сидит на валу, привинчен к кулачку поворота двумя винтами М2 (ред. 0.18g)')
        elif o['name'] == 'cycle stop arm':
            rec.update(fastener='pin', status='modeled', basis='штифт 2 мм сквозь ступицу и вал (ред. 0.18g)')
    elif o['name'].startswith('cycle bearing block'):
        V = S.V[S.idx['cycle shaft']]; c = V.mean(0)
        rec.update(type='revolute', fastener=None, status='modeled', source='manual:rule', axis=dict(p=c.tolist(), d=[1.0, 0.0, 0.0]),
                   basis='вал вращается во втулке опоры (ред. 0.14)', note='')


def main():
    S = MS.Snap()
    pairs = json.load(open(os.path.join(U.GEN, 'pairs.json')))
    names = set(S.names)
    owners = {n: inlay_owner(n, names) for n in S.names}
    owners = {k: v for k, v in owners.items() if v}
    dfm, skip = deformable(S)
    import contacts as CT
    audit = {}
    for grp, title, states, prs in CT.groups():
        for a, b, note, *_ in prs:
            audit[(a, b)] = audit[(b, a)] = note
    path = os.path.join(U.DATA, 'joints.json')
    manual = []
    if os.path.exists(path):
        manual = [j for j in json.load(open(path))['joints'] if j.get('source') == 'manual']
    mkeys = {(j['a'], j['b']) for j in manual} | {(j['b'], j['a']) for j in manual}
    joints = []
    # the frame is one ground body (its pairs are checked separately -- spec §4.3 A)
    ground = ['frame front', 'frame back', 'frame side -1', 'frame side +1']
    for pr in pairs:
        a, b = pr['a'], pr['b']
        if (a, b) in mkeys:
            continue
        if a in ground and b in ground:
            continue
        pa, pb = S.p(a), S.p(b)
        i, j = S.idx[a], S.idx[b]
        rec = dict(a=a, b=b, gap=pr['gap'], overlap=pr['overlap'], allow=pr['allow'], doc='', note='')
        fa, fb = a.startswith(FAST.PREFIX), b.startswith(FAST.PREFIX)
        if fa or fb:
            # rev. 0.16b: a screw, nut, insert, T-nut, bracket of fasteners.py with a part it holds (or another of its set)
            fp = pa if fa else pb
            rec.update(type='rigid', fastener=fp['bom'], status='modeled', source='auto:fastener', range={},
                       basis=f'крепёж в модели: {fp["note"].split(":")[0]}', doc='tools/model/fasteners.py (ред. 0.16b)')
            joints.append(rec); continue
        if a in dfm or b in dfm:
            rec.update(type='flex', source='auto:pose', status='modeled', fastener=None,
                       note='деформируемая деталь модели (пружина, лента, лист, трос, рычаг переменной длины)')
            joints.append(rec); continue
        Ms = rel_motion(S, i, j, skip)
        typ, ax, rng = classify(Ms)
        rec.update(range=rng)
        if typ == 'rigid':
            t, f, st, why = basis_rigid(pa, pb, pr, owners)
            rec.update(type=t, fastener=f, status=st, source='auto:geom', basis=why)
            # rev. 0.16b: not on the base plate -- its screw holes (feet.py) are no bores, and 'Y rod eye' is no rod
            if t == 'planar_rest' and pr['overlap'] == 0.0 and (is_rod(pa) or is_rod(pb)) and not any(x == 'base plate' or x.startswith('base plate ') for x in (a, b)):
                ir, io = (i, j) if is_rod(pa) else (j, i)
                cov, c, d = bore_cover(S, ir, io, pr['gap'])
                rec['cover_deg'] = round(cov, 1)
                if cov >= 270.0:
                    rec.update(type='revolute', status='modeled', fastener=None, source='auto:geom', axis=dict(p=c.tolist(), d=d.tolist()),
                               basis=f'{S.names[ir]} в отверстии {S.names[io]} с зазором {pr["gap"]} мм (охват {cov:.0f}°); вращение модель не показывает',
                               rod=S.names[ir])
            if rec['type'] == 'revolute' and rec.get('source') == 'auto:geom':
                r = RL.rule(pa, pb)                 # rev. 0.16b: a pin pressed into its bore (the code combs) is no axle
                if r and r['type'] == 'rigid' and r.get('fastener') == 'press':
                    rec.update(r, source='doc', axis=None)
            if rec['type'] == 'planar_rest':
                r = RL.rule(pa, pb)
                if r:
                    rec.update(r, source='doc' if r['status'] == 'described' else 'manual:rule', basis=rec.get('basis'))
        elif typ in ('revolute', 'cylindrical', 'prismatic'):
            rec.update(type=typ, axis=ax, fastener=None, status='modeled', source='auto:pose')
            if pr['overlap'] > 0.5 and typ != 'prismatic':
                rec['note'] = f'ось с пересечением {pr["overlap"]} мм³ — посадка с натягом при подвижном соединении?'
        else:
            k = 'cam' if (a, b) in audit else 'contact_only'
            rec.update(type=k, fastener=None, status='modeled', source='auto:pose')
        shaft_override(S, pa, pb, rec)
        r_ = RL.rule(pa, pb)                    # rev. 0.16i: a rule that names the joint whatever the motion shows
        if r_ and r_.get('override'):
            rec.update({k: v for k, v in r_.items() if k != 'override'}, source='doc')
        if (a, b) in audit:
            rec['audit'] = audit[(a, b)]
        joints.append(rec)
    for n, o in owners.items():
        if not any({j['a'], j['b']} == {n, o} for j in joints):
            joints.append(dict(a=n, b=o, type='rigid', fastener='print', status='modeled', source='auto:geom', gap=None, overlap=None,
                               basis='одна печать', doc='§«Корпус»', note=''))
    # rev. 0.16b: a fixed joint whose fasteners are built (fasteners.py) is modeled; a joint whose parts are one body
    # through other built joints needs none of its own
    F = FAST.load()
    built = {}
    for e in F.get('fasteners', []):
        built.setdefault(frozenset((e['a'], e['b'])), []).append(e)
    via = {frozenset((r['a'], r['b'])) for r in F.get('redundant', [])}
    # rev. 0.18e: the case's seam plates and angles are built too (F['plates'], each joins two panels); a panel's
    # silver relief is a body of its own in the model only for its colour -- in print it is the panel
    plates = {frozenset((pl['a'], pl['b'])) for pl in F.get('plates', [])}
    own = lambda n: n[:-6] if n.endswith(' inlay') else n
    for rec in joints:
        k = frozenset((rec['a'], rec['b']))
        if rec.get('type') not in ('rigid', 'planar_rest') or rec.get('source') == 'auto:fastener':
            continue
        k2 = frozenset((own(rec['a']), own(rec['b'])))
        if len(k2) == 1:
            rec.update(type='rigid', status='modeled', built=True, fastener='print',
                       basis='рельеф печатается вместе со своей панелью: отдельное тело в модели только ради цвета (ред. 0.18e)')
            continue
        if k2 != k and k2 in built:
            k = k2
        if k2 in plates and k not in built:
            rec.update(type='rigid', status='modeled', built=True, fastener='seam plate',
                       basis='шов скреплён накладкой или уголком на винтах М3 (fasteners.py, ред. 0.16b; учтено с ред. 0.18e)')
            continue
        if k in built:
            es = built[k]
            rec.update(type='rigid', status='modeled', built=True, fastener=FAST.label(es[0]),
                       basis=f'крепёж построен: {len(es)} × ' + FAST.label(es[0]) + ' (fasteners.py)')
        elif k in via and rec['status'] in ('described', 'missing'):
            rec.update(type='rigid', status='modeled', built=True, fastener='via',
                       basis='детали — одно тело через другие скреплённые стыки; своего крепежа стыку не нужно (fasteners.py)')
    # rev. 0.18e: the base is nine tiles; a part standing on two of them is screwed to one (its feet), a profile
    # lying along a seam touches the next tile with its face: those contacts are one body through the screws built
    isb = lambda n: n == 'base plate' or n.startswith('base plate ')
    screwed = {e['b'] if isb(e['a']) else e['a'] for e in F.get('fasteners', []) if isb(e['a']) != isb(e['b'])}
    for rec in joints:
        a_, b_ = rec['a'], rec['b']
        if isb(a_) == isb(b_) or rec.get('built') or rec.get('source') == 'auto:fastener' or rec.get('type') not in ('rigid', 'planar_rest'):
            continue
        o_ = b_ if isb(a_) else a_
        if o_ in screwed:
            rec.update(type='rigid', status='modeled', built=True, fastener='via',
                       basis='деталь привинчена к соседней части основания, а части основания — к профилям рамы: '
                             'одно тело через построенный крепёж (ред. 0.18e)')
    # rev. 0.18e: a fixed joint with a screw named but not built whose two parts are one body already through the
    # joints built (screws, plates, press fits, prints) needs no screw of its own (rev. 0.18f: nor does one with no
    # fastener named: two parts screwed to the same plate that touch side by side)
    par_ = {}

    def root_(x):
        par_.setdefault(x, x)
        while par_[x] != x:
            par_[x] = par_[par_[x]]
            x = par_[x]
        return x
    for g in ground[1:]:
        par_[root_(g)] = root_(ground[0])
    for rec in joints:
        if rec.get('type') == 'rigid' and rec.get('status') == 'modeled':
            par_[root_(rec['a'])] = root_(rec['b'])
    for rec in joints:
        if rec.get('type') == 'rigid' and rec.get('status') in ('described', 'missing') and str(rec.get('fastener') or 'screw').startswith(('screw', 'setscrew')) \
                and root_(rec['a']) == root_(rec['b']):
            rec.update(status='modeled', built=True, fastener='via',
                       basis='детали — одно тело через построенный крепёж и посадки соседних стыков; своего винта стыку не нужно (ред. 0.18e)')
    joints = manual + joints
    out = dict(version=1, model_revision='0.12', ground=ground, deformable=sorted(dfm), bodies_override={}, joints=joints)
    json.dump(out, open(path, 'w'), ensure_ascii=False, indent=1)
    from collections import Counter
    print('joints', len(joints), Counter(j['type'] for j in joints))
    print('status', Counter((j['type'], j['status']) for j in joints))


if __name__ == '__main__':
    main()
