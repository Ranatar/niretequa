"""ТПМ-2, rev. 0.16b: the order of assembly, found by taking the finished machine apart.
Usage: python3 -I plan.py WEB_DIR FACTS_JSON OUT_JSON

Taking parts out of the machine one by one can never make another part harder to take out, so a greedy
disassembly always finds an order if there is one; read backwards, it is an order of assembly in which every part
comes in along a straight path (or a turn and then a straight path) without going into anything already there.

A part may leave along a path once every part its path goes into (facts.py) is out. Where no single part can leave,
the smallest set that can leave together along one axis is taken out as a unit: a subassembly, put together on its own
(its order found the same way) and then put in whole. A set that cannot be taken apart at all, neither part by part
nor as smaller units, is captive: those parts cannot be put together as modelled; the plan keeps them with the paths
they would need and what stops each.

Flexible parts (springs, retaining clips, steel tapes, ball links, cable ends on their wires) go in by bending: they
need no free path, but they go in after every part they touch (a spring is hooked on once both its ends are there).
The ribbon is a consumable and goes in last; the sheet of paper is not part of the machine.

The order is chosen node by node (the groups of the model and of its assembly sheets) as far as geometry allows: a
node is put in whole once everything it needs is there; within a node, parts that touch more of what is already
there come first, the flexible ones and the fasteners last."""
import sys, os, json, re, math, hashlib, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tpm_progress import Console

progress = Console("сборка / план")
import meshes, geom  # noqa: E402

web, facts_path, out = sys.argv[1:4]
progress.note(f'Чтение геометрии, путей и опор · {facts_path}')
F = json.load(open(facts_path, encoding='utf-8'))
meta, PM = meshes.load(web)
parts = meta['parts']
names = [p['n'] for p in parts]
N = len(parts)
paths = [[(np.array(d), set(h)) for d, h in pp] for pp in F['paths']]
skip = set(F['skip'])
grp = [p['g'] for p in parts]
bom = {}
for b in json.load(open(os.path.join(os.path.dirname(os.path.abspath(web)), 'model', 'model.json'), encoding='utf-8'))['bom']:
    for nm in b['names']:
        bom[nm] = b['id']

# ------------------------------------------------------------------ kinds of parts
FLEX_BOM = {'ball_link': 'шаровой наконечник: защёлкивается на шар', 'bowden_end': 'наконечник троса: заводится вместе с тросом',
            'cable_end': 'наконечник троса: заводится вместе с тросом',
            # rev. 0.17a: the cords and the housings are laid along their ways, after every part they touch
            'cord_dyneema_0_5': 'шнур троса: заводится по роликам и в оболочку',
            'bowden_housing_2_5': 'оболочка троса: укладывается по трассе', 'noodle_2x12': 'гнутая трубка: вставляется в направляющую',
            'chain05B_62': 'роликовая цепь: надевается на звёздочки, замыкается замком',        # rev. 0.19
            # rev. 0.18
            'stake': 'головка оси: расклёпывается горячим инструментом на месте', 'eclip1_5': 'стопорное кольцо: надевается с разжимом',
            'spring_t_2_0': 'пружина'}


def flex_kind(i):
    """flexible parts by their kind in the bill of materials (not by name: 'tape rail', 'tape idler' are rigid)"""
    p = parts[i]
    if p['k'] == 'ref':
        return 'лента пишущая: расходный материал, заправляется последней'
    if p['k'] != 'buy':
        return None
    b = bom.get(p['n'], '')
    if b in FLEX_BOM:
        return FLEX_BOM[b]
    if b.startswith('eclip'):
        return 'стопорное кольцо: надевается с разжимом'
    if b.startswith('tnut'):
        return 'Т-гайка: заводится в паз профиля сверху и встаёт поворотом (ред. 0.16b)'
    if b == 'tape':
        return 'стальная лента: заводится изгибом'
    if b in ('mainspring', 'mainspring2'):
        return 'заводная пружина: навивается в барабан'
    if 'spring' in b or b.startswith(('gov_leaf', 'leaf_')):
        return 'пружина'
    return None


flex = {i: flex_kind(i) for i in range(N) if i not in skip and flex_kind(i)}
ribbon = {i for i in range(N) if parts[i]['k'] == 'ref' and i not in skip}
FASTEN = re.compile(r'\b(grub|pin|dowels?|screws?|inserts?|axle|rod|shaft|nut)\b')
fasten = {i for i in range(N) if parts[i]['k'] == 'buy' and FASTEN.search(names[i])}
touch = {i: set() for i in range(N)}
_tnut = {i for i in range(N) if bom.get(names[i], '').startswith('tnut')}
for a, b in F['touch'] + F['overlap']:
    if (a in _tnut and b in fasten) or (b in _tnut and a in fasten):
        continue                  # rev. 0.16b: a T-nut goes into its slot before its screw (it touches the screw's thread)
    touch[a].add(b); touch[b].add(a)
# rev. 0.16d: a T-nut lies loose in its profile's slot (more than TOUCH off its walls), so it did not count as touching
# it and could be put in before the profile: a frame side put together at the bench then slid into place along the nut
# already in its slot. It touches the profile it lies in (the one whose box holds its centre)
_prof = [j for j in range(N) if re.match(r'^(frame |beam (?!post))', names[j])]
_pbox = {j: (PM[j][0].min(0), PM[j][0].max(0)) for j in _prof}
for i in _tnut:
    c_ = PM[i][0].mean(0)
    for j in _prof:
        if (c_ >= _pbox[j][0]).all() and (c_ <= _pbox[j][1]).all():
            touch[i].add(j); touch[j].add(i)
# rev. 0.16b: a part stands only on what bears it (seats.py). A fit or a shaft in its bore hold both ways; a seat holds
# up the part above it, and the part below it only where the two are fastened; two parts side by side hold each other
# (a bracket on a wall: the screws the document names are mostly not built) unless they move on each other there
# (the registry's cam and contact joints; a prismatic one -- a slide in its guide -- only where one of the two stands
# still: the code plates side by side, both moving, do not);
# a contact over a line, a point or an edge (a grub's end on a round bar, a cam and its follower, gear teeth) holds
# nothing. Fastened: a rigid joint of the registry (data/joints.json), and the code plates on their levers (an M2
# screw at the key, parts.py: plate_mesh; the registry sees the two move a little apart in the model)
SEATS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(facts_path)), 'seats.json'), encoding='utf-8'))
_reg = json.load(open(os.path.join(os.path.dirname(os.path.abspath(web)), '..', 'data', 'joints.json'), encoding='utf-8'))
_ix = {n: i for i, n in enumerate(names)}
JOINT = {frozenset((_ix[r['a']], _ix[r['b']])): r['type'] for r in _reg['joints'] if r['a'] in _ix and r['b'] in _ix}
FASTENED = {p for p, t in JOINT.items() if t == 'rigid'}
FASTENED |= {frozenset((i, _ix['lever ' + names[i][6:]])) for i in range(N) if names[i].startswith('plate ') and 'lever ' + names[i][6:] in _ix}
SLIDE = ('prismatic', 'cam', 'contact_only')
FIXED = {i for i in range(N) if parts[i].get('m', {}).get('t') == 'fixed'}
FASTENED |= {frozenset((i, _ix['selector bar ' + names[i][13:]])) for i in range(N)
             if names[i].startswith('selector rod ') and 'selector bar ' + names[i][13:] in _ix}   # the rod pressed into its bar
support = {i: set() for i in range(N)}     # the parts that hold i up
carries = {i: set() for i in range(N)}     # the parts i holds up


def _holds(x, y):
    support[y].add(x); carries[x].add(y)


for a, b, kd, hold in SEATS['pairs']:
    if kd not in ('fit', 'seat'):
        continue
    p = frozenset((a, b))
    both = hold == 'both' or p in FASTENED or (hold == '' and (JOINT.get(p) not in SLIDE or
                                                          (JOINT.get(p) == 'prismatic' and (a in FIXED or b in FIXED))))
    if both or hold == 'a':
        _holds(a, b)
    if both or hold == 'b':
        _holds(b, a)
_near = {frozenset(q) for q in F['near']}
for p in FASTENED & _near:                  # fastened where the parts only come near each other
    a, b = tuple(p)
    _holds(a, b); _holds(b, a)


def _reach():
    g, st = set(BASES0), list(BASES0)
    while st:
        a = st.pop()
        for b in carries[a] - g:
            g.add(b); st.append(b)
    return g


# a part held in the finished machine by nothing the above counts (its axle not built: the escapement bellcrank, the
# lift bellcrank; a slide held only by its spring: the escapement dog; a pawl on its wheel) stands, for the order,
# on whatever it touches, as before
# rev. 0.18e: the base is nine printed tiles ('base plate 1..9'; 'base plate' before): they are laid first, the first
# of them where the single plate was
BASES0 = [i for i, n in enumerate(names) if n == 'base plate' or n.startswith('base plate ')]
BASE0 = BASES0[0]
UNHELD = sorted(set(range(N)) - _reach() - skip)
for i in UNHELD:
    for a, b, kd, hold in SEATS['pairs']:
        if i in (a, b):
            _holds(a, b); _holds(b, a)
# rev. 0.16b: the fasteners of fasteners.py (screws, inserts, nuts, T-nuts, brackets, set screws -- some 740 parts)
# are left out of the search and put into the order afterwards, each by its joint: an insert or a T-nut right after
# the part it goes into, the screw (and its nut) once both of its parts are in (FAST_ORDER below)
_FJ = json.load(open(os.path.join(os.path.dirname(os.path.abspath(web)), '..', 'data', 'fasteners.json'), encoding='utf-8'))
FAST_PREFIX = ('screw M', 'screw 2', 'insert M', 'nut M', 'T-nut M', 'bracket M', 'grub M', 'washer M')
FAST = {i for i in range(N) if names[i].startswith(FAST_PREFIX) and i not in skip}
if FAST:
    paths = [pp if i in FAST else [(d, h - FAST) for d, h in pp] for i, pp in enumerate(paths)]
    for i in range(N):
        touch[i] -= FAST; support[i] -= FAST; carries[i] -= FAST
    skip = skip | FAST
    flex = {i: v for i, v in flex.items() if i not in FAST}
    fasten -= FAST


def fast_order(steps):
    """the fasteners into the order of the other parts"""
    at = {}
    for k, st in enumerate(steps):
        for j in members(st):
            at[j] = k
    ins = {}                                      # step index -> [fastener steps after it]
    ix = {n: i for i, n in enumerate(names)}
    for i in sorted(FAST):
        nm = names[i]
        e = _FJ['fasteners'][int(nm.split()[2].split('/')[0]) - 1]
        a, b = ix.get(e['a']), ix.get(e['b'])
        ka, kb = at.get(a, -1), at.get(b, -1)
        d = -np.asarray(e['d'], float)
        kind = nm.split()[0]
        if e['type'] == 'corner' and kind in ('screw', 'T-nut'):
            d = -np.asarray(e['screws'][int(nm.split('/')[1]) - 1]['d'], float)
        if kind in ('insert', 'T-nut'):
            k = kb if (kb >= 0 and (ka < 0 or kb <= ka)) else max(ka, kb)
            if e['type'] == 'grub':
                k = ka
            if kind == 'T-nut' and ka > kb >= 0:
                k = ka - 1                         # into the slot just before the part it holds
            if kind == 'T-nut' and e['type'] == 'corner':
                # rev. 0.16d: an angle bracket's two T-nuts lie one in each profile: each goes in right after the profile
                # it lies in (the rule above put the nut in a's own slot before a, and a frame side put together at the
                # bench was then slid into place along it)
                q_ = np.asarray(e['screws'][int(nm.split('/')[1]) - 1].get('q', e['screws'][int(nm.split('/')[1]) - 1]['p']), float)
                host = next((h for h in (a, b) if h is not None and (PM[h][0].min(0) - 0.5 <= q_).all() and (q_ <= PM[h][0].max(0) + 0.5).all()), None)
                if host is not None and at.get(host, -1) >= 0:
                    k = at[host]
            order = 0
        elif kind == 'bracket':
            k, order = max(ka, kb), 1
            d = np.asarray(e['m'], float) - np.asarray(e['n'], float)
        elif kind == 'washer':
            k, order = max(ka, kb), 1
        elif kind == 'nut':
            k, order = max(ka, kb), 3
            d = -d
        else:
            k, order = max(ka, kb), 2
        how = 'bend' if kind == 'T-nut' else 'bench' if kind == 'insert' else 'path'
        st = dict(t='part', i=i, how=how, d=(d / (np.linalg.norm(d) or 1)).round(6).tolist(),
                  node=grp[b if b is not None else i], fastener=True, reach=float(e.get('L', 10)) + 2.0, own=[e['a'], e['b']])
        if e['type'] == 'corner' and kind == 'screw':
            # rev. 0.16d: which profile this screw goes into (its T-nut lies there), and its bracket and T-nut
            sc_ = e['screws'][int(nm.split('/')[1]) - 1]
            q_ = np.asarray(sc_.get('q', sc_['p']), float)
            host = next((h for h in (a, b) if h is not None and (PM[h][0].min(0) - 0.5 <= q_).all() and (q_ <= PM[h][0].max(0) + 0.5).all()), None)
            base_ = nm.split()[2].split('/')[0]
            st['corner'] = dict(host=host, bracket=_ix.get(f"bracket {e['size']} {base_}"), tnut=_ix.get('T-nut ' + nm[6:]))
        if how == 'bench':
            st['flex'] = 'резьбовая вставка: вплавляется в деталь паяльником до того, как деталь ставят'
        if kind == 'T-nut':
            st['flex'] = 'Т-гайка: заводится в паз профиля и встаёт поворотом'
        ins.setdefault(max(k, -1), []).append((order, i, st))
    out = [st for _, _, st in sorted(ins.get(-1, []), key=lambda x: x[:2])]
    for k, st in enumerate(steps):
        out.append(st)
        out += [x for _, _, x in sorted(ins.get(k, []), key=lambda x: x[:2])]
    return fast_repair(out)


def _hits(st, present):
    if st['t'] != 'part' or st.get('how') in ('bend', 'bench', 'base', 'captive') or 'turn' in st:
        return []
    pr = mask(set(present) - {st['i']})
    h = SW.sweep(st['i'], st['d'], pr)
    if st.get('reach'):
        h = [x for x in h if x[0] <= st['reach'] and not (x[0] < 0.5 and names[x[1]] in st.get('own', ()))]
    return h


def bench_corner(out, k, st):
    """rev. 0.16d: put the corner's bracket, this screw and its T-nut into the step of the profile the screw goes into
    (a unit put together at the bench); False if that profile is not before the screw or the bracket is already in"""
    c = st['corner']
    h, br, tn = c['host'], c['bracket'], c['tnut']
    kh = next((q for q in range(k) if h in members(out[q])), None)
    if kh is None or br is None:
        return False
    kb = next((q for q in range(len(out)) if out[q]['t'] == 'part' and out[q]['i'] == br), None)
    if kb is None or kb < kh:
        return False
    saved = list(out)
    take = [q for q in range(len(out)) if out[q]['t'] == 'part' and out[q]['i'] in (br, tn, st['i'])]
    moved_ = [out[q] for q in take]
    for q in sorted(take, reverse=True):
        out.pop(q)
    kh = next(q for q in range(len(out)) if h in members(out[q]))
    rank_ = {tn: 0, br: 1, st['i']: 2}
    moved_.sort(key=lambda x: rank_.get(x['i'], 3))
    host_st = out[kh]
    if host_st['t'] == 'sub':
        host_st = dict(host_st, parts=sorted(set(host_st['parts']) | {x['i'] for x in moved_}), steps=host_st['steps'] + moved_)
    else:
        host_st = dict(t='sub', parts=sorted({h} | {x['i'] for x in moved_}), d=host_st.get('d', [0, 0, -1]), steps=[host_st] + moved_,
                       node=host_st.get('node'))
    # rev. 0.18a: the unit must still come in as a whole along its way, the bracket and the screw on it (the frame's
    # right side with a corner's bracket met the comb post and the motor's cheek put in before it); else another
    # straight way, else the corner is not put on the bench
    pre = set()
    for q in range(kh):
        pre |= set(members(out[q]))
    M_ = list(host_st['parts'])
    if not clear(M_, np.asarray(host_st['d'], float), pre):
        dw = next((d_ for d_ in ([0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, -1])
                   if clear(M_, np.asarray(d_, float), pre)), None)
        if dw is None:
            out[:] = saved
            return False
        host_st = dict(host_st, d=dw)
    out[kh] = host_st
    return True


def bench_own(out, k, st, j):
    """rev. 0.16e: a fastener blocked by a part j that came in a bench unit together with all the fastener's own parts
    (the frame's front member with the carriage release key: the key's spring made them one unit): the fastener goes
    into that unit just after the last of its own parts, if its way is free there; False otherwise"""
    own = {_ix[n] for n in st.get('own', ()) if n in _ix}
    kj = next((q for q in range(k) if j in members(out[q])), None)
    if kj is None or out[kj]['t'] != 'sub' or not own or not own <= set(out[kj]['parts']):
        return False
    sub = out[kj]
    pos = max(q for q, t in enumerate(sub['steps']) if set(members(t)) & own) + 1
    present = set()
    for q in range(kj):
        present |= set(members(out[q]))
    for t in sub['steps'][:pos]:
        present |= set(members(t))
    steps_ = list(sub['steps'])
    if _hits(st, present):
        # rev. 0.17: a part of the unit put in before the fastener's own parts and in the fastener's way (the
        # carriage release key over its bracket's screw): it goes in just after the fastener, if its way is free then
        q = next((i for i, t in enumerate(steps_[:pos]) if t['t'] == 'part' and t['i'] == j), None)
        if q is None:
            return False
        pres2 = present - set(members(steps_[q]))
        if _hits(st, pres2):
            return False
        tj = steps_.pop(q); pos -= 1
        if _hits(tj, pres2 | {st['i']}):
            return False
        steps_ = steps_[:pos] + [st, tj] + steps_[pos:]
        out.pop(k)
        out[kj] = dict(sub, parts=sorted(set(sub['parts']) | {st['i']}), steps=steps_)
        return True
    out.pop(k)
    out[kj] = dict(sub, parts=sorted(set(sub['parts']) | {st['i']}), steps=sub['steps'][:pos] + [st] + sub['steps'][pos:])
    return True


def fast_repair(out):
    """a part whose way is blocked by a fastener put in before it: the fastener goes in after it; a fastener blocked
    by a part before it: another way in (a bracket), else it stays as it is (listed by verify.py)"""
    for _ in range(10):                     # rev. 0.17: 10 passes (3 left the selector post blocked by a screw of the brake plate)
        moved = False
        present = set()
        k = 0
        while k < len(out):
            st = out[k]
            h = _hits(st, present)
            if h:
                blockers = [j for _, j in h if j in FAST]
                if blockers and st['t'] == 'part':
                    j = blockers[0]
                    kj = next((q for q in range(k) if out[q]['t'] == 'part' and out[q]['i'] == j), None)
                    if kj is not None:
                        sj = out.pop(kj)
                        out.insert(k, sj)                 # now just after the blocked part (k shifted down by one)
                        moved = True
                        present = set()
                        for q in range(k):
                            present |= set(members(out[q]))
                        continue
                elif st.get('fastener') and st.get('corner') and st['corner']['host'] is not None and \
                        bench_corner(out, k, st):
                    # rev. 0.16d: an angle bracket's screw into a profile whose leg a part put in before blocks (the
                    # key comb's posts beside the front corners): the bracket and this screw go onto that profile at
                    # the bench, and the profile comes in with them
                    moved = True
                    present = set()
                    k = 0
                    continue
                elif st.get('fastener'):
                    # put in before the part in its way, if its own parts are in by then
                    j = h[0][1]
                    kj = next((q for q in range(k) if j in members(out[q])), None)
                    own = {_ix[n] for n in st.get('own', ()) if n in _ix}
                    kown = [q for q in range(k) if set(members(out[q])) & own]
                    if kj is not None and kown and max(kown) == kj and bench_own(out, k, st, j):
                        moved = True
                        present = set()
                        k = 0
                        continue
                    if kj is not None and (not kown or max(kown) < kj):
                        sj = out.pop(k)
                        out.insert(kj, sj)
                        moved = True
                        present = set()
                        for q in range(kj):
                            present |= set(members(out[q]))
                        k = kj
                        continue
                    for d in ([0, 0, 1], [0, 0, -1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]):
                        if names[st['i']].startswith('bracket'):
                            st2 = dict(st, d=d)
                            if not _hits(st2, present):
                                out[k] = st2; moved = True
                                break
            present |= set(members(st))
            k += 1
        if not moved:
            break
    return out


zc = np.array([(v[:, 2].min() + v[:, 2].max()) / 2 for v, f in PM])

# node order wished for (first put in first); geometry decides where it must differ
NODE_PREF = ['frame', 'drive', 'levers', 'plates', 'bails', 'keys', 'sectors', 'select', 'height', 'reader', 'esc',
             'uframe', 'shuttle', 'hammer', 'carriage', 'ribbon', 'case']
rank = {g: k for k, g in enumerate(NODE_PREF)}

G = geom.Parts(PM)
SW = geom.Sweeper(G, [v for v, f in PM], F['overlap'])
bores = json.load(open(os.path.join(os.path.dirname(os.path.abspath(web)), 'model', 'bores.json'), encoding='utf-8'))['cuts']


def penalty(d):
    """the way out wished for: lifted out (put in from above) first, sideways next, from below last"""
    d = np.asarray(d)
    if d[2] > 0.99:
        return 0.0
    if d[2] < -0.99:
        return 6.0
    return 2.0 if np.max(np.abs(d)) > 0.99 else 3.0


def free_paths(i, pres):
    """paths along which part i can leave now, best first"""
    res = [(penalty(d) + 0.01 * len(h), k) for k, (d, h) in enumerate(paths[i]) if not (h & pres)]
    return [k for s, k in sorted(res)]


def held_by_flex(i, pres):
    return i not in flex and any(e in pres and e != i for e in touch[i] if e in flex)


def can_leave(i, pres):
    """('path', k) | ('flex', k or None) | None"""
    if held_by_flex(i, pres):
        return None
    fp = free_paths(i, pres)
    if i in flex:
        return ('flex', fp[0] if fp else None)
    return ('path', fp[0]) if fp else None


# ------------------------------------------------------------------ turns (for parts held only by their own shape)
def axes_of(i):
    out_ = []
    for b in bores:
        if b['host'] == names[i] and b['guest'] in names:
            v = PM[names.index(b['guest'])][0]
            c = v.mean(0); w, V = np.linalg.eigh((v - c).T @ (v - c))
            if w[2] > 4 * w[1]:
                out_.append((c, V[:, 2]))
    c = (G.lo[i] + G.hi[i]) / 2
    for k in range(3):
        out_.append((c, np.eye(3)[k]))
    return out_


def try_turn(i, pres):
    pr = np.zeros(N, bool); pr[list(pres)] = True
    for c, a in axes_of(i):
        for deg in (15, -15, 30, -30, 45, -45, 60, -60, 90, -90, 135, -135, 180):
            hit, pose = geom.turn(SW, i, c, a, math.radians(deg), pr)
            if hit is not None:
                continue
            R, s = pose
            for d in [np.eye(3)[k] * sg for k in range(3) for sg in (1, -1)] + [R @ d for d in geom.directions(PM[i][0])]:
                if not SW.sweep(i, d, pr, pose=pose):
                    return dict(c=c.tolist(), a=(a / np.linalg.norm(a)).tolist(), deg=deg, d=np.asarray(d).tolist())
    return None


def cluster(i, k, pres):
    C = {i}; st = [i]
    while st:
        a = st.pop()
        for j in paths[a][k][1]:
            if j in pres and j not in C:
                C.add(j); st.append(j)
    # flexible parts that touch the set go with it; so do parts held only by those
    return C


def connected(C):
    C = set(C); start = next(iter(C)); seen = {start}; st = [start]
    while st:
        a = st.pop()
        for b in touch[a]:
            if b in C and b not in seen:
                seen.add(b); st.append(b)
    return len(seen) == len(C)


def removal_score(i, pres):
    """which removable part goes out first in phase 1 (flexible parts and fasteners, then the least touching)"""
    nb = sum(1 for j in touch[i] if j in pres)
    return (0 if i in flex else 1 if i in fasten else 2, nb, -zc[i])


BASE = BASE0
BASES = set(BASES0)


# ------------------------------------------------------------------ phase 1: units (single parts and subassemblies)
def static_turn(i, t):
    """all parts the turn and the straight path after it go into, in the finished machine"""
    pr = np.ones(N, bool); pr[list(skip)] = False
    hits, pose = geom.turn(SW, i, t['c'], t['a'], math.radians(t['deg']), pr, first=False)
    rest = SW.sweep(i, t['d'], pr, first=False, pose=pose)
    return hits | {j for _, j in rest}


# rev. 0.16b: parts put together at the bench and handled as one in the machine: a key lever with its code plate (an
# M2 at the key) and the plate's grubs -- the lever with the plate is laid on its rod from above (the rod's hole is open
# downwards), it is not threaded along the rod with the plate hanging under it
# rev. 0.16b: a lever printed in two pieces comes with the two pins pressed across its lap
BENCH = []
for i in range(N):
    if names[i].startswith('lever ') and not names[i].startswith('lever lap pin') and names[i] not in ('lever keeper', 'lever pivot rod'):
        kid = names[i][6:]
        g = [i] + [j for j in range(N) if names[j].startswith('lever lap pin ' + kid + ' ')]
        if 'plate ' + kid in _ix:
            g += [_ix['plate ' + kid]] + [j for j in range(N) if names[j].startswith('grub ' + kid + ' ')]
        if len(g) > 1:
            BENCH.append(frozenset(g))
BENCH_OF = {j: g for g in BENCH for j in g}


def record(log, message):
    log.append(message)
    progress.note(message)


def phase1(S, depth, log):
    """take S apart greedily (any part that can leave; else a turn; else the smallest set along one axis; else captive);
    returns ops in the order of taking apart"""
    pres = set(S); ops = []
    base = BASE if BASE in pres else None          # the base plate stays to the end: the machine is built on it
    bases = BASES & pres                           # rev. 0.18e: so do all its tiles
    benches = [g for g in BENCH if g <= pres and g != pres] if depth == 0 else []
    while pres:
        if depth == 0:
            progress.count("Разборка", len(S) - len(pres), len(S), f"осталось {len(pres)}")
        done_b = False
        for g in benches:                          # a bench unit leaves whole, along one axis
            if not g <= pres:
                continue
            for k in sorted(range(6), key=lambda k: penalty(paths[min(g)][k][0])):
                bl = set()
                for j in g:
                    bl |= paths[j][k][1]
                if not (bl - g) & pres:
                    ops.append(('sub', sorted(g), k, phase1(set(g), depth + 1, log))); pres -= g
                    done_b = True
                    break
        if done_b:
            continue
        inb = {j for g in benches if g <= pres for j in g}
        cand = [i for i in pres if i not in bases and i not in inb and can_leave(i, pres)]
        if cand:
            for i in sorted(cand, key=lambda i: removal_score(i, pres)):
                if i in pres and can_leave(i, pres):
                    ops.append(('part', i, can_leave(i, pres))); pres.discard(i)
            continue
        if base is not None and pres <= bases:
            for i in sorted(pres - {base}, reverse=True):
                ops.append(('part', i, ('base', None)))
            pres.clear(); ops.append(('part', base, ('base', None))); break
        if len(pres) == 1:
            i = pres.pop(); ops.append(('part', i, ('base', None))); break
        sizes = []
        for i in pres:
            for k in range(min(6, len(paths[i]))):
                C = cluster(i, k, pres)
                if len(C) < len(pres) and not (bases & C):
                    sizes.append((not connected(C), len(C), i, k, C))
        sizes.sort(key=lambda s: s[:2])
        tried, turned = set(), None
        for nc, n_, i, k, C in sizes[:12]:
            for j in sorted(C):
                if j in tried or j in flex or j in bases:
                    continue
                tried.add(j)
                t = try_turn(j, pres)
                if t:
                    turned = (j, t); break
            if turned:
                break
        if not turned and not sizes:
            # rev. 0.16d: no smaller set leaves (a rocker on its post): a turn of any one part is tried before calling
            # the rest captive (the cluster list above is empty here, so no turn was tried)
            for j in sorted(pres - bases - set(flex), key=lambda j: (len([e for e in touch[j] if e in pres]), -zc[j])):
                t = try_turn(j, pres)
                if t:
                    turned = (j, t); break
        if turned:
            j, t = turned
            ops.append(('part', j, ('turn', t))); pres.discard(j)
            record(log, f"{'  ' * depth}поворот: {names[j]} на {t['deg']}°")
            continue
        if sizes:
            nc, n_, i, k, C = sizes[0]
            record(log, f"{'  ' * depth}подузел ({len(C)}): " + ', '.join(sorted(names[j] for j in C)))
            ops.append(('sub', sorted(C), k, phase1(C, depth + 1, log))); pres -= C
            continue
        # captive: no part and no smaller set leaves
        pr = np.zeros(N, bool); pr[list(pres)] = True
        i = min(pres - bases or pres, key=lambda i: (len([j for j in touch[i] if j in pres]), -zc[i]))
        best = None
        for k, (d, h) in enumerate(paths[i]):
            hits = SW.sweep(i, d, pr, first=False)
            stop = sorted({j for t_, j in hits})
            key = (len(stop), penalty(d))
            if best is None or key < best[0]:
                best = (key, k, stop)
        record(log, f"{'  ' * depth}НЕ СОБИРАЕТСЯ: {names[i]} — мешают {', '.join(names[j] for j in best[2])}")
        ops.append(('part', i, ('captive', best[1], best[2]))); pres.discard(i)
    return ops


def fwd_steps(ops_):
    """a subassembly's own order (assembly = taking apart backwards)"""
    res = []
    for op in reversed(ops_):
        if op[0] == 'part':
            res.append(part_step(op[1], op[2]))
        else:
            res.append(dict(t='sub', parts=op[1], d=paths[op[1][0]][op[2]][0].round(6).tolist(), steps=fwd_steps(op[3])))
    return res


def part_step(i, how):
    kind = how[0]
    st = dict(t='part', i=i, how=kind)
    if kind in ('path', 'flex') and how[1] is not None:
        st['d'] = paths[i][how[1]][0].round(6).tolist()
    elif kind == 'captive':
        st['d'] = paths[i][how[1]][0].round(6).tolist(); st['stop'] = how[2]
    elif kind == 'turn':
        st['d'] = [round(x, 6) for x in how[1]['d']]; st['turn'] = {k: how[1][k] for k in ('c', 'a', 'deg')}
    if i in flex:
        st['flex'] = flex[i]
    return st


# ------------------------------------------------------------------ phase 2: the order, node by node, standing on the base
class Unit:
    def __init__(self, members, ways, step, sub=None):
        self.m = list(members)          # parts
        self.ways = ways                # [(penalty, blockers (set of parts), step dict)]
        self.sub = sub
        self.step = step
        self.flex = len(self.m) == 1 and self.m[0] in flex
        self.node = grp[self.m[0]] if len(self.m) == 1 else max({grp[j] for j in self.m}, key=lambda g: sum(grp[j] == g for j in self.m))
        nb = set()
        for j in self.m:
            nb |= touch[j]
        self.touch = nb - set(self.m) - skip
        sp = set()
        for j in self.m:
            sp |= support[j]
        self.support = sp - set(self.m) - skip


def make_units(ops):
    units = []
    for op in ops:
        if op[0] == 'part':
            i, how = op[1], op[2]
            ways = []
            for k, (d, h) in enumerate(paths[i]):
                ways.append((penalty(d) + 0.0001 * len(h), set(h), dict(t='part', i=i, how='flex' if i in flex else 'path', d=d.round(6).tolist())))
            if how[0] == 'turn':
                ways.append((5.0, static_turn(i, how[1]), part_step(i, how)))
            if how[0] == 'captive':
                k, stop = how[1], set(how[2])
                ways.append((50.0, paths[i][k][1] - stop, part_step(i, how)))
            if i in flex:
                # bent into place: no free path needed; shown coming in along its least obstructed path
                k = min(range(len(paths[i])), key=lambda k: (len(paths[i][k][1]), penalty(paths[i][k][0])))
                ways.append((20.0, set(), dict(t='part', i=i, how='bend', d=paths[i][k][0].round(6).tolist())))
            if how[0] == 'base':
                ways.append((100.0, set(), dict(t='part', i=i, how='base')))
            for w in ways:
                if i in flex:
                    w[2]['flex'] = flex[i]
            units.append(Unit([i], ways, None))
        else:
            C = set(op[1]); steps = fwd_steps(op[3])
            ways = []
            for k in range(6):
                bl = set()
                for j in C:
                    bl |= paths[j][k][1]
                bl -= C
                d = paths[op[1][0]][k][0]
                ways.append((penalty(d) + 0.0001 * len(bl), bl, dict(t='sub', parts=op[1], d=d.round(6).tolist(), steps=steps)))
            units.append(Unit(op[1], ways, None, sub=steps))
    return units


def phase2(units, log):
    owner = {}
    for u, U in enumerate(units):
        for j in U.m:
            owner[j] = u
    allparts = set(owner)

    def leaves(u, present):
        """unit u can be taken out of present (as the plan's backward check)"""
        U = units[u]
        if not U.flex:
            for j in U.touch:
                if j in present and j in flex:
                    return False
        return any(not (bl & present) for p_, bl, st in U.ways)

    def certificate(placed_units, cert):
        """an order taking out every unit not yet placed from the finished machine, keeping the placed ones: proof
        that the assembly can still be finished. Tries the last proof first."""
        present = set(allparts)
        todo = [u for u in cert if u not in placed_units]
        ok = True
        for u in todo:
            if not leaves(u, present):
                ok = False; break
            present -= set(units[u].m)
        if ok:
            return todo
        present = set(allparts)
        left = [u for u in range(len(units)) if u not in placed_units]
        order = []
        again = True
        while left and again:
            again = False
            rest = []
            for u in left:
                if leaves(u, present):
                    order.append(u); present -= set(units[u].m); again = True
                else:
                    rest.append(u)
            left = rest
        if left and len(placed_units) <= 1:
            for u in left[:6]:
                U = units[u]
                fl = [names[j] for j in U.touch if j in present and j in flex] if not U.flex and U.sub is None else []
                record(log, f"  {names[U.m[0]]}: flex {fl}; " + ' | '.join(str(sorted(names[j] for j in (bl & present))[:4]) for p_, bl, st in U.ways))
            record(log, 'не разбирается: ' + '; '.join(', '.join(names[j] for j in units[u].m) for u in left[:20]))
        return order if not left else None

    placed_units, placed = set(), set()
    cert = certificate(placed_units, list(range(len(units))))
    assert cert is not None, 'the machine cannot be taken apart: ' + '\n'.join(log[-7:])
    seq, cur = [], None
    while len(placed_units) < len(units):
        progress.count("Построение порядка", len(placed_units), len(units), f"поставлено деталей {len(placed)}")
        cands = []
        for u, U in enumerate(units):
            if u in placed_units or (not placed_units and BASE not in U.m):
                continue
            if U.flex and not all(j in placed or j in flex for j in U.touch):
                continue
            ways = [(p_, st) for p_, bl, st in U.ways if not (bl & placed)]
            if not ways:
                continue
            p_, st = min(ways, key=lambda w: w[0])
            nsup = len(U.support & placed)
            standing = nsup > 0 or bool(BASES & set(U.m))
            # the node in hand first, then the nodes in the order wished for; within a node what stands on the
            # built part first, fasteners and springs as soon as they can go in, then from the bottom up
            key = (U.node != cur, 0 if U.node == cur else rank.get(U.node, 99), not standing,
                   0 if (U.flex or (len(U.m) == 1 and U.m[0] in fasten)) else 1, p_ >= 50, -min(nsup, 3),
                   min(zc[j] for j in U.m))
            cands.append((key, u, st, standing))
        cands.sort(key=lambda c: c[0])
        for key, u, st, standing in cands:
            c2 = certificate(placed_units | {u}, cert)
            if c2 is not None:
                cert = c2
                placed_units.add(u); placed |= set(units[u].m)
                st = dict(st); st['node'] = units[u].node
                if BASES & set(units[u].m):
                    st['base'] = True
                if not standing:
                    st['loose'] = True
                seq.append(st); cur = units[u].node
                break
        else:
            u = cert[-1]; U = units[u]
            msg = [f'placed {len(placed_units)}; next by proof: {[names[j] for j in U.m][:5]} flex={U.flex}',
                   'flex nb unplaced: ' + str([names[j] for j in U.touch if j not in placed][:8]),
                   'ways: ' + ' | '.join(str(sorted(names[j] for j in bl & placed)[:4]) for p_, bl, st in U.ways)]
            raise RuntimeError('no unit can go in\n' + '\n'.join(msg) + '\n' + '\n'.join(log[-8:]))
    return seq


# ------------------------------------------------------------------ phase 3: nothing hangs in the air
def members(st):
    return [st['i']] if st['t'] == 'part' else list(st['parts'])


def mask(S):
    m = np.zeros(N, bool)
    m[list(S)] = True
    return m


def clear(M, d, present):
    """every part of M moves together along d without going into a part of present (swept, not from the lists)"""
    pr = np.asarray(mask(set(present) - set(M)), bool)
    return all(_clear1(j, d, pr) for j in M)


_met = {}                                                         # (part, way) -> per obstacle: 1 passed, 2 hit


def _clear1(i, d, pr):
    """part i goes along d past the parts of pr. Whether it goes into one obstacle does not depend on the others,
    so what each pair gave is kept: the search for supports asks the same pairs over and over"""
    d = np.asarray(d, float)
    met = _met.setdefault((i, d.tobytes()), np.zeros(len(pr), np.int8))
    if np.any(met[pr] == 2):
        return False
    ask = pr & (met == 0)
    if not ask.any():
        return True
    h = SW.sweep(i, d, ask)
    if h:
        met[h[0][1]] = 2
        return False
    met[ask] = 1
    return True


def free_way(st, present):
    """a straight way for the step's part(s) clear of present: (penalty, d) or None"""
    M = members(st)
    if st.get('turn') or st.get('how') in ('captive', 'base'):
        return None
    if st.get('how') == 'bend':
        return (0.0, st.get('d') or [0, 0, 1])
    dirs = [paths[M[0]][k][0] for k in range(len(paths[M[0]]))] if len(M) == 1 else [paths[M[0]][k][0] for k in range(6)]
    for d in sorted(dirs, key=penalty):
        if clear(M, d, present):
            return (penalty(d), d.round(6).tolist())
    return None


def grounding(steps):
    """for each step: the index of the step from which its parts stand on the base through placed parts (itself if
    they stand at once)"""
    grounded, placed, when = set(), set(), [None] * len(steps)
    owner_step = {}
    for k, st in enumerate(steps):
        M = set(members(st))
        for j in M:
            owner_step[j] = k
        placed |= M
        if BASES & M or any(grounded & support[j] for j in M):
            stack = list(M); grounded |= M
            while stack:
                a = stack.pop()
                for b in carries[a]:
                    if b in placed and b not in grounded:
                        grounded.add(b); stack.append(b)
                        if when[owner_step[b]] is None:
                            when[owner_step[b]] = k
            when[k] = k
    return when


def n_loose(when):
    return sum(1 for k, g in enumerate(when) if g is not None and g > k)


def score(when):
    """parts held in the air, then how long they are held, in steps"""
    gaps = [g - k for k, g in enumerate(when) if g is not None and g > k]
    return (len(gaps), sum(gaps))


def way_of(st, present):
    """the step goes in along its own way past the parts of present"""
    if st.get('how') == 'bend':
        return True
    if st.get('turn') or st.get('how') == 'captive':
        return not (set(present) & set().union(*[touch[j] for j in members(st)]))
    if st['t'] == 'sub':
        return all(way_of(x, present) for x in st['steps']) and clear(members(st), np.array(st['d']), present)
    return clear([st['i']], np.array(st['d']), present)


def merge_into(st, gs, on, before_g):
    """st put on gs off the machine, then the two go in together along gs's way; None if it does not go"""
    M = set(members(st))
    dg = gs.get('d')
    if dg is None or gs.get('turn') or gs.get('how') in ('captive', 'bend', 'base') or \
            st.get('how') in ('bend', 'captive') or st.get('turn') or not clear(M, np.array(dg), before_g):
        return None
    win = free_way(st, on)
    if win is None:
        return None
    inner_steps = [dict(x) for x in gs['steps']] if gs['t'] == 'sub' else \
        [dict(t='part', i=gs['i'], how=gs.get('how', 'path'), d=gs['d'])]
    mine = [dict(x) for x in st['steps']] if st['t'] == 'sub' else [dict(st, d=win[1])]
    have = set(on)
    for x in mine:                                # each one in turn, onto what is already there
        x.pop('loose', None); x.pop('node', None); x.pop('held_by', None)
        if x.get('turn') or x.get('how') in ('bend', 'captive') or x.get('t') != 'part' or \
                not clear([x['i']], np.array(x['d']), have):
            return None
        have.add(x['i'])
    return dict(t='sub', parts=sorted(on | M), d=dg, steps=inner_steps + mine, node=gs['node'])


def step_ok(x, have):
    """part step x goes in past the parts of have the way it is written (a turn as well)"""
    if x.get('how') in ('bend',):
        return True
    if x.get('how') == 'captive' or x.get('t') != 'part':
        return False
    pr = mask(have)
    if x.get('turn'):
        t = x['turn']
        hit, pose = geom.turn(SW, x['i'], t['c'], t['a'], math.radians(t['deg']), pr)
        return hit is None and not SW.sweep(x['i'], np.array(x['d']), pr, pose=pose)
    return not SW.sweep(x['i'], np.array(x['d']), pr)


def group_bench(steps, H, g):
    """all the steps of H put on step g off the machine in their order, then in together along one way"""
    gs = steps[g]
    if gs.get('turn') or gs.get('how') in ('captive', 'bend', 'base'):
        return None
    on = set(members(gs))
    HM = set()
    for k in H:
        HM |= set(members(steps[k]))
    before_g = set()
    for b in steps[:g]:
        before_g |= set(members(b))
    before_g -= HM
    dirs = ([np.array(gs['d'])] if gs.get('d') is not None else []) + sorted([paths[0][k][0] for k in range(6)], key=penalty)
    dg = next((d for d in dirs if clear(HM | on, d, before_g)), None)
    if dg is None:
        return None
    carrier = [dict(x) for x in gs['steps']] if gs['t'] == 'sub' else \
        [dict(t='part', i=gs['i'], how=gs.get('how', 'path'), d=gs['d'])]
    held = []
    for k in H:
        st = steps[k]
        for x in ([dict(x) for x in st['steps']] if st['t'] == 'sub' else [dict(st)]):
            x.pop('loose', None); x.pop('node', None); x.pop('held_by', None)
            held.append(x)

    def chain(xs, have):
        out = []
        for x in xs:
            x = dict(x)
            if not step_ok(x, have):
                if x.get('turn') or x.get('how') in ('bend', 'captive') or x.get('t') != 'part':
                    return None
                w = free_way(x, have)
                if w is None:
                    return None
                x['d'] = w[1]
            have = have | {x['i']}
            out.append(x)
        return out
    a1 = chain(held, set(on))                     # onto what carries them
    inner = carrier + a1 if a1 is not None else None
    if inner is None:                             # or put together first, then what carries them goes in
        c1 = chain(carrier, set(HM))
        inner = held + c1 if c1 is not None else None
    if inner is None:
        return None
    sub = dict(t='sub', parts=sorted(on | HM), d=np.round(dg, 6).tolist(), steps=inner, node=gs['node'])
    keep = [b for k, b in enumerate(steps) if k not in H and k != g]
    pos = g - len(H)
    return keep[:pos] + [sub] + keep[pos:]


def forward(steps, Q, k, when):
    """the steps Q (in their order) moved to the earliest place after step k where they go in and the steps after them
    still do; the steps that hang on them and would come after are put just before them"""
    Q = sorted(Q)
    if any(steps[q].get('turn') or steps[q].get('how') in ('captive', 'base') for q in Q):
        return None
    last = Q[-1]
    on = set()
    for q in Q:
        on |= set(members(steps[q]))
    hang = {j for j in range(k + 1, last) if j not in Q and when[j] in Q}
    okb, newd = {}, {}                             # each step left between goes in past Q and what hangs on Q after it
    before = set()
    for b in steps[:k + 1]:
        before |= set(members(b))
    for b in range(k + 1, last):
        if b in hang or b in Q:
            before |= set(members(steps[b]))
            continue
        after = set(on)
        for j in hang:
            if j > b:
                after |= set(members(steps[j]))
        ok = way_of(steps[b], after)
        if not ok and steps[b]['t'] == 'part' and not steps[b].get('turn') and steps[b].get('how') not in ('bend', 'captive'):
            w = free_way(steps[b], (before | after) - set(members(steps[b])))      # another way in
            if w is not None:
                newd[b] = w[1]
                ok = True
        okb[b] = ok
        before |= set(members(steps[b]))
    present = set()
    for b in steps[:k + 1]:
        present |= set(members(b))
    for p in range(k + 1, Q[0] + 1):
        if p > k + 1:
            present |= set(members(steps[p - 1]))
        if not all(okb[b] for b in range(p, last) if b in okb):
            continue
        late = [j for j in sorted(hang) if j >= p]
        pres = set(present)
        for j in late:
            pres |= set(members(steps[j]))
        moved = []
        for q in Q:
            w = free_way(steps[q], pres)
            if w is None:
                break
            moved.append(dict(steps[q], d=w[1]))
            pres |= set(members(steps[q]))
        if len(moved) < len(Q):
            continue
        mid = [dict(steps[j], d=newd[j]) if j in newd else steps[j] for j in range(p, last) if j not in hang and j not in Q]
        return steps[:p] + [steps[j] for j in late] + moved + mid + steps[last + 1:]
    return None


def settle(steps, log):
    """a part put in before anything it stands on: moved to just after what carries it; else put on that part off
    the machine (a subassembly); else what carries it is brought forward to just after it; else it is moved to just
    before that part and marked: it is held until that part goes in (a shaft pushed through the cams)"""
    tried = set()
    for it in range(8000):
        when = grounding(steps)
        now = score(when)
        progress.count("Поиск опор · итерация (из допустимых)", it + 1, 8000,
                       f"шагов с временным удержанием {now[0]}")
        done = False
        for k in range(len(steps) - 1, -1, -1):
            g = when[k]
            if g is None or g <= k:
                continue
            st, gs = steps[k], steps[g]
            M = set(members(st))
            key = (tuple(sorted(M)), tuple(members(gs)), g - k)
            if key in tried:
                continue
            tried.add(key)
            between = steps[k + 1:g + 1]
            if any(b.get('how') == 'bend' and any(touch[j] & M for j in members(b)) for b in between):
                continue
            upto_g = set()
            for b in steps[:g + 1]:
                if b is not st:
                    upto_g |= set(members(b))
            on = set(members(gs))
            cands = []
            w = free_way(st, upto_g)
            if w is not None:                                     # (1) after what carries it
                st2 = dict(st); st2['d'] = w[1]; st2.pop('loose', None)
                cands.append(('after', steps[:k] + steps[k + 1:g + 1] + [st2] + steps[g + 1:]))
            sub = merge_into(st, gs, on, upto_g - on)
            if sub is not None:                                   # (2) on what carries it, off the machine
                cands.append(('bench', steps[:k] + steps[k + 1:g] + [sub] + steps[g + 1:]))
            sup = set()
            for j in M:
                sup |= support[j]
            carriers = [g] + sorted({q for q in range(k + 1, len(steps)) if q != g and set(members(steps[q])) & sup})[:3]
            for q in carriers:                                    # (3) what carries it brought forward, as early as
                f = forward(steps, [q], k, when)                  #     it goes in (with what hangs on it), or
                if f is None:                                     #     together with what it stands on in turn
                    qs = set()
                    for j in members(steps[q]):
                        qs |= support[j]
                    Q = sorted({b for b in range(k + 1, q) if set(members(steps[b])) & qs} | {q})
                    if 1 < len(Q) <= 4:
                        f = forward(steps, Q, k, when)
                if f is not None:
                    cands.append(('forward', f))
            if g > k + 1:                                         # (4) held as short a time as it can be:
                before = set()                                    #     moved as late as it still goes in
                for b in steps[:g]:
                    if b is not st:
                        before |= set(members(b))
                for p in range(g, k + 1, -1):
                    if p < g:
                        before -= set(members(steps[p]))
                    if any(b.get('how') == 'bend' and any(touch[j] & M for j in members(b)) for b in steps[k + 1:p]):
                        continue
                    w = free_way(st, before)
                    if w is not None:
                        st2 = dict(st); st2['d'] = w[1]
                        cands.append(('next to', steps[:k] + steps[k + 1:p] + [st2] + steps[p:]))
                        break
            H = [j for j in range(g) if when[j] == g]
            if len(H) > 1 and ('grp', g, tuple(H)) not in tried:
                tried.add(('grp', g, tuple(H)))
                new = group_bench(steps, H, g)
                if new is not None:
                    cands.insert(0, ('group', new))
            for how, new in cands:
                wn = grounding(new)
                if score(wn) < now:
                    if how == 'group':
                        record(log, f"на верстаке: {len(H)} шагов — на {names[members(gs)[0]]}")
                    if how == 'bench':
                        record(log, f"на верстаке: {', '.join(names[j] for j in sorted(M))} — на {names[members(gs)[0]]}")
                    steps = new
                    done = True
                    break
            if done:
                break
        if not done:
            break
    when = grounding(steps)
    for k, st in enumerate(steps):
        st.pop('loose', None); st.pop('held_by', None)
        if when[k] is not None and when[k] > k:
            st['loose'] = True
            st['held_by'] = names[members(steps[when[k]])[0]]
    return steps


def bench_fix(out):
    """rev. 0.17: a fastener still blocked after the repairs by a part of an earlier bench unit that holds all its own
    parts (the carriage release key over its bracket's screw): it goes into that unit after its own parts, and the
    blocking part, if put in before them, just after it -- when both ways are then free"""
    present = set()
    k = 0
    while k < len(out):
        st = out[k]
        h = _hits(st, present) if st.get('fastener') else []
        own = {_ix[n] for n in st.get('own', ()) if n in _ix} if h else set()
        cand = []
        for _, j_ in h:
            kj_ = next((q for q in range(k) if j_ in members(out[q])), None)
            if kj_ is not None and out[kj_]['t'] == 'sub' and own and own <= set(out[kj_]['parts']):
                cand.append((j_, kj_))
        if h:
            print('plan: bench fix? ' + names[st['i']] + ' -- ' + ', '.join(f'{names[x[1]]} {x[0]:.1f}' for x in h[:4]) + f' · units {len(cand)}')
        if cand:
            j, kj = cand[0]
            if True:
                sub = out[kj]; ss = list(sub['steps'])
                pre = set()
                for q in range(kj):
                    pre |= set(members(out[q]))
                qj = next((i for i, t in enumerate(ss) if j in members(t)), None)
                tj = ss.pop(qj)
                pos = max(i for i, t in enumerate(ss) if set(members(t)) & own) + 1
                p1 = set(pre)
                for t in ss[:pos]:
                    p1 |= set(members(t))
                ok_s = not _hits(st, p1)
                if ok_s and _hits(tj, p1 | {st['i']}) and tj['t'] == 'part':
                    for d_ in ([0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, 1], [0, 0, -1]):
                        t2 = dict(tj, d=d_)
                        if not _hits(t2, p1 | {st['i']}):
                            tj = t2
                            break
                print(f'plan: bench fix: screw free {ok_s}, part free {not _hits(tj, p1 | {st["i"]})}, part way {tj.get("d")}')
                if ok_s and not _hits(tj, p1 | {st['i']}):
                    out[kj] = dict(sub, parts=sorted(set(sub['parts']) | {st['i']}), steps=ss[:pos] + [st, tj] + ss[pos:])
                    out.pop(k)
                    print(f'plan: bench fix -- {names[st["i"]]} into the unit of {names[sub["steps"][0]["i"]] if sub["steps"][0]["t"] == "part" else "?"}, {names[j]} after it')
                    present = set()
                    for q in range(k):
                        present |= set(members(out[q]))
                    continue
        present |= set(members(st))
        k += 1
    return out


def bench_stack(out, k):
    """rev. 0.18g: the fastener of step k, the parts it goes through and the other fasteners of the same two parts put
    together at the bench, the whole then put in as one (the cams bolted to the rotate cam: the bearing block leaves
    no room for a driver once they are on the shaft); None if some way is not free"""
    st = out[k]
    own = {_ix[n] for n in st.get('own', ()) if n in _ix}
    plates = own | {j for j in touch[st['i']] if not any(t.get('i') == j and t.get('fastener') for t in out)}
    fast = [t for t in out if t.get('fastener') and t['t'] == 'part' and set(t.get('own', ())) == set(st['own'])]
    unit = plates | {t['i'] for t in fast}
    at = [q for q, t in enumerate(out) if set(members(t)) & unit]
    if any(out[q]['t'] != 'part' for q in at) or any('turn' in t or t.get('how') not in ('path', 'bench') for t in fast):
        return None
    inner, have = [], set()
    for t in [out[q] for q in at if out[q]['i'] in plates] + fast:
        x = {a: b for a, b in t.items() if a not in ('loose', 'held_by', 'node')}
        if t in fast:
            if _hits(x, have):
                return None
        elif have:
            w = free_way(x, have)
            if w is None:
                return None
            x['d'] = w[1]
        inner.append(x); have.add(x['i'])
    rest = [t for t in out if t['t'] != 'part' or t['i'] not in unit]
    ways = [out[q]['d'] for q in at if out[q]['i'] in plates] + [[0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0]]
    end = k - len([q for q in at if q < k])
    for p in range(at[0], end + 1):
        before = set().union(*[set(members(t)) for t in rest[:p]])
        d = next((d for d in ways if clear(unit, np.asarray(d, float), before)), None)
        if d is None:
            continue
        for t in rest[p:end]:                             # what was put in between: past the whole unit now
            if t['t'] == 'part' and t.get('how') in ('bend', 'bench', 'base', 'captive', 'flex'):
                continue
            if 'turn' in t:
                if not step_ok(t, before | unit):
                    break
            elif t.get('fastener'):
                if _hits(t, before | unit):
                    break
            elif not clear(members(t), np.asarray(t['d'], float), unit):
                break
            before |= set(members(t))
        else:
            sub = dict(t='sub', parts=sorted(unit), d=[float(v) for v in d], steps=inner, node=out[at[0]]['node'])
            return rest[:p] + [sub] + rest[p:]
    return None


def before_blocker(out):
    """a fastener still blocked after the repairs by a part put in earlier on its own: see bench_stack"""
    present, k = set(), 0
    while k < len(out):
        st = out[k]
        h = _hits(st, present) if st.get('fastener') and 'turn' not in st else []
        if h:
            new = bench_stack(out, k)
            print(f"plan: bench stack: {names[st['i']]} (blocked by {names[h[0][1]]}): "
                  + ('no room' if new is None else 'put in with its parts as one unit'))
            if new is not None:
                when = grounding(new)
                for q, t in enumerate(new):
                    t.pop('loose', None); t.pop('held_by', None)
                    if when[q] is not None and when[q] > q:
                        t['loose'] = True
                        t['held_by'] = names[members(new[when[q]])[0]]
                out, present, k = new, set(), 0
                continue
        present |= set(members(st))
        k += 1
    return out


def sub_repair(steps):
    """rev. 0.16e: the steps inside a bench unit swept again in their order: a part whose way an earlier part of the
    same unit blocks takes another free way, else the blocking part goes in just after it (if it then has a way of
    its own) -- the shuttle's unit put a comb pin before the font ring that it blocked by 0.2 mm"""
    present = set()
    for k, st in enumerate(steps):
        if st['t'] == 'sub':
            ss = list(st['steps'])
            for _ in range(len(ss)):
                bad = False
                have = set(present)
                for q, x in enumerate(ss):
                    if x['t'] == 'part' and x.get('how') == 'path' and not x.get('fastener') and 'turn' not in x and \
                            not clear([x['i']], np.asarray(x['d'], float), have):
                        fw = free_way(x, have)
                        if fw is not None:
                            ss[q] = dict(x, d=fw[1]); bad = True; break
                        blk = [j for j in members_hit(x, have)]
                        qb = next((r for r in range(q) if set(members(ss[r])) & set(blk)), None)
                        if qb is not None:
                            y = ss.pop(qb)                       # now x is at q - 1: the blocker after it
                            have2 = set(present)
                            for r in range(q):
                                have2 |= set(members(ss[r]))
                            fy = free_way(y, have2)
                            if fy is not None:
                                ss.insert(q, dict(y, d=fy[1]) if y['t'] == 'part' and y.get('how') == 'path' else y)
                                bad = True; break
                            ss.insert(qb, y)
                    have |= set(members(x))
                if not bad:
                    break
            steps[k] = dict(st, steps=ss)
        present |= set(members(st))
    return steps


_SUB_BAD = {}


def _sub_bad(x, have):
    """rev. 0.18: the check verify.py makes of a step inside a unit (only the unit's own parts present); remembered
    (rev. 0.18a: the orders tried share most of their steps)"""
    if x['t'] != 'part':
        return False
    k = (x['i'], tuple(np.round(x.get('d', (0, 0, 0)), 6)), json.dumps(x.get('turn')), x.get('how'), x.get('reach'),
         frozenset(have) - {x['i']})
    if k not in _SUB_BAD:
        _SUB_BAD[k] = _sub_bad0(x, have)
    return _SUB_BAD[k]


def _sub_bad0(x, have):
    if x['t'] != 'part' or x.get('how') in ('bend', 'bench', 'base', 'captive') or \
            (x.get('how') == 'flex' and 'd' not in x):
        return False
    pr = mask(set(have) - {x['i']})
    if x.get('turn'):
        t = x['turn']
        hit, pose = geom.turn(SW, x['i'], t['c'], t['a'], math.radians(t['deg']), pr)
        if hit is not None:
            return True
        h = SW.sweep(x['i'], np.asarray(x['d'], float), pr, pose=pose)
    else:
        h = SW.sweep(x['i'], np.asarray(x['d'], float), pr)
    if h and x.get('reach'):
        h = [y for y in h if y[0] <= x['reach'] and not (y[0] < 0.5 and names[y[1]] in x.get('own', ()))]
    return bool(h)


def _sub_fails(ss):
    have, bad = set(), []
    for q, x in enumerate(ss):
        if _sub_bad(x, have):
            bad.append(q)
        have |= set(members(x))
    return bad


def _sub_tries(ss, q):
    """the orders to try for the failing step q of a unit: its own way changed; it put earlier; another part put
    later (with a free straight way if its own is then shut), the blocked step then given another way as well"""
    x = ss[q]
    if x['t'] == 'part' and x.get('how') == 'path' and not x.get('turn') and not x.get('fastener'):
        for d_ in ([0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, -1]):
            yield (ss[:q] + [dict(x, d=d_)] + ss[q + 1:])
    for r in range(q):
        yield (ss[:r] + [ss[q]] + ss[r:q] + ss[q + 1:])
    for r in range(q):
        y = ss[r]
        for p in range(q, len(ss)):
            t2 = ss[:r] + ss[r + 1:p + 1] + [y] + ss[p + 1:]
            yield (t2)
            if x['t'] == 'part' and x.get('how') == 'path' and not x.get('turn') and not x.get('fastener'):
                for d_ in ([0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, -1]):
                    yield (t2[:q - 1] + [dict(x, d=d_)] + t2[q:])
            if y['t'] == 'part' and y.get('how') == 'path' and not y.get('turn'):
                have = set()
                for z in t2[:p]:
                    have |= set(members(z))
                for d_ in ([0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, -1]):
                    y2 = dict(y, d=d_)
                    if not _sub_bad(y2, have):
                        yield (t2[:p] + [y2] + t2[p + 1:])
                        break


def _sub_improve(ss, bad):
    """the first order tried that has fewer failing steps, or as many with the first of them later in the unit (at
    most 4000 orders: rev. 0.18a)"""
    for n_, t2 in enumerate(_sub_tries(ss, bad[0])):
        if n_ >= 4000:
            break
        b2 = _sub_fails(t2)
        if len(b2) < len(bad) or (b2 and len(b2) == len(bad) and b2[0] > bad[0]):
            return t2, b2
    return None


def sub_reorder(steps):
    """rev. 0.18: what sub_repair leaves blocked inside a unit, checked as verify.py checks it (only the unit's own
    parts present): the blocked step given another way, or put earlier, or a part before it put later -- two such
    moves one after another when one alone only shifts the failure further on (the stop finger turns in only before the selector lever,
    and the lever then comes in only before the memory pawl shaft); kept while fewer steps of the unit fail or the first failing one comes later"""
    for k, st in enumerate(steps):
        if st['t'] != 'sub':
            continue
        ss = list(st['steps'])
        bad = _sub_fails(ss)
        n0 = len(bad)
        for _ in range(3 * len(ss)):
            if not bad:
                break
            r = _sub_improve(ss, bad)
            if r is None:
                break
            ss, bad = r
        if bad:
            ss = list(st['steps']) if len(bad) >= n0 else ss
        if n0:
            print(f'plan: unit {k} reordered, failing steps {n0} -> {len(bad)}')
        steps[k] = dict(st, steps=ss)
    return steps

def members_hit(x, have):
    pr = mask(set(have) - {x['i']})
    return [j for _, j in SW.sweep(x['i'], np.asarray(x['d'], float), pr)]


# ------------------------------------------------------------------ rev. 0.18d: the last settled order as the start
WARM = os.path.join(os.path.dirname(os.path.abspath(out)), 'plan_warm.json')
_IDX_KEYS = ('i', 'parts', 'stop')


def _rename(x, f):
    if isinstance(x, list):
        return [_rename(y, f) for y in x]
    if isinstance(x, dict):
        return {k: (f(v) if k in _IDX_KEYS else _rename(v, f)) for k, v in x.items()}
    return x


def save_warm(steps, log):
    """the settled order with the parts' names (indices change when a part is added), for the next run to start from"""
    def f(v):
        return [names[j] for j in v] if isinstance(v, list) else names[v]
    json.dump(dict(steps=_rename(steps, f), log=log, keys={names[i]: _mkey(i) for i in range(N)}),
              open(WARM, 'w', encoding='utf-8'), ensure_ascii=False)


_MK = {}


def _mkey(i):
    """the part's geometry as this run has it (the key of its mesh, tools/rcache.py)"""
    k = _MK.get(i)
    if k is None:
        import rcache as RC
        k = _MK[i] = RC.array_key(*PM[i])
    return k


def warm_steps(S, log):
    """the last run's settled order, if it still holds: the same parts, and every step still goes in its way past what
    is before it (a step whose way is shut now gets another straight way if it has one). None: start cold (phase 2
    from nothing) -- no file, TPM_COLD=1, other parts, or a step that cannot go in. The order is then settled again
    (settle() finds nothing to move when nothing changed), and verify.py checks it as it checks any order; a failing
    check of a warm order makes the Makefile run the plan cold."""
    if os.environ.get('TPM_COLD') == '1' or os.environ.get('TPM_RCACHE') == '0' or not os.path.exists(WARM):
        return None
    try:
        W = json.load(open(WARM, encoding='utf-8'))
    except ValueError:
        return None
    ix = {n: k for k, n in enumerate(names)}

    def f(v):
        return [ix[n] for n in v] if isinstance(v, list) else ix[v]
    try:
        steps = _rename(W['steps'], f)
    except KeyError as e:
        print(f'plan: warm order not used: no part {e} now')
        return None
    have = set()
    for st in steps:
        have |= set(members(st))
    if have != set(S):
        print(f'plan: warm order not used: parts differ ({len(have ^ set(S))})')
        return None
    keys = W.get('keys')
    if not keys:
        print('plan: warm order not used: no keys of the parts in it')
        return None
    changed = {i for i in S if keys.get(names[i]) != _mkey(i)}
    STRAIGHT = (None, 'path')

    def inner_ok(st, have=None):
        # a subassembly is put together off the machine (each of its steps past the ones before it, as verify.py
        # checks it), then goes in whole along its way; its steps are checked again only where a part changed
        have = set() if have is None else have
        for x in st['steps']:
            if x['t'] == 'sub':
                if not inner_ok(x, set()):
                    return False
            elif set(members(x)) & changed and not way_of(x, have):
                return False
            have |= set(members(x))
        return True

    def warm_ok(st, present):
        M = set(members(st))
        if st.get('turn') or st.get('how') not in STRAIGHT and st['t'] == 'part':
            # a turn, a bent part, a captive one, a flexed one: the way the planner found for it holds as long as the
            # part is the same; a changed one is checked as the planner checks it (verify.py checks every way after)
            return not (M & changed) or way_of(st, present)
        if not clear(sorted(M), np.array(st['d'], float), present):
            return False
        return st['t'] != 'sub' or inner_ok(st)

    present, out_, fixed = set(), [], 0
    print(f'plan: warm start: parts changed since the last order {len(changed)}:',
          ', '.join(sorted(names[i] for i in changed))[:300])
    for k, st in enumerate(steps):
        progress.count("Проверка прежнего порядка", k + 1, len(steps), f"исправлено путей {fixed}", every=50)
        st = dict(st)
        if not warm_ok(st, present):
            w = free_way(st, present) if st['t'] == 'part' and not st.get('turn') and st.get('how') in STRAIGHT else None
            if w is None and st['t'] == 'sub' and not st.get('turn') and inner_ok(st):
                w = next(((0.0, d_) for d_ in ([0, 0, 1], [0, 1, 0], [0, -1, 0], [1, 0, 0], [-1, 0, 0], [0, 0, -1])
                          if clear(sorted(members(st)), np.array(d_, float), present)), None)
            if w is None:
                print(f'plan: warm order not used: step {k} ({names[members(st)[0]]}) cannot go in')
                return None
            st['d'] = list(w[1]); fixed += 1
        out_.append(st)
        present |= set(members(st))
    record(log, f'начало от прежнего порядка: путей исправлено {fixed}')
    print(f'plan: warm start from {WARM}: {len(out_)} steps, ways changed {fixed}')
    return out_


def main():
    t0 = time.time()
    S = [i for i in range(N) if i not in skip and i not in ribbon]
    log = []
    progress.note(f"Поиск порядка разборки · деталей {len(S)}")
    ops = phase1(S, 0, log)
    units = make_units(list(reversed(ops)))
    print(f'plan: phase 1 {time.time() - t0:.0f} s, {len(units)} units')
    print(f'plan: held by nothing but touch ({len(UNHELD)}):', ', '.join(names[i] for i in UNHELD))
    cache = os.environ.get('PLAN_CACHE')                  # the order before settling, kept for trying settle alone
    warm = None if cache else warm_steps(S, log)
    if warm is not None:
        steps = warm
    elif cache and os.path.exists(cache):
        progress.note(f'Чтение порядка из кэша {cache}')
        steps, log = json.load(open(cache, encoding='utf-8'))
    else:
        progress.note(f"Построение порядка сборки · единиц {len(units)}")
        steps = phase2(units, log)
        if cache:
            json.dump([steps, log], open(cache, 'w', encoding='utf-8'))
    if warm is None:
        print('plan: cold start (phase 2 from nothing)')
    n0 = sum(1 for st in steps if st.get('loose'))
    sc = (cache + '.settled') if cache else None
    if sc and os.path.exists(sc):
        progress.note(f'Чтение порядка с опорами из кэша {sc}')
        steps, log = json.load(open(sc, encoding='utf-8'))
    elif warm is not None:
        # rev. 0.18d: the last run's order is already settled: settle() would only try again, step after step, the
        # moves it tried then and found no room for (the 94 min of a cold run). The held steps stay as they were;
        # verify.py checks every way of the order. TPM_COLD=1 settles anew from nothing.
        progress.note(f"Опоры прежнего порядка · шагов с временным удержанием {n0}")
    else:
        progress.note(f"Поиск опор · шагов с временным удержанием {n0}")
        steps = settle(steps, log)
        if sc:
            json.dump([steps, log], open(sc, 'w', encoding='utf-8'))
    save_warm(steps, log)
    print(f"plan: held in the air {n0} -> {sum(1 for st in steps if st.get('loose'))}")
    progress.note("Уточнение порядка установки крепежа")
    steps = fast_order(steps)
    progress.note("Перепроверка и поправка шагов внутри подузлов")
    steps = sub_repair(steps)
    steps = bench_fix(steps)                # rev. 0.17
    steps = before_blocker(steps)           # rev. 0.18g
    steps = sub_reorder(steps)              # rev. 0.18
    for i in sorted(ribbon):
        steps.append(dict(t='part', i=i, how='bend', flex=flex.get(i), d=[0, 0, 1], node=grp[i]))
    json.dump(dict(steps=steps, log=log, time=round(time.time() - t0), warm=warm is not None), open(out, 'w', encoding='utf-8'),
              ensure_ascii=False, indent=0)
    print(f'plan: {len(steps)} steps, {time.time() - t0:.0f} s')
    progress.note(f'Готово · {out}')


main()
