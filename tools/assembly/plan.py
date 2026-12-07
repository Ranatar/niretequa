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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import meshes, geom  # noqa: E402

web, facts_path, out = sys.argv[1:4]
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
            'cable_end': 'наконечник троса: заводится вместе с тросом'}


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
    if b == 'tape':
        return 'стальная лента: заводится изгибом'
    if b == 'mainspring':
        return 'заводная пружина: навивается в барабан'
    if 'spring' in b or b.startswith(('gov_leaf', 'leaf_')):
        return 'пружина'
    return None


flex = {i: flex_kind(i) for i in range(N) if i not in skip and flex_kind(i)}
ribbon = {i for i in range(N) if parts[i]['k'] == 'ref' and i not in skip}
FASTEN = re.compile(r'\b(grub|pin|dowels?|screws?|inserts?|axle|rod|shaft|nut)\b')
fasten = {i for i in range(N) if parts[i]['k'] == 'buy' and FASTEN.search(names[i])}
touch = {i: set() for i in range(N)}
for a, b in F['touch'] + F['overlap']:
    touch[a].add(b); touch[b].add(a)
support = {i: set() for i in range(N)}
for a, b in F['near'] + F['overlap']:
    support[a].add(b); support[b].add(a)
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


BASE = names.index('base plate')


# ------------------------------------------------------------------ phase 1: units (single parts and subassemblies)
def static_turn(i, t):
    """all parts the turn and the straight path after it go into, in the finished machine"""
    pr = np.ones(N, bool); pr[list(skip)] = False
    hits, pose = geom.turn(SW, i, t['c'], t['a'], math.radians(t['deg']), pr, first=False)
    rest = SW.sweep(i, t['d'], pr, first=False, pose=pose)
    return hits | {j for _, j in rest}


def phase1(S, depth, log):
    """take S apart greedily (any part that can leave; else a turn; else the smallest set along one axis; else captive);
    returns ops in the order of taking apart"""
    pres = set(S); ops = []
    base = BASE if BASE in pres else None          # the base plate stays to the end: the machine is built on it
    while pres:
        cand = [i for i in pres if i != base and can_leave(i, pres)]
        if cand:
            for i in sorted(cand, key=lambda i: removal_score(i, pres)):
                if i in pres and can_leave(i, pres):
                    ops.append(('part', i, can_leave(i, pres))); pres.discard(i)
            continue
        if pres == {base}:
            pres.pop(); ops.append(('part', base, ('base', None))); break
        if len(pres) == 1:
            i = pres.pop(); ops.append(('part', i, ('base', None))); break
        sizes = []
        for i in pres:
            for k in range(min(6, len(paths[i]))):
                C = cluster(i, k, pres)
                if len(C) < len(pres) and base not in C:
                    sizes.append((not connected(C), len(C), i, k, C))
        sizes.sort(key=lambda s: s[:2])
        tried, turned = set(), None
        for nc, n_, i, k, C in sizes[:12]:
            for j in sorted(C):
                if j in tried or j in flex or j == base:
                    continue
                tried.add(j)
                t = try_turn(j, pres)
                if t:
                    turned = (j, t); break
            if turned:
                break
        if turned:
            j, t = turned
            ops.append(('part', j, ('turn', t))); pres.discard(j)
            log.append(f"{'  ' * depth}поворот: {names[j]} на {t['deg']}°")
            continue
        if sizes:
            nc, n_, i, k, C = sizes[0]
            log.append(f"{'  ' * depth}подузел ({len(C)}): " + ', '.join(sorted(names[j] for j in C)))
            ops.append(('sub', sorted(C), k, phase1(C, depth + 1, log))); pres -= C
            continue
        # captive: no part and no smaller set leaves
        pr = np.zeros(N, bool); pr[list(pres)] = True
        i = min(pres - {base}, key=lambda i: (len([j for j in touch[i] if j in pres]), -zc[i]))
        best = None
        for k, (d, h) in enumerate(paths[i]):
            hits = SW.sweep(i, d, pr, first=False)
            stop = sorted({j for t_, j in hits})
            key = (len(stop), penalty(d))
            if best is None or key < best[0]:
                best = (key, k, stop)
        log.append(f"{'  ' * depth}НЕ СОБИРАЕТСЯ: {names[i]} — мешают {', '.join(names[j] for j in best[2])}")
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
                log.append(f"  {names[U.m[0]]}: flex {fl}; " + ' | '.join(str(sorted(names[j] for j in (bl & present))[:4]) for p_, bl, st in U.ways))
            log.append('не разбирается: ' + '; '.join(', '.join(names[j] for j in units[u].m) for u in left[:20]))
        return order if not left else None

    placed_units, placed = set(), set()
    cert = certificate(placed_units, list(range(len(units))))
    assert cert is not None, 'the machine cannot be taken apart: ' + '\n'.join(log[-7:])
    seq, cur = [], None
    while len(placed_units) < len(units):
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
            standing = nsup > 0 or BASE in U.m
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
                if BASE in units[u].m:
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


def main():
    t0 = time.time()
    S = [i for i in range(N) if i not in skip and i not in ribbon]
    log = []
    ops = phase1(S, 0, log)
    units = make_units(list(reversed(ops)))
    print(f'plan: phase 1 {time.time() - t0:.0f} s, {len(units)} units')
    steps = phase2(units, log)
    for i in sorted(ribbon):
        steps.append(dict(t='part', i=i, how='bend', flex=flex.get(i), d=[0, 0, 1], node=grp[i]))
    json.dump(dict(steps=steps, log=log, time=round(time.time() - t0)), open(out, 'w', encoding='utf-8'),
              ensure_ascii=False, indent=0)
    print(f'plan: {len(steps)} steps, {time.time() - t0:.0f} s')
    for l in log:
        print(' ', l)


main()
