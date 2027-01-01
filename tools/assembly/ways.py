"""rev. 0.20: the true way in of every part, for the page and for the order itself.

plan.py leaves out of its sweeps every pair that overlaps in the finished machine (a pin in its bore, a spring round a
boss), sweeps a fastener only as far as its driver goes and a bent part not at all; the page then moved a compression
spring down through the lever that stands on it. Here every step is tried by volume, as the page will show it:
* the plan's way, if nothing is in it (a fastener: shortened to what is free on its axis);
* another straight way, or a broken one (out of the seat, then aside);
* the step put earlier: a spring on its seat before what presses on it, an insert before its joint is closed, a roller
  before the second cheek;
* a part that bends (a spring, a T-nut, a cord): shown appearing in its place, with no false way.
A snap ring opens over its shaft: the passage through that shaft is allowed.

    python3 tools/assembly/ways.py PLAN_JSON OUT_JSON          (the order with ways, for verify.py and webdata.py)"""
import os, sys, json, math, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(ROOT, 'tools'), os.path.join(ROOT, 'tools', 'model')]
import paths  # noqa: E402
from tpm_progress import Console  # noqa: E402
import parts as PT, bores as BO  # noqa: E402

progress = Console('сборка / ходы')
MM3 = 0.04                       # a passage: more than this over the overlap in place (verify.py takes 0.05: here a step of 0.4 mm may miss the most of it)


class World:
    def __init__(self, web):
        ps = PT.build(PT.State())
        vm, _ = BO.apply(ps, json.load(open(os.path.join(paths.MODEL, 'bores.json')))['cuts'], 'view')
        mesh = {p.name: vm.get(p.name, p.mesh) for p in ps}
        meta = json.load(open(os.path.join(web, 'model.json'), encoding='utf-8'))
        self.names = [p['n'] for p in meta['parts']]
        self.mesh = [mesh.get(n) for n in self.names]
        self.inlay = {i for i, p in enumerate(meta['parts']) if p['k'] == 'inlay'}
        self.box = np.array([m.bounding_box() if m is not None else [1e9] * 3 + [-1e9] * 3 for m in self.mesh])
        self.vol = [m.volume() if m is not None else 0.0 for m in self.mesh]
        self._rest = {}
        by = {p.name: p for p in ps}
        self.soft = {i for i, n in enumerate(self.names) if ('spring' in n and 'barrel' not in n and 'post' not in n and by[n].kind == 'buy') or n.endswith(('wire anchor', 'wire end'))}
        # a rail in its carriage: the carriage's inside was cut with the rail's countersinks in it
        rl = [i for i, n in enumerate(self.names) if n.startswith(('rail MGN', 'tape rail'))]; bl = [i for i, n in enumerate(self.names) if n.startswith(('MGN12H', 'tape slider'))]
        self.rails = {(a, b) for a in rl for b in bl}
        self.clip = {i for i, n in enumerate(self.names) if (by[n].bom or '').startswith('eclip')}

    def rest(self, i, j):
        k = (i, j)
        if k not in self._rest:
            self._rest[k] = (self.mesh[i] ^ self.mesh[j]).volume()
        return self._rest[k]

    def touching(self, i, pres, gap=0.15):
        b = self.box[i]
        return [j for j in pres if j != i and not (b[:3] - gap > self.box[j, 3:]).any() and not (b[3:] + gap < self.box[j, :3]).any()
                and self.mesh[i].min_gap(self.mesh[j], gap * 2) <= gap]

    def hit(self, i, o, pres):
        """the first part of pres that part i, moved by o, goes into"""
        b = self.box[i]; lo, hi = b[:3] + o, b[3:] + o
        q = self.box[pres]
        near = pres[~((lo > q[:, 3:]).any(1) | (hi < q[:, :3]).any(1))]
        if len(near) == 0:
            return None
        m = self.mesh[i].translate(tuple(o))
        for j in near:
            if j == i:
                continue
            lim = MM3 + min(0.3, 1e-4 * min(self.vol[i], self.vol[j])) + self.rest(i, j) + (8.0 if (i, j) in self.rails or (j, i) in self.rails else 0.0) + (0.1 * min(self.vol[j], 20.0) if j in self.soft else 0.0)      # a spring, a wire's end gives way
            if i in self.clip and self.rest(i, j) >= 0 and self.is_shaft(i, j):
                continue
            if (m ^ self.mesh[j]).volume() > lim:
                return int(j)
        return None

    def is_shaft(self, i, j):
        """does the ring i sit round the part j"""
        c = (self.box[i, :3] + self.box[i, 3:]) / 2
        import geo
        s = geo.Manifold.sphere(0.25, 8).translate(tuple(c))
        return (s ^ self.mesh[j]).volume() > 0.5 * s.volume()

    def clear(self, mem, d, L, pres, o0=None):
        """how far the parts mem go along d from the offset o0 before they meet something: (length, what)"""
        o0 = np.zeros(3) if o0 is None else o0
        # what lies in the tube of the way
        ok = np.zeros(len(pres), bool)
        for i in mem:
            b = self.box[i]; e = o0 + d * L
            lo, hi = b[:3] + np.minimum(o0, e), b[3:] + np.maximum(o0, e)
            q = self.box[pres]
            ok |= ~((lo > q[:, 3:]).any(1) | (hi < q[:, :3]).any(1))
        near = pres[ok]
        if len(near) == 0:
            return L, None
        t, free = 0.4, 0.0
        while t <= L + 1e-6:
            for i in mem:
                h = self.hit(i, o0 + d * t, near)
                if h is not None:
                    return free, h
            free = t
            t += 0.4 if t < 4 else 1.0
        return L, None


def unit(v):
    v = np.asarray(v, float); return v / (np.linalg.norm(v) or 1.0)


AXES = [np.array(a, float) for a in ((0, 0, 1), (0, -1, 0), (0, 1, 0), (1, 0, 0), (-1, 0, 0), (0, 0, -1))]
DIAG = [unit(a) for a in ((0, -1, 1), (0, 1, 1), (1, 0, 1), (-1, 0, 1), (1, -1, 0), (-1, -1, 0), (1, 1, 0), (-1, 1, 0), (1, 1, 1), (-1, 1, 1), (1, -1, 1), (-1, -1, 1),
                          (0, -1, -1), (0, 1, -1), (1, 0, -1), (-1, 0, -1))]


def own_axes(W, i):
    V = np.asarray(W.mesh[i].to_mesh().vert_properties)[:, :3].astype(float); c = V - V.mean(0)
    w, U = np.linalg.eigh(c.T @ c)
    return [s * U[:, k] for k in (2, 0, 1) for s in (1, -1)]


def find(W, mem, d0, pres, kind):
    """a way in: (offsets from far to home, clear length) or None. kind: 'screw' | 'nut' | 'insert' | 'tnut' | 'flex' | 'rigid' """
    d0 = unit(d0); want = 30.0 if kind != 'rigid' else 45.0
    if kind in ('screw', 'insert', 'nut'):
        best = None
        for d in ([d0] if kind == 'screw' else [d0, -d0]):
            L, h = W.clear(mem, d, want, pres)
            if best is None or L > best[0]:
                best = (L, d, h)
        need = {'screw': 7.0, 'insert': 5.0, 'nut': 2.5}[kind]
        if best[0] >= need:
            return [best[1] * best[0], np.zeros(3)], best[0]
        # a head under an overhang: out along the axis, then aside
        dirs, short = [best[1]], 1.5
    elif kind == 'tnut':
        dirs, short = [d for d in AXES if abs(d @ d0) < 0.5], 12.0
    else:
        more = [d for j in pres for d in own_axes(W, j)] if len(pres) <= 3 else []          # at the bench: along the neighbours' axes too
        dirs, short = [d0] + AXES if kind == 'long' else [d0] + AXES + more + (own_axes(W, mem[0]) if len(mem) == 1 else []) + DIAG, 25.0
    got = []
    for d in dirs:
        L, h = W.clear(mem, d, want, pres)
        got.append((L, d))
        if L >= want - 1e-6:
            return [d * L, np.zeros(3)], L
    if kind == 'tnut':
        L, d = max(got, key=lambda g: g[0])
        return ([d * L, np.zeros(3)], L) if L >= short else None
    if kind == 'long':
        return None
    seen = []
    for L, d in sorted(got, key=lambda g: -g[0]):
        if L < 0.8 or any(d @ e > 0.999 for e in seen):
            continue
        seen.append(d)
        for s in sorted({x for x in (1.6, 3.0, 6.0, 10.0, 16.0, 24.0, 36.0) if x < L} | {L}):
            for e in AXES + DIAG[:8]:
                if abs(e @ d) > 0.75:
                    continue
                M, h = W.clear(mem, e, 30.0, pres, o0=d * s)
                if M >= 30.0 - 1e-6:
                    return [d * s + e * M, d * s, np.zeros(3)], s + M
        if len(seen) >= 10:
            break
    L, d = max(got, key=lambda g: g[0])
    ext = float(np.ptp([W.box[mem][:, :3].min(0) @ np.abs(d), W.box[mem][:, 3:].max(0) @ np.abs(d)])) if len(mem) else 0
    if L >= short or (L >= 8.0 and L >= ext):
        return [d * L, np.zeros(3)], L
    return None


def kind_of(W, st):
    n = W.names[st['i']]
    if n.startswith(('screw', 'grub')):
        return 'screw'
    if n.startswith('nut '):
        return 'nut'
    if n.startswith('insert'):
        return 'insert'
    if n.startswith('T-nut'):
        return 'tnut'
    if n.startswith(('sheath', 'read cord', 'read slide cord', 'wire cord', 'H slide cord', 'winding chain', 'ribbon')):
        return 'long'                     # a cord or a housing: laid along its way, not pushed in
    return 'flex' if st.get('flex') or st.get('how') in ('bend', 'flex') else 'rigid'


def members(st):
    return [st['i']] if st['t'] == 'part' else list(st['parts'])


def free_way(W, mem, way, pres):
    wy = [np.array(p, float) for p in way]
    for a, b in zip(wy[:-1], wy[1:]):
        L = float(np.linalg.norm(a - b))
        if L > 0 and W.clear(mem, (a - b) / L, L, pres, o0=b)[0] < L - 1.1:
            return False
    return True


# put together at the bench and lowered in as one: the sleeve's two flanges hold the lever's inner end, the lever's outer
# end sits in the wedge, and all three stand in slots of the memory arm
BENCH = [('M coupling sleeve', 'M coupling lever', 'memory coupling wedge')]
# cannot be put together as modelled: (what, by what); the page says so
UNDER = ('ribbon vibrator',)      # rev. 0.24: it stands under four of the lower screws of the type blocks
CAPTIVE = []                     # (the shuttle over its collar's keeper, till 0.20: the keeper was changed)


# the plan put the collar and its keeper together with the fork (it takes a unit out by its hull); really the keeper goes
# into the shuttle from above, the three go down the shaft together. Rev. 0.21: the collar is two halves, each put in from
# its side between the shuttle's web and the keeper's hooks; then the fork's arms with their pins close on them
def shuttle_unit(W, steps, rep):
    ix = {n: i for i, n in enumerate(W.names)}
    with open(os.path.join(ROOT, 'data', 'fasteners.json'), encoding='utf-8') as f:      # rev. 0.27: by what they hold: their numbers move
        own = [f'screw {e["size"]} {k + 1:04d}' for k, e in enumerate(json.load(f)['fasteners']) if e.get('a') == 'lift collar keeper']
    take = [ix[n] for n in ('lift collar keeper', *own, 'lift collar half +1', 'lift collar half -1') if n in ix]
    pins = []
    q = next((k for k, s in enumerate(steps) if s['t'] != 'part' and ix['shuttle'] in s['parts']), None)
    if q is None or ix['lift collar half +1'] in steps[q]['parts']:
        return steps
    got = {}

    def strip(S):
        out = []
        for s in S:
            if s['t'] == 'part':
                if s['i'] in take + pins:
                    got[s['i']] = s; continue
                out.append(s)
            else:
                s['steps'] = strip(s['steps']); s['parts'] = [p for p in s['parts'] if p not in take + pins]
                if len(s['steps']) == 1 and s['steps'][0]['t'] == 'part':
                    d = s['d']; s = s['steps'][0]; s['d'] = d; s['how'] = 'path'
                if s['t'] == 'part' or s['steps']:
                    out.append(s)
        return out
    sub = steps[q]; steps = strip(steps); q = steps.index(sub)
    for i, d in zip(take, ([0, 0, 1], [0, 0, 1], [0, 0, 1], [0, 1, 0], [0, -1, 0])):
        got[i]['d'] = d; got[i]['how'] = 'path'; sub['steps'].append(got[i]); sub['parts'].append(i)
    for i, d in zip(pins, ([0, 1, 0], [0, -1, 0])):
        got[i]['d'] = d; got[i]['how'] = 'path'; steps.insert(q + 1, got[i])
    rep['units'].append('shuttle + lift collar keeper + lift collar halves')
    return steps


# ways given by hand: the link of the row detent goes in 1 mm off the wedge's corner and then onto the roller
WAYS = {'row detent link': [[1.0, -45.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0]]}


# rev. 0.21: a unit of the plan taken apart: its first part goes in alone, along its slot, behind the named step; the others
# (the roller and its rivet) after it from the side. The plan took the three out together, which their post does not let
LOOSE = [('row detent wedge', [-0.766, 0.0, -0.643], (('row detent roller', [0.0, 1.0, 0.0]), ('row detent roller axle', [0.0, 1.0, 0.0])),
          'row detent wedge lug')]


def loose_units(W, steps, rep):
    ix = {n: i for i, n in enumerate(W.names)}
    for first, d, rest, behind in LOOSE:
        want = [ix[n] for n in (first, *[n for n, _ in rest]) if n in ix]
        q = next((k for k, s in enumerate(steps) if s['t'] != 'part' and set(s['parts']) == set(want)), None)
        at = next((k for k, s in enumerate(steps) if s['t'] == 'part' and s['i'] == ix.get(behind)), None)
        if q is None or at is None:
            continue
        sub = steps.pop(q); by = {s['i']: s for s in sub['steps']}
        at = next(k for k, s in enumerate(steps) if s['t'] == 'part' and s['i'] == ix[behind])
        out = []
        for n, u in ((first, d), *rest):
            s = by[ix[n]]; s['d'] = u; s['how'] = 'path'; out.append(s)
        steps[at + 1:at + 1] = out
        rep['units'].append('apart: ' + ' + '.join(W.names[i] for i in want))
    return steps


# rev. 0.26: the beam of the return is put on the rod's pin from the side, through the place its spacer takes afterwards; then the
# spacer, the pivot and its ring. The plan put the pivot first
BEFORE = [('return rocker rotate', ('return rocker spacer rotate', 'return rocker pin rotate', 'return rocker clip rotate'))]


def side_first(W, steps, rep):
    ix = {n: i for i, n in enumerate(W.names)}
    for first, rest in BEFORE:
        at = {s['i']: k for k, s in enumerate(steps) if s['t'] == 'part'}
        I = [ix.get(n) for n in (first, *rest)]
        if any(i not in at for i in I) or steps[at[I[0]]].get('turn'):
            continue
        S = [steps[at[i]] for i in I]; q = min(at[i] for i in I)
        steps = [s for s in steps if s not in S]; steps[q:q] = S
        rep['units'].append('order: ' + ' > '.join((first, *rest)))
    return steps


# rev. 0.27: (part, its way, after what): the wheel is screwed to the barrel's bottom from outside, the barrel does not go in past it
AFTER = [('winding gear', [1.0, 0.0, 0.0], 'rear barrel')]


def part_after(W, steps, rep):
    ix = {n: i for i, n in enumerate(W.names)}
    for n, d, other in AFTER:
        a = next((k for k, s in enumerate(steps) if s['t'] == 'part' and s['i'] == ix.get(n)), None)
        b = next((k for k, s in enumerate(steps) if ix.get(other) in members(s)), None)
        if a is None or b is None or a > b:
            continue
        s = steps.pop(a); s['d'] = d; s['how'] = 'path'; steps.insert(b, s)
        rep['units'].append(f'after: {n} > {other}')
    return steps


def bench_units(W, steps, rep):
    ix = {n: i for i, n in enumerate(W.names)}
    for unit_ in BENCH:
        own = {ix[n] for n in unit_ if n in ix}          # a part of the unit the plan has already put together: taken apart first
        steps = [x for s in steps for x in (s['steps'] if s['t'] != 'part' and set(members(s)) < own else [s])]
        at = {s['i']: k for k, s in enumerate(steps) if s['t'] == 'part'}
        I = [ix[n] for n in unit_ if n in ix]
        if len(I) < len(unit_) or any(i not in at for i in I):
            continue
        S = [steps[at[i]] for i in I]
        q = min(at[i] for i in I)
        steps = [s for s in steps if s not in S]
        S[0]['how'] = 'bench'
        steps.insert(q, dict(t='sub', parts=I, d=[0.0, 0.0, 1.0], steps=S))
        rep['units'].append(' + '.join(unit_))
    return steps


class LazyUnion:
    def __init__(self, sets):
        self.s = sets

    def __contains__(self, i):
        return any(i in x for x in self.s)


def work(W, steps, rep, top=True):
    """the steps of one list (the machine's, or a subassembly's), in order"""
    for st in steps:
        if st['t'] != 'part':
            st['steps'] = work(W, st['steps'], rep, False)
    out, moved, placed, k = list(steps), {}, {}, 0
    cum = []
    while k < len(out):
        while len(cum) < k:
            cum.append(set(members(out[len(cum)])))
        del cum[k:]
        before = LazyUnion(cum)
        st = out[k]; mem = members(st); kind = 'rigid' if st['t'] != 'part' else kind_of(W, st)
        if 'way' in st or st.get('done'):                       # looked at before a step was put earlier: only that part is new to it
            new = [i for i in placed if i not in st['_seen'] and i in before] if placed else []
            if not new or not st.get('way') or free_way(W, mem, st['way'], np.array(new, int)):
                st['_seen'].update(new); k += 1; continue
            st.pop('way'); st.pop('place', None); st.pop('blocked', None)
        st['done'] = True; st['_seen'] = set(placed)
        progress.count('Ходы', k + 1, len(out), W.names[mem[0]])
        if any(W.mesh[i] is None for i in mem) or st.get('how') in ('base', 'captive') or st.get('base') or k == 0:
            k += 1; continue
        if len(mem) == 1 and mem[0] in W.inlay:                  # printed with its panel: comes with it
            st['way'] = []; st['place'] = 'inlay'; k += 1; continue
        pres = np.array(sorted({j for s in out[:k] for j in members(s)} - set(mem)), int)
        pres = np.array([j for j in pres if W.mesh[j] is not None and j not in W.inlay], int)
        if st.get('turn'):
            k += 1; continue
        d0 = st.get('d', [0, 0, 1])
        w = find(W, mem, d0, pres, kind)
        if len(mem) == 1 and W.names[mem[0]] in WAYS and free_way(W, mem, WAYS[W.names[mem[0]]], pres):
            w = ([np.array(p, float) for p in WAYS[W.names[mem[0]]]], 45.0)
        if w is None and kind != 'long' and moved.get(mem[0], 0) < 2:
            # earlier: the latest place where it goes in and still has something to sit on
            lay = W.touching(mem[0], list(pres)) if len(mem) == 1 else []
            pos = {j: q for q, s in enumerate(out[:k]) for j in members(s)}
            host = None
            if kind in ('insert', 'tnut', 'nut'):
                c = (W.box[mem[0], :3] + W.box[mem[0], 3:]) / 2
                inside = [j for j in lay if (W.box[j, :3] - 0.6 <= c).all() and (c <= W.box[j, 3:] + 0.6).all()]
                own = [j for j in inside if W.names[j] in st.get('own', ())]
                host = min((pos[j] for j in own or inside), default=None)
                last = [q for q in [host] if q is not None]
            else:
                last = sorted({pos[j] for j in lay}, reverse=True)[1:]            # one touching part after another taken off
                if kind == 'rigid' and lay:
                    last.append(min(pos[j] for j in lay) - 1)                     # before all it touches
            for q in last:
                if q + 1 >= k or (q < 0 and top):
                    continue
                pr = np.array(sorted({j for s in out[:q + 1] for j in members(s)} - set(mem)), int)
                pr = np.array([j for j in pr if W.mesh[j] is not None and j not in W.inlay], int)
                w2 = find(W, mem, d0, pr, kind)
                if w2 is None:
                    continue
                # nothing put in between may find its way closed by it (the driver's or the bent part's apart)
                closes = None
                for z in range(q + 1, k):
                    if out[z].get('turn') or out[z].get('place') or 'way' not in out[z]:
                        continue
                    if free_way(W, members(out[z]), out[z]['way'], np.array(mem, int)):
                        continue
                    bad = z
                    prz = np.array(sorted(({j for s in out[:bad] for j in members(s)} | set(mem)) - set(members(out[bad]))), int)
                    prz = np.array([j for j in prz if W.mesh[j] is not None and j not in W.inlay], int)
                    zz = out[bad]
                    wz = find(W, members(zz), zz.get('d', [0, 0, 1]), prz, 'rigid' if zz['t'] != 'part' else kind_of(W, zz))
                    if wz is None:
                        closes = bad; break
                if closes is not None:
                    continue
                rep['earlier'].append(f"{W.names[mem[0]]}: на {k - q - 1} шагов раньше, после {W.names[members(out[q])[0]]}")
                moved[mem[0]] = moved.get(mem[0], 0) + 1; placed[mem[0]] = True; st.pop('done', None)
                out.insert(q + 1, out.pop(k)); k = q + 1; del cum[k:]
                break
            else:
                w2 = None
            if w2 is not None:
                continue                                        # again from its new place on
            if kind in ('screw', 'nut') and moved.get(('later', k), 0) == 0:
                # what stands over its head goes in after it
                L, h = W.clear(mem, unit(d0) if kind == 'screw' else -unit(d0), 30.0, pres)
                q = pos.get(h) if h is not None else None
                if q is not None and out[q]['t'] == 'part' and W.names[h] not in st.get('own', ()) and h not in moved and W.names[h] not in UNDER and \
                        sum(1 for s in out[q + 1:k] if any(j in W.touching(h, members(s)) for j in members(s))) <= 2:
                    moved[h] = 1; placed[h] = True
                    rep['later'].append(f'{W.names[h]}: после {W.names[mem[0]]}')
                    x = out.pop(q); x.pop('way', None); x.pop('done', None); x.pop('place', None); out.insert(k, x)
                    k = q; del cum[k:]
                    st.pop('done', None); continue
            if kind == 'rigid' and len(mem) == 1:
                # with a neighbour as one unit, put together at the bench
                done = False
                for j in lay:
                    q = pos[j]
                    if out[q]['t'] != 'part' or W.vol[j] > 20000 or out[q].get('base'):
                        continue
                    wa = find(W, mem, d0, np.array([j], int), 'rigid')
                    pr = np.array(sorted({z for s in out[:q] for z in members(s)}), int)
                    pr = np.array([z for z in pr if W.mesh[z] is not None and z not in W.inlay], int)
                    wu = find(W, [j] + mem, out[q].get('d', [0, 0, 1]), pr, 'rigid') if wa is not None else None
                    if wu is None:
                        continue
                    bad = [z for z in range(q + 1, k) if 'way' in out[z] and out[z]['way'] and not free_way(W, members(out[z]), out[z]['way'], np.array(mem, int))]
                    ok = True
                    for z in bad:
                        zz = out[z]; prz = np.array([a for a in sorted(({a for s in out[:z] for a in members(s)} | set(mem)) - set(members(zz))) if W.mesh[a] is not None and a not in W.inlay], int)
                        if find(W, members(zz), zz.get('d', [0, 0, 1]), prz, 'rigid' if zz['t'] != 'part' else kind_of(W, zz)) is None:
                            ok = False; break
                    if not ok:
                        continue
                    a_ = out[q]; a_['way'] = []; a_['place'] = 'bench'; st['way'] = [[round(float(x), 3) for x in p] for p in wa[0]]
                    d_ = unit(wu[0][0]).round(6).tolist()
                    for z in (a_, st):
                        z.pop('done', None); z.pop('_seen', None)
                    out[q] = dict(t='sub', parts=[int(j)] + [int(x) for x in mem], d=d_, steps=[a_, st], node=st.get('node') or a_.get('node'))
                    if not out[q]['node']:
                        out[q].pop('node')
                    out.pop(k); placed[mem[0]] = True
                    rep['units'].append(f'{W.names[j]} + {W.names[mem[0]]}')
                    k = q; del cum[k:]; done = True
                    break
                if done:
                    continue
        if w is None:
            L, h = W.clear(mem, unit(d0), 30.0, pres)
            hn = W.names[h] if h is not None else ''
            cap = next((c for c in CAPTIVE if W.names[mem[0]] == c[0] and hn == c[1]), None)
            if cap:
                st['how'] = 'captive'; st['stop'] = [int(h)]; st['way'] = []
                rep['captive'].append(f'{cap[0]}: {cap[1]}')
            elif kind == 'screw' and any(h == b for _, b in W.rails):        # the carriage is slid aside along its rail
                st['way'] = []; st['place'] = 'bend'; rep['place'].append(W.names[mem[0]])
            elif kind == 'screw' and hn in UNDER:                        # the shuttle is turned by hand until the screw is beside it
                st['way'] = []; st['place'] = 'bend'; rep['place'].append(W.names[mem[0]])
            elif kind in ('flex', 'long', 'tnut') or st.get('how') in ('bend', 'bench'):
                st['way'] = []; st['place'] = 'bend'
                rep['place'].append(W.names[mem[0]])
            else:
                rep['blocked'].append(f"{W.names[mem[0]]} [{kind}, {st.get('how')}]: {L:.1f} мм до {W.names[h] if h is not None else '—'}")
                st['way'] = [[round(float(x), 3) for x in unit(d0) * max(L, 0.0)], [0.0, 0.0, 0.0]]; st['blocked'] = True
        else:
            way, L = w
            if st['t'] != 'part':                    # put together aside, then brought in: from farther off, if it is free
                u = unit(way[0] - way[1]); M, h = W.clear(mem, u, 180.0, pres, o0=way[0])      # along its last piece: the bend stays where it is
                way[0] = way[0] + u * M
            st['way'] = [[round(float(x), 3) for x in p] for p in way]
        k += 1
    for st in out:
        st.pop('done', None); st.pop('_seen', None)
    return out


def main():
    src, dst = [a for a in sys.argv[1:] if not a.startswith('-')][:2]
    t0 = time.time()
    plan = json.load(open(src, encoding='utf-8'))
    W = World(os.environ.get('TPM_WEB') or os.path.join(ROOT, 'gen', 'web'))        # rev. 0.27: trial.py's own
    rep = dict(earlier=[], later=[], units=[], captive=[], place=[], blocked=[])
    plan['steps'] = work(W, loose_units(W, bench_units(W, part_after(W, side_first(W, shuttle_unit(W, plan['steps'], rep), rep), rep), rep), rep), rep)
    plan['ways'] = rep
    n = dict(ok=0, bend=0, captive=0, base=0)

    def count(S):
        for s in S:
            if s['t'] != 'part':
                count(s['steps'])
            elif s.get('how') == 'captive':
                n['captive'] += 1
            elif s.get('place') in ('bend', 'inlay') or (s.get('flex') and s.get('how') != 'path'):
                n['bend'] += 1
            else:
                n['ok'] += 1
    count(plan['steps'])
    plan['counts'] = dict(n, bad=[x for x in rep['blocked']])
    json.dump(plan, open(dst, 'w', encoding='utf-8'), ensure_ascii=False)
    print(f"ways: put earlier {len(rep['earlier'])}, appear in place {len(rep['place'])}, blocked {len(rep['blocked'])}; {time.time() - t0:.0f} s")
    for k in ('blocked', 'captive', 'units', 'later', 'earlier', 'place'):
        for x in rep[k]:
            print(f'  {k}: {x}')
    sys.exit(1 if rep['blocked'] else 0)


if __name__ == '__main__':
    main()
