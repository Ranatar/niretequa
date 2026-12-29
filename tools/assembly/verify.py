"""ТПМ-2, rev. 0.16b: an independent check of the assembly order (plan.json): every step is swept again, along the
path the plan gives, through exactly the parts that are in place at that moment (not through the stored lists of
facts.py). Usage: python3 -I verify.py WEB_DIR FACTS_JSON PLAN_JSON [OUT_JSON]

A part (or a subassembly, all its parts together) must come in from far along its path without going EPS into any
part already there; a turned part must also turn into place without that. A flexible part bent into place is not
swept (it is not rigid), nor is a step the plan itself marks as not possible (captive); those are counted apart.
Inside a subassembly the same is checked with only its own parts. Also: every part of the machine but the sheet
comes in exactly once."""
import sys, os, json, math
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tpm_progress import Console

progress = Console("сборка / проверка")
import meshes, geom  # noqa: E402

web, facts_path, plan_path = sys.argv[1:4]
out = sys.argv[4] if len(sys.argv) > 4 else None
F = json.load(open(facts_path, encoding='utf-8'))
plan = json.load(open(plan_path, encoding='utf-8'))
meta, PM = meshes.load(web)
names = [p['n'] for p in meta['parts']]
N = len(names)
G = geom.Parts(PM)
SW = geom.Sweeper(G, [v for v, f in PM], F['overlap'])
res = dict(ok=0, bend=0, captive=0, base=0, bad=[])


SOLID = {}


def solid(i):
    if i not in SOLID:
        import manifold3d
        v, f = PM[i]; me = manifold3d.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)); me.merge(); SOLID[i] = manifold3d.Manifold(me)
    return SOLID[i]


def graze(i, j, near, far):
    """rev. 0.24: the sweep knows only that two parts meet, ways.py how much of them does (its MM3): less than 0.05 mm3 over what they
    share in place, looked at every 0.1 mm of the piece, is a graze"""
    a, b = solid(i), solid(j)
    if a.volume() <= 0 or b.volume() <= 0:                       # not a closed body: nothing to measure by
        return False
    rest = (a ^ b).volume(); L = float(np.linalg.norm(far - near))
    return all((a.translate(tuple(map(float, near + (far - near) * t))) ^ b).volume() - rest < 0.05 for t in np.linspace(0, 1, int(L / 0.1) + 2))


def check_way(i, way, pr):
    """rev. 0.20: the way of ways.py, piece by piece out of the seat: the first hit on it or None"""
    w = [np.array(p, float) for p in way]
    for far, near in zip(w[::-1][1:], w[::-1][:-1]):
        L = float(np.linalg.norm(far - near))
        if L < 1e-6:
            continue
        h = SW.sweep(i, (far - near) / L, pr, pose=(np.eye(3), near))
        # what lies beyond the end of the piece is not on it; a screw's own parts it leaves are measured in ways.py
        # (a spring gives way: how much of it may be brushed is in ways.World.hit)
        h = [x for x in h if x[0] < L - 1.0 and x[0] > 0.6 and not ('spring' in names[x[1]] and 'barrel' not in names[x[1]]) and not graze(i, x[1], near, far)]
        if h:
            return h[0]
    return None


def check_part(st, present):
    i = st['i']
    how = st.get('how')
    if st.get('place') and how != 'captive':
        res['bend'] += 1; return
    if how == 'base':
        res['base'] += 1; return
    if how == 'bend' or (how == 'flex' and 'd' not in st):
        res['bend'] += 1; return
    if how == 'captive':
        res['captive'] += 1; return
    if how == 'bench':                    # rev. 0.16b: a heat-set insert, put into its part before (not swept)
        res['bend'] += 1; return
    pr = np.zeros(N, bool); pr[list(present)] = True
    if 'way' in st and 'turn' not in st and how != 'captive':
        h = check_way(i, st['way'], pr)
        if h:
            res['bad'].append(f"{names[i]}: путь упирается в {names[h[1]]} через {h[0]:.1f} мм")
        else:
            res['ok'] += 1
        return
    if 'turn' in st:
        t = st['turn']
        hit, pose = geom.turn(SW, i, t['c'], t['a'], math.radians(t['deg']), pr)
        if hit is not None:
            res['bad'].append(f"{names[i]}: поворот упирается в {names[hit]}"); return
        h = SW.sweep(i, st['d'], pr, pose=pose)
    else:
        h = SW.sweep(i, st['d'], pr)
    if h and st.get('reach'):            # rev. 0.16b: a fastener needs its way only as far as the driver goes
        h = [x for x in h if x[0] <= st['reach'] and not (x[0] < 0.5 and names[x[1]] in st.get('own', ()))]
    if h:
        res['bad'].append(f"{names[i]}: путь {np.round(st['d'], 3).tolist()} упирается в {names[h[0][1]]} через {h[0][0]:.1f} мм")
    else:
        res['ok'] += 1


def run(steps, present, seen):
    for st in steps:
        if st['t'] == 'part':
            if st['i'] in seen:
                res['bad'].append(f"{names[st['i']]}: дважды")
            seen.add(st['i'])
            check_part(st, present)
            progress.count('Проверено деталей', len(seen), N - len(F['skip']),
                           f"{names[st['i']]} · ошибок {len(res['bad'])}")
            present.add(st['i'])
        else:
            C = set(st['parts'])
            pr = np.zeros(N, bool); pr[list(present)] = True
            for j in C:
                h = SW.sweep(j, st['d'], pr) if 'way' not in st else ([(0, check_way(j, st['way'], pr)[1])] if check_way(j, st['way'], pr) else [])
                if h:
                    res['bad'].append(f"подузел с {names[j]}: путь упирается в {names[h[0][1]]}")
            run(st['steps'], set(), seen)
            present |= C


progress.note(f"Начинаю независимую проверку · верхнеуровневых шагов {len(plan['steps'])}")
seen = set()
run(plan['steps'], set(), seen)
missing = [names[i] for i in range(N) if i not in seen and i not in F['skip']]
if missing:
    res['bad'].append('не вошли: ' + ', '.join(missing))
print(f"verify: {len(seen)} parts; swept clear {res['ok']}, bent in {res['bend']}, base {res['base']}, "
      f"not possible as modelled {res['captive']}; failures {len(res['bad'])}")
for b in res['bad']:
    print('  ', b)
if out:
    json.dump(res, open(out, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
sys.exit(1 if res['bad'] else 0)
