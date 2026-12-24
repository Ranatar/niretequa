"""ТПМ-2, rev. 0.16b: the geometric facts the assembly order rests on, from the parts as the page shows them.
Usage: python3 -I facts.py WEB_DIR OUT_JSON

For every part and every candidate straight path (geom.directions) the parts it would go into on its way out of the
finished machine (all of them, not only the first): it can leave that way once all of those are out. Also the
pairs that touch (closer than TOUCH) and the pairs that already overlap at rest by EPS or more (a spring hooked
through its lever, a cam on its shaft without a bore, an inlay in its pocket): those two do not stop each other.
Pairs closer than NEAR count as resting on each other (the order keeps what is built standing on the base plate).
The result does not depend on the order chosen later; it is kept with the md5 of the model files and of this code,
and computed again only when they change."""
import sys, os, json, hashlib
import numpy as np
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tpm_progress import Console, collect

progress = Console("сборка / пути")
import meshes, geom  # noqa: E402

TOUCH = 0.15
NEAR = 0.6         # closer than this: one rests on the other (the case's standoffs keep 0.2 mm off the frame)
web, out = sys.argv[1:3]
progress.note(f"Проверка кэша {out}")
here = os.path.dirname(os.path.abspath(__file__))
h = hashlib.md5()
for f in [os.path.join(web, 'model.json'), os.path.join(web, 'model.bin')] + \
         [os.path.join(here, n) for n in ('meshes.py', 'geom.py', 'facts.py')]:
    h.update(open(f, 'rb').read())
key = h.hexdigest()
if os.path.exists(out):
    try:
        if json.load(open(out, encoding='utf-8')).get('key') == key:
            progress.note("Кэш путей актуален")
            sys.exit(0)
    except ValueError:
        pass

progress.note(f"Загрузка геометрии из {web}")
meta, P = meshes.load(web)
names = [p['n'] for p in meta['parts']]
G = geom.Parts(P)
N = G.n
skip = {i for i, p in enumerate(meta['parts']) if p['k'] == 'ref' and p['n'] == 'paper'}  # the sheet is not a part

# rev. 0.18d: what is computed for a part or a pair is kept by the meshes it reads (tools/rcache.py): a part whose
# mesh did not change, among neighbours whose meshes did not change, is not swept again
import rcache as RC  # noqa: E402
CODE = [os.path.join(here, n) for n in ('meshes.py', 'geom.py', 'facts.py')]
MK = [RC.array_key(v, f) for v, f in P]
PAIR = RC.store('facts_pair', CODE, 'collide / distance, v1')
SWEEP = RC.store('facts_sweep', CODE, 'sweep hits, v1')


def pair_facts(i, j):
    ovl = bool(G.collide(i, j) or G.collide(j, i))
    r = __import__('fcl').DistanceResult()
    return ovl, float(__import__('fcl').distance(G.obj[i], G.obj[j], __import__('fcl').DistanceRequest(), r))


overlap, touch, near = [], [], []
for i in progress.track("Поиск касаний и пересечений", range(N),
                        describe=lambda i: f"{names[i]} · касаний {len(touch)}, пересечений {len(overlap)}"):
    ov = np.all((G.lo[i] <= G.hi + NEAR) & (G.hi[i] >= G.lo - NEAR), axis=1)
    for j in np.nonzero(ov)[0]:
        j = int(j)
        if j <= i or i in skip or j in skip:
            continue
        ovl, dd = PAIR.get((MK[i], MK[j]), lambda: pair_facts(i, j))
        if ovl:
            overlap.append([i, j])
        if dd < TOUCH:
            touch.append([i, j])
        if dd < NEAR:
            near.append([i, j])
S = geom.Sweeper(G, [v for v, f in P], overlap)
present = np.ones(N, bool)
for i in skip:
    present[i] = False


C = meta['C']


def extra(i):
    """the type blocks stand in the band's pockets between radial faces: they come out along their own radius only"""
    nm = names[i]
    if nm.startswith('type block '):
        m = int(nm.split()[-1])
        th = np.radians(-(m - (C['NPOS'] - 1) / 2) * C['STEP_DEG'])
        r = np.array([-np.sin(th), np.cos(th), 0.0])
        return [r, -r]
    return []


OVL_OF = {}
for a_, b_ in overlap:
    OVL_OF.setdefault(a_, set()).add(b_); OVL_OF.setdefault(b_, set()).add(a_)
FAR = 5000.0


def sweep_key(i, d):
    """what a sweep of i along d reads: i's mesh, the meshes of every part in the corridor (i's box drawn out along d),
    the pairs i may pass through (they overlap at rest), the parts left out"""
    lo = np.minimum(G.lo[i], G.lo[i] + FAR * np.asarray(d)) - 1.0
    hi = np.maximum(G.hi[i], G.hi[i] + FAR * np.asarray(d)) + 1.0
    cand = np.nonzero(np.all((G.lo <= hi) & (G.hi >= lo), axis=1) & present)[0]
    h = __import__('hashlib').md5()
    h.update(MK[i].encode()); h.update(np.round(np.asarray(d, float), 6).tobytes())
    for j in cand:
        if j != i:
            h.update(MK[j].encode())
    h.update(repr(sorted(MK[j] for j in OVL_OF.get(i, ()))).encode())
    return h.hexdigest()


def work(i):
    """-> the paths of i, and the sweeps made anew (key, hits) for the store"""
    if i in skip:
        return [], []
    res, new = [], []
    for d in geom.directions(P[i][0]) + extra(i):
        k = sweep_key(i, d)
        hits = SWEEP.map.get(k) if RC.ON else None
        if hits is None:
            hits = sorted({MK[j] for t, j in S.sweep(i, d, present, first=False)})
            new.append((k, hits))
        res.append([[round(float(x), 6) for x in d], hits])
    return res, new


jobs = int(os.environ.get('TPM_JOBS', os.cpu_count() or 1))
progress.note(f"Поиск путей снятия · деталей {N - len(skip)}, процессов {jobs}")
part_ids = sorted(set(range(N)) - skip)
with Pool(jobs) as pool:
    calculated = collect(pool, work, part_ids, progress, "Пути снятия", chunksize=4,
                         describe=lambda i: names[i])
paths = [[] for _ in range(N)]
IX = {}
for j, k in enumerate(MK):
    IX.setdefault(k, []).append(j)
made = 0
for i, (result, new) in zip(part_ids, calculated):
    # the hits are kept as meshes' keys (an index changes when a part is added before it): back to the indices here
    paths[i] = [[d, sorted({j for k in hk for j in IX.get(k, ())})] for d, hk in result]
    SWEEP.merge(dict(new)); made += len(new)
progress.note(f"Путей посчитано заново {made}, взято из кэша {sum(len(p) for p in paths) - made}")
progress.note(f"Найдено направлений {sum(len(p) for p in paths)} · запись {out}")
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
json.dump(dict(key=key, names=names, skip=sorted(skip), overlap=overlap, touch=touch, near=near, paths=paths),
          open(out, 'w', encoding='utf-8'), ensure_ascii=False, separators=(',', ':'))
progress.note(f'Готово · {out}')
