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

overlap, touch, near = [], [], []
for i in progress.track("Поиск касаний и пересечений", range(N),
                        describe=lambda i: f"{names[i]} · касаний {len(touch)}, пересечений {len(overlap)}"):
    ov = np.all((G.lo[i] <= G.hi + NEAR) & (G.hi[i] >= G.lo - NEAR), axis=1)
    for j in np.nonzero(ov)[0]:
        j = int(j)
        if j <= i or i in skip or j in skip:
            continue
        if G.collide(i, j) or G.collide(j, i):
            overlap.append([i, j])
        r = __import__('fcl').DistanceResult()
        dd = __import__('fcl').distance(G.obj[i], G.obj[j], __import__('fcl').DistanceRequest(), r)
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


def work(i):
    if i in skip:
        return []
    res = []
    for d in geom.directions(P[i][0]) + extra(i):
        hits = S.sweep(i, d, present, first=False)
        res.append([[round(float(x), 6) for x in d], sorted({j for t, j in hits})])
    return res


jobs = int(os.environ.get('TPM_JOBS', os.cpu_count() or 1))
progress.note(f"Поиск путей снятия · деталей {N - len(skip)}, процессов {jobs}")
part_ids = sorted(set(range(N)) - skip)
with Pool(jobs) as pool:
    calculated = collect(pool, work, part_ids, progress, "Пути снятия", chunksize=4,
                         describe=lambda i: names[i])
paths = [[] for _ in range(N)]
for i, result in zip(part_ids, calculated):
    paths[i] = result
progress.note(f"Найдено направлений {sum(len(p) for p in paths)} · запись {out}")
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
json.dump(dict(key=key, names=names, skip=sorted(skip), overlap=overlap, touch=touch, near=near, paths=paths),
          open(out, 'w', encoding='utf-8'), ensure_ascii=False, separators=(',', ':'))
progress.note(f'Готово · {out}')
