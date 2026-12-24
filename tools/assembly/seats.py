"""ТПМ-2, rev. 0.16b: the shape of every contact the assembly order counts as support (facts.json: touch and near pairs).
Usage: python3 -I seats.py WEB_DIR FACTS_JSON OUT_JSON

A part stands on another only where they really bear on each other: a fit (the pair overlaps at rest: a thread, a
press fit, a spring hooked through), or surfaces that follow each other over a patch at least SEAT mm wide (face on
face, a shaft in its bore, with its clearance). A contact over a line, a point or an edge -- a grub screw's flat end
on a round bail bar, a cam and its follower, two gears, a pawl on its ratchet, a roller on a roller -- carries
motion, not the part: the order may not rest a part on it (it is still a contact for the paths: facts.json).
A seat holds up the part above it; a shaft in a bore and a fit hold both ways; two parts side by side (a vertical
patch) hold each other only where they are fastened (the joints' registry, data/joints.json: plan.py).

Points are sampled on the surface of one part near the other; those within the pair's gap whose normal is opposite
the other's nearest face (within CONFORM_DEG) make the conforming patch. Both ways are tried, the wider patch kept.
Kept with the md5 of facts.json and this code."""
import sys, os, json, hashlib
import numpy as np
import trimesh
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tpm_progress import Console, collect

progress = Console("сборка / опоры")
import meshes  # noqa: E402
import rcache as RC  # noqa: E402

SEAT = 0.8          # mm: the narrower extent of a conforming patch that bears (or a strip twice as long, all conforming)
CONFORM_DEG = 6.0   # normals of the two surfaces opposite within this
TOL_TOUCH, TOL_NEAR = 0.15, 0.65
ENCLOSE_GAP = 120.0  # deg
UP = 0.5             # the patch's normal this far up: the lower part holds the upper one
SAMPLES = 1500

web, facts_path, out = sys.argv[1:4]
progress.note(f'Проверка кэша {out}')
h = hashlib.md5()
for f in (facts_path, os.path.abspath(__file__)):
    h.update(open(f, 'rb').read())
key = h.hexdigest()
if os.path.exists(out):
    try:
        if json.load(open(out, encoding='utf-8')).get('key') == key:
            progress.note("Кэш опор актуален")
            sys.exit(0)
    except ValueError:
        pass

F = json.load(open(facts_path, encoding='utf-8'))
meta, PM = meshes.load(web)
MK = [RC.array_key(v, f) for v, f in PM]          # rev. 0.18d: the meshes' keys
names = [p['n'] for p in meta['parts']]
fi = [names.index(n) if n in names else -1 for n in F['names']]
_tm = {}


def tm(i):
    if i not in _tm:
        if len(_tm) > 12:
            _tm.clear()
        _tm[i] = trimesh.Trimesh(*PM[i], process=False)
    return _tm[i]


def sample_near(a, lo, hi, rng):
    m = tm(a)
    T = m.triangles
    sel = np.all(T.max(1) >= lo, 1) & np.all(T.min(1) <= hi, 1)
    idx = np.nonzero(sel)[0]
    if not len(idx):
        return None
    ar = m.area_faces[idx]
    if ar.sum() <= 0:
        return None
    n = SAMPLES * 12                              # big faces reach far past the other part: keep what is near it
    k = rng.choice(idx, size=n, p=ar / ar.sum())
    u = rng.random((n, 2))
    flip = u.sum(1) > 1
    u[flip] = 1 - u[flip]
    t = T[k]
    X = t[:, 0] + u[:, :1] * (t[:, 1] - t[:, 0]) + u[:, 1:] * (t[:, 2] - t[:, 0])
    inb = np.nonzero(np.all((X >= lo) & (X <= hi), 1))[0][:SAMPLES]
    if not len(inb):
        return None
    return X[inb], m.face_normals[k[inb]]


def encloses(NB, X, Va):
    """b's surface near a faces it from all round one axis and towards it: a is inside b there (a shaft in a bore, a
    pin in a hole -- of a flat part too, a stem in its comb's slot). The axes tried: a's own three and the one b's
    normals are square to; round it the normals (those mostly across it) leave no gap of ENCLOSE_GAP or more, and they
    point at one line (a flat end on a round bar: the bar's normals all point up; a bore round a pin, seen from the
    pin's side: they point away). Low-poly bores and shafts of different facet counts do not follow each other within
    CONFORM_DEG, but they hold all the same"""
    if len(NB) < 6:
        return False
    c0 = Va - Va.mean(0)
    axes = list(np.linalg.svd(c0, full_matrices=False)[2]) + [np.linalg.svd(NB, full_matrices=False)[2][-1]]
    for ax in axes:
        Q = NB - np.outer(NB @ ax, ax)
        ln = np.linalg.norm(Q, axis=1)
        keep = ln > 0.7
        if keep.sum() < 6:
            continue
        Q, Xq = Q[keep] / ln[keep][:, None], X[keep]
        e1 = np.cross(ax, [1, 0, 0] if abs(ax[0]) < 0.9 else [0, 1, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(ax, e1)
        ang = np.sort(np.degrees(np.arctan2(Q @ e2, Q @ e1)))
        if np.diff(np.r_[ang, ang[0] + 360]).max() >= ENCLOSE_GAP:
            continue
        # the point (in the plane square to the axis) the normals' lines pass nearest: least squares
        U = np.c_[Q @ e1, Q @ e2]; Y = np.c_[Xq @ e1, Xq @ e2]
        A = len(U) * np.eye(2) - U.T @ U
        rhs = Y.sum(0) - U.T @ (U * Y).sum(1)
        try:
            c = np.linalg.solve(A, rhs)
        except np.linalg.LinAlgError:
            continue
        v = c - Y
        vn = np.linalg.norm(v, axis=1)
        ok = vn > 1e-6
        if ok.sum() >= 6 and np.median((U[ok] * v[ok]).sum(1) / vn[ok]) > 0.5:
            return True
    return False


def patch_width(a, b, tol, rng):
    """the extents (wide, narrow) of a's surface following b's within tol"""
    lo, hi = tm(b).bounds[0] - tol, tm(b).bounds[1] + tol
    s = sample_near(a, lo, hi, rng)
    if s is None:
        return None
    X, NA = s
    cp, d, tri = trimesh.proximity.closest_point(tm(b), X)
    ok = d <= tol
    if ok.sum() < 3:
        return None
    NB = tm(b).face_normals[tri[ok]]
    enclosed = encloses(NB, X[ok], PM[a][0])
    good = np.degrees(np.arccos(np.clip(-(NA[ok] * NB).sum(1), -1, 1))) < CONFORM_DEG
    C = X[ok][good]
    if len(C) < 3:
        return (0.0, 0.0, 0.0, enclosed, 0.0, False)
    nz = float(np.median(NB[good][:, 2]))          # > 0: b is under a there (b's surface faces up into a)
    Ng = NB[good]
    slot = bool(len(Ng) >= 6 and (Ng @ Ng.T).min() < -0.8)   # b faces a from two opposite sides: a slide in its slot
    C = C - C.mean(0)
    V = np.linalg.svd(C, full_matrices=False)[2]
    return float(np.ptp(C @ V[0])), float(np.ptp(C @ V[1])), float(good.mean()), enclosed, nz, slot


def kind(job):
    """-> (kind, which part holds the other up: 'a', 'b', 'both' or '' -- side by side, nothing holds by itself)"""
    a, b, tol = job
    # rev. 0.18d: the samples' seed from the two meshes, not from their indices: the same pair gives the same answer
    # when parts are added elsewhere (and the answer can be kept by the meshes: tools/rcache.py)
    rng = np.random.default_rng(int(MK[a][:8], 16) ^ int(MK[b][8:16], 16))
    best = None
    for t in sorted({tol, TOL_NEAR}):             # a bore touching at one place surrounds its shaft over its clearance
        for x, y in ((a, b), (b, a)):
            w = patch_width(x, y, t, rng)
            if w is None:
                continue
            if w[3]:
                return 'seat', 'both'
            if t != tol:                              # the patch itself is taken at the pair's own gap
                continue
            if w[5] and w[1] >= SEAT / 2:               # a slide between two faces of b: held to it both ways
                return 'seat', 'both'
            if best is None or (min(w[1], SEAT), w[2]) > (min(best[1], SEAT), best[2]):
                best, under = w, (y if w[4] > UP else x if w[4] < -UP else None)
    if best is None:
        return 'edge', ''
    hold = 'a' if under == a else 'b' if under == b else ''
    if best[1] >= SEAT and best[2] >= 0.6:         # most of what is near follows: not two gears' flanks in passing
        return 'seat', hold
    # a narrow strip where the two surfaces follow each other all over (a thin plate's edge in its slot, an inlay in
    # its window) bears as well; a strip where most of the near surface does not follow (a cam on its follower,
    # a flat end on a round bar) does not
    if best[0] >= 2 * SEAT and best[2] >= 0.8:
        return 'seat', hold
    return ('line' if best[0] >= SEAT else 'point'), ''


fits = {frozenset(p) for p in F['overlap']}
touch = {frozenset(p) for p in F['touch']}
jobs, keys = [], []
progress.note(f"Отбор пар для расчёта опор · соседних пар {len(F['near'])}")
for a, b in F['near']:
    if frozenset((a, b)) in fits or fi[a] < 0 or fi[b] < 0:
        continue
    jobs.append((fi[a], fi[b], TOL_TOUCH if frozenset((a, b)) in touch else TOL_NEAR))
    keys.append([a, b])
jobs_n = int(os.environ.get('TPM_JOBS', 1))     # trimesh's proximity is heavy on memory: one at a time by default
# rev. 0.18d: kept by the two meshes and the tolerance (tools/rcache.py); only the pairs not kept are classified
SEATS = RC.store('seats', [os.path.abspath(__file__)], 'seat kind, v1')
jkey = [(MK[a], MK[b], t) for a, b, t in jobs]
todo = [q for q, k in enumerate(jkey) if not (RC.ON and k in SEATS.map)]
progress.note(f'Пар из кэша {len(jobs) - len(todo)}, классифицируется заново {len(todo)}')
jobs = [jobs[q] for q in todo]
progress.note(f'Классификация опор · пар {len(jobs)}, процессов {jobs_n}')
def pair_name(job):
    return f"{names[job[0]]} / {names[job[1]]}"


if jobs_n > 1:
    with Pool(jobs_n, maxtasksperchild=50) as pool:
        kinds = collect(pool, kind, jobs, progress, "Проверка опор", chunksize=8, describe=pair_name)
else:
    kinds = [kind(j) for j in progress.track('Проверка опор', jobs, describe=pair_name)]
SEATS.merge({jkey[q]: tuple(k) for q, k in zip(todo, kinds)})
kinds = [SEATS.map[k] if RC.ON else None for k in jkey] if RC.ON else kinds
res = [[a, b, 'fit', 'both'] for a, b in F['overlap']] + [k + list(t) for k, t in zip(keys, kinds)]
json.dump(dict(key=key, pairs=res), open(out, 'w', encoding='utf-8'), separators=(',', ':'))
from collections import Counter  # noqa: E402
print('seats:', dict(Counter(r[2] + (':' + r[3] if r[2] == 'seat' else '') for r in res)))
