"""Build the TPM-2 layout model: checks, bill of materials, printable STL, assembly GLB and pictures.
Usage: python3 -I build.py OUT_DIR GEN_DIR"""
import sys, os, json, math, hashlib, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402 rev. 0.16b: all tools/ folders
from tpm_progress import Console

progress = Console("модель")
progress.note("Загрузка данных и модулей модели")
import numpy as np
import trimesh
from manifold3d import Manifold
import params as P
import parts as PT
import geo, checks, render, relief, contacts, strike
import scenarios

out, gen = sys.argv[1:3]
os.makedirs(os.path.join(out, 'stl'), exist_ok=True)
for _f in os.listdir(os.path.join(out, 'stl')):          # no stale files from an earlier revision
    os.remove(os.path.join(out, 'stl', _f))
os.makedirs(os.path.join(out, 'renders'), exist_ok=True)
t0 = time.time()
progress.note(f"Построение деталей в покое · вывод в {out}")
REST = PT.State()
parts = PT.build(REST)
progress.note(f"Построено деталей {len(parts)}")
_empty = [p.name for p in parts if p.mesh.is_empty() or p.mesh.volume() < 1e-6]
assert not _empty, f'empty parts: {_empty}'
# rev. 0.18e: every screw hole of the base has its screw (in 0.17-0.18a twelve had none) -- fasteners.base_check
import fasteners as _FX
_bc = _FX.base_check()
assert not _bc, 'base screws: ' + '; '.join(_bc)

# ------------------------------------------------------------------ checks
progress.note("Проверка пересечений в покое")
rest_int = checks.interferences(parts)
progress.note(f"Пересечений в покое {len(rest_int)}")
# rev. 0.27: the scenarios' report (45 min) is kept by everything the model is made of: a build stopped after it does not run them again
import glob
import rcache as _RC
_src = sorted(f for d_ in ('tools/model/*.py', 'tools/shuttle/*.py', 'data/*.json', 'gen/shuttle/stats.json') for f in glob.glob(os.path.join(paths.ROOT, d_))
              if os.path.basename(f) not in ('build.py', 'contacts.py', 'driven.py', 'strike.py', 'tables.py', 'webexport.py', 'joints.json', 'springs.json', 'numbers.json'))
_scs = _RC.store('scenarios', _src, 'v1')

scen = _scs.get('report', lambda: scenarios.run(verbose=False, progress=progress))
_scs.save()
from memtrim import trim as _free                   # (on 7 GB the export was killed at the GLB)
_free()
nstates = {'shuttle': 11 * 21, 'slide': 3 * 3 * 5, 'carriage': 18, 'keys': 2 * 2 * len(PT.key_list()), 'cycle': 36 * 4, 'marks': (9 + 10) * 3 * 2,
           'escape': len(scenarios.escape_states()),
           'read': 2 * sum(1 for m in range(P.NPOS) for r in range(P.NROWS) if __import__('reader').cell_code(m, r) is not None),
           'idle': 36 * 3, 'height': 3 * 3 + 2 * 3 + 1 + 5}
# rev. 0.9c: contact audit of the driving pairs
cont = contacts.run(progress=progress)
json.dump(cont, open(os.path.join(out, 'contacts.json'), 'w'), ensure_ascii=False, indent=1)
open(paths.tex('tab_contacts.tex'), 'w').write(contacts.tex(cont))
print('contacts', len(cont), 'failed', sum(1 for r in cont if not r['ok']))
# rev. 0.9.2: the blow for every item: chain closed, the ink is the item's own glyph, nothing foreign near the face
strk = strike.run(progress=progress)
json.dump(strk, open(os.path.join(out, 'strike.json'), 'w'), ensure_ascii=False, indent=1)
strike.tex(strk, paths.tex('tab_strike.tex'))
print('strike', len(strk), 'failed', sum(1 for r in strk if not r['ok']))
os.makedirs(os.path.join(out, 'renders'), exist_ok=True)
strike.figure(os.path.join(out, 'renders', 'strike.png'))
# rev. 0.15: the height of the tehta -- values of the font, the audit of the H block, the comparison figure
import heightreport as HR
progress.note("Проверка высоты техт и подготовка рисунка")
_hrows, _hbars, _hk, _hrep = HR.table()
_haud = __import__('heightblock').audit()
json.dump(dict(letters=_hrows, bars=_hbars, k_bar=_hk, report=_hrep, audit=_haud), open(os.path.join(out, 'height.json'), 'w'),
          ensure_ascii=False, indent=1)
print('height', HR.tex(_hrows, _hbars, _hk, _haud, _hrep))
HR.figure(os.path.join(out, 'renders', 'height_compare.png'))
print('rest interferences', len(rest_int), {k: len(v) for k, v in scen.items()}, round(time.time() - t0))
# rev. 0.21a: an overlap stops the build (it was only counted, and the build went on to its end)
_over = [('rest',) + tuple(x) for x in rest_int] + [(k,) + tuple(x) for k, v in scen.items() for x in v]
for x in _over[:40]:
    print('  overlap:', *x)
assert not _over, f'{len(_over)} overlaps'
_nocon = [(r['a'], r['b'], r['title'], r['gap_max'], r['worst']) for r in cont if not r['ok']]
assert not _nocon, f'working contacts not made: {_nocon}'
# rev. 0.27: every motion of the model has something that leads it and something that brings it back
import driven
_drv, _drv_err = driven.audit(parts, cont)
json.dump([dict(mov=m, parts=n, led=a, back=b) for m, n, a, b in _drv], open(os.path.join(out, 'driven.json'), 'w'), ensure_ascii=False, indent=1)
print('driven', len(_drv), 'failed', len(_drv_err))
import sheaths as _SH_                       # rev. 0.27: every housing held at both ends, nothing in its way
_sh_err = _SH_.check(parts)
print('sheaths', len(_SH_.load()), 'failed', len(_sh_err))
for _e in _sh_err:
    print('   ', _e)
assert not _sh_err, 'housings: ' + '; '.join(_sh_err)
assert not _drv_err, 'parts moved by formula alone: ' + '; '.join(_drv_err)
_free()
# ------------------------------------------------------------------ rev. 0.15: holes for the parts that sit in others
import bores, dataclasses
progress.note("Расчёт посадочных отверстий для печатных деталей и вида сборки")
_cuts, _left = bores.plan(parts)
_stl_m, _split_s = bores.apply(parts, _cuts, 'stl')
_view_m, _split_v = bores.apply(parts, _cuts, 'view')
json.dump(dict(cuts=_cuts, left=_left, split=sorted(set(map(tuple, _split_s + _split_v)))), open(os.path.join(out, 'bores.json'), 'w'),
          ensure_ascii=False, indent=1)
_no_rebuild = []
_by0 = {p.name: p for p in parts}
def _rebored(p):
    # rev. 0.16c: a case panel or pillar printed with its silver pieces is rebuilt when only those got holes, too
    inl_names = [n for n in getattr(p.printable, 'inlays', []) if n in _by0]
    if p.name not in _stl_m and not any(n in _stl_m for n in inl_names):
        return p
    q = dataclasses.replace(p, mesh=_stl_m.get(p.name, p.mesh))
    if p.printable is not None:
        if hasattr(p.printable, 'rebuild') and inl_names:
            inls = [_stl_m.get(n, _by0[n].mesh) for n in inl_names]
            q.printable = (lambda f, m, il: (lambda: f(m, il)))(p.printable.rebuild, q.mesh, inls)
        elif hasattr(p.printable, 'rebuild'):
            q.printable = (lambda f, m: (lambda: f(m)))(p.printable.rebuild, _stl_m[p.name])
        else:
            # rev. 0.16b: the laying out found from the part as built (a rigid motion of the same vertices) and put on
            # the part with its holes and bosses
            import fasteners as _F
            base = getattr(p, '_pre', None) or p.mesh
            P0 = p.printable()
            A, B = _F._verts(base), _F._verts(P0)
            Rt = None
            if len(A) == len(B):
                ca, cb = A.mean(0), B.mean(0)
                U_, _s, Vt = np.linalg.svd((A - ca).T @ (B - cb))
                dd = np.sign(np.linalg.det(Vt.T @ U_.T))
                R = Vt.T @ np.diag([1.0, 1.0, dd]) @ U_.T
                t = cb - R @ ca
                if np.abs(A @ R.T + t - B).max() < 0.02:
                    Rt = (R, t)
            if Rt is not None:
                q.printable = (lambda m, Rt: (lambda: _F._moved(m, Rt)))(_stl_m[p.name], Rt)
            else:
                _no_rebuild.append(p.name)
    return q
stl_parts = [_rebored(p) for p in parts]
view_parts = [dataclasses.replace(p, mesh=_view_m[p.name]) if p.name in _view_m else p for p in parts]
# rev. 0.18f: every mesh that leaves the build is cleaned (geo.clean) and checked (geo.faults); the build stops on a fault
MESH_FAULTS = []


def _out_mesh(name, m, scale=1.0):
    """the cleaned mesh of m as arrays, as the file will hold it (float32, in mm * scale); its faults are kept"""
    V, F = geo.to_arrays(geo.clean(m))
    bad = geo.faults((V * scale).astype(np.float32).astype(float) / scale, F)
    if bad:
        MESH_FAULTS.append((name, bad))
    return V, F


def _stop_on_faults(where):
    if MESH_FAULTS:
        for n_, b_ in MESH_FAULTS:
            print('  mesh fault:', where, n_, b_)
        raise SystemExit(f'{where}: {len(MESH_FAULTS)} meshes with faults (geo.faults)')


print('bores: cut', len(_cuts), 'left', len(_left), 'split', len(_split_s) + len(_split_v), 'printables not rebuilt', _no_rebuild)

# ------------------------------------------------------------------ BOM
import stock
stock.check(parts)                  # rev. 0.21a: a bought rod's name is its size
DENS = 1.27e-3      # g/mm3, PETG
bom = {}
for p in stl_parts:
    if p.bom is None:
        continue
    b = bom.setdefault(p.bom, dict(id=p.bom, kind=p.kind, group=p.group, mat=p.mat, note=p.note, qty=0, vol=0.0, names=[]))
    b['qty'] += 1; b['vol'] += p.mesh.volume(); b['names'].append(p.name)

# printable unique shapes (a part may be printed in several pieces)
uniq = {}
for p in stl_parts:
    if p.kind != 'print':
        continue
    pcs = p.printable() if p.printable else p.mesh
    pcs = pcs if isinstance(pcs, list) else [pcs]
    for pi, m in enumerate(pcs):
        V = np.asarray(m.to_mesh().vert_properties)[:, :3]
        Vn = np.round(V - V.min(0), 2)
        Vn = Vn[np.lexsort(Vn.T[::-1])]
        sig = (p.bom, hashlib.md5(Vn.tobytes()).hexdigest())
        if (p.bom or '').startswith('case_seam_'):
            # rev. 0.16b: the seam plates are one shape each kind wherever they sit (the triangulation of the posed
            # plate differs; its size, volume and holes do not)
            sig = (p.bom, round(m.volume(), 0), tuple(np.round(np.sort(V.max(0) - V.min(0)), 1)), len(m.decompose()))
        keep = p.printable is not None and p.bom not in ('comb', 'comb_space')
        u = uniq.setdefault(sig, dict(bom=p.bom, mesh=m, names=[], vol=m.volume(), keep=keep, piece=pi, npcs=len(pcs)))
        u['names'].append(p.name)
print('unique printable shapes', len(uniq))

fit_rows = []
SAFE = lambda t: ''.join(c if (c.isascii() and (c.isalnum() or c in '_+.-')) else '_' for c in t)
# rev. 0.16b: numbers NNDD by the order of assembly, frozen in data/numbers.json (numbering.py)
import numbering
_grp = {p.name: p.group for p in stl_parts}
_key = {sig: numbering.key(u['bom'], u['names'], u['piece'] if u['npcs'] > 1 else 0) for sig, u in uniq.items()}
_num = numbering.assign(sorted(((_key[sig], u['names']) for sig, u in uniq.items()), key=lambda kn: kn[0]), _grp)
numbered_shapes = sorted(uniq.items(), key=lambda kv: _num[_key[kv[0]]])
_name_num = {n: _num[_key[sig]] for sig, u in uniq.items() for n in u['names']}
import supports as _SUP
import partnum
import reader as _RD
_mach = partnum.Machine([(p.name, p.mov, p.mesh) for p in view_parts if p.kind != 'ref'])
# rev. 0.25: the neighbours' numbers on the parts with three printed neighbours or more screwed to them (the base has its own way)
_mates = partnum.mates_of(json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'fasteners.json'), encoding='utf-8')), _name_num, _SUP.is_base)
MATES_PUT = {}
_arr = {}                      # the arrays of the printed parts' meshes in the machine
MARKS = {}                     # {part: [marks in the machine's coordinates]} -> numbers.json
for i, (sig, u) in enumerate(progress.track("Нумерация и экспорт STL", numbered_shapes,
                                           describe=lambda row: row[1]['names'][0])):
    num_ = _num[_key[sig]]
    m = u['mesh']
    marks = where = None
    if u['bom'] in ('keycap', 'spacebar'):          # the cap's rear face, hidden from the typist: the top has the legend
        k_ = partnum.place(m, num_, only=(0, 1, 0))
        marks, where = [k_] if k_ else [], 'rear' if k_ else None
    elif u['bom'].startswith('base_tile_'):
        # a tile of the base: the numbers by its screws and its own (supports.tile_labels), printed with its top face on
        # the bed (the flattest face carries the parts and the shift's carriages)
        marks, where = _SUP.tile_labels(int(u['bom'].rsplit('_', 1)[1]), _name_num), 'bottom'
        _flip = np.diag([1.0, -1.0, -1.0])
        m = m.rotate((180, 0, 0)); marks = [partnum.moved(k, _flip, np.zeros(3)) for k in marks]
        u['keep'] = True
    elif u['bom'].startswith('code_comb_'):          # no room for a number: notches, as many as the comb's place on the ring
        marks, where = [_RD.comb_notches(int(u['bom'].rsplit('_', 1)[1]))], 'notches'
    rot, dims, fits = checks.bed_fit(m, keep_up=u['keep'])
    lay = lambda q: q.rotate((rot[0], rot[1], 0)).rotate((0, 0, rot[2]))
    mm = lay(m)
    b = mm.bounding_box(); mm = mm.translate((-b[0], -b[1], -b[2]))
    if marks:
        E_ = np.asarray(lay(Manifold.tetrahedron()).to_mesh().vert_properties)[:, :3].astype(float)     # the same turn as a matrix
        T_ = np.asarray(Manifold.tetrahedron().to_mesh().vert_properties)[:, :3].astype(float)
        R_ = np.round(np.linalg.lstsq(T_, E_, rcond=None)[0].T, 9)
        marks = [partnum.moved(k, R_, -np.array(b[:3])) for k in marks]
    VF_ = geo.to_arrays(mm)
    for n_ in u['names']:
        if n_ not in _arr:
            _arr[n_] = geo.to_arrays(next(p.mesh for p in stl_parts if p.name == n_))
    laid = [partnum.register(*VF_, *_arr[n_]) for n_ in u['names']]
    assert all(laid), f"{u['names'][0]}: the printed piece is not found in the machine"
    if marks is None:
        k_ = partnum.place(mm, num_, _mach.judge(u['names'], laid, u['bom'].startswith('case')))
        marks, where = ([k_], partnum.side(k_)) if k_ else ([], None)
    if len(u['names']) == 1 and u['names'][0] in _mates:
        n_ = u['names'][0]; R_m, t_m = laid[0]
        at_ = {q: [(np.asarray(p, float) - t_m) @ R_m for p in ps_] for q, ps_ in _mates[n_].items()}
        if u['npcs'] > 1:                 # printed in pieces: the screws of this one
            b_ = np.array(mm.bounding_box()).reshape(2, 3)
            at_ = {q: [p for p in ps_ if (p > b_[0] - 4).all() and (p < b_[1] + 4).all()] for q, ps_ in at_.items()}
            at_ = {q: ps_ for q, ps_ in at_.items() if ps_ and q not in MATES_PUT.get(n_, ())}
        more, miss_ = partnum.place_mates(mm, marks, at_, _mach.judge([n_], laid, u['bom'].startswith('case')), num_)
        marks = list(marks) + more
        MATES_PUT.setdefault(n_, set()).update(set(at_) - set(miss_))
    mm = partnum.cut(mm, marks)
    for n_, Rt_ in zip(u['names'], laid):
        own = [n_] + list(getattr(_by0[n_].printable, 'inlays', []))
        for k in (partnum.moved(k, *Rt_) for k in marks):
            MARKS.setdefault(n_ if len(own) == 1 else partnum.carrier(k, [(p.name, p.mesh) for p in view_parts if p.name in own]), []).append(k)
    # rev. 0.16c: slivers of no volume that a cut along a coinciding face may leave are dropped; a closed cavity (a
    # shell of negative volume) is a fault as a second body is
    _cs = mm.decompose()
    assert not any(c.volume() < -bores.SLIVER for c in _cs), f'{u["names"][0]}: a closed cavity'
    _cs = [c for c in _cs if c.volume() > bores.SLIVER]
    bodies = len(_cs)
    assert bodies == 1, f'{u["names"][0]}: {bodies} bodies'
    mm = _cs[0]
    base = SAFE(u['names'][0].replace(' ', '_'))
    suf = f"_p{u['piece'] + 1}" if u['npcs'] > 1 else ''
    fn = f"{num_}_{SAFE(u['bom'])}__{base}{suf}" + (f"_x{len(u['names'])}" if len(u['names']) > 1 else '') + '.stl'
    V, F = _out_mesh(fn, mm)
    trimesh.Trimesh(V, F, process=False).export(os.path.join(out, 'stl', fn))
    fit_rows.append(dict(num=num_, file=fn, bom=u['bom'], qty=len(u['names']), dims=[round(float(d), 1) for d in dims], fits=bool(fits),
                         vol=round(float(u['vol']), 0), mass=round(float(u['vol']) * DENS, 1), first=u['names'][0], names=u['names'],
                         number_on=where, bodies=bodies))
_stop_on_faults('stl')
print('base tiles: labels without room:', _SUP.LABEL_MISS or 'none')
json.dump(fit_rows, open(os.path.join(out, 'printable.json'), 'w'), ensure_ascii=False, indent=1)
json.dump({n: [dict(k, A=[[round(float(x), 6) for x in r] for r in k['A']]) for k in ks] for n, ks in sorted(MARKS.items()) if ks},
          open(os.path.join(out, 'numbers.json'), 'w'), ensure_ascii=False, separators=(',', ':'))
MATES_MISS = {n: sorted(set(m) - MATES_PUT.get(n, set())) for n, m in _mates.items() if set(m) - MATES_PUT.get(n, set())}
json.dump(dict(parts=len(_mates), all=sum(map(len, _mates.values())), put=sum(sum(k['t'][0][0] == 'v' for k in ks) for ks in MARKS.values()), miss=dict(sorted(MATES_MISS.items()))),
          open(os.path.join(out, 'mates.json'), 'w'), ensure_ascii=False, indent=1)
print('neighbours\' numbers:', sum(sum(k['t'][0][0] == 'v' for k in ks) for ks in MARKS.values()), 'on', sum(any(k['t'][0][0] == 'v' for k in ks) for ks in MARKS.values()),
      'parts of', len(_mates), '; without room:', MATES_MISS or 'none')
_bare = [(r['num'], r['first'], r['dims']) for r in fit_rows if not r['number_on'] and sorted(r['dims'])[1] >= 25]
print('numbers:', sum(1 for r in fit_rows if r['number_on'] not in (None, 'notches')), 'of', len(fit_rows), 'files; without a number and 25 mm or more both ways:', len(_bare))
for r in _bare:
    print('   ', *r)


# rev. 0.16a: the parts cut from stock and the bought ones get STL files too, in their own folders (gen/model/stl_cut,
# gen/model/stl_buy): one file per shape (parts of one shape share it, _xN in the name), in the assembly's orientation
# with the corner at the origin (a shape turned by right angles in another place is the same file), without numbers (they are not printed); the holes of the parts sitting in them are cut
# as in the printed ones. Bought parts are drawn as the model has them (springs as their envelope, screws without
# threads): a reference for the size and the place, not a drawing of the part. The list: stock_parts.json.
import itertools
_ROT24 = [np.array(Pm, float) * np.array(sg, float)[:, None] for Pm in (np.eye(3)[list(q)] for q in itertools.permutations(range(3)))
          for sg in itertools.product((1, -1), repeat=3) if round(np.linalg.det(np.array(Pm) * np.array(sg)[:, None])) == 1]
assert len(_ROT24) == 24


def _sig(V):
    Vn = np.round(V - V.min(0), 2) + 0.0
    return hashlib.md5(Vn[np.lexsort(Vn.T[::-1])].tobytes()).hexdigest()


# rev. 0.16c: one file per shape, whatever the triangulation and however the part is turned in the machine (a pin of a
# comb at another angle, a bracket whose faces another cut split differently): the two surfaces laid on their principal
# axes and matched by a proper rotation only (a left and a right bent rod stay two files), checked point by point
import trimesh as _tm
from scipy.spatial import cKDTree as _KD
SAME_TOL = 0.05                  # mm: farthest a point of one surface may be from the other


def _frame(mesh):
    """the mesh's centre of mass, principal axes (columns, right-handed) and moments"""
    c = mesh.center_mass
    I = mesh.moment_inertia
    w, E = np.linalg.eigh(I)
    if np.linalg.det(E) < 0:
        E[:, 2] = -E[:, 2]
    return c, E, w


def _rotations(w):
    """proper rotations of the principal frame worth trying: the four sign flips; round an axis of symmetry (two equal
    moments) every 2 degrees, too"""
    flips = [np.diag(d) for d in ((1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1))]
    rel = lambda a, b: abs(a - b) / max(abs(a), abs(b), 1e-9)
    out = list(flips)
    for k in range(3):
        i, j = [x for x in range(3) if x != k]
        if rel(w[i], w[j]) < 2e-3:              # axis k unique, the plane (i, j) symmetric: turn round k
            for a in np.radians(np.arange(2.0, 360.0, 2.0)):
                R = np.eye(3)
                R[i, i] = R[j, j] = math.cos(a); R[i, j] = -math.sin(a); R[j, i] = math.sin(a)
                out += [R @ F for F in flips]
    return out


def _canon_tm(M):
    """rev. 0.18d: the mesh with its vertices and triangles in a canonical order: the surface samples below are drawn
    face by face, so the same shape with its triangles in another order gave other samples, and a shape near the
    tolerance (a turned part faceted at another phase: the governor weights) was one file or two by chance"""
    V, F = np.asarray(M.vertices, float), np.asarray(M.faces, np.int64)
    order = np.lexsort(V.T[::-1])
    inv = np.empty(len(order), np.int64)
    inv[order] = np.arange(len(order))
    F2 = inv[F]
    k = np.argmin(F2, axis=1)
    F2 = np.take_along_axis(F2, (k[:, None] + np.arange(3)[None, :]) % 3, 1)
    return _tm.Trimesh(V[order], F2[np.lexsort(F2.T[::-1])], process=False)


def _same_shape(A, B):
    """A, B: trimesh meshes. True if B is A turned (a proper rotation) and moved, within SAME_TOL"""
    A, B = _canon_tm(A), _canon_tm(B)
    if abs(A.volume - B.volume) > 1e-3 * max(A.volume, 1.0) or abs(A.area - B.area) > 1e-3 * max(A.area, 1.0):
        return False
    ca, Ea, wa = _frame(A)
    cb, Eb, wb = _frame(B)
    if np.abs(wa - wb).max() > 2e-3 * max(np.abs(wa).max(), 1e-9):
        return False
    Pa = (_tm.sample.sample_surface(A, 1500, seed=1)[0] - ca) @ Ea       # A's points in its principal frame
    best, bR = None, None
    kd_b = _KD((_tm.sample.sample_surface(B, 4000, seed=2)[0] - cb) @ Eb)
    for R in _rotations(wa):
        d, _ = kd_b.query(Pa @ R.T, k=1)
        m = float(np.percentile(d, 95))
        if best is None or m < best:
            best, bR = m, R
    if best is None or best > 3.0:
        return False
    # exact: A's points against B's surface, B's against A's, in the best pose
    Bt = _tm.Trimesh(((np.asarray(B.vertices) - cb) @ Eb) @ bR, B.faces, process=False)
    At = _tm.Trimesh((np.asarray(A.vertices) - ca) @ Ea, A.faces, process=False)
    _, d1, _ = _tm.proximity.closest_point(Bt, Pa)
    pb = (_tm.sample.sample_surface(B, 1500, seed=3)[0] - cb) @ Eb @ bR
    _, d2, _ = _tm.proximity.closest_point(At, pb)
    return max(float(d1.max()), float(d2.max())) <= SAME_TOL


FAST_NAME = __import__('re').compile(r'^(screw|grub|insert|nut|T-nut|washer|bracket) (M\d|ST|2\.2)')   # fasteners.py, feet.py (not the code's set screws of the keys)


def _export_kind(kind, sub, pick=lambda p: True):
    progress.note(f'Экспорт STL · {kind} → {sub}')
    d = os.path.join(out, sub)
    os.makedirs(d, exist_ok=True)
    for _f in os.listdir(d):
        os.remove(os.path.join(d, _f))
    groups = {}                                   # (bom, volume) -> [shape dicts]
    for p in stl_parts:
        if p.kind != kind or p.bom is None or p.mesh.is_empty() or not pick(p):
            continue
        V, F = geo.to_arrays(p.mesh)
        T = _tm.Trimesh(V, F, process=False)
        key = (p.bom, round(float(T.volume), 0))
        L = groups.setdefault(key, [])
        sig = min(_sig(V @ R.T) for R in _ROT24)     # the same shape turned by right angles: exact, cheap
        for u in L:
            if u['sig'] == sig or _same_shape(u['tm'], T):
                u['names'].append(p.name)
                break
        else:
            L.append(dict(bom=p.bom, mesh=p.mesh, tm=T, sig=sig, names=[p.name], mat=p.mat, note=p.note, vol=p.mesh.volume()))
    rows, used = [], set()
    for u in sorted((u for L in groups.values() for u in L), key=lambda u: (u['bom'], u['names'][0])):
        b = u['mesh'].bounding_box()
        mm = u['mesh'].translate((-b[0], -b[1], -b[2]))
        fn = f"{SAFE(u['bom'])}__{SAFE(u['names'][0].replace(' ', '_'))}" + (f"_x{len(u['names'])}" if len(u['names']) > 1 else '')
        k = 2
        while fn in used:
            fn = f"{fn}_{k}"; k += 1
        used.add(fn)
        # rev. 0.16b: a part cut from stock is one piece too (the lock comb's slots had cut it into 47 teeth); a bought
        # one may be a set (two guide rods, the ring's dowels)
        if kind == 'cut':
            _cs = [c for c in mm.decompose() if abs(c.volume()) > bores.SLIVER]
            assert not any(c.volume() < 0 for c in _cs), f"{u['names'][0]}: a closed cavity"
            _nb = len(_cs)
            assert _nb == 1, f"{u['names'][0]}: {_nb} bodies"
            mm = _cs[0]
        V, F = _out_mesh(sub + '/' + fn, mm)
        trimesh.Trimesh(V, F, process=False).export(os.path.join(d, fn + '.stl'))
        rows.append(dict(file=fn + '.stl', bom=u['bom'], qty=len(u['names']), names=u['names'], mat=u['mat'], note=u['note'],
                         dims=[round(float(b[3] - b[0]), 1), round(float(b[4] - b[1]), 1), round(float(b[5] - b[2]), 1)]))
    return rows
# rev. 0.16c: the fasteners (screws, inserts, nuts, T-nuts, washers, angle brackets, set screws of fasteners.py and
# feet.py) in a folder of their own, gen/model/stl_fast; the other bought parts stay in stl_buy
stock = dict(cut=_export_kind('cut', 'stl_cut'), buy=_export_kind('buy', 'stl_buy', lambda p: not FAST_NAME.match(p.name)),
             fast=_export_kind('buy', 'stl_fast', lambda p: bool(FAST_NAME.match(p.name))))
_stop_on_faults('stl of stock parts')
json.dump(stock, open(os.path.join(out, 'stock_parts.json'), 'w'), ensure_ascii=False, indent=1)
print('stl of stock parts: cut', len(stock['cut']), 'buy', len(stock['buy']), 'fasteners', len(stock['fast']))
# rev. 0.12a: the device is a decal (data/device/*.svg), not parts: no colour files
import shutil
shutil.rmtree(os.path.join(out, 'stl', 'device'), ignore_errors=True)
# rev. 0.9c: assembly sheets and the table of part numbers
import assembly
FONT_B = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'fonts', 'PT_Sans-Web-Bold.ttf')
progress.note("Подготовка сборочных листов и таблицы номеров")
asm = assembly.sheets(view_parts, fit_rows, os.path.join(out, 'renders'), FONT_B, progress=progress)
json.dump(asm, open(os.path.join(out, 'assembly.json'), 'w'), ensure_ascii=False, indent=1)
grp_of = {p.name: p.group for p in parts}
TT = lambda t: t.replace('_', '\\_').replace('&', '\\&').replace('#', '\\#')
with open(paths.tex('tab_part_numbers.tex'), 'w') as f_:
    for r in fit_rows:
        where = {'top': 'сверху', 'bottom': 'снизу', 'side': 'сбоку', 'rear': 'сзади', 'notches': 'насечки', None: '—'}[r['number_on']]
        g_ = assembly.TITLES.get(grp_of.get(r['first'], ''), '')
        f_.write(f"{r['num']} & \\texttt{{\\footnotesize {TT(r['first'])}}} & {r['qty']} & {g_} & {where} \\\\\n")
print('assembly sheets', len(asm), round(time.time() - t0))
print('stl written', round(time.time() - t0))

# ------------------------------------------------------------------ GLB of the assembly
parts = view_parts          # rev. 0.15: from here on (the assembly, the pictures at rest) with the holes cut
progress.note("Экспорт сборочной модели GLB")
del _mach, _arr, laid
_free()
scene = trimesh.Scene()
# rev. 0.18f: the colour is a material's (glTF: baseColorFactor is linear, the palette is sRGB; as vertex colours, which
# glTF takes for linear, the model came out too light), and the sheet of paper is left out: it is no part of the machine
def _linear(c):
    c = np.asarray(c, float) / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


_mats = {}
for p in parts:
    if p.name == 'paper':
        continue
    V, F = _out_mesh(p.name, partnum.cut(p.mesh, MARKS.get(p.name, [])), 1e-3)          # with its number
    if len(F) == 0:
        continue
    if p.color not in _mats:
        _mats[p.color] = trimesh.visual.material.PBRMaterial(name='rgb_%02x%02x%02x' % tuple(p.color), metallicFactor=0.0, roughnessFactor=0.7,
                                                             baseColorFactor=[float(x) for x in _linear(p.color)] + [1.0])
    tm = trimesh.Trimesh(V / 1000.0, F, process=False)
    tm.visual = trimesh.visual.TextureVisuals(material=_mats[p.color])
    scene.add_geometry(tm, node_name=p.name, geom_name=p.name)
_stop_on_faults('glb')
def _exact_colours(glb):
    """trimesh keeps a material's colour in 8 bits, too coarse for a dark linear one: the exact numbers put into the file"""
    import struct
    n = struct.unpack('<I', glb[12:16])[0]
    J = json.loads(glb[20:20 + n])
    want = {m.name: [round(float(x), 6) for x in _linear(c)] + [1.0] for c, m in _mats.items()}
    for m in J['materials']:
        m['pbrMetallicRoughness']['baseColorFactor'] = want[m['name']]
    t = json.dumps(J, separators=(',', ':')).encode()
    t += b' ' * (-len(t) % 4)
    rest = glb[20 + n:]
    return struct.pack('<4sII', b'glTF', 2, 20 + len(t) + len(rest)) + struct.pack('<I4s', len(t), b'JSON') + t + rest


with open(os.path.join(out, 'tpm2_assembly.glb'), 'wb') as f_:
    f_.write(_exact_colours(scene.export(file_type='glb')))

# rev. 0.18c: the pictures are drawn by tools/docs/modelpictures.py (a rule of their own in the Makefile: a change
# of a picture no longer rebuilds the model)

# ------------------------------------------------------------------ numbers for the document
# rev. 0.18e: what the STL files say (how many parts got a number, where) is not here but in printable.json (tables.py
# counts it there): model.json is read by the physics and the order of assembly, and a change of the numbers' font
# alone ran them all again
num = dict(parts=len(parts), unique_print=len(uniq), rest_interferences=len(rest_int), contacts=len(cont),
           contacts_failed=sum(1 for r in cont if not r['ok']), strike=len(strk), strike_failed=sum(1 for r in strk if not r['ok']),
           scen={k: len(v) for k, v in scen.items()}, nstates=nstates,
           footprint=[2 * P.FRAME_X, P.FRAME_Y1 - P.FRAME_Y0],
           height=round(max(p.mesh.bounding_box()[5] for p in parts), 1),
           extent=[[round(float(min(p.mesh.bounding_box()[i] for p in parts)), 1) for i in range(3)],
                   [round(float(max(p.mesh.bounding_box()[i + 3] for p in parts)), 1) for i in range(3)]],
           case_parts=sum(1 for p in parts if p.group == 'case' and p.kind == 'print'),
           case_inlays=sum(1 for p in parts if p.group == 'case' and p.kind == 'inlay'),
           case_mass_g=round(sum(p.mesh.volume() for p in parts if p.group == 'case') * DENS, 0),
           case_extent=[[round(float(min(p.mesh.bounding_box()[i] for p in parts if p.group == 'case')), 1) for i in range(3)],
                        [round(float(max(p.mesh.bounding_box()[i + 3] for p in parts if p.group == 'case')), 1) for i in range(3)]],
           device_colours=len(__import__('case').decal_meshes()), inscription=__import__('case').info(),
           print_mass_g=round(sum(b['vol'] for b in bom.values() if b['kind'] == 'print') * DENS, 0),
           not_fit=[r['file'] for r in fit_rows if not r['fits']])
# rev. 0.16b: the fasteners built (fasteners.py)
import fasteners as _FS
_F = _FS.load()
_fp = [p for p in parts if p.name.startswith(_FS.PREFIX) and not p.name.startswith('case seam plate')]
num['fast'] = dict(entries=len(_F.get('fasteners', [])), parts=len(_fp),
                   screws=sum(1 for p in _fp if p.name.startswith('screw')), inserts=sum(1 for p in _fp if p.name.startswith('insert')),
                   tnuts=sum(1 for p in _fp if p.name.startswith('T-nut')), nuts=sum(1 for p in _fp if p.name.startswith('nut')),
                   brackets=sum(1 for p in _fp if p.name.startswith('bracket')), grubs=sum(1 for p in _fp if p.name.startswith('grub')),
                   plates=len(_F.get('plates', [])), ears=sum(len(e.get('ears', [])) for e in _F.get('fasteners', [])),
                   pressed=len(_F.get('pressed', [])), redundant=len(_F.get('redundant', [])), fails=len(_F.get('fails', [])))
# rev. 0.16c: the table of the joints with no room is written by tables.py (with what is proposed for each)
json.dump(dict(numbers=num, bom=list(bom.values()), rest=rest_int, scen=scen), open(os.path.join(out, 'model.json'), 'w'),
          ensure_ascii=False, indent=1)
print(json.dumps(num, ensure_ascii=False, indent=1))
progress.note(f"Готово · отчёт {os.path.join(out, 'model.json')}")
