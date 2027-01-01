# -*- coding: utf-8 -*-
"""rev. 0.22, 0.23: the second stage of OpenCascade: every part the first stage (stepout.py, bodies off a lathe) did not take: the
printed ones, the inlays, rails, profiles, gears, springs, housings, cords.

    python3 tools/step/printed.py [out_dir] [name pattern | --only NAME]      (make step; needs cadquery-ocp; --only: one body put into what is written)

The builder of the model is not touched: shadow.py writes down what operations it calls, exact.py does the same operations in
OpenCascade with true circles, curves.py brings the font's own curves and true involutes, wound.py winds the springs' wire. Every body
is then held against the model:
  * the same operations with eight times the sides (exact.fine): the volume and the area must agree;
  * points of that finer mesh must lie on the surface of the exact body;
  * its box must be the part's box in the model to within BOX (rev. 0.23);
  * no curve may be left as a chain of narrow flat sides: exact.facets counts the edges between them (rev. 0.23);
  * the file is read back: as many bodies, the same volumes, none broken.
A wound spring is only a tube in the model, so for it there are its box, one sound body and the file. A body that does not pass is not
written: it is named in printed.json.

Out: printed-parts.zip (a file per shape, in the place it has in the machine), printed.json (what is where, how it was checked, what
was not written and why). assembly.py puts them together with the first stage's into one file."""
import collections
import hashlib
import json
import multiprocessing as mp
import os
import re
import signal
import sys
import shutil
import tempfile
import time
import zipfile

os.environ['TPM_RCACHE'] = '0'; os.environ['TPM_BMEMO'] = '0'
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'model'), os.path.join(HERE, '..')]
import shadow
shadow.install()
import geo                                   # noqa: E402,F401
import paths                                 # noqa: E402
shadow.hooks()
import numpy as np                           # noqa: E402
import bores                                 # noqa: E402
import exact                                 # noqa: E402
import parts as PT                           # noqa: E402
import stepout                               # noqa: E402
import wound                                 # noqa: E402

LIMIT = 3600                                 # s for one part
DV, DA, OFF, BOX = 2e-3, 2e-3, 0.025, 0.1
FACETS = 24                                  # narrow flat neighbours a part may keep (the joints of a thickened letter's strokes)
# where more is right, and why
LOOSE_BOX = {'back link': (0.65, 'кромка ушка: в модели отверстие в шаровой головке гранёное, тонкий край срезан раньше'),
             'back link spring': (0.6, 'виток не доходит до угла короткой трубки')}
LOOSE_FACETS = {'cycle stop arm': (640, 'торцевой кулачок задан 288 ступенями по 1,25°'), 'case device relief': (300, 'грани камней и звёзд: так и задуманы'), 'case left wall 2 inlay': (160, 'рисунок Древ: мелкие изломы'), 'case right wall 2 inlay': (160, 'рисунок Древ: мелкие изломы')}
JOBS, VIEW, TMP, SPEC = [], {}, None, {}


def points(m, n=60):
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float)
    return V[np.random.default_rng(1).choice(len(V), min(n, len(V)), replace=False)]


def quiet():
    from OCP.Message import Message
    ms = Message.DefaultMessenger_s() if hasattr(Message, 'DefaultMessenger_s') else Message.DefaultMessenger()
    for x in list(ms.Printers()):
        ms.RemovePrinter(x)


def shown(got, box, v0):
    """what a program that reads the file draws (a net 0.02 mm fine), None or what is wrong with it: a face without a net, a net that
    runs out of the body, a volume the coarseness does not explain (rev. 0.23: some stars were filled whole, clock springs' turns ran together)"""
    N = [exact.net(x, 0.02, 0.2) for x in got]; v, a, bare_ = (sum(n[k] for n in N) for k in (0, 1, 2))
    if bare_:
        return f'граней без сетки: {bare_}'
    if min(n[0] for n in N) <= 0 or abs(v - v0) > min(0.025 * a, 0.2 * v0) + 1e-3:
        return f'сетка просмотра: объём {v:.3f} вместо {v0:.3f}'
    if any((n[3][:3] < box[:3] - 0.1).any() or (n[3][3:] > box[3:] + 0.1).any() for n in N):
        return 'сетка просмотра выходит за тело'
    return None


def written(s, f, vol):
    """the body into a file and back: (needs its curves on the surfaces too?, worst volume, broken bodies, what a viewer would draw wrong)"""
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.Interface import Interface_Static
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
    STEPControl_Writer()                                                               # makes the settings known: before it they are lost
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS'); Interface_Static.SetCVal_s('write.step.unit', 'MM')
    a = np.sort([exact.rough(x) for x in exact.solids(s)])
    for full in (0, 1):                                                                # without them the file is half as long
        Interface_Static.SetIVal_s('write.surfacecurve.mode', full)
        w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(f)
        rd = STEPControl_Reader(); rd.ReadFile(f); rd.TransferRoots(); got = exact.solids(rd.OneShape()); b = np.sort([exact.rough(x) for x in got])
        worst = float(np.abs(b / a - 1).max()) if len(a) == len(b) else 9.0; broken = sum(not BRepCheck_Analyzer(x).IsValid() for x in got)
        if worst < 1e-3 and not broken:
            wrong = shown(got, exact.box(s), vol)
            if not wrong:
                break
        else:
            wrong = None
    return full, worst, broken, wrong


def bare(t):
    return bare(t.kids[0]) if t.op == 'move' else t


def has(t, op):
    return t.op == op or any(has(k, op) for k in t.kids)


def one(i):
    p = JOBS[i]; m = VIEW.get(p.name, p.mesh); t0 = time.time(); r = dict(name=p.name, i=i); exact.STAT.clear()

    def bell(*a):
        raise TimeoutError(f'{LIMIT} s')
    signal.signal(signal.SIGALRM, bell); signal.alarm(LIMIT)
    try:
        what = wound.wind(p, SPEC.get(p.name)) if 'spring' in (p.bom or '') and p.kind == 'buy' and not p.name.startswith('governor leaf') else None
        if what:                                         # only its box is in the model
            from OCP.BRepCheck import BRepCheck_Analyzer
            s = exact.solid(p.mesh.t, {}); v = exact.rough(s)
            r.update(wound=what, valid=bool(BRepCheck_Analyzer(s).IsValid()), bodies=len(exact.solids(s)), own=1, vol=v, dv=0.0, da=0.0, mesh=0.0, facets={}, off=0.0); m = p.mesh
        elif bare(m.t).op == 'sweep':                    # a housing, a cord: one long smooth tube
            from OCP.BRepCheck import BRepCheck_Analyzer
            s = exact.solid(m.t, {}); f = exact.fine(m.t).volume(); v = exact.meshed(s, 0.01, 0.2)[0]
            r.update(soft=True, valid=bool(BRepCheck_Analyzer(s).IsValid()), bodies=len(exact.solids(s)), own=1, vol=v, dv=v / f - 1, da=0.0, mesh=m.volume() / v - 1, facets={}, off=0.0)
        elif p.bom == 'device_relief':                   # a ready mesh in the model: its parts are drawn anew, and held against that very mesh
            import case
            import device_exact
            whole = p.mesh; lo = np.asarray(whole.bounding_box())[:3]; s = device_exact.build(case.DEV_SINK, lo)
            for turn in (0.0, 0.7, exact.SINGLY):                     # the exact body in the place of the mesh, then the same cuts for the screws
                for smooth in (True, False):
                    for true in (True, False):
                        whole.t.memo['occ', turn, smooth, true] = (s, {})
            v0 = exact.volume(s); s, rep = exact.build(m.t, m); r.update(exact.check(s, m.t, m)); pts = device_exact.drawn(points(m, 10 ** 9), case.DEV_SINK, lo)
            r['cuts'] = [round(whole.volume() - m.volume(), 3), round(v0 - r['vol'], 3)]; r['facets'] = rep; r['off'] = stepout.off(s, pts)
            assert abs(r['cuts'][0] - r['cuts'][1]) < 0.05 * abs(r['cuts'][0]) + 0.02, r['cuts']
        else:
            s, rep = exact.build(m.t, m); r.update(exact.check(s, m.t, m)); r['facets'] = rep; r['soft'] = has(m.t, 'sweep') or p.mat in ('СВМПЭ', 'полиэфир')
            r['off'] = 0.0 if r['soft'] else stepout.off(s, points(exact.fine(m.t)))
        r['narrow'] = exact.facets(s); r['box'] = float(np.abs(exact.box(s) - np.asarray(m.bounding_box())).max());
        if r['box'] > BOX:                               # rev. 0.27: the kernel takes the box of a bent tube's face by its poles, outside it: then by the net
            N_ = np.array([exact.net(x, 0.02, 0.2)[3] for x in exact.solids(s)]); r['box'] = min(r['box'], float(np.abs(np.r_[N_[:, :3].min(0), N_[:, 3:].max(0)] - np.asarray(m.bounding_box())).max()))
        r['contours'] = dict(exact.STAT)
        r['surf'] = stepout.surfaces(s)
        quiet(); r['full'], r['back'], r['broken'], r['shown'] = written(s, os.path.join(TMP, f'{i}.step'), r['vol'])
    except Exception as e:
        r['error'] = f'{type(e).__name__}: {e}'[:200]
    signal.alarm(0); r['s'] = round(time.time() - t0, 1)
    exact.forget(m.t); exact.forget(p.mesh.t); return r


def fails(r):
    if 'error' in r:
        return r['error']
    if not r['valid']:
        return 'тело с ошибками'
    if r['bodies'] != r['own']:
        return f"тел {r['bodies']}, а в модели {r['own']}"
    k = 30 if r.get('soft') else 4 if r['name'] == 'case device relief' else 1        # a smooth tube against a chain of straight ones; a relief against its own coarse mesh
    if abs(r['dv']) > k * DV:
        return f"объём {r['dv']:+.5f}"
    if r['back'] > 1e-3 or r['broken']:
        return f"из файла читается с ошибкой: объём {r['back']:.1e}, негодных тел {r['broken']}"
    if r['shown']:
        return r['shown']
    if abs(r['da']) > k * DA:
        return f"поверхность {r['da']:+.5f}: шов внутри сетки?"
    if r['off'] > OFF:
        return f"точка в стороне на {r['off']:.4f} мм"
    clock = 'band' in (r.get('wound') or {})
    if r['box'] > (1.6 if clock else 0.55 if r.get('wound') else LOOSE_BOX.get(r['name'], (BOX,))[0]):
        return f"габарит в стороне на {r['box']:.3f} мм"
    if r['narrow'] > max(LOOSE_FACETS.get(r['name'], (0,))[0], FACETS):
        return f"кривая гранями: {r['narrow']}"
    return None


def run(jobs, view, spec, out, stem, pr):
    """the bodies of the jobs into out/stem-parts.zip; the report's rows, the places, what was not written"""
    global JOBS, VIEW, TMP, SPEC
    VIEW, SPEC = view, spec; like = {}; left = {}; every = sorted(jobs, key=lambda p: p.name)
    for p in every:                                      # the same shape elsewhere, only moved: made once
        M = VIEW.get(p.name, p.mesh).to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float); o = V.min(0)
        like.setdefault((p.bom, len(V), tuple((p.color or ())[:3]), np.unique(np.round(V - o, 2) + 0.0, axis=0).tobytes()), []).append((p, o))
    like = list(like.values()); JOBS = [g[0][0] for g in like]; got = [None] * len(JOBS)
    with tempfile.TemporaryDirectory() as TMP_:
        TMP = TMP_
        with mp.Pool(max(1, os.cpu_count() or 1), maxtasksperchild=12) as pool:
            for n, r in enumerate(pool.imap_unordered(one, range(len(JOBS)), 1)):
                got[r['i']] = r; pr.count('Тела', n + 1, len(JOBS), r['name'], every=50)
        rows = []; places = []; os.makedirs(out, exist_ok=True)
        with zipfile.ZipFile(os.path.join(out, stem + '-parts.zip'), 'w') as Z:
            for g, r in zip(like, got):
                p, o0 = g[0]; why = fails(r)
                if why:
                    left.update({q.name: why for q, _ in g}); continue
                fn = re.sub(r'[^A-Za-z0-9._+-]', '_', p.name) + '.step'; col = [int(x) for x in (p.color or (150, 150, 150))[:3]]
                # without the time in the header: the same parts, the same bytes
                text = re.sub(rb"(FILE_NAME\('[^']*',)'[^']*'", rb"\1'2026-12-28T00:00:00'", open(os.path.join(TMP, f"{r['i']}.step"), 'rb').read(), count=1)
                z = zipfile.ZipInfo(fn, (2026, 12, 28, 0, 0, 0)); z.compress_type = zipfile.ZIP_DEFLATED; Z.writestr(z, text, compresslevel=9)
                rows.append(dict(file=fn, bom=p.bom, kind=p.kind, n=len(g), names=[q.name for q, _ in g], bodies=r['bodies'], volume=round(r['vol'], 3), dv=round(r['dv'], 6), over_mesh=round(1 / (1 + r['mesh']), 4), off_mm=round(r['off'], 5),
                                 box_mm=round(r['box'], 4), narrow=r['narrow'], full=r['full'], surfaces=r['surf'], facets=r['facets'], **{k: r[k] for k in ('cuts', 'wound', 'contours') if r.get(k)}))
                places += [[q.name, fn, q.group, col, [1, 0, 0, 0, 1, 0, 0, 0, 1], [round(float(x), 6) for x in o - o0]] for q, o in g]
    json.dump(got, open(os.environ['TPM_RAW'], 'w'), default=str) if os.environ.get('TPM_RAW') else None
    return rows, places, left


def model_sig():
    """what the bodies were made from: the model's own assembly (stale.py compares it)"""
    f = os.path.join(paths.ROOT, 'gen', 'model', 'tpm2_assembly.glb')
    return hashlib.sha256(open(f, 'rb').read()).hexdigest() if os.path.exists(f) else None


def summary(rows, left):
    n = sum(r['n'] for r in rows)
    return dict(shapes=len(rows), parts=n, bodies=sum(r['bodies'] * r['n'] for r in rows), by_kind=dict(collections.Counter(k for r in rows for k in [r['kind']] * r['n'])),
                surfaces=dict(sum((collections.Counter({k: v * r['n'] for k, v in r['surfaces'].items()}) for r in rows), collections.Counter())),
                contours=dict(sum((collections.Counter(r.get('contours') or {}) for r in rows), collections.Counter())),
                worst=dict(dv=max((abs(r['dv']) for r in rows), default=0), off_mm=max((r['off_mm'] for r in rows), default=0),
                           box_mm=max((r['box_mm'] for r in rows if 'wound' not in r and r['names'][0] not in LOOSE_BOX), default=0), narrow=max((r['narrow'] for r in rows), default=0)),
                narrow={r['file']: r['narrow'] for r in rows if r['narrow']}, left=dict(sorted(left.items())))


def merged(old, rows, places, left, out, tmp):
    """rev. 0.24: one body made anew (--only NAME) among the others as they are, in the archive and in the report"""
    assert len(rows) == 1 and rows[0]['n'] == 1 and not left, left
    fn = rows[0]['file']; was, = [r for r in old['files'] if r['file'] == fn]; assert was['names'] == rows[0]['names']
    a, b, c = os.path.join(out, 'printed-parts.zip'), os.path.join(tmp, 'printed-parts.zip'), os.path.join(tmp, 'new.zip')
    with zipfile.ZipFile(a) as A, zipfile.ZipFile(b) as B, zipfile.ZipFile(c, 'w') as C:
        for i in A.infolist():
            z = zipfile.ZipInfo(i.filename, i.date_time); z.compress_type = zipfile.ZIP_DEFLATED
            C.writestr(z, (B if i.filename == fn else A).read(i.filename), compresslevel=9)
    shutil.move(c, a); files = [rows[0] if r['file'] == fn else r for r in old['files']]
    return dict(model=model_sig(), all_parts=old['all_parts'], first_stage=old['first_stage'], **summary(files, {}), files=files,
                places=[places[0] if p[0] == places[0][0] else p for p in old['places']])


def main():
    from tpm_progress import Console
    import springlegs, springhooks
    pr = Console('STEP: остальные'); t0 = time.time()
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'step'); only = '--only' in sys.argv; pat = sys.argv[-1] if len(sys.argv) > 2 else ''
    tmp = tempfile.mkdtemp() if only else out
    ps = PT.build(PT.State()); view, _ = bores.apply(ps, json.load(open(os.path.join(paths.ROOT, 'gen', 'model', 'bores.json')))['cuts'], 'view')
    # the numbers debossed into the printed parts (partnum.py), cut before the bodies are made: they are checked with them
    import partnum
    marks = json.load(open(os.path.join(paths.ROOT, 'gen', 'model', 'numbers.json')))
    view = dict(view, **{p.name: partnum.cut(view.get(p.name, p.mesh), marks[p.name]) for p in ps if p.name in marks})
    first = json.load(open(os.path.join(out, 'step.json'))); have = {re.sub(r' · \d+$', '', x[0]) for x in first['places']}
    jobs = [p for p in ps if p.kind != 'ref' and p.name not in have and (p.name == pat if only else re.search(pat, p.name))]
    rows, places, left = run(jobs, view, dict(springlegs.load(), **springhooks.specs(ps)), tmp, 'printed', pr)
    rep = dict(model=model_sig(), all_parts=sum(p.kind != 'ref' for p in ps), first_stage=len(have), **summary(rows, left), files=rows, places=places)
    if only:
        rep = merged(json.load(open(os.path.join(out, 'printed.json'))), rows, places, left, out, tmp)
    json.dump(rep, open(os.path.join(out, 'printed.json'), 'w'), indent=None, separators=(',', ':'), ensure_ascii=False)
    print(f"printed: {rep['parts']} parts, {len(rows)} shapes, {rep['bodies']} bodies in {time.time() - t0:.0f} s; with the first stage {rep['parts'] + len(have)} of {rep['all_parts']}; not written {len(left)}")
    for k, v in left.items():
        print('  left:', k, '--', v)
    if left and not pat:
        raise SystemExit('STEP: не все детали прошли проверку')


if __name__ == '__main__':
    main()
