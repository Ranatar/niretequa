# -*- coding: utf-8 -*-
"""rev. 0.22: the second stage of OpenCascade: the printed parts (and the metal the first stage could not turn on a lathe) as exact
bodies.

    python3 tools/step/printed.py [out_dir] [name pattern]      (make step; needs cadquery-ocp)

The builder of the model is not touched: shadow.py writes down what operations it calls, exact.py does the same operations in
OpenCascade with true circles. Every body is then held against the model twice:
  * the same operations with eight times the sides (exact.fine): the volume and the area must agree;
  * points of that finer mesh must lie on the surface of the exact body.
A body that does not pass is not written: it is named in printed.json.

Out: printed.step.zip (all of them in place, with names and colours), printed-parts.zip (a file per shape, in the place it has in the
machine), printed.json (what is where, how it was checked, what was not written and why)."""
import collections
import json
import multiprocessing as mp
import os
import re
import signal
import sys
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

SOFT = ('СВМПЭ', 'войлок', 'полиэфир')
SKIP = ('spring', 'bowden_housing')                                              # wound or soft
LIMIT = 900                                  # s for one part
DV, DA, OFF = (-1e-3, 4e-3), 4e-3, 0.025                    # up to 4e-3 more: what a wire of 64 sides still loses
JOBS, VIEW, TMP = [], {}, None


def points(m, n=60):
    M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float)
    return V[np.random.default_rng(1).choice(len(V), min(n, len(V)), replace=False)]


def quiet():
    from OCP.Message import Message
    ms = Message.DefaultMessenger_s() if hasattr(Message, 'DefaultMessenger_s') else Message.DefaultMessenger()
    for x in list(ms.Printers()):
        ms.RemovePrinter(x)


def written(s, f):
    """the body into a file and back: (needs its curves on the surfaces too?, worst volume, broken bodies)"""
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.Interface import Interface_Static
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
    STEPControl_Writer()                                                               # makes the settings known: before it they are lost
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS'); Interface_Static.SetCVal_s('write.step.unit', 'MM')
    a = np.sort([exact.props(x)[0] for x in exact.solids(s)])
    for full in (0, 1):                                                                # without them the file is half as long
        Interface_Static.SetIVal_s('write.surfacecurve.mode', full)
        w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(f)
        rd = STEPControl_Reader(); rd.ReadFile(f); rd.TransferRoots(); got = exact.solids(rd.OneShape()); b = np.sort([exact.props(x)[0] for x in got])
        worst = float(np.abs(b / a - 1).max()) if len(a) == len(b) else 9.0; broken = sum(not BRepCheck_Analyzer(x).IsValid() for x in got)
        if worst < 1e-4 and not broken:
            break
    return full, worst, broken


def one(i):
    from OCP.BRepTools import BRepTools
    p = JOBS[i]; m = VIEW.get(p.name, p.mesh); t0 = time.time(); r = dict(name=p.name, i=i)

    def bell(*a):
        raise TimeoutError(f'{LIMIT} s')
    signal.signal(signal.SIGALRM, bell); signal.alarm(LIMIT)
    try:
        if p.bom == 'device_relief':                    # a ready mesh in the model: its parts are drawn anew, and held against that very mesh
            import case
            import device_exact
            whole = p.mesh; lo = np.asarray(whole.bounding_box())[:3]; s = device_exact.build(case.DEV_SINK, lo)
            for turn in (0.0, 0.7):                     # the exact body in the place of the mesh, then the same cuts for the screws
                for smooth in (True, False):
                    whole.t.memo['occ', turn, smooth] = (s, {})
            s, rep = exact.build(m.t, m); r.update(exact.check(s, m.t, m)); pts = device_exact.drawn(points(m, 10 ** 9), case.DEV_SINK, lo)
            r['cuts'] = [round(whole.volume() - m.volume(), 3), round(exact.props(whole.t.memo['occ', 0.0, True][0])[0] - r['vol'], 3)]
            assert abs(r['cuts'][0] - r['cuts'][1]) < 0.05 * abs(r['cuts'][0]) + 0.01, r['cuts']
        else:
            s, rep = exact.build(m.t, m); r.update(exact.check(s, m.t, m)); pts = points(exact.fine(m.t))
        r['facets'] = rep; r['off'] = stepout.off(s, pts); r['surf'] = stepout.surfaces(s)
        BRepTools.Write_s(s, os.path.join(TMP, f'{i}.brep'))
        quiet(); r['full'], r['back'], r['broken'] = written(s, os.path.join(TMP, f'{i}.step'))
    except Exception as e:
        r['error'] = f'{type(e).__name__}: {e}'[:200]
    signal.alarm(0); r['s'] = round(time.time() - t0, 1)
    m.t.memo.clear(); return r


def fails(r):
    if 'error' in r:
        return r['error']
    if not r['valid']:
        return 'тело с ошибками'
    if r['bodies'] != r['own']:
        return f"тел {r['bodies']}, а в модели {r['own']}"
    if not DV[0] < r['dv'] < DV[1]:
        return f"объём {r['dv']:+.5f}"
    if r['back'] > 1e-3 or r['broken']:
        return f"из файла читается с ошибкой: объём {r['back']:.1e}, негодных тел {r['broken']}"
    if abs(r['da']) > DA:
        return f"поверхность {r['da']:+.5f}: шов внутри сетки?"
    if r['off'] > OFF:
        return f"точка в стороне на {r['off']:.4f} мм"
    return None


def main():
    global JOBS, VIEW, TMP
    from tpm_progress import Console
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.Interface import Interface_Static
    from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
    from OCP.TCollection import TCollection_ExtendedString as Ext
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS_Shape
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool
    from OCP.gp import gp_Trsf, gp_Vec
    quiet()
    pr = Console('STEP: печатные')
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'step'); pat = sys.argv[2] if len(sys.argv) > 2 else ''
    ps = PT.build(PT.State()); VIEW, _ = bores.apply(ps, json.load(open(os.path.join(paths.ROOT, 'gen', 'model', 'bores.json')))['cuts'], 'view')
    lathe = json.load(open(os.path.join(out, 'step.json')))['left']            # what the first stage left
    lathe = {n for v in lathe.values() for n in v['names']}
    JOBS = [p for p in ps if re.search(pat, p.name) and p.mat not in SOFT and not any(k in (p.bom or '') for k in SKIP)
            and (p.kind in ('print', 'inlay') or p.kind in ('buy', 'cut') and p.name in lathe)]
    left = {p.name: 'витая или гибкая' for p in ps if p.kind in ('print', 'inlay', 'buy', 'cut') and any(k in (p.bom or '') for k in SKIP)}
    JOBS.sort(key=lambda p: p.name); got = [None] * len(JOBS); t0 = time.time()
    with tempfile.TemporaryDirectory() as TMP_:
        TMP = TMP_
        with mp.Pool(max(1, os.cpu_count() or 1), maxtasksperchild=30) as pool:
            for n, r in enumerate(pool.imap_unordered(one, range(len(JOBS)), 1)):
                got[r['i']] = r; pr.count('Тела', n + 1, len(JOBS), r['name'], every=50)
        STEPControl_Writer()                                                           # makes the settings known: before it they are lost
        Interface_Static.SetCVal_s('write.step.schema', 'AP214IS'); Interface_Static.SetCVal_s('write.step.unit', 'MM')
        Interface_Static.SetIVal_s('write.surfacecurve.mode', int(any(r.get('full') for r in got)))
        d = os.path.join(TMP, 'printed'); os.makedirs(d)
        doc = TDocStd_Document(Ext('MDTV-XCAF')); XCAFApp_Application.GetApplication_s().InitDocument(doc)
        tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); paint = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
        root = tool.NewShape(); TDataStd_Name.Set_s(root, Ext('TPM-2 printed')); forms = {}; rows = []; bodies = 0; volume = []
        for p, r in zip(JOBS, got):
            why = fails(r)
            if why:
                left[p.name] = why; continue
            s = TopoDS_Shape(); BRepTools.Read_s(s, os.path.join(TMP, f"{r['i']}.brep"), BRep_Builder())
            m = VIEW.get(p.name, p.mesh); M = m.to_mesh(); V = np.asarray(M.vert_properties)[:, :3].astype(float); o = V.min(0)
            q = np.round((V - o), 2) + 0.0; key = (p.bom, len(V), round(r['vol'], 2), tuple(p.color or ()), np.unique(q, axis=0).tobytes())
            if key not in forms:                                           # the same shape elsewhere, only moved: one file
                fn = re.sub(r'[^A-Za-z0-9._+-]', '_', p.name) + '.step'
                os.replace(os.path.join(TMP, f"{r['i']}.step"), os.path.join(d, fn))
                lab = tool.AddShape(s, False); TDataStd_Name.Set_s(lab, Ext(p.name))
                c = [x / 255 for x in (p.color or (150, 150, 150))[:3]]
                paint.SetColor(lab, Quantity_Color(*c, Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorGen)
                row = dict(file=fn, bom=p.bom, kind=p.kind, n=0, names=[], volume=round(r['vol'], 3), dv=round(r['dv'], 6), over_mesh=round(1 / (1 + r['mesh']), 4),
                           off_mm=round(r['off'], 5), full=r['full'], surfaces=r['surf'], facets=r['facets'], **({'cuts': r['cuts']} if 'cuts' in r else {}))
                forms[key] = (lab, o, row); rows.append(row)
            lab, o0, row = forms[key]; row['n'] += 1; row['names'].append(p.name); bodies += r['bodies']; volume += [exact.props(x)[0] for x in exact.solids(s)]
            T = gp_Trsf(); T.SetTranslation(gp_Vec(*map(float, o - o0)))
            c = tool.AddComponent(root, lab, TopLoc_Location(T)); TDataStd_Name.Set_s(c, Ext(p.name))
        tool.UpdateAssemblies(); pr.note('пишу общий файл') if hasattr(pr, 'note') else None
        f = os.path.join(TMP, 'printed.step')
        w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True); w.Transfer(doc, STEPControl_AsIs); w.Write(f)
        rd = STEPControl_Reader(); rd.ReadFile(f); rd.TransferRoots(); sh = rd.OneShape()
        from OCP.BRepCheck import BRepCheck_Analyzer
        got_ = exact.solids(sh); a, b = (np.sort(x) for x in ([exact.props(x)[0] for x in got_], volume))
        assert len(a) == len(b) == bodies, (len(a), len(b), bodies)
        back = dict(solids=len(a), volume=round(float(a.sum()), 2), worst=round(float(np.abs(a / b - 1).max()), 7), broken=sum(not BRepCheck_Analyzer(x).IsValid() for x in got_))
        assert back['worst'] < 1e-3 and not back['broken'], back
        for zn, files in (('printed.step.zip', [f]), ('printed-parts.zip', [os.path.join(d, r['file']) for r in rows])):
            with zipfile.ZipFile(os.path.join(out, zn), 'w') as Z:
                for g in files:                                            # without the time in the header: the same parts, the same bytes
                    text = re.sub(rb"(FILE_NAME\('[^']*',)'[^']*'", rb"\1'2026-12-27T00:00:00'", open(g, 'rb').read(), count=1)
                    z = zipfile.ZipInfo(os.path.basename(g), (2026, 12, 27, 0, 0, 0)); z.compress_type = zipfile.ZIP_DEFLATED
                    Z.writestr(z, text, compresslevel=9)
    n = sum(r['n'] for r in rows)
    rep = dict(shapes=len(rows), parts=n, bodies=bodies, read_back=back, by_kind=dict(collections.Counter(k for r in rows for k in [r['kind']] * r['n'])),
               surfaces=dict(sum((collections.Counter({k: v * r['n'] for k, v in r['surfaces'].items()}) for r in rows), collections.Counter())),
               faceted=[r['file'] for r in rows if r['facets']], worst=dict(dv=max((abs(r['dv']) for r in rows), default=0), off_mm=max((r['off_mm'] for r in rows), default=0)),
               files=rows, left=dict(sorted(left.items())))
    json.dump(rep, open(os.path.join(out, 'printed.json'), 'w'), indent=1, ensure_ascii=False)
    json.dump(got, open('/tmp/printed_raw.json', 'w'), default=str) if os.environ.get('TPM_RAW') else None
    print(f"printed: {n} parts, {len(rows)} shapes, {bodies} bodies in {time.time() - t0:.0f} s; in facets {len(rep['faceted'])}; not written {len(left)}")
    for k, v in collections.Counter(left.values()).items():
        print('  left:', v, k, '--', next(n for n, w in left.items() if w == k))


if __name__ == '__main__':
    main()
