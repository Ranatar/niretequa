# -*- coding: utf-8 -*-
"""rev. 0.23: the whole machine in one STEP: every part of both stages in its place, with its name and colour, in the groups of the
model (the page's own: carriage, shuttle, motor ...).

    python3 tools/step/assembly.py [step_dir]        (make step; reads what stepout.py and printed.py wrote, builds nothing anew)

Out: tpm2.step.zip (not kept in the repository: make step writes it), assembly.json."""
import collections
import json
import multiprocessing as mp
import os
import re
import sys
import tempfile
import zipfile

import numpy as np
from OCP.BRep import BRep_Builder
from OCP.Interface import Interface_Static
from OCP.Message import Message
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TCollection import TCollection_ExtendedString as Ext
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool
from OCP.gp import gp_Trsf

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, '..')]
import paths                                 # noqa: E402


def solids(s):
    e = TopExp_Explorer(s, TopAbs_SOLID); out = []
    while e.More():
        out.append(e.Current()); e.Next()
    return out


def read(f):
    r = STEPControl_Reader(); r.ReadFile(f); r.TransferRoots(); ss = solids(r.OneShape())
    if len(ss) == 1:
        return ss[0]
    c = TopoDS_Compound(); b = BRep_Builder(); b.MakeCompound(c)
    for s in ss:
        b.Add(c, s)
    return c


def count(f):
    return len(solids(read(f)))


def freed():
    """rev. 0.25: what the kernel let go of goes back to the system: the text of the file needs the room"""
    import ctypes
    import gc
    gc.collect(); ctypes.CDLL('libc.so.6').malloc_trim(0)


def main():
    reader = mp.get_context('fork').Pool(1)              # started while there is little to copy
    ms = Message.DefaultMessenger_s() if hasattr(Message, 'DefaultMessenger_s') else Message.DefaultMessenger()
    for x in list(ms.Printers()):
        ms.RemovePrinter(x)
    d = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'step'); A, B = (json.load(open(os.path.join(d, f))) for f in ('step.json', 'printed.json'))
    places = [('a', *x) for x in A['places']] + [('b', *x) for x in B['places']]; groups = collections.defaultdict(list)
    for p in places:
        groups[p[3]].append(p)
    doc = TDocStd_Document(Ext('MDTV-XCAF')); XCAFApp_Application.GetApplication_s().InitDocument(doc); tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); paint = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    STEPControl_Writer(); Interface_Static.SetCVal_s('write.step.schema', 'AP214IS'); Interface_Static.SetCVal_s('write.step.unit', 'MM')
    Interface_Static.SetIVal_s('write.surfacecurve.mode', int(any(r['full'] for r in B['files'])))
    root = tool.NewShape(); TDataStd_Name.Set_s(root, Ext('TPM-2')); label = {}; want = 0
    with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(os.path.join(d, 'printed-parts.zip')) as Z:
        def form(k, fn, col):
            key = (k, fn, tuple(col))
            if key not in label:
                f = os.path.join(d, 'parts', fn) if k == 'a' else Z.extract(fn, tmp); s = read(f); lab = tool.AddShape(s, False); TDataStd_Name.Set_s(lab, Ext(fn[:-5]))
                paint.SetColor(lab, Quantity_Color(*[c / 255 for c in col], Quantity_TOC_sRGB), XCAFDoc_ColorType.XCAFDoc_ColorGen); label[key] = (lab, len(solids(s)))
            return label[key]
        for g in sorted(groups):
            node = tool.NewShape(); TDataStd_Name.Set_s(node, Ext(g))
            for k, name, fn, _, col, R, o in groups[g]:
                lab, n = form(k, fn, col); T = gp_Trsf(); T.SetValues(*[float(x) for i in range(3) for x in (*R[3 * i:3 * i + 3], o[i])])
                TDataStd_Name.Set_s(tool.AddComponent(node, lab, TopLoc_Location(T)), Ext(name)); want += n
            tool.UpdateAssemblies(); TDataStd_Name.Set_s(tool.AddComponent(root, node, TopLoc_Location()), Ext(g))
        tool.UpdateAssemblies(); f = os.path.join(tmp, 'tpm2.step')
        w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True); w.Transfer(doc, STEPControl_AsIs)
        # rev. 0.25: the document is not needed any more, only what the writer made of it: both with the file's text did not fit in 8 GB
        label.clear(); root = node = lab = None; doc.Main().ForgetAllAttributes(True); tool = paint = doc = None; freed()
        w.Write(f); del w; freed()
        # read back in a process of its own
        back = dict(solids=reader.apply(count, (f,))); assert back['solids'] == want, (back, want)
        with open(f, encoding='utf8', errors='replace') as F:
            names = sum(1 for x in F if 'NEXT_ASSEMBLY_USAGE_OCCURRENCE' in x)
        z = zipfile.ZipInfo('tpm2.step', (2026, 12, 28, 0, 0, 0)); z.compress_type = zipfile.ZIP_DEFLATED
        with zipfile.ZipFile(os.path.join(d, 'tpm2.step.zip'), 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as Y, Y.open(z, 'w') as W, open(f, 'rb') as F:
            while True:
                x = F.read(1 << 22)
                if not x:
                    break
                W.write(x)
        size = os.path.getsize(f)
    parts = len({re.sub(r' · \d+$', '', p[1]) for p in places})
    rep = dict(parts=parts, occurrences=names, solids=want, read_back=back, groups={g: len(v) for g, v in sorted(groups.items())}, step_mb=round(size / 1e6, 1), zip_mb=round(os.path.getsize(os.path.join(d, 'tpm2.step.zip')) / 1e6, 1))
    json.dump(rep, open(os.path.join(d, 'assembly.json'), 'w'), indent=1, ensure_ascii=False); print('assembly:', rep)


if __name__ == '__main__':
    main()
