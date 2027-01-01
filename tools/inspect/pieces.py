"""rev. 0.27: parts that fall into pieces or whose mesh is at fault, with the holes of what sits in them cut as for printing.
Seconds instead of the full build.

Usage: python3 -I tools/inspect/pieces.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import parts as PT, bores, geo  # noqa: E402

ps = [p for p in PT.build(PT.State()) if p.kind != 'ref']; cuts = bores.plan(ps)[0]; bad = 0
for mode in ('stl', 'view'):
    M, _ = bores.apply(ps, cuts, mode)
    for p in ps:
        m = M.get(p.name, p.mesh)
        if m.is_empty():
            print(mode, p.name, 'пуста'); bad += 1; continue
        f = geo.faults(*geo.to_arrays(geo.clean(m))); n = sum(1 for x in m.decompose() if x.volume() > .05)
        if f or (n > 1 and p.kind in ('print', 'cut') and 'set' not in p.name):
            print(mode, p.name, p.kind, 'ошибки сетки:', f, 'кусков:', n); bad += 1
print('замечаний', bad)
