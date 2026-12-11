"""rev. 0.16f: the springs drawn as helices on the pages (webexport._helix) against the springs of the model: the
helix's box must match the spring's box (to 0.6 mm: a slanted spring's few coils do not quite reach its box -- the
pinch springs, 0.52 mm, are the worst in 0.16f); prints the springs that differ or got no helix.

Usage: python3 -I tools/web/helixcheck.py [--tol MM]"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import types  # noqa: E402
import parts as PT, geo  # noqa: E402

# webexport.py is a script: take only its helix code (from 'import re as _re' to the parts' loop)
_src = open(os.path.join(paths.TOOLS, 'model', 'webexport.py'), encoding='utf-8').read()
WE = types.SimpleNamespace()
_ns = dict(np=np)
exec(_src[_src.index('import re as _re'):_src.index('out_parts, geoms, blob, seen')], _ns)
WE._helix, WE._SPRING_SKIP = _ns['_helix'], _ns['_SPRING_SKIP']

TOL = float(sys.argv[sys.argv.index('--tol') + 1]) if '--tol' in sys.argv else 0.6
bad = 0
for p in PT.build(PT.State()):
    if p.kind != 'buy' or 'spring' not in p.name or WE._SPRING_SKIP.match(p.name):
        continue
    V = np.asarray(geo.to_arrays(p.mesh)[0], float)
    h = WE._helix(V)
    if h is None:
        print('no helix:', p.name); bad += 1; continue
    d = np.abs(np.r_[h[0].min(0) - V.min(0), h[0].max(0) - V.max(0)]).max()
    if d > TOL:
        bad += 1
        print(f'{p.name}: off by {d:.2f} mm; spring {np.round(V.max(0) - V.min(0), 2)}, helix {np.round(h[0].max(0) - h[0].min(0), 2)}')
print('springs that differ:', bad)
sys.exit(1 if bad else 0)
