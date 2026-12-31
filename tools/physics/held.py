# -*- coding: utf-8 -*-
"""rev. 0.26: is every part held? A part that nothing holds stops the build.

    python3 tools/physics/held.py [out.json]        (make physics, after stage 1)

Stage 1 lists the bodies its supports leave free (mobility: the twists no support stops); until 0.26 the list was only printed, and
the drive bails of the selection unit hung on one pin while their formula moved them. Here each such twist is tried on the model: the
body is shifted along it (or turned about it) both ways until a stiff part stops it. A play of up to PLAY mm (TURN degrees) with a stop at
either end is a play; no stop is a fault, unless the body is round about that very axis, or OK says what holds it."""
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, '..'), os.path.join(HERE, '..', 'model')]
import paths                                 # noqa: E402
import parts as PT, bores                    # noqa: E402
from manifold3d import Manifold, OpType      # noqa: E402

PLAY, TURN = 1.5, 12.0
SOFT = re.compile(r'\bcord\b(?! (hanger|frame))|spring|wire anchor|wire end|sheath |^ribbon$|^paper$|tape$|tape return')        # these give: they are no stop
OK = {}                                      # {part: what holds it that the model does not show}


def moved(m, kind, d, c, q):
    if kind == 'сдвиг':
        return m.translate(tuple(q * d))
    a = math.radians(q); x, y, z = d; k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]]); R = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
    return m.transform(np.c_[R, c - R @ c])


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'physics', 'held.json')
    S = json.load(open(os.path.join(paths.ROOT, 'gen', 'physics', 'stage1.json'), encoding='utf-8'))
    ps = PT.build(PT.State())
    view, _ = bores.apply(ps, json.load(open(os.path.join(paths.MODEL, 'bores.json'), encoding='utf-8'))['cuts'], 'view')
    M = {p.name: view.get(p.name, p.mesh) for p in ps if p.kind != 'ref'}
    B = {n: np.array(m.bounding_box()) for n, m in M.items()}
    rows = []; bad = []
    for x in S['mobility']:
        own = set(x['parts'])
        for t in x['twists']:
            if t['harmless']:
                continue
            d = np.array(t['d'], float); d /= np.linalg.norm(d); kind = t['kind']
            if kind != 'сдвиг' and abs(t.get('pitch_mm') or 0.0) > 1e3:           # a screw of so steep a pitch is a shift
                kind = 'сдвиг'
            lim, step = (PLAY, 0.1) if kind == 'сдвиг' else (TURN, 1.0)
            m = Manifold.batch_boolean([M[n] for n in own if n in M], OpType.Add); b = np.array(m.bounding_box())
            c = np.array(t['p_mm'], float) if t.get('p_mm') is not None and kind != 'сдвиг' else (b[:3] + b[3:]) / 2
            near = [n for n in M if n not in own and not SOFT.search(n) and (B[n][:3] < b[3:] + 4).all() and (B[n][3:] > b[:3] - 4).all()]
            v0 = {n: (m ^ M[n]).volume() for n in near}; stop = []
            for s in (1, -1):
                got = None
                for q in np.arange(step, lim + step / 2, step):
                    w = moved(m, kind, d, c, s * q)
                    hit = next((n for n in near if (w ^ M[n]).volume() - v0[n] > 0.02), None)
                    if hit:
                        got = (round(float(q), 1), hit); break
                stop.append(got)
            round_ = kind != 'сдвиг' and min((m - moved(m, kind, d, c, q)).volume() for q in (15.0, 17.0, 30.0)) < 0.08 * m.volume()
            why = 'упоры' if all(stop) else 'круглая' if round_ else next((OK[n] for n in own if n in OK), None)
            rows.append(dict(parts=sorted(own), kind=kind, d=[round(float(v), 3) for v in d], stops=stop, why=why))
            if why is None:
                bad.append(rows[-1])
    json.dump(dict(rows=rows, bad=len(bad)), open(out, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(f'held: free twists of stage 1 tried {len(rows)}; without a stop {len(bad)}')
    for r in bad:
        print('  not held:', ', '.join(r['parts'][:4]), '·', r['kind'], r['d'], '· stops', r['stops'])
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
