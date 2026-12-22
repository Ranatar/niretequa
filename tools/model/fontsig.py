"""rev. 0.17a: the signature of what a font set is built and checked against -- the shuttle's blocks and combs, the
reading head, the hammer, the ribbon, the sheet and the roller at the print point, and the code of the chain. The font
sets' reports depend on this file (Makefile), not on the whole model: a change of the escapement or the case does not
rebuild 31 sets any more. The file is rewritten only when the signature changes, so make sees it as new only then.

Usage: python3 -I tools/model/fontsig.py OUT"""
import os, sys, hashlib
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import parts as PT, params as P, geo  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = [os.path.join(HERE, f) for f in ('typeblocks.py', 'strike.py', 'heights.py', 'heightblock.py',
                                         'fontset.py')] + \
    sorted(os.path.join(paths.TOOLS, 'font', f) for f in os.listdir(os.path.join(paths.TOOLS, 'font')) if f.endswith('.py'))
# the print point's neighbourhood: the hammer, the ribbon, the sheet and the roller that a blow meets
BOX = (-40.0, 40.0, P.AXIS_Y + 30.0, 80.0, P.ZP - 45.0, P.ZP + 45.0)
NAMES = ('type block', 'code comb', 'comb pin', 'shuttle', 'font ring', 'feeler', 'hammer', 'ribbon')


def main(out):
    h = hashlib.md5()
    for f in CODE:
        if os.path.exists(f):
            h.update(open(f, 'rb').read())
    for p in sorted(PT.build(PT.State()), key=lambda q: q.name):
        if p.name.startswith(('reading', 'read ', 'head ', 'screw ', 'insert ', 'nut ', 'grub ', 'T-nut ', 'washer ', 'sheath ', 'shift cable', 'hammer lock')):   # rev. 0.18a: the hammer's lock is no part of a blow   # the head's body, the fasteners (renumbered by every plan), the housings
            continue
        b = p.mesh.bounding_box()
        near = all(b[i] < BOX[2 * i + 1] and b[i + 3] > BOX[2 * i] for i in range(3))
        if not (p.name.startswith(NAMES) or near):
            continue
        m = p.mesh
        if p.name.startswith('feeler '):            # rev. 0.17a: what reads -- the strip in front of its yoke (not the yoke's holes)
            m = m ^ geo.box(-10, 10, P.AXIS_Y + 20.0, 0.0, 0.0, 400.0)
        V, F = geo.to_arrays(m)
        h.update(p.name.encode())
        h.update(np.round(np.asarray(V, float), 3).tobytes())
        h.update(np.asarray(F, np.int64).tobytes())
    sig = h.hexdigest()
    old = open(out).read().strip() if os.path.exists(out) else None
    if old != sig:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        open(out, 'w').write(sig + '\n')
        print(f'font sets: the shuttle\'s signature changed ({sig[:10]}): the sets will be rebuilt')
    else:
        print('font sets: the shuttle\'s signature is the same: the sets stand')


if __name__ == '__main__':
    main(sys.argv[1])
