# -*- coding: utf-8 -*-
"""rev. 0.23: the swap sets of the shuttle as exact bodies: 11 type blocks and 11 code combs of one font, where they stand in the
machine, the blocks with the holes of their screws.

    TPM_FONT=<id> python3 tools/step/fontstep.py [out_dir]          (make step-fonts [SETS="..."]; out: gen/step/fonts/<id>-parts.zip, <id>.json)"""
import hashlib
import json
import os
import sys
import time

sys.path[:0] = [os.path.dirname(os.path.abspath(__file__))]
import printed as PR                          # its imports put the exact kernel under the builder
import bores
import paths
import parts as PT

PR.FACETS = 120                               # some fonts are drawn in short straight sides themselves (Mazarbul: 141 shallow corners between them in its own outlines), or have sides so close that smooth ones will not do (Greifswalder)


def stl_sig(fid):
    """the set's printed files: stale.py compares it"""
    d = os.path.join(paths.ROOT, 'gen', 'fonts', fid, 'stl'); h = hashlib.sha256()
    for f in sorted(os.listdir(d)) if os.path.isdir(d) else []:
        h.update(f.encode()); h.update(open(os.path.join(d, f), 'rb').read())
    return h.hexdigest()


def main():
    from tpm_progress import Console
    fid = os.environ.get('TPM_FONT', 'alcarin'); out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.ROOT, 'gen', 'step', 'fonts'); t0 = time.time()
    ps = PT.build(PT.State()); mine = [p for p in ps if p.name.startswith(('type block ', 'code comb '))]
    cuts = [c for c in json.load(open(os.path.join(paths.ROOT, 'gen', 'model', 'bores.json')))['cuts'] if c['host'] in {p.name for p in mine}]
    view, _ = bores.apply(ps, cuts, 'view'); assert len(mine) == 22, len(mine)
    import partnum                                  # the numbers and the notches of the set's printed files (fontset.py)
    marks = json.load(open(os.path.join(paths.ROOT, 'gen', 'fonts', fid, 'marks.json'), encoding='utf-8'))
    view = dict(view, **{p.name: partnum.cut(view.get(p.name, p.mesh), marks[p.name]) for p in mine})
    rows, places, left = PR.run(mine, view, {}, out, fid, Console(f'STEP: {fid}'))
    rep = dict(font=fid, stl=stl_sig(fid), **PR.summary(rows, left), files=rows, places=places)
    json.dump(rep, open(os.path.join(out, fid + '.json'), 'w'), indent=None, separators=(',', ':'), ensure_ascii=False)
    print(f"{fid}: {rep['parts']} of 22 in {time.time() - t0:.0f} s, contours {rep['contours']}, narrow {rep['worst']['narrow']}; not written {left}")
    if left:
        raise SystemExit(f'STEP {fid}: не все детали прошли проверку')


if __name__ == '__main__':
    main()
