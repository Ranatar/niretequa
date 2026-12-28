# -*- coding: utf-8 -*-
"""rev. 0.23: are the STEP files those of the present model? (the last step of make all; needs no OpenCascade)

The bodies carry the sum of the model they were made from: the machine's by gen/model/tpm2_assembly.glb, a font set's by its STL.
make all runs make step itself where cadquery-ocp is installed; where it is not, or a set has changed, this says so and stops it."""
import hashlib
import json
import os
import sys

sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')]
import paths                                 # noqa: E402

S = os.path.join(paths.ROOT, 'gen', 'step'); bad = []
sha = lambda f: hashlib.sha256(open(f, 'rb').read()).hexdigest()
f = os.path.join(S, 'printed.json')
if not os.path.exists(f) or json.load(open(f)).get('model') != sha(os.path.join(paths.ROOT, 'gen', 'model', 'tpm2_assembly.glb')):
    bad.append('машинка: make step')
old = []
for fid in sorted(os.listdir(os.path.join(paths.ROOT, 'gen', 'fonts'))):
    d = os.path.join(paths.ROOT, 'gen', 'fonts', fid, 'stl')
    if not os.path.isdir(d):
        continue
    h = hashlib.sha256()
    for x in sorted(os.listdir(d)):
        h.update(x.encode()); h.update(open(os.path.join(d, x), 'rb').read())
    j = os.path.join(S, 'fonts', fid + '.json')
    if not os.path.exists(j) or json.load(open(j)).get('stl') != h.hexdigest():
        old.append(fid)
if old:
    bad.append(f'наборы шрифтов: make step-fonts SETS="{" ".join(old)}"')
if bad:
    raise SystemExit('STEP устарел -- ' + '; '.join(bad))
print('STEP: из нынешней модели')
