# -*- coding: utf-8 -*-
"""rev. 0.26: the stores of gen/rcache kept in the repository (*.pkl) cut down to CAP MB each: GitHub takes no file over 100 MB, and
facts_sweep.pkl grows by some 10 MB with every change of the model. The oldest entries go (a store is written in the order its values
were made); what is asked for again is computed anew. By hand, before a commit; no build running: python3 -I tools/rcache_trim.py [MB]"""
import glob
import os
import pickle
import sys

DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'gen', 'rcache')
CAP = float(sys.argv[1]) if len(sys.argv) > 1 else 45.0

for f in sorted(glob.glob(os.path.join(DIR, '*.pkl'))):
    mb = os.path.getsize(f) / 1e6
    if mb <= CAP:
        continue
    with open(f, 'rb') as h:
        d = pickle.load(h)
    m = list(d['map'].items()); keep = m[int(len(m) * (1 - 0.9 * CAP / mb)):]
    d['map'] = dict(keep)
    with open(f + '.tmp', 'wb') as h:
        pickle.dump(d, h, protocol=pickle.HIGHEST_PROTOCOL)
    os.replace(f + '.tmp', f)
    print(f'{os.path.basename(f)}: {mb:.0f} -> {os.path.getsize(f) / 1e6:.0f} MB, entries {len(m)} -> {len(keep)}')
