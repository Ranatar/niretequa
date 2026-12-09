"""rev. 0.16c: the checkpoint of the fasteners' plan from the plan as it stands (data/fasteners.json).

fasteners.py plans from its checkpoint gen/model/fasteners_ck.json (new joints are planned, done ones kept), which the
repository does not keep; a plan from nothing is another plan (384 places instead of 414 in 0.16c). To change the plan
for some joints only, the checkpoint is made again from data/fasteners.json with everything done but those joints:

    python3 -I tools/model/fastck.py ["part a|part b" ...]     # no pairs: the joints with no room (fails) again
    python3 -I tools/model/fasteners.py                         # plans those, keeps the rest; TPM_FAST_DEBUG=1 says why
"""
import os, sys, json, hashlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import fasteners as FA

F = json.load(open(FA.DATA, encoding='utf-8'))
J = json.load(open(FA.JOINTS, encoding='utf-8'))['joints']
redo = {tuple(sorted(x.split('|'))) for x in sys.argv[1:]} or {tuple(sorted((f['a'], f['b']))) for f in F['fails']}
pairs = ({(j['a'], j['b']) for j in J} | {(f['a'], f['b']) for f in F['fasteners']} | {(p['a'], p['b']) for p in F['plates']}
         | {(f['a'], f['b']) for f in F['fails']})
done = set()
for a, b in pairs:
    if tuple(sorted((a, b))) in redo:
        continue
    for k in ('joint', 'corner', 'seam'):
        done.update({f'{k}|{a}|{b}', f'{k}|{b}|{a}'})
key = lambda f: tuple(sorted((f['a'], f['b'])))
ck = dict(sig=hashlib.md5(repr(FA.ONLY).encode() + FA.CK_VERSION.encode()).hexdigest(), done=sorted(done),
          res=[f for f in F['fasteners'] if key(f) not in redo], fails=[f for f in F['fails'] if key(f) not in redo],
          redundant=F['redundant'], pressed=F['pressed'], plates=F['plates'])
out = os.path.join(paths.MODEL, 'fasteners_ck.json')
json.dump(ck, open(out, 'w', encoding='utf-8'), ensure_ascii=False)
print(f'{out}: {len(ck["res"])} fasteners kept, {len(redo)} joints to plan again')
