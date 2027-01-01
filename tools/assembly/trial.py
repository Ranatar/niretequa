"""rev. 0.27: does the machine still go together? The order of assembly tried on the model as it stands in the sources, before the full
build: the bill of parts and the holes are made anew, then facts, seats, plan and ways run into a directory of their own (some
15 minutes against hours). gen/model/bores.json is written too: webexport reads it there, and the next build makes it again.

Usage: python3 -I tools/assembly/trial.py NEW_DIR"""
import collections, json, os, shutil, subprocess, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import parts as PT, bores  # noqa: E402

if len(sys.argv) != 2 or os.path.exists(sys.argv[1]):
    sys.exit(__doc__)
out = os.path.join(os.path.abspath(sys.argv[1]), 'gen'); os.makedirs(out); os.symlink(os.path.join(paths.ROOT, 'data'), os.path.join(out, '..', 'data')); os.makedirs(os.path.join(out, 'web')); os.makedirs(os.path.join(out, 'model'))
ps = PT.build(PT.State()); by = collections.defaultdict(list)
for p in ps:
    if p.bom:
        by[p.bom].append(p.name)
M = json.load(open(os.path.join(paths.MODEL, 'model.json'))); B = {b['id']: b for b in M['bom']}
M['bom'] = [dict(B.get(k, {}), id=k, names=v, qty=len(v)) for k, v in by.items()]
json.dump(M, open(os.path.join(out, 'model', 'model.json'), 'w'), ensure_ascii=False)
cuts, left = bores.plan(ps); split = bores.apply(ps, cuts, 'stl')[1] + bores.apply(ps, cuts, 'view')[1]
json.dump(dict(cuts=cuts, left=left, split=sorted(set(map(tuple, split)))), open(os.path.join(paths.MODEL, 'bores.json'), 'w'), ensure_ascii=False)
for x in ('bores.json', 'numbers.json', 'printable.json'):
    shutil.copy(os.path.join(paths.MODEL, x), os.path.join(out, 'model', x))
A = os.path.join(paths.ROOT, 'tools', 'assembly'); w = os.path.join(out, 'web'); f = lambda n: os.path.join(out, n)
for c in ([os.path.join(paths.ROOT, 'tools', 'model', 'webexport.py'), os.path.join(w, 'model.json')], [os.path.join(A, 'facts.py'), w, f('facts.json')],
          [os.path.join(A, 'seats.py'), w, f('facts.json'), f('seats.json')], [os.path.join(A, 'plan.py'), w, f('facts.json'), f('plan.json')],
          [os.path.join(A, 'ways.py'), f('plan.json'), f('order.json')]):
    print('--', os.path.basename(c[0]), flush=True)
    if subprocess.run([sys.executable, '-I'] + c, env=dict(os.environ, TPM_WEB=w)).returncode:
        sys.exit(f'{os.path.basename(c[0])}: не прошло')
print('порядок сборки сходится')
