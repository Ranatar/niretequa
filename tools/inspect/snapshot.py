"""rev. 0.16f: a snapshot of the model's parts for quick looks (the other tools of tools/inspect/ read it in seconds
instead of building the model for minutes). Builds the parts at rest and pickles their meshes and descriptions.

Usage: python3 -I tools/inspect/snapshot.py [OUT.pkl] [--fasteners]
  OUT.pkl      default gen/inspect/parts.pkl (not kept in the repository)
  --fasteners  with the fasteners (screws, inserts, T-nuts...); by default without them, as fasteners.py plans"""
import os, sys, time, pickle
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402

args = [a for a in sys.argv[1:] if not a.startswith('--')]
out = args[0] if args else os.path.join(paths.GEN, 'inspect', 'parts.pkl')
if '--fasteners' not in sys.argv:
    os.environ['TPM_NO_FASTENERS'] = '1'
import parts as PT, geo  # noqa: E402

t = time.time()
ps = PT.build(PT.State())
d = {p.name: dict(group=p.group, kind=p.kind, mov=p.mov, bom=p.bom, mat=p.mat, note=p.note, mesh=geo.to_arrays(p.mesh))
     for p in ps}
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
with open(out, 'wb') as f:
    pickle.dump(d, f)
print(f'{len(d)} parts -> {out}, {time.time() - t:.0f} s')
