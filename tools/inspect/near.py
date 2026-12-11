"""rev. 0.16f: the neighbours of parts -- every part whose box comes within M mm of the part's box, described.
Reads the snapshot (tools/inspect/snapshot.py).

Usage: python3 -I tools/inspect/near.py M NAME [NAME ...] [--no-fasteners] [--snap PATH]"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import snap  # noqa: E402

args = sys.argv[1:]
path = None
if '--snap' in args:
    i = args.index('--snap'); path = args[i + 1]; del args[i:i + 2]
fast = '--no-fasteners' not in args
args = [a for a in args if a != '--no-fasteners']
if len(args) < 2:
    sys.exit(__doc__)
D = snap.load(path)
for n in args[1:]:
    if n not in D:
        print('no part', n); continue
    print('==', snap.info(D, n))
    for k in snap.near(D, n, float(args[0]), fast):
        print('   ', snap.info(D, k))
