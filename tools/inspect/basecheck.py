"""rev. 0.18e: the base's screw holes against its screws (tools/model/fasteners.py, base_check): every point of
data/feet.json has its screw, every screw of the base its point, every tile its M5 into the profiles.
Usage: python3 -I tools/inspect/basecheck.py [OUT.json]   (exits 1 on a fault)"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'model'))
import fasteners as FX

bad = FX.base_check()
if len(sys.argv) > 1:
    json.dump(dict(ok=not bad, problems=bad), open(sys.argv[1], 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
print('base check:', 'ok' if not bad else '\n  ' + '\n  '.join(bad))
sys.exit(1 if bad else 0)
