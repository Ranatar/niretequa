"""rev. 0.20: what the page of assembly really shows. verify.py checks the order: rigid parts, with the pairs that overlap at rest
left out, a fastener only as far as its driver goes, the bent ones not at all. This one plays every operation as
assembly.js does -- the same way in, the same length -- and measures by volume what the moving part goes through.

    python3 tools/assembly/pathaudit.py [WEB_DIR]     exit 1 if any operation goes through a part in place"""
import os, sys, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
STEP = 1.0


def load_ops(web):
    t = open(os.path.join(web, 'tpm2-assembly-data.js'), encoding='utf-8').read()
    t = t[t.index('window.TPM2_ASM = ') + len('window.TPM2_ASM = '):].rstrip().rstrip(';')
    return json.loads(t.replace('<\\/', '</'))


def offsets(op, step=STEP):
    """the places of the part on its way, from far to home, as the page shows them (rev. 0.20: way -- a broken line)"""
    if op.get('way'):
        pts = [np.array(p, float) for p in op['way']]
    else:
        pts = [np.array(op['d'], float) * op['L'], np.zeros(3)]
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * k / n for k in range(n)]
    return out


def audit(A, W):
    """every operation as the page plays it: what the moving part goes into (the rules of ways.World.hit)"""
    placed, res = {}, []
    for k, op in enumerate(A['ops']):
        mov = [i for i in op['p'] if W.mesh[i] is not None]
        S = set(mov)
        others = np.array([j for j, s in placed.items() if j not in S and s == op['sub'] and W.mesh[j] is not None and j not in W.inlay], int)
        if not op.get('turn') and op.get('L') and op['how'] != 'captive' and len(others) and not (len(mov) == 1 and mov[0] in W.inlay):
            off = offsets(op)
            for i in mov:
                if i in W.inlay:
                    continue
                for o in off:
                    h = W.hit(i, o, others)
                    if h is not None:
                        res.append(dict(op=k, part=W.names[i], how=op['how'], through=W.names[h], at=[round(float(x), 1) for x in o], d=op['d'], L=op['L']))
                        break
        for i in op['p']:
            placed[i] = op['sub']
    return res


if __name__ == '__main__':
    sys.path[:0] = [HERE]
    import ways
    web = next((a for a in sys.argv[1:] if not a.startswith('-')), os.path.join(ROOT, 'gen', 'web'))
    A = load_ops(web)
    r = audit(A, ways.World(web))
    print(f"pathaudit: operations {len(A['ops'])}, through a part in place {len(r)}")
    for x in r[:60]:
        print('  ', x)
    sys.exit(1 if r else 0)
