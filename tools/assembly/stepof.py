"""rev. 0.16f: where parts go in the assembly order: the step (and the step inside a bench sub-assembly), how the part
goes in, along what, in which node, and whether it is held by hand.

Usage: python3 -I tools/assembly/stepof.py NAME [NAME ...] [--model gen/web/model.json] [--plan gen/assembly/plan.json]"""
import json, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402


def main():
    args = sys.argv[1:]
    def opt(k, d):
        if k in args:
            i = args.index(k); v = args[i + 1]; del args[i:i + 2]; return v
        return d
    model = opt('--model', os.path.join(paths.GEN, 'web', 'model.json'))
    plan = opt('--plan', os.path.join(paths.GEN, 'assembly', 'plan.json'))
    if not args:
        sys.exit(__doc__)
    names = [p['n'] for p in json.load(open(model, encoding='utf-8'))['parts']]
    idx = {n: i for i, n in enumerate(names)}
    flat = []
    for k, s in enumerate(json.load(open(plan, encoding='utf-8'))['steps']):
        if s['t'] == 'sub':
            flat += [(f'{k}.{j}', t) for j, t in enumerate(s['steps'])]
        else:
            flat.append((str(k), s))
    for nm in args:
        if nm not in idx:
            print(f'{nm}: no such part'); continue
        hits = [(k, s) for k, s in flat if s.get('i') == idx[nm]]
        if not hits:
            print(f'{nm}: not in the plan')
        for k, s in hits:
            print(f'{nm:34s} step {k:7s} how={s.get("how")} d={s.get("d")} node={s.get("node")} own={s.get("own")}')


if __name__ == '__main__':
    main()
