"""rev. 0.16b: the numbers of the printed parts, NNDD -- NN the node (assembly sheet) in the order the machine is put
together, DD the part's place in its node by the order of assembly (the first time its shape goes in).

The numbers are frozen in data/numbers.json: the order of assembly is computed again at every change of the model and
would move, while the numbers are printed on the parts. A shape the file does not know yet (a new part) gets the next
free DD of its node (the build writes it back); the number of a part taken out is not given again. To number the
whole machine anew by the present order of assembly: python3 -I tools/model/numbering.py
(reads gen/assembly/plan.json, gen/web/model.json, gen/model/printable.json; the build has to run after it, the
numbers are debossed on the parts)."""
import os, sys, json

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(ROOT, 'data', 'numbers.json')


def key(bom, names, piece):
    return f'{bom}|{sorted(names)[0]}|{piece}'


def load():
    return json.load(open(DATA, encoding='utf-8')) if os.path.exists(DATA) else dict(nodes=[], numbers={})


def assign(shapes, group_of):
    """shapes: [(key, names)] -> {key: 'NNDD'}; new shapes get the next free number of their node (written back)"""
    F = load()
    nodes, nums = F['nodes'], F['numbers']
    used = {}
    for k, v in nums.items():
        used.setdefault(v[:2], set()).add(int(v[2:]))
    out, new = {}, 0
    for k, names in shapes:
        if k in nums:
            out[k] = nums[k]
            continue
        g = group_of.get(sorted(names)[0], 'misc')
        if g not in nodes:
            nodes.append(g)
        nn = f'{nodes.index(g) + 1:02d}'
        dd = max(used.get(nn, {0})) + 1
        assert dd <= 99, f'node {g}: more than 99 shapes'
        used.setdefault(nn, set()).add(dd)
        nums[k] = out[k] = f'{nn}{dd:02d}'
        new += 1
    if new:
        json.dump(dict(note=F.get('note', __doc__.splitlines()[0]), nodes=nodes, numbers=dict(sorted(nums.items(), key=lambda kv: kv[1]))),
                  open(DATA, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
        print(f'numbering: {new} new shapes numbered')
    return out


def renumber():
    gen = os.path.join(ROOT, 'gen')
    plan = json.load(open(os.path.join(gen, 'assembly', 'plan.json'), encoding='utf-8'))
    meta = json.load(open(os.path.join(gen, 'web', 'model.json'), encoding='utf-8'))
    pr = json.load(open(os.path.join(gen, 'model', 'printable.json'), encoding='utf-8'))
    parts = meta['parts']
    names = [p['n'] for p in parts]
    group = {p['n']: p['g'] for p in parts}
    order = []

    def walk(steps):
        for s in steps:
            if s['t'] == 'sub':
                walk(s.get('steps', []))
                order.extend(s['parts'])
            else:
                order.append(s['i'])
    walk(plan['steps'])
    seen, first = set(), []
    for i in order:
        if i not in seen:
            seen.add(i); first.append(names[i])
    pos = {n: k for k, n in enumerate(first)}
    # each printed shape at the first moment one of its parts goes in; pieces of one part one after another
    shapes = []
    for r in pr:
        piece = int(r['file'].rsplit('_p', 1)[1].split('_')[0].split('.')[0]) - 1 if '_p' in r['file'].split('__', 1)[1] and \
            r['file'].split('__', 1)[1].rsplit('_p', 1)[1][:1].isdigit() else 0
        t = min(pos.get(n, 10 ** 6) for n in r['names'])
        shapes.append((t, piece, key(r['bom'], r['names'], piece), r['names']))
    shapes.sort()
    nodes, nums, cnt = [], {}, {}
    for n in first:                                     # the nodes in the order their first part (of any kind) goes in
        g = group.get(n)
        if g and g != 'paper' and g not in nodes:
            nodes.append(g)
    for t, piece, k, nm in shapes:
        n0 = min(nm, key=lambda n: pos.get(n, 10 ** 6))
        g = group.get(n0, 'misc')
        if g not in nodes:
            nodes.append(g)
        nn = nodes.index(g) + 1
        cnt[nn] = cnt.get(nn, 0) + 1
        assert cnt[nn] <= 99, g
        nums[k] = f'{nn:02d}{cnt[nn]:02d}'
    json.dump(dict(note='tools/model/numbering.py: номера печатных деталей NNDD по порядку сборки (ред. 0.16b); заморожены',
                   nodes=nodes, numbers=dict(sorted(nums.items(), key=lambda kv: kv[1]))),
              open(DATA, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(f'{DATA}: {len(nums)} shapes in {len(nodes)} nodes: ' + ', '.join(f'{i + 1:02d} {g} ({cnt[i + 1]})' for i, g in enumerate(nodes)))


if __name__ == '__main__':
    renumber()
