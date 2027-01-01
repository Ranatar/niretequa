"""rev. 0.27: does something drive every part the model moves?

The model moves a part by a formula: its place is computed from the state, so it goes where it should even when nothing leads it
there. Until 0.27 nine places had such parts (the lock comb, the shift's carriages, the followers of W, O and R, the N lever, the
resets, the idle cycle's locks, the cycle's trip and its latch), and every other check passed: nothing overlapped, everything was held.

Parts that move alike carry one name of a motion (Part.mov). For every motion two things are asked:

* what leads it: from a source (a key, the cycle shaft, the carriage, the crank) a chain of working contacts must reach it. A link of the
  chain is a pair of contacts.py -- the two meshes touch in the states where one drives the other, measured in this build -- or a
  cable of sheaths.py between its two bare ends;
* what brings it back (RETURN): a spring that is in the model, or a reason in words (a slot or teeth that lead both ways, weight, a hand).

A motion without either stops the build. A new motion therefore needs a line in RETURN and a pair in contacts.py.

    python3 -I tools/model/driven.py [gen/model/contacts.json]"""
import json, os, re, sys, collections
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402

SOURCE = re.compile(r'key-?\d+$|cycle$|carriage$')
HAND = {'pmu': 'рычажок ±u ставит рука, держит фиксатор', 'lssel': 'переключатель интервала ставит рука'}
_T = lambda s: ('text', s)
_S = lambda *n: ('spring',) + n
SLOT = _T('паз, зубья или губа ведут в обе стороны')
# (pattern of the motion, what brings it back); the first that fits
RETURN = [
    (r'key-?\d+$', _T('пружина рычага клавиши или рамка')), (r'cycle$', _T('вал идёт в одну сторону')), (r'(train|gov)$', _T('вал идёт в одну сторону')),
    (r'carriage$', _S('carriage drive spring')), (r'cmcord$', _T('шнур двигателя каретки')),
    (r'lock$', _S('lock spring')), (r'bailR$', _S('bail R spring -1', 'bail R spring +1')), (r'bailW$', _S('bail W spring -1', 'bail W spring +1')),
    (r'bailO$', _S('bail O spring -1', 'bail O spring +1')), (r'bailN$', _S('bail N spring -1', 'bail N spring +1')),
    (r'(tier|tshaft)$', _S('tier spring')), (r'ishaft$', _S('read lock spring', 'hammer lock spring')),
    (r'followR$', SLOT), (r'followB$', _S('sector return spring B')), (r'followC$', _S('sector return spring C')), (r'followH$', _S('sector return spring H')),
    (r'followW$', _S('escapement stop return spring')), (r'followO$', SLOT),
    (r'mpawl$', _S('memory pawl spring B', 'memory pawl spring C')), (r'hpawl$', _S('memory pawl spring H')),
    (r'mlift$', _T('вес планки, сверху собачки на пружинах')), (r'hlift$', _T('вес планки, сверху собачка на пружине')), (r'mdog$', _T('висит на штифте: вес')),
    (r'wlatch$', _S('W latch spring')), (r'uframe$', _S('slide return spring')), (r'(stopcar|stopbc)$', _S('stop carrier spring')),
    (r'stopfin$', SLOT), (r'nsel$', _S('bail N spring -1', 'stop selector spring')),
    (r'orod(A|Af|B)$|orock$|obc$', SLOT), (r'sel(S-?)?\d+$', _T('вес толкателя, сверху планка на пружине')),
    (r'bit(\w\d)$', _S(r'selector bar return spring \1')), (r'(tape|drum|shuttle)$', _T('замкнутая лента, обратный кулачок')),
    (r'(lift|collar|wtree)$', _T('обратный кулачок; ползуны на пружинах')), (r'detent$', _S('detent pawl spring', 'row detent wedge spring')),
    (r'cock$', _S('hammer rod return spring')), (r'hammer$', _T('губа рычага взвода уводит молоток с листа')),
    (r'hammerlock$', _S('hammer lock spring')), (r'readlock$', _S('read lock spring')),
    (r'feel(\w)$', _S(r'feeler spring \1 -1', r'feeler spring \1 +1')), (r'(feelbar|readrocker)$', _T('пружины щупов через тягу отвода; обратно — кулачок')),
    (r'slide(B|C)$', _S(r'read slide return spring \1')), (r'hslideH$', _S('H slide return spring')),
    (r'mlock$', _S('margin lock spring')), (r'bell$', _S('bell spring', 'bell finger spring')),
    (r'roller$', _T('идёт в одну сторону, ручка — в обе')), (r'(lspin|lsrack|retlever)$', _S('return lever spring', 'line space pawl spring')),
    (r'esc$', _S('carriage drive spring')), (r'escdog$', _S('escapement dog spring')), (r'escG$', _S('finger guard spring 1', 'finger guard spring 2')),
    (r'(backB|backK|rockbksp|rockback)$', _S('bksp link spring', 'back link spring')), (r'escM$', _S('memory lever M return spring')),
    (r'(mwedge|mlever|msleeve|mfork)$', _S('M coupling fork spring', 'M coupling lever spring')), (r'msector$', _S('M sector spring')),
    (r'bsw$', _T('тяга клавиши «назад» ведёт в обе стороны')), (r'folesc(G|D|R)$', _T('трос тянет назад пружиной своего ведомого')),
    (r'release$', _S('carriage release key spring')), (r'ribbon$', _S('ribbon vibrator spring')),
    (r'(trip|triplink)$', _S('cycle trip spring')), (r'latch$', _S('cycle stop latch spring')),
    (r'hcar$', _S('H carrier spring')), (r'hfin$', _S('H finger spring')), (r'hdrv$', _S('shift drive spring')), (r'rocker$', _S('shift rocker spring')),
    (r'(pmu|lssel)$', _T('рука')),
]


def audit(parts, rows):
    """-> [(motion, parts, led by, brought back by)], [errors]"""
    import sheaths as SH
    mv = collections.OrderedDict()
    for p in parts:
        if p.kind != 'ref' and p.mov and p.mov != 'fixed':
            mv.setdefault(p.mov, []).append(p.name)
    of = {n: m for m, ns in mv.items() for n in ns}; names = {p.name for p in parts}
    adj = collections.defaultdict(list)
    def link(a, b, how):
        x, y = of.get(a), of.get(b)
        if x and y and x != y:
            adj[x].append((y, how)); adj[y].append((x, how))
    for r in rows:
        if r['ok']:
            link(r['a'], r['b'], f"{r['a']} — {r['b']}")
    for n, (l, q) in SH.BARE.items():
        for a in l:
            for b in q:
                link(a, b, f'трос {n}')
    led = {m: 'источник' for m in mv if SOURCE.match(m)}
    led.update({m: v for m, v in HAND.items() if m in mv})
    todo = [m for m in led if m not in HAND]
    while todo:
        m = todo.pop(0)
        for q, how in adj[m]:
            if q not in led:
                led[q] = how; todo.append(q)
    out, err = [], []
    for m, ns in mv.items():
        soft = all('spring' in n for n in ns)                # a spring's own shape: it goes with its ends
        if soft:
            continue
        back = None
        for pat, w in RETURN:
            g = re.match(pat, m)
            if g:
                if w[0] == 'text':
                    back = w[1]
                else:
                    s = [g.expand(n) for n in w[1:]]; miss = [n for n in s if n not in names]
                    back = ', '.join(s)
                    if miss:
                        err.append(f'{m}: нет в модели пружины {", ".join(miss)}')
                break
        if m not in led:
            err.append(f'{m} ({", ".join(ns[:4])}): ничто не ведёт')
        if back is None:
            err.append(f'{m} ({", ".join(ns[:4])}): нет строки о возврате (driven.RETURN)')
        out.append((m, len(ns), led.get(m), back))
    return out, err


if __name__ == '__main__':
    import parts as PT
    src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(paths.MODEL, 'contacts.json')
    out, err = audit(PT.build(PT.State()), json.load(open(src, encoding='utf-8')))
    for m, n, a, b in out:
        print(f'{m:12s} {n:4d}  ведёт: {a}; возврат: {b}')
    print(f'движений {len(out)}, без привода или возврата {len(err)}')
    for e in err:
        print('  ', e)
    sys.exit(1 if err else 0)
