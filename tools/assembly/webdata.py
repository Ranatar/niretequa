"""ТПМ-2, rev. 0.16b: the data of the assembly page (gen/web/tpm2-assembly-data.js) and the page itself.
Usage: python3 -I webdata.py WEB_DIR PLAN_JSON VERIFY_JSON WEB_SRC_DIR

The plan's steps are laid out flat as operations (one part moving in, or a whole subassembly moving in; the steps of a
subassembly come before it, at its place of building, which is where it starts its way in). The page takes the
parts' shapes from tpm2-model-data.js, the same file the model's page uses: every part as the model has it."""
import sys, os, json, re
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tpm_progress import Console

progress = Console("веб / сборка")
import meshes  # noqa: E402

web, plan_path, verify_path, src = sys.argv[1:5]
gen = os.path.dirname(os.path.abspath(web))
progress.note(f"Загрузка плана {plan_path} и геометрии из {web}")
meta, PM = meshes.load(web)
parts = meta['parts']
names = [p['n'] for p in parts]
N = len(parts)
plan = json.load(open(plan_path, encoding='utf-8'))
ver = json.load(open(verify_path, encoding='utf-8'))
ver.update(plan.get('counts', {}))            # rev. 0.20: ways.py: the way in of every step, tried by volume
model = json.load(open(os.path.join(gen, 'model', 'model.json'), encoding='utf-8'))
printable = json.load(open(os.path.join(gen, 'model', 'printable.json'), encoding='utf-8'))
asm = json.load(open(os.path.join(gen, 'model', 'assembly.json'), encoding='utf-8'))

num, bom, note = [None] * N, [None] * N, [''] * N
idx = {n: i for i, n in enumerate(names)}
for p in printable:
    for n in p['names']:
        if n in idx:
            num[idx[n]] = p['num']
for b in model['bom']:
    for n in b['names']:
        if n in idx:
            bom[idx[n]] = b['id']; note[idx[n]] = b['note']

TITLES = {a['group']: a['title'] for a in asm}
TITLES.update({'reader': 'Чтение кода: головка, щупы, ползунки', 'ribbon': 'Лента', 'paper': 'Лист'})

V = [v for v, f in PM]


def approach(members, d):
    """how far off the part starts (mm): its own size along the path and a margin"""
    d = np.asarray(d, float)
    pr = np.concatenate([V[j] @ d for j in members])
    return float(np.clip(45.0 + 0.6 * (pr.max() - pr.min()), 60.0, 240.0))


# how a flexible part goes in, by its kind in the bill of materials (plan.py only marks it flexible)
FLEX_WORDS = [('chain05B', 'роликовая цепь: надевается на обе звёздочки, замыкается замком'), ('mainspring', 'заводная пружина: навивается в барабан'),
              ('eclip', 'стопорное кольцо: разжимается и защёлкивается в канавку'),
              ('tnut', 'Т-гайка: заводится в паз профиля и встаёт поворотом'),
              ('insert', 'резьбовая вставка: вплавляется в деталь паяльником до того, как деталь ставят'),
              ('ball_link', 'шаровой наконечник: защёлкивается на шар'),
              ('bowden_end', 'наконечник троса: заводится вместе с гибким тросом'), ('cable_end', 'наконечник троса: заводится вместе с гибким тросом'),
              ('tape', 'стальная лента: изгибается по шкивам'), ('gov_leaf', 'плоская пружина: изгибается между муфтами'),
              ('torsion', 'пружина кручения: ставится с закруткой'), ('comp_spring', 'пружина сжатия: ставится сжатой'),
              ('spring_frame', 'пружина сжатия: ставится сжатой'), ('ext_spring', 'пружина растяжения: зацепляется растянутой'),
              ('spring_hc', 'пружина растяжения: зацепляется растянутой'), ('spring_ext', 'пружина растяжения: зацепляется растянутой'),
              ('spring_ret', 'пружина растяжения: зацепляется растянутой'), ('spring_key', 'пружина сжатия: ставится сжатой'),
              ('spring_oA', 'пружина сжатия: ставится сжатой'), ('leaf_', 'плоская пружина: изгибается при установке')]


def flex_words(i):
    if parts[i]['k'] == 'ref':
        return 'пишущая лента: расходный материал, заправляется последней'
    b = bom[i] or ''
    for key, w in FLEX_WORDS:
        if b.startswith(key):
            return w
    return 'гибкая деталь: ставится с изгибом'


ops, subs = [], []


def true_way(op, st):
    """rev. 0.20: the way of ways.py: way -- the offsets from far to home, L -- its length, d -- the last piece's
    direction (into the seat), d0 -- the first one's, if it is another; no way: the part appears in its place"""
    if 'way' not in st:
        return
    w = [np.array(p, float) for p in st['way']]
    if st.get('place'):
        op['place'] = st['place']
        if st['place'] == 'bend':
            op['how'] = 'bend'
    if len(w) < 2:
        op['L'] = 0.0; return
    seg = [a - b for a, b in zip(w[:-1], w[1:])]
    u = lambda v: [round(float(x), 5) for x in v / (np.linalg.norm(v) or 1.0)]
    op['way'] = [[round(float(x), 2) for x in p] for p in w]
    op['L'] = round(float(sum(np.linalg.norm(x) for x in seg)), 1)
    op['d'] = u(seg[-1])
    if len(seg) > 1:
        op['d0'] = u(seg[0])
    if op.get('how') == 'bend' and st.get('how') != 'captive':
        op['how'] = 'flex'                      # it bends to be hooked, but there is a free way to its place


def lay(steps, sub):
    for st in steps:
        if st['t'] == 'part':
            i = st['i']
            d = st.get('d') or [0, 0, 1]
            op = dict(k='p', p=[i], d=[round(x, 5) for x in d], how=st.get('how') or 'path', node=st.get('node', parts[i]['g']),
                      sub=sub, L=round(approach([i], d), 1))
            true_way(op, st)
            for key in ('turn', 'loose', 'held_by', 'flex', 'base'):
                if key in st:
                    op[key] = st[key]
            if 'flex' in op:
                op['flex'] = flex_words(i)
            if 'stop' in st:
                op['stop'] = st['stop']
            if op['how'] == 'bench':              # rev. 0.16b: a heat-set insert (shown as put in with its part)
                op['how'] = 'bend'; op['flex'] = flex_words(i)
            if 'way' in st:
                pass
            elif op['how'] == 'bend' or (op['how'] == 'flex' and 'd' not in st):
                op['L'] = 35.0
            if st.get('fastener') and 'way' not in st:
                op['L'] = min(op['L'], 30.0)
            ops.append(op)
        else:
            sid = len(subs)
            d = st['d']
            w_ = {'d': d, 'L': 0.0}; true_way(w_, st); d = w_['d']
            subs.append(dict(parent=sub, d=[round(x, 5) for x in d], L=w_['L'] or round(approach(st['parts'], d) + 40, 1), **({'way': w_['way']} if 'way' in w_ else {}),
                             parts=st['parts'], node=st.get('node', parts[st['parts'][0]]['g']), begin=len(ops)))
            subs[sid].update({'d0': w_['d0']} if 'd0' in w_ else {})
            lay(st['steps'], sid)
            subs[sid]['end'] = len(ops)
            ops.append(dict(k='s', p=st['parts'], d=subs[sid]['d'], node=subs[sid]['node'], sub=sub, s=sid, L=subs[sid]['L'],
                            how='sub', **{q: w_[q] for q in ('way', 'd0') if q in w_}))
            if st.get('loose'):
                ops[-1]['loose'] = True
                ops[-1]['held_by'] = st.get('held_by')


lay(plan['steps'], -1)

# the nodes in the order their first part goes in
order = []
for op in ops:
    for j in op['p']:
        g = parts[j]['g']
        if g not in order and g != 'paper':
            order.append(g)
nodes = [dict(id=g, title=TITLES.get(g, g), n=sum(1 for j in range(N) if parts[j]['g'] == g)) for g in order]

# where the model cannot be put together as it stands: groups of captive steps with what was found
PROBLEMS = [
    (('carriage release key', 'carriage release bracket'), 'Клавиша освобождения каретки',
     'Плечо клавиши лежит под упором оболочки троса — планкой, отлитой заодно с кронштейном; ступица стоит между '
     'щёчками на оси. Сверху клавишу не пускает эта планка, снизу — основание кронштейна, с боков — щёчки; повернуть '
     'клавишу на оси в рабочее положение не даёт та же планка.',
     'упор оболочки сделать отдельной деталью на винтах (ставится после клавиши) или прорезать в планке ход для плеча.'),
    (('selector rod', 'selector comb'), 'Тяги выбора и их гребёнка',
     'Тяга — гнутый пруток: внизу колено к своей планке, вверху палец под защёлкой, а над гребёнкой — буртик Ø4,8 '
     '(упор покоя), в модели заодно с прутком. Колено и палец не дают продеть пруток в отверстие гребёнки снизу, '
     'буртик — сверху.',
     'буртик сделать отдельной втулкой на прутке (стопорный винт или пайка после установки) либо дать гребёнке открытые '
     'прорези с накладкой.'),
    (('memory sleeve',), 'Втулки повторителей R, B, C',
     'Три трубки вложены одна в другую на оси секторов: R (Ø5, x 110…170) в B (Ø6, x 139…162), B в C (Ø7, x 144…157). '
     'У R повторитель на x 112 и палец сброса на x 168,5 — по обе стороны B; у B повторитель на x 141 и сектор на '
     'x 160,5 — по обе стороны C. Напечатанные целиком, трубки друг в друга не вдеваются.',
     'сектор B и палец сброса R делать отдельными деталями, надеваемыми на трубку после сборки (штифт или клей), либо '
     'делить трубки.'),
    (('stem', 'comb'), 'Штоки клавиш со смещённым колпачком',
     'Шток проходит сквозь отверстие гребёнки: под гребёнкой у него буртик (упор покоя), над ней — перемычка к '
     'колпачку, стоящему в стороне от штока. И буртик, и перемычка шире отверстия, так что шток в гребёнку не '
     'вставить ни сверху, ни снизу.',
     'перемычку отнести к колпачку (колпачок со смещённым гнездом надевается на прямой шток) или сделать буртик '
     'отдельной насадкой.'),
    (('lift fork', 'lift collar', 'lift push rod', 'lift collar keeper'), 'Подъём челнока: вилка, муфта, толкатель, держатель',
     'Пальцы муфты подъёма отлиты заодно с ней и сидят в закрытых пазах плеч вилки; серьга толкателя с пальцем — одна '
     'деталь с толкателем и охватывает вилку; крючки держателя проходят в дуговые пазы диска челнока и заходят под '
     'муфту. Каждая пара сцеплена так, что ни одну из деталей не вынуть прямым ходом.',
     'пальцы муфты и палец серьги — отдельными штифтами, вставляемыми после установки; пазы вилки — открытыми с одного '
     'конца (с упором) или держатель — разъёмным.'),
    (('line space rack', 'line space guide'), 'Рейка перевода строки и её направляющая',
     'Штифт рейки с буртиком отлит заодно с рейкой: тело рейки — под верхней пластиной направляющей, буртик — над ней, '
     'а паз под штифт закрыт с обоих концов.',
     'штифт с буртиком сделать отдельным (запрессовывается в рейку после установки направляющей) или открыть паз к '
     'переднему краю.'),
]
problems = []
captive = [k for k, op in enumerate(ops) if op['how'] == 'captive']
used = set()
for keys, title, why, fix in PROBLEMS:
    ks = [k for k in captive if k not in used and any(x in names[ops[k]['p'][0]] for x in keys)
          and all(any(x in names[j] for x in keys) for j in ops[k].get('stop', []))]
    if ks:
        used |= set(ks)
        problems.append(dict(title=title, why=why, fix=fix, ops=ks))
for k in captive:
    if k not in used:
        i = ops[k]['p'][0]
        problems.append(dict(title=names[i], why='Деталь нельзя поставить ни прямым ходом, ни поворотом: мешают '
                             + ', '.join(names[j] for j in ops[k].get('stop', [])) + '.', fix='', ops=[k]))

# what each part meets (facts.json, beside the plan): in contact (touching or fitted in, under 0.15 mm), and near
# (a gap under 0.6 mm) -- for the page's hint on the part under the pointer
facts = json.load(open(os.path.join(os.path.dirname(os.path.abspath(plan_path)), 'facts.json'), encoding='utf-8'))
fi = [idx.get(n, -1) for n in facts['names']]
# rev. 0.16b: and how (seats.py): bearing (a fit or a patch: con), with a gap (gap), or over a line, a point or an
# edge -- a working contact (a cam, gear teeth, a grub's end on a bar) that carries motion, not the part (wrk)
seats = json.load(open(os.path.join(os.path.dirname(os.path.abspath(plan_path)), 'seats.json'), encoding='utf-8'))
kd = {frozenset((a, b)): k for a, b, k, *_ in seats['pairs']}
touching = {frozenset(p) for p in facts['touch'] + facts['overlap']}
con, gap, wrk = [set() for i in range(N)], [set() for i in range(N)], [set() for i in range(N)]
for a, b in facts['near'] + facts['overlap']:
    if fi[a] < 0 or fi[b] < 0:
        continue
    k = kd.get(frozenset((a, b)), 'seat')
    to = wrk if k in ('line', 'point', 'edge') else con if frozenset((a, b)) in touching else gap
    to[fi[a]].add(fi[b]); to[fi[b]].add(fi[a])
data = dict(nodes=nodes, ops=ops, subs=subs, num=num, bom=bom, note=note, problems=problems,
            con=[sorted(x) for x in con], gap=[sorted(x) for x in gap], wrk=[sorted(x) for x in wrk],
            verify=dict(ok=ver['ok'], bend=ver['bend'], captive=ver['captive'], bad=ver['bad']),
            counts=dict(parts=sum(len(op['p']) for op in ops if op['k'] == 'p'),
                        print=sum(1 for op in ops if op['k'] == 'p' and parts[op['p'][0]]['k'] == 'print'),
                        buy=sum(1 for op in ops if op['k'] == 'p' and parts[op['p'][0]]['k'] == 'buy'),
                        cut=sum(1 for op in ops if op['k'] == 'p' and parts[op['p'][0]]['k'] == 'cut'),
                        inlay=sum(1 for op in ops if op['k'] == 'p' and parts[op['p'][0]]['k'] == 'inlay'),
                        ref=sum(1 for op in ops if op['k'] == 'p' and parts[op['p'][0]]['k'] == 'ref'),
                        subs=len(subs)))
dump = lambda v: json.dumps(v, ensure_ascii=False, separators=(',', ':'))
lines = ['// ТПМ-2: the order of assembly for tpm2-assembly.html. Made by tools/assembly (facts.py, plan.py, verify.py,',
         '// webdata.py) from the model as the page shows it; do not edit. ops: one per line (k: p -- parts moving in,',
         '// s -- a subassembly moving in; d -- the way it comes from, L -- from how far, mm).',
         'window.TPM2_ASM = {']
keys = list(data)
for n, k in enumerate(keys):
    sep = ',' if n < len(keys) - 1 else ''
    if k == 'ops':
        lines.append('"ops": [')
        lines += [dump(o) + (',' if i < len(ops) - 1 else '') for i, o in enumerate(ops)]
        lines.append(']' + sep)
    else:
        lines.append(f'{dump(k)}: {dump(data[k])}{sep}')
lines += ['};', '']
open(os.path.join(web, 'tpm2-assembly-data.js'), 'w', encoding='utf-8').write('\n'.join(lines).replace('</', '<\\/'))
progress.note(f'Подготовлено операций {len(ops)} · запись страницы в {web}')
for a, b in (('assembly.html', 'tpm2-assembly.html'), ('assembly.js', 'tpm2-assembly.js')):
    open(os.path.join(web, b), 'w', encoding='utf-8').write(open(os.path.join(src, a), encoding='utf-8').read())
# numbers for the document (docs/src/gen/asm_num.tex)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import paths  # noqa: E402
c = data['counts']


def held_gap(o):
    """steps until the part a held one stands on goes in"""
    k = ops.index(o)
    for j in range(k + 1, len(ops)):
        if any(parts[x]['n'] == o.get('held_by') for x in ops[j]['p']):
            return j - k
    return len(ops)



nums = dict(asmparts=c['parts'], asmprint=c['print'], asmint=c['inlay'], asmbuy=c['buy'], asmcut=c['cut'], asmsubs=c['subs'],
            asmops=len(ops), asmclear=ver['ok'], asmbend=ver['bend'], asmcaptive=ver['captive'], asmbad=len(ver['bad']),
            asmheld=sum(1 for o in ops if o.get('loose')), asmheldnext=sum(1 for o in ops if o.get('loose') and held_gap(o) <= 3))
open(paths.tex('asm_num.tex'), 'w', encoding='utf-8').write(
    '% the order of assembly (tools/assembly/webdata.py); do not edit\n' + ''.join(f'\\newcommand\\{k}{{{v}}}\n' for k, v in nums.items()))
print(f"webdata: {len(ops)} operations, {len(subs)} subassemblies, {len(problems)} problems")
