"""rev. 0.16b: the check of the pages' languages (after Quettamin's tests/test_outputs.py): every key the pages use
is in tools/web/messages.json in both languages with the same placeholders; no key is left unused; the texts of the
data the pages translate (node titles, how a flexible part goes in, materials) are in its '@data'.
Usage: python3 tools/web/check_i18n.py [gen/web]   (run by build_page.py; exits non-zero on a fault)"""
import json, os, re, sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))


def placeholders(v):
    if isinstance(v, dict):
        return set().union(*(placeholders(x) for x in v.values()))
    return set(re.findall(r'\{(\w+)\}', v))


def check(web=None):
    cat = json.load(open(os.path.join(HERE, 'messages.json'), encoding='utf-8'))
    data = cat.pop('@data', {})
    faults = []
    used = set()
    for f in ('page.html', 'assembly.html'):
        t = open(os.path.join(HERE, f), encoding='utf-8').read()
        used |= set(re.findall(r'data-i18n(?:-html)?="([^"]+)"', t))
        for a in re.findall(r'data-i18n-attr="([^"]+)"', t):
            used |= {p.split(':')[1].strip() for p in a.split(';') if ':' in p}
    for f in ('viewer.js', 'assembly.js', 'transcribe.js', 'sound.js'):
        t = open(os.path.join(HERE, f), encoding='utf-8').read()
        used |= set(re.findall(r"I18N\.tn?\(\s*'([^']+)'", t))
        used |= set(re.findall(r"'((?:v|a|tr|m)\.[\w.-]+)'", t)) & set(cat)        # keys kept in variables
        for a, b in re.findall(r"I18N\.tn?\(\s*\w+[^,)]*\?\s*'([^']+)'\s*:\s*'([^']+)'", t):
            used |= {a, b}
    for k in sorted(used - set(cat)):
        faults.append(f'no message {k}')
    for k in sorted(set(cat) - used):
        faults.append(f'unused message {k}')
    for k, v in cat.items():
        if not v.get('ru') or not v.get('en'):
            faults.append(f'{k}: a language is missing')
        elif placeholders(v['ru']) != placeholders(v['en']):
            faults.append(f'{k}: placeholders differ ru {sorted(placeholders(v["ru"]))} en {sorted(placeholders(v["en"]))}')
    if web:
        texts = set()
        a = open(os.path.join(web, 'tpm2-assembly-data.js'), encoding='utf-8').read() if os.path.exists(os.path.join(web, 'tpm2-assembly-data.js')) else ''
        if a:
            A = json.loads(a[a.index('window.TPM2_ASM = ') + len('window.TPM2_ASM = '):a.rindex('};') + 1])
            texts |= {n['title'] for n in A['nodes']} | {o['flex'] for o in A['ops'] if o.get('flex')}
            texts |= {x for q in A['problems'] for x in (q.get('title'), q.get('why'), q.get('fix')) if x}
        m = os.path.join(web, 'model.json')
        if os.path.exists(m):
            texts |= {p['mt'] for p in json.load(open(m, encoding='utf-8'))['parts'] if p.get('mt')}
        for x in sorted(texts):
            if re.search('[А-Яа-яЁё]', x) and x not in data:
                faults.append(f"'@data' has no English for: {x}")
    return faults


if __name__ == '__main__':
    f = check(sys.argv[1] if len(sys.argv) > 1 else None)
    print('\n'.join(f) or 'i18n: ok')
    sys.exit(1 if f else 0)
