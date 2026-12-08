"""rev. 0.16b: one-off tool -- marks the Russian text of a page's markup with data-i18n keys and puts the texts into
tools/web/messages.json (ru; en is written by hand). Kept for pages to come.
Usage: python3 tools/web/i18n_extract.py tools/web/page.html m
A text inside an element made only of text and inline markup becomes the element's message (data-i18n, or
data-i18n-html if it has markup; the page's numbers <span data-num="k"> turn into {k}); a text beside controls is
wrapped in <span data-i18n>; the attributes title, aria-label, placeholder, content -> data-i18n-attr."""
import json, os, re, sys
from bs4 import BeautifulSoup, NavigableString, Tag

HERE = os.path.dirname(os.path.abspath(__file__))
CAT = os.path.join(HERE, 'messages.json')
CYR = re.compile('[А-Яа-яЁё]')
INLINE = {'sub', 'sup', 'br', 'b', 'i', 'em', 'strong', 'code', 'a', 'span', 'kbd'}
ATTRS = ('title', 'aria-label', 'placeholder', 'content')
norm = lambda s: re.sub(r'\s+', ' ', s).strip()


def inline_only(el):
    for c in el.children:
        if isinstance(c, Tag):
            if c.name not in INLINE or c.get('id') or not inline_only(c):
                return False
    return True


def main(path, prefix):
    cat = json.load(open(CAT, encoding='utf-8')) if os.path.exists(CAT) else {}
    soup = BeautifulSoup(open(path, encoding='utf-8').read(), 'html.parser')
    n = [0]

    def key(el, kind=''):
        i = el.get('id') if isinstance(el, Tag) else None
        if i:
            k = f'{prefix}.{i}' + (f'.{kind}' if kind else '')
            if k not in cat:
                return k
        n[0] += 1
        while f'{prefix}.{n[0]:03d}' in cat:
            n[0] += 1
        return f'{prefix}.{n[0]:03d}'

    for el in soup.find_all(True):
        if el.name in ('script', 'style'):
            continue
        pairs = []
        for a in ATTRS:
            v = el.get(a)
            if v and CYR.search(v):
                k = key(el, a.replace('-', ''))
                cat[k] = dict(ru=norm(v), en='')
                pairs.append(f'{a}:{k}')
        if el.get('data-num-title'):
            t = el['data-num-title']
            k = key(el, 'title')
            cat[k] = dict(ru=norm(t), en='')
            pairs = [p for p in pairs if not p.startswith('title:')] + [f'title:{k}']
            del el['data-num-title']
        if pairs:
            el['data-i18n-attr'] = ';'.join(pairs)

    def walk(el):
        for c in list(el.children):
            if isinstance(c, Tag):
                if c.name in ('script', 'style', 'textarea', 'select') and c.name != 'select':
                    continue
                text = c.get_text()
                if CYR.search(text) and inline_only(c):
                    for s in c.find_all('span', attrs={'data-num': True}):
                        s.replace_with('{' + s['data-num'] + '}')
                    inner = norm(''.join(str(x) for x in c.contents))
                    k = key(c)
                    if any(isinstance(x, Tag) for x in c.contents):
                        c['data-i18n-html'] = k
                    else:
                        c['data-i18n'] = k
                        inner = norm(c.get_text())
                    cat[k] = dict(ru=inner, en='')
                    c.clear(); c.append(soup.new_string(inner) if 'data-i18n' in c.attrs else BeautifulSoup(inner, 'html.parser'))
                else:
                    walk(c)
            elif isinstance(c, NavigableString) and CYR.search(str(c)) and el.name not in ('script', 'style'):
                s = soup.new_tag('span')
                k = key(None)
                s['data-i18n'] = k
                s.string = norm(str(c))
                cat[k] = dict(ru=norm(str(c)), en='')
                lead = ' ' if str(c)[:1].isspace() else ''
                trail = ' ' if str(c)[-1:].isspace() else ''
                c.replace_with(s)
                if lead:
                    s.insert_before(lead)
                if trail:
                    s.insert_after(trail)
    walk(soup)
    open(path, 'w', encoding='utf-8').write(str(soup))
    json.dump(dict(sorted(cat.items())), open(CAT, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print(f'{path}: {sum(1 for k in cat if k.startswith(prefix + "."))} messages')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
