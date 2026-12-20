"""rev. 0.16b: the document as a web page -- the same text as the PDF, the pictures beside it, not inside.

Usage: python3 -I tools/docs/tex2html.py docs/src docs/tpm2-design-<ver>.html

Needs the PDF built first (docs/src/build/main.aux gives the numbers of the sections and figures the text refers to).
  - \\input and \\tabinput are put in place;
  - every drawing of LaTeX (tikzpicture, and \\tikz in the tables) is set by XeLaTeX with the document's own preamble,
    one page each (package preview), and turned into SVG by pdftocairo: docs/html/fig/fig-NN.svg, the letters as
    outlines, so the drawing is the PDF's;
  - the tengwar of the text and the tables ({\\tgsmall\\symbol{"E071}}) stay text, in the font of the machine
    (@font-face from fonts/ of the repository, like the document's PT fonts);
  - the rest is pandoc's (LaTeX -> HTML5); \\ref and the figures' numbers are put in from the .aux;
  - formulas stay TeX and are set in the browser by KaTeX (docs/html/katex/: katex.min.js, .css and the woff2 fonts of
    KaTeX 0.16.47, MIT, kept in the repository so that the page needs no network);
  - on top: links to the PDF beside it and to the model's page (tools/docs/pages.py rewrites them for GitHub Pages);
  - photographs and renders are not copied either: the page refers to them where they lie (gen/...).
"""
import os
import re
import shutil
import subprocess
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402

from tpm_progress import Console

progress = Console("документ / HTML")

SRC, OUT = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
BUILD = os.path.join(SRC, 'build')
OUT_DIR = os.path.dirname(OUT)
ASSETS = os.path.join(OUT_DIR, 'html')
FIG = os.path.join(ASSETS, 'fig')
FIG_BUILD = os.path.join(BUILD, 'fig')
TITLE = 'Тенгварская пишущая машинка ТПМ-2 — проектный документ'


def braced(s, i):
    """The end (index after '}') of the group that opens at s[i] == '{'."""
    assert s[i] == '{', s[i:i + 40]
    depth = 0
    for j in range(i, len(s)):
        c = s[j]
        if c == '\\':
            continue
        if c == '{' and s[j - 1] != '\\':
            depth += 1
        elif c == '}' and s[j - 1] != '\\':
            depth -= 1
            if depth == 0:
                return j + 1
    raise ValueError('unbalanced group at ' + s[i:i + 60])


def strip_comments(s):
    return re.sub(r'(?<!\\)%[^\n]*', '', s)


def expand(s, depth=0):
    """\\input{X} and \\tabinput{X} in place (preamble.tex excepted)."""
    def rep(m):
        name = m.group(2)
        if name in ('preamble.tex', 'preamble'):
            return ''
        fn = os.path.join(SRC, name if name.endswith('.tex') else name + '.tex')
        return expand(strip_comments(open(fn, encoding='utf-8').read()), depth + 1)
    assert depth < 8
    return re.sub(r'\\(input|tabinput)\{([^}]+)\}', rep, s)


def unroll(s):
    """\\foreach \\g in {a,b}{\\IfFileExists{..\\g..}{X}{}} (the assembly sheets) -> X for every file that exists."""
    def rep(m):
        var, items, body = m.group(1), m.group(2).split(','), m.group(3)
        out = []
        for it in items:
            it = it.strip()
            b = body.replace('\\' + var, it)
            f = re.match(r'\\IfFileExists\{([^}]+)\}\{', b)
            if f and not os.path.exists(os.path.join(SRC, f.group(1))):
                continue
            if f:
                k = braced(b, f.end() - 1)
                b = b[f.end():k - 1]
            out.append(b)
        return '\n'.join(out)
    s = re.sub(r'\\IfFileExists\{[^}]+\}\{\}\{\}', '', s)
    return re.sub(r'\\foreach\s*\\(\w+)\s+in\s*\{([^}]*)\}\{\s*(\\IfFileExists.*?\})\}\n', rep, s)


def column_spec(spec):
    """A column spec pandoc reads: without >{..}, <{..}, @{..}, !{..} (pandoc loses the table on some of them); p{..},
    m{..}, b{..}, X and l/c/r stay."""
    out, i = [], 0
    while i < len(spec):
        c = spec[i]
        if c in '><@!':
            i = braced(spec, i + 1)
            continue
        if c in 'pmb' and i + 1 < len(spec) and spec[i + 1] == '{':
            k = braced(spec, i + 1)
            out.append(spec[i:k]); i = k
            continue
        if c in 'lcrX':
            out.append(c)
        i += 1
    return ''.join(out)


def simple_tables(s):
    """\\begin{tabular|longtable}{spec} and \\begin{tabularx}{width}{spec} with the spec made simple."""
    out, i = [], 0
    pat = re.compile(r'\\begin\{(tabularx|tabular|longtable)\}')
    while True:
        m = pat.search(s, i)
        if not m:
            out.append(s[i:])
            return ''.join(out)
        j = m.end()
        if m.group(1) == 'tabularx':
            j = braced(s, j)
        k = braced(s, j)
        out.append(s[i:j] + '{' + column_spec(s[j + 1:k - 1]) + '}')
        i = k


def simple_multicolumns(s):
    """\\multicolumn{n}{spec}{..} with the spec made simple (pandoc drops the whole table on @{} in it)."""
    out, i = [], 0
    while True:
        m = re.search(r'\\multicolumn\{\d+\}', s[i:])
        if not m:
            out.append(s[i:])
            return ''.join(out)
        j = i + m.end()
        k = braced(s, j)
        out.append(s[i:j] + '{' + (column_spec(s[j + 1:k - 1]) or 'l') + '}')
        i = k


def simple_lists(s):
    """Lists with enumitem's options: the options go; an enumerate with label=X\\arabic*. becomes a description with
    the labels written out (Э1., Э2., ...), as in the PDF."""
    def enum(m):
        opts, body = m.group(1), m.group(2)
        lab = re.search(r'label=([^,\]]*?)\\arabic\*([^,\]]*)', opts or '')
        if not lab:
            return '\\begin{enumerate}' + body + '\\end{enumerate}'
        n = [0]

        def item(mi):
            n[0] += 1
            return '\\item[%s%d%s] ' % (lab.group(1), n[0], lab.group(2))
        return '\\begin{description}' + re.sub(r'\\item\b(?!\[)\s*', item, body) + '\\end{description}'
    s = re.sub(r'\\begin\{enumerate\}(\[[^\]]*\])?(.*?)\\end\{enumerate\}', enum, s, flags=re.S)
    return re.sub(r'\\begin\{(itemize|description)\}\[[^\]]*\]', r'\\begin{\1}', s)


def labels():
    """\\newlabel{key}{{number}{page}...} of the .aux."""
    aux = open(os.path.join(BUILD, 'main.aux'), encoding='utf-8').read()
    return {m.group(1): m.group(2) for m in re.finditer(r'\\newlabel\{([^}]+)\}\{\{([^}]*)\}', aux)}


ENV_START = re.compile(r'\\begin\{(figure|center|longtable|tabularx|tabular|titlepage)\}')


def tgem_at(s, pos):
    """The \\tgem in force at pos: the last \\setlength\\tgem since the start of the enclosing figure/table (5mm)."""
    starts = [m.start() for m in ENV_START.finditer(s, 0, pos)]
    lo = starts[-1] if starts else 0
    # a group opened just before the environment ({\\small\\setlength\\tgem{5mm} \\begin{longtable}) counts too
    lo = max(0, s.rfind('\n\n', 0, lo))
    found = re.findall(r'\\setlength\\tgem\{([^}]+)\}', s[lo:pos])
    return found[-1] if found else '5mm'


def take_drawings(s):
    """Every tikzpicture and inline \\tikz[..]{..} -> a placeholder; returns the text and the drawings."""
    out, figs, i = [], [], 0
    pat = re.compile(r'\\begin\{tikzpicture\}|\\tikz(?=\s*[\[{])')
    while True:
        m = pat.search(s, i)
        if not m:
            out.append(s[i:])
            break
        out.append(s[i:m.start()])
        if m.group(0).startswith('\\begin'):
            e = s.index('\\end{tikzpicture}', m.end()) + len('\\end{tikzpicture}')
            inline = False
        else:
            j = m.end()
            while s[j].isspace():
                j += 1
            if s[j] == '[':
                d = 0
                for k in range(j, len(s)):
                    d += {'[': 1, ']': -1}.get(s[k], 0)
                    if d == 0:
                        j = k + 1
                        break
            while s[j].isspace():
                j += 1
            e = braced(s, j)
            inline = True
        figs.append(dict(code=s[m.start():e], tgem=tgem_at(s, m.start()), inline=inline))
        out.append(f'TIKZFIG{len(figs) - 1:03d}X')
        i = e
    return ''.join(out), figs


def render(figs):
    """All drawings in one XeLaTeX run (a page each), then SVG per page; returns size and depth of each (pt)."""
    progress.note(f"XeLaTeX · подготовка {len(figs)} чертежей · журнал build/fig/figs.log")
    os.makedirs(FIG_BUILD, exist_ok=True)
    if os.path.isdir(FIG):
        shutil.rmtree(FIG)
    os.makedirs(FIG)
    doc = ['\\input{preamble.tex}', '\\usepackage[active,tightpage]{preview}', '\\setlength\\PreviewBorder{0.5pt}',
           '\\pagestyle{empty}', '\\begin{document}']
    for f in figs:
        doc.append('\\begin{preview}\\setlength\\tgem{%s}\\sbox0{%s}\\typeout{FIGDIM \\the\\ht0\\space\\the\\dp0\\space'
                   '\\the\\wd0}\\usebox0\\end{preview}' % (f['tgem'], f['code']))
    doc.append('\\end{document}')
    open(os.path.join(FIG_BUILD, 'figs.tex'), 'w', encoding='utf-8').write('\n'.join(doc) + '\n')
    r = subprocess.run(
        ['xelatex', '-interaction=nonstopmode', '-halt-on-error', '-file-line-error',
         '-output-directory=build/fig', 'build/fig/figs.tex'], cwd=SRC)
    if r.returncode:
        sys.exit(f'XeLaTeX: код {r.returncode} · {os.path.join(FIG_BUILD, "figs.log")}')
    log = open(os.path.join(FIG_BUILD, 'figs.log'), encoding='utf-8', errors='replace').read()
    if not os.path.exists(os.path.join(FIG_BUILD, 'figs.pdf')):
        sys.exit(f'XeLaTeX не записал {os.path.join(FIG_BUILD, "figs.pdf")}')
    # height, depth and width of each drawing (pt), from \\typeout
    snip = [tuple(float(x) for x in m.groups()) for m in re.finditer(r'FIGDIM (-?[\d.]+)pt ?(-?[\d.]+)pt ?(-?[\d.]+)pt', log)]
    assert len(snip) == len(figs), (len(snip), len(figs))
    for k in progress.track("Конвертация чертежей в SVG", range(len(figs)),
                            describe=lambda k: f"fig-{k:03d}.svg", every=10):
        subprocess.run(['pdftocairo', '-svg', '-f', str(k + 1), '-l', str(k + 1), os.path.join(FIG_BUILD, 'figs.pdf'),
                        os.path.join(FIG, f'fig-{k:03d}.svg')], check=True)
        h, d, w = snip[k]
        figs[k].update(h=h, d=d, w=w)


GLYPHS = re.compile(r'\{\\(?:tgsmall|tengw)\s*((?:\\symbol\{"[0-9A-Fa-f]+\}\s*)+)\}|\\TGtext\{((?:\\symbol\{"[0-9A-Fa-f]+\}\s*)+)\}')


def take_glyphs(s):
    def rep(m):
        codes = re.findall(r'"([0-9A-Fa-f]+)', m.group(1) or m.group(2))
        return 'TGLYPH' + 'x'.join(c.upper() for c in codes) + 'XEND'
    return GLYPHS.sub(rep, s)


def number_figures(s):
    """'Рис. N.' at the head of each caption of a figure, as LaTeX numbers them (the figure counter)."""
    out, n, i = [], 0, 0
    for m in re.finditer(r'\\begin\{figure\}.*?\\end\{figure\}', s, re.S):
        out.append(s[i:m.start()])
        body = m.group(0)
        if '\\caption{' in body:
            n += 1
            body = body.replace('\\caption{', '\\caption{Рис.~%d. ' % n, 1)
        out.append(body)
        i = m.end()
    out.append(s[i:])
    return ''.join(out), n


def main():
    progress.note(f"Чтение LaTeX и ссылок из main.aux · {OUT}")
    L = labels()
    pre = strip_comments(open(os.path.join(SRC, 'preamble.tex'), encoding='utf-8').read())
    tex = strip_comments(open(os.path.join(SRC, 'main.tex'), encoding='utf-8').read())
    body = tex[tex.index('\\begin{document}') + len('\\begin{document}'):tex.index('\\end{document}')]
    body = simple_lists(simple_multicolumns(simple_tables(unroll(expand(body)))))
    body, figs = take_drawings(body)
    render(figs)
    body = take_glyphs(body)
    # \\paragraph is a run-in heading without a number in the PDF: bold text here too
    body = re.sub(r'\\paragraph\*?\{', r'\\textbf{', body)
    body, nfig = number_figures(body)
    # figure numbers in the .aux must be the ones counted here
    for k, v in L.items():
        if k.startswith('fig:') and not re.fullmatch(r'\d+', v):
            print('label', k, v)
    body = re.sub(r'\\(?:ref|autoref)\{([^}]+)\}', lambda m: L.get(m.group(1), '??'), body)
    body = re.sub(r'\\pageref\{[^}]+\}', '', body)
    missing = sorted(set(re.findall(r'\\(?:ref)\{([^}]+)\}', tex)) - set(L))
    if missing:
        print('no number for', missing)
    rel = os.path.relpath(SRC, OUT_DIR)
    # the drawings: \includegraphics of their SVG; pictures: where they lie (paths are relative to docs/src)
    body = re.sub(r'(\\includegraphics(?:\[[^]]*\])?\{)([^}]+)\}',
                  lambda m: m.group(1) + os.path.normpath(os.path.join(rel, m.group(2))).replace(os.sep, '/') + '}', body)
    for k, f in enumerate(figs):
        body = body.replace(f'TIKZFIG{k:03d}X', '\\includegraphics{html/fig/fig-%03d.svg}' % k)
    # what pandoc should know of the preamble: the simple macros (numbers of the generated files, \code, \un)
    macros = [ln for ln in expand(pre).split('\n') if re.match(r'\s*\\(?:re)?newcommand\s*\{?\\[a-zA-Z]', ln)
              and not re.search(r'\\(tengw|selectfont|XeTeXglyph|@@input|fontsize)', ln)]
    prelude = '\n'.join(macros) + '\n'
    # every table on its own through pandoc: a table pandoc cannot read then stays one table's trouble, not the text's
    tables = []

    def table(m):
        r = subprocess.run(['pandoc', '-f', 'latex', '-t', 'html5', '--katex'],
                           input=prelude + '\\begin{document}\n' + m.group(0) + '\n\\end{document}\n',
                           capture_output=True, text=True)
        if '<table' not in r.stdout:
            print('table not read:', m.group(0)[:120].replace('\n', ' '))
        tables.append(r.stdout)
        if len(tables) % 10 == 0:
            progress.note(f"Pandoc · таблиц обработано {len(tables)}")
        return '\n\nRAWTABLE%03dX\n\n' % (len(tables) - 1)
    body = re.sub(r'\\begin\{(longtable|tabularx|tabular)\}.*?\\end\{\1\}', table, body, flags=re.S)
    progress.note(f"Pandoc · таблиц обработано {len(tables)} · сборка HTML документа")
    src = prelude + '\\begin{document}\n' + body + '\n\\end{document}\n'
    src = re.sub(r'\\begin\{titlepage\}|\\end\{titlepage\}', '', src)
    os.makedirs(BUILD, exist_ok=True)
    flat = os.path.join(BUILD, 'flat.tex')
    open(flat, 'w', encoding='utf-8').write(src)
    css = os.path.join(ASSETS, 'style.css')
    nav = os.path.join(BUILD, 'nav.html')
    pdf = os.path.splitext(os.path.basename(OUT))[0] + '.pdf'
    model = os.path.relpath(os.path.join(paths.WEB, 'tpm2-model.html'), OUT_DIR).replace(os.sep, '/')
    open(nav, 'w', encoding='utf-8').write(
        f'<nav class="doclinks"><a href="{pdf}">PDF</a> · <a href="{model}">модель машинки (3D)</a> · '
        '<a href="https://github.com/Ranatar/niretequa">исходники</a></nav>\n')
    r = subprocess.run(['pandoc', flat, '-f', 'latex', '-t', 'html5', '-s', '--katex=html/katex/', '--include-before-body', nav, '--number-sections', '--toc',
                        '--toc-depth=2', '-M', 'pagetitle=' + TITLE, '-M', 'lang=ru', '-c', 'html/style.css', '-o', OUT],
                       capture_output=True, text=True, cwd=OUT_DIR)
    if r.returncode:
        sys.exit(r.stderr)
    warn = [ln for ln in r.stderr.split('\n') if ln.strip()]
    h = open(OUT, encoding='utf-8').read()
    h = re.sub(r'(?:<p>)?RAWTABLE(\d{3})X(?:</p>)?', lambda m: tables[int(m.group(1))], h)
    h = re.sub(r'TGLYPH([0-9A-Fx]+)XEND',
               lambda m: '<span class="tg">' + ''.join('&#x%s;' % c for c in m.group(1).split('x')) + '</span>', h)
    # the drawings from the tables keep the baseline and the size of the PDF
    def img(m):
        k = int(m.group(2)); f = figs[k]
        st = f'width:{f["w"] + 1:.2f}pt;height:{f["h"] + f["d"] + 1:.2f}pt'
        if f['inline']:
            st += f';vertical-align:{-(f["d"] + 0.5):.2f}pt'
        return f'<img src="{m.group(1)}" class="{"tikz-inline" if f["inline"] else "tikz"}" style="{st}" alt=""'
    h = re.sub(r'<img src="(html/fig/fig-(\d{3})\.svg)"(?: style="[^"]*")?(?: alt="[^"]*")?', img, h)
    # the appendices are lettered (A, B, ...) as in the PDF, pandoc goes on counting
    if '\\appendix' in body:
        n_main = len(re.findall(r'\\section\{', body[:body.index('\\appendix')]))

        def letter(m):
            n = int(m.group(2))
            return m.group(1) + (chr(ord('A') + n - n_main - 1) if n > n_main else str(n))
        h = re.sub(r'(data-number=")(\d+)(?=[."])', letter, h)
        h = re.sub(r'(class="(?:header|toc)-section-number">)(\d+)(?=[.<])', letter, h)
    # the contents after the title block (in the PDF it follows the title page), not before it
    m = re.search(r'<nav id="TOC".*?</nav>\n?', h, re.S)
    if m:
        h = h[:m.start()] + h[m.end():]
        k = h.index('<h1 data-number=')
        h = h[:k] + m.group(0) + h[k:]
    open(OUT, 'w', encoding='utf-8').write(h)
    # the style; the fonts are the repository's own (fonts/), not copies
    os.makedirs(ASSETS, exist_ok=True)
    open(css, 'w', encoding='utf-8').write(CSS.replace('url(fonts/', 'url(%s/' % os.path.relpath(paths.FONTS_DIR, ASSETS)))
    left = sorted(set(re.findall(r'TIKZFIG\d+X|TGLYPH\w+', h)))
    print(f'{OUT}: {len(figs)} drawings, {nfig} figures, {len(h) // 1024} KB; pandoc warnings {len(warn)}'
          + (f'; LEFT {left[:5]}' if left else ''))
    for w_ in warn[:60]:
        print('  ', w_)


CSS = """@font-face{font-family:'PT Serif';src:url(fonts/PT_Serif-Web-Regular.ttf)}
@font-face{font-family:'PT Serif';font-weight:bold;src:url(fonts/PT_Serif-Web-Bold.ttf)}
@font-face{font-family:'PT Serif';font-style:italic;src:url(fonts/PT_Serif-Web-Italic.ttf)}
@font-face{font-family:'PT Serif';font-weight:bold;font-style:italic;src:url(fonts/PT_Serif-Web-BoldItalic.ttf)}
@font-face{font-family:'PT Sans';src:url(fonts/PT_Sans-Web-Regular.ttf)}
@font-face{font-family:'PT Sans';font-weight:bold;src:url(fonts/PT_Sans-Web-Bold.ttf)}
@font-face{font-family:'PT Mono';src:url(fonts/PTMono.ttf)}
@font-face{font-family:'Alcarin Tengwar';src:url(fonts/AlcarinTengwar-Regular.otf)}
html{background:#fff;color:#1F2328}
body{font-family:'PT Serif',serif;font-size:17px;line-height:1.5;max-width:52em;margin:0 auto;padding:2em 1.2em 6em}
h1,h2,h3,h4,h5{font-family:'PT Sans',sans-serif;line-height:1.25}
h1.title{font-size:1.9em}
code,tt{font-family:'PT Mono',monospace;font-size:.9em}
.tg{font-family:'Alcarin Tengwar';font-size:1.45em;line-height:1}
figure{margin:1.6em 0;text-align:center}
figure img{max-width:100%;height:auto}
.katex{font-size:1.05em}
.math.display{display:block;overflow-x:auto}
img.tikz{max-width:100%;height:auto}
img.tikz-inline{max-width:none}
figcaption{font-size:.88em;text-align:left;margin-top:.4em}
table{border-collapse:collapse;margin:1em auto;font-size:.86em}
th,td{padding:.15em .55em;vertical-align:baseline}
th{white-space:nowrap}
dt{font-weight:bold;margin-top:.6em}
dd{margin-left:1.6em}
dd > p{margin:.2em 0}
thead th{border-bottom:1px solid #888}
table{border-top:1.5px solid #333;border-bottom:1.5px solid #333}
nav.doclinks{font-family:'PT Sans',sans-serif;font-size:.92em;margin-bottom:1.5em}
nav#TOC{font-family:'PT Sans',sans-serif;font-size:.92em}
nav#TOC ul{list-style:none;padding-left:1.2em}
a{color:#1F5FAD}
"""

if __name__ == '__main__':
    main()
