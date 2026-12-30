"""rev. 0.16b: what GitHub Pages shows (the branch gh-pages): the model's page at the top, the document in doc/.

Usage: python3 -I tools/docs/pages.py SITE_DIR        (SITE_DIR -- a worktree of gh-pages; `make pages` makes one)

  /                 the model's page (gen/web: index.html is tpm2-model.html, its script, style, data and font sets) and
                    the page of the order of assembly (tpm2-assembly.html, its script and data; it uses the model's data)
  /doc/             the document (docs/tpm2-design-<ver>.html as index.html) with everything it uses copied beside it:
                    fig/ (the drawings, SVG), katex/, style.css, fonts/ (the ones style.css names), img/ (the renders and
                    pictures it shows from gen/, same subfolders), tpm2-design.pdf (the PDF under a name that does not
                    change with the revision, so that the model's page can link to it)
In the repository the document refers to gen/ and fonts/ where they lie; here the links are rewritten to the copies.
doc/ is made anew each time; at the top only the model's files are replaced.
"""
import glob
import hashlib
import os
import re
import shutil
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402

from tpm_progress import Console

progress = Console("веб / сайт")
SITE = os.path.abspath(sys.argv[1])
DOC = os.path.join(SITE, 'doc')
MODEL_FILES = ('tpm2-model.html', 'tpm2-model.js', 'tpm2-model.css', 'tpm2-model-data.js', 'model.json', 'model.bin',
               'tpm2-assembly.html', 'tpm2-assembly.js', 'tpm2-assembly-data.js',
               'tpm2-i18n.js')                                  # rev. 0.16b: the pages' languages     # rev. 0.16b: the order of assembly


def copy(src, dst):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copyfile(src, dst)


def stamp(f):
    return hashlib.md5(open(f, 'rb').read()).hexdigest()[:10]


def stamped_doc():
    """rev. 0.24a: the same for the document: its PDF keeps its name from revision to revision, and the browser opened the old one;
    a drawing's number passes to another drawing"""
    f = os.path.join(DOC, 'index.html'); h = open(f, encoding='utf-8').read()

    def ref(m):
        q = os.path.join(DOC, m.group(2))
        return f'{m.group(1)}="{m.group(2)}?{stamp(q)}"' if os.path.exists(q) else m.group(0)
    h, n = re.subn(r'\b(src|href)="((?:(?:fig|img)/[^"?#]+|style\.css|tpm2-design\.pdf))"', ref, h); assert n > 50, n
    open(f, 'w', encoding='utf-8').write(h)
    pdf, doc = stamp(os.path.join(DOC, 'tpm2-design.pdf')), stamp(f); n = 0
    for g in ('index.html', 'tpm2-model.html', 'tpm2-assembly.html', 'tpm2-i18n.js'):          # the links are in the translations too
        g = os.path.join(SITE, g); h = open(g, encoding='utf-8').read()
        h, k = re.subn(r'(niretequa/doc/)(tpm2-design\.pdf)?(?=\\?")', lambda m: f'{m.group(1)}{m.group(2)}?{pdf}' if m.group(2) else f'{m.group(1)}?{doc}', h); n += k
        open(g, 'w', encoding='utf-8').write(h)
    assert n >= 8, n


def stamped():
    """rev. 0.24: the sum of a script's (a style's) content in its address. The browser keeps the files for ten minutes, each on its own:
    after an update it could take the new order of assembly with the old model, and the page would not open"""
    for page in ('index.html', 'tpm2-model.html', 'tpm2-assembly.html'):
        f = os.path.join(SITE, page); h = open(f, encoding='utf-8').read()

        def ref(m):
            q = os.path.join(SITE, m.group(2))
            return f'{m.group(1)}="{m.group(2)}?{hashlib.md5(open(q, "rb").read()).hexdigest()[:10]}"' if os.path.exists(q) else m.group(0)
        h, n = re.subn(r'\b(src|href)="([\w.-]+\.(?:js|css))"', ref, h); assert n >= 3, (page, n)
        open(f, 'w', encoding='utf-8').write(h)


def main():
    progress.note(f"Копирование страницы модели и порядка сборки · {SITE}")
    # the model's page
    for f in MODEL_FILES:
        if os.path.exists(os.path.join(paths.WEB, f)):
            copy(os.path.join(paths.WEB, f), os.path.join(SITE, f))
    copy(os.path.join(paths.WEB, 'tpm2-model.html'), os.path.join(SITE, 'index.html'))
    if os.path.isdir(os.path.join(SITE, 'fonts')):
        shutil.rmtree(os.path.join(SITE, 'fonts'))
    shutil.copytree(os.path.join(paths.WEB, 'fonts'), os.path.join(SITE, 'fonts'))
    progress.note("Подготовка документа, ссылок и ресурсов сайта")
    # the document
    htmls = sorted(glob.glob(os.path.join(paths.DOCS, 'tpm2-design-*.html')))
    assert htmls, 'no docs/tpm2-design-*.html: make doc'
    src = htmls[-1]
    pdf = os.path.splitext(src)[0] + '.pdf'
    if os.path.isdir(DOC):
        shutil.rmtree(DOC)
    os.makedirs(DOC)
    h = open(src, encoding='utf-8').read()
    imgs = set()

    def gen_ref(m):
        rel = m.group(2)
        imgs.add(rel)
        return f'{m.group(1)}="img/{rel}"'
    h = h.replace('href="../gen/web/tpm2-model.html"', 'href="../"')     # the model's page is the site's top
    h = re.sub(r'\b(src|href)="\.\./gen/([^"]+)"', gen_ref, h)
    h = h.replace('="html/fig/', '="fig/').replace('="html/katex/', '="katex/').replace('="html/style.css"', '="style.css"')
    h = h.replace(f'href="{os.path.basename(pdf)}"', 'href="tpm2-design.pdf"')
    left = sorted(set(re.findall(r'(?:src|href)="(\.\./[^"]+|html/[^"]*)"', h)))
    assert not left, left
    open(os.path.join(DOC, 'index.html'), 'w', encoding='utf-8').write(h)
    for rel in progress.track("Копирование иллюстраций", sorted(imgs), every=50):
        copy(os.path.join(paths.GEN, rel), os.path.join(DOC, 'img', rel))
    html_assets = os.path.join(paths.DOCS, 'html')
    shutil.copytree(os.path.join(html_assets, 'fig'), os.path.join(DOC, 'fig'))
    shutil.copytree(os.path.join(html_assets, 'katex'), os.path.join(DOC, 'katex'))
    css = open(os.path.join(html_assets, 'style.css'), encoding='utf-8').read()
    fonts = sorted(set(re.findall(r'url\([./]*fonts/([^)]+)\)', css)))
    css = re.sub(r'url\([./]*fonts/', 'url(fonts/', css)
    open(os.path.join(DOC, 'style.css'), 'w', encoding='utf-8').write(css)
    for f in fonts:
        copy(os.path.join(paths.FONTS_DIR, f), os.path.join(DOC, 'fonts', f))
    copy(pdf, os.path.join(DOC, 'tpm2-design.pdf'))
    stamped_doc()
    stamped()
    n = sum(len(fs) for _, _, fs in os.walk(DOC))
    print(f'{SITE}: model page; doc/ from {os.path.basename(src)}: {n} files, {len(imgs)} pictures, {len(fonts)} fonts')


if __name__ == '__main__':
    main()
