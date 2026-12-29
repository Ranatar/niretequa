"""rev. 0.18c: the signatures of the font sets -- each set is rebuilt only when its own font changes: the font file's
bytes and its entry in tools/font/fontsets.py (but for its number, no). Neither the model nor the code of the chain rebuilds them any more (a
full rebuild of the 31 sets takes some 12 hours, and changes of the machine that do not touch the blocks, the combs or
the print point were rebuilding them all). After a change that does touch them -- the type blocks, the combs, the
reading head, the hammer, the ribbon, the sheet, or the code that cuts and checks a set -- rebuild them by hand:
`make fonts-rebuild` (all) or `make fonts-rebuild SETS="alcarin hanno"`.

Writes gen/fonts/<id>/font.sig for every set; a file is rewritten only when its signature changes, so make sees it as
new only then.
Usage: python3 -I tools/font/fontsig.py gen/fonts"""
import os, sys, json, hashlib
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
sys.path.insert(0, os.path.join(paths.TOOLS, 'font'))
import fontsets as FS  # noqa: E402


def main(out):
    changed = []
    for f in FS.FONTSETS:
        h = hashlib.md5()
        h.update(json.dumps({k: v for k, v in f.items() if k != 'no'}, sort_keys=True, ensure_ascii=False).encode())
        fp = os.path.join(paths.ROOT, f['file'])
        if os.path.exists(fp):
            h.update(open(fp, 'rb').read())
        sig = h.hexdigest()
        fn = os.path.join(out, f['id'], 'font.sig')
        old = open(fn).read().strip() if os.path.exists(fn) else None
        if old != sig:
            os.makedirs(os.path.dirname(fn), exist_ok=True)
            open(fn, 'w').write(sig + '\n')
            changed.append(f['id'])
    print(f'font sets: changed fonts {", ".join(changed)} -- these sets will be rebuilt' if changed else
          'font sets: no font changed: the sets stand')


if __name__ == '__main__':
    main(sys.argv[1])
