"""rev. 0.16f: types a phrase on the model's page and checks the sheet against the transcriber's preview: the same
signs, in the same order, at the same places (to 0.01 mm, the line moved as a whole). The page is typed through
"Print" as a user would; a headless browser draws slowly, so this also checks that a long frame does not move what
is printed (the error of 0.16b-0.16f: the feed started 28 ms after the blow and a frame that passed both printed on
the fed carriage). About 10 s a sign without a GPU.

Usage: python3 tools/web/printcheck.py [PAGE_HTML] [PHRASE] [--mode MODE] [--svg PREFIX]
  defaults: gen/web/tpm2-model.html, 'elen sila lumenn omentielvo', the page's default mode
  --svg PREFIX  also saves PREFIX.sheet.svg and PREFIX.preview.svg (the page's own exports)
three.js: see tools/web/headless.py (TPM_THREE, TPM_CHROME). Exit 1 on a difference."""
import asyncio, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
import headless  # noqa: E402

TOL = 0.01


async def run(page, phrase, mode, svg):
    from playwright.async_api import async_playwright
    errs = []
    async with async_playwright() as p:
        b, pg = await headless.open_page(p, page, errors=errs)
        if mode:
            await pg.select_option('#tr-mode', mode)
        await pg.fill('#tr-in', phrase)
        await pg.dispatch_event('#tr-in', 'input')
        prev = json.loads(await pg.evaluate('JSON.stringify(window.__tpm.compose(window.__tpm.tr().items))'))
        await pg.click('#tr-print')
        await pg.wait_for_timeout(500)
        t0 = time.time()
        while not await pg.evaluate('window.__tpm.idle()'):
            if time.time() - t0 > 1800:
                print('the page did not finish typing in 30 min'); return 1
            await pg.wait_for_timeout(2000)
        sheet = json.loads(await pg.evaluate('JSON.stringify(window.__tpm.lines().slice().reverse().filter(l => l.length))'))
        if svg:
            for btn, suf in (('#sheet-svg', 'sheet'), ('#tr-svg', 'preview')):
                async with pg.expect_download() as dl:
                    await pg.click(btn)
                await (await dl.value).save_as(f'{svg}.{suf}.svg')
        await b.close()
    bad = [e for e in errs if e.startswith('pageerror') or 'не та литера' in e]
    P = [(g['g'], g['x'], g.get('y') or 0) for ln in prev for g in ln]
    S = [(g['g'], g['x'], g.get('y') or 0) for ln in sheet for g in ln]
    ok = len(P) == len(S) and all(a[0] == c[0] for a, c in zip(P, S))
    dx = S[0][1] - P[0][1] if ok and P else 0
    worst = max((abs(c[1] - dx - a[1]) for a, c in zip(P, S)), default=0) if ok else None
    print(f'phrase {phrase!r}: preview {len(P)} signs, sheet {len(S)} signs')
    if not ok:
        print('  signs differ:', [a[0] for a in P], [c[0] for c in S])
    else:
        print(f'  worst place difference {worst:.3f} mm' + (f' (tolerance {TOL})' if worst > TOL else ''))
        for a, c in zip(P, S):
            if abs(c[1] - dx - a[1]) > TOL:
                print(f'    {a[0]}: preview {a[1]:.2f}, sheet {c[1] - dx:.2f}')
    for e in bad:
        print(' ', e[:300])
    return 0 if ok and worst <= TOL and not bad else 1


if __name__ == '__main__':
    a = sys.argv[1:]
    def opt(k):
        if k in a:
            i = a.index(k); v = a[i + 1]; del a[i:i + 2]; return v
    mode, svg = opt('--mode'), opt('--svg')
    page = a[0] if a else os.path.join(paths.GEN, 'web', 'tpm2-model.html')
    phrase = a[1] if len(a) > 1 else 'elen sila lumenn omentielvo'
    sys.exit(asyncio.run(run(page, phrase, mode, svg)))
