"""rev. 0.16f: opens the model's page (or the assembly page) headless, presses the given buttons, takes a screenshot
and prints the console's errors and warnings and the page's uncaught errors (exit 1 if any uncaught error).

Usage: python3 tools/web/pagecheck.py PAGE_HTML OUT.png [BUTTON_TEXT ...]
  e.g. python3 tools/web/pagecheck.py gen/web/tpm2-model.html /tmp/m.png Motor Sheet
three.js: see tools/web/headless.py (TPM_THREE, TPM_CHROME)."""
import asyncio, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import headless  # noqa: E402


async def main(page, shot, buttons):
    from playwright.async_api import async_playwright
    errs = []
    async with async_playwright() as p:
        b, pg = await headless.open_page(p, page, errors=errs)
        await pg.wait_for_timeout(3000)
        for btn in buttons:
            await pg.get_by_text(btn, exact=True).first.click()
            await pg.wait_for_timeout(3000)
        await pg.screenshot(path=shot)
        await b.close()
    for e in errs[:30]:
        print(e[:400])
    bad = [e for e in errs if e.startswith('pageerror')]
    print(f'{len(errs)} messages, {len(bad)} uncaught errors; screenshot {shot}')
    return 1 if bad else 0


if __name__ == '__main__':
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    sys.exit(asyncio.run(main(sys.argv[1], sys.argv[2], sys.argv[3:])))
