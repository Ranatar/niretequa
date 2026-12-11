"""rev. 0.16f: opening the model's page in headless Chromium for the checks (pagecheck.py, printcheck.py).

three.js r128 is served from local files (the CDN may be out of reach): TPM_THREE -- the folder of the npm package
three@0.128 (with build/three.min.js and examples/js/controls/OrbitControls.js), default /tmp/threejs/node_modules/three
(`npm install --prefix /tmp/threejs three@0.128`). TPM_CHROME -- a Chrome/Chromium to run instead of playwright's own.
Other requests from the page (web fonts) are refused, so the checks run the same offline."""
import os

THREE = os.environ.get('TPM_THREE', '/tmp/threejs/node_modules/three')
GL_ARGS = ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist']


async def open_page(p, html, width=1200, height=800, errors=None):
    """a page of the browser with the model's page loaded and ready (window.__READY); errors: a list that gets the
    console's errors and warnings and the page's uncaught errors"""
    kw = dict(args=GL_ARGS)
    if os.environ.get('TPM_CHROME'):
        kw['executable_path'] = os.environ['TPM_CHROME']
    b = await p.chromium.launch(**kw)
    pg = await b.new_page(viewport={'width': width, 'height': height})
    if errors is not None:
        pg.on('console', lambda m: errors.append(f'{m.type}: {m.text}') if m.type in ('error', 'warning') else None)
        pg.on('pageerror', lambda e: errors.append(f'pageerror: {e}'))
    files = {'three.min.js': os.path.join(THREE, 'build', 'three.min.js'),
             'OrbitControls.js': os.path.join(THREE, 'examples', 'js', 'controls', 'OrbitControls.js')}

    async def route(r):
        u = r.request.url
        for k, f in files.items():
            if k in u:
                return await r.fulfill(path=f, content_type='application/javascript')
        if u.startswith('file://') or u.startswith('data:') or u.startswith('blob:'):
            return await r.continue_()
        await r.abort()
    await pg.route('**/*', route)
    await pg.goto('file://' + os.path.abspath(html))
    await pg.wait_for_function('window.__READY === true', timeout=180000)
    return b, pg
