"""rev. 0.27: pictures of parts from the model's page (as the reader sees them: colours, numbers, springs' coils), without a screen.
Needs playwright with chromium (tools/web/headless.py says where three.js is taken from).

Usage: python3 tools/inspect/shot.py OUT_DIR NAME|/REGEX/ [...] [--page HTML] [--state JSON]
  each NAME (or everything a /REGEX/ finds, together) -> OUT_DIR/0.png, 1.png ...
  --page   default gen/web/tpm2-model.html
  --state  fields of the page's state set first, e.g. '{"tier": 1}'"""
import asyncio, json, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')); import paths  # noqa: E402
sys.path.insert(0, os.path.join(paths.ROOT, 'tools', 'web')); import headless  # noqa: E402
from playwright.async_api import async_playwright  # noqa: E402

VIEW = """(n)=>{const T=window.__tpm,R=n[0]==='/'?new RegExp(n.slice(1,-1)):null,b=new THREE.Box3();let k=0;
T.scene.traverse(m=>{if(!m.isMesh)return;const u=m.userData&&m.userData.n;m.visible=!!u&&(R?R.test(u):u===n);if(m.visible){b.expandByObject(m,true);k++}});
if(!k)return 0;const c=b.getCenter(new THREE.Vector3()),s=b.getSize(new THREE.Vector3()).length();T.camera.near=.05;T.controls.minDistance=0;
T.controls.target.copy(c);T.camera.position.copy(c).add(new THREE.Vector3(1,.7,.5).normalize().multiplyScalar(s*1.6));T.camera.updateProjectionMatrix();T.controls.update();return k}"""


async def main():
    a = sys.argv[1:]; page, state = os.path.join(paths.GEN, 'web', 'tpm2-model.html'), None
    for k in ('--page', '--state'):
        if k in a:
            i = a.index(k); v = a[i + 1]; del a[i:i + 2]
            page, state = (os.path.abspath(v), state) if k == '--page' else (page, json.loads(v))
    if len(a) < 2:
        sys.exit(__doc__)
    os.makedirs(a[0], exist_ok=True)
    async with async_playwright() as p:
        b, pg = await headless.open_page(p, page, errors=[])
        await pg.wait_for_timeout(1500)
        if state:
            await pg.evaluate('(s)=>{Object.assign(window.__tpm.st,s);window.__tpm.apply()}', state)
        for i, n in enumerate(a[1:]):
            k = await pg.evaluate(VIEW, n); await pg.wait_for_timeout(900)
            f = os.path.join(a[0], f'{i}.png'); await pg.screenshot(path=f, clip=dict(x=0, y=160, width=770, height=550)); print(n, 'деталей', k, f)
        await b.close()


asyncio.run(main())
