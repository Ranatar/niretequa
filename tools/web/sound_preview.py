"""rev. 0.16b: the page's sound rendered to a file, to hear and to measure it outside the page.
Usage: python3 tools/web/sound_preview.py gen/web/sound.json OUT.wav
Runs tools/web/sound.js in headless Chromium (playwright) into an OfflineAudioContext: a few signs at the middle of the
wind as the page types them (the finger's stroke 40 ms, the cycle by its law, the release 80 ms, a pause), a space,
a backspace, a new line, the winding; writes a 16-bit mono WAV and prints the level and the moment of each sound."""
import asyncio, json, os, sys, wave
import numpy as np
from playwright.async_api import async_playwright

HERE = os.path.dirname(os.path.abspath(__file__))
SR = 44100
SCRIPT = r"""
async (S) => {
  const SND = TPM2_Sound(S);
  const dur = 9.0, octx = new OfflineAudioContext(1, Math.round(44100 * dur), 44100);
  const ctl = SND._offline(octx);
  const log = [];
  let t = 0.2;
  const at = (x) => ctl.at(x);
  const ease = (x) => (x < 0.5 ? 2 * x * x : 1 - Math.pow(-2 * x + 2, 2) / 2);
  const easeInv = (y) => (y < 0.5 ? Math.sqrt(y / 2) : 1 - Math.sqrt((1 - y) * 2) / 2);
  function sign(cell, frac) {
    at(t + 0.04); SND.hit('key_bottom', 1);
    const L = SND.law(cell, frac);
    at(t + 0.04); SND.cycle(L, 1);
    log.push([cell, +(t).toFixed(3), +L.T.toFixed(1)]);
    const tr = t + 0.04 + L.T / 1000 + 0.08;
    at(tr); SND.hit('key_top', 1); SND.hit('frame', 1, 1); SND.hit('frame', 1, 2.5);
    t = tr + 0.12;
  }
  for (const c of ['0,0', '4,1', '2,0', '7,2', '3,0']) sign(c, 0.5);
  sign('idle', 0.5);
  for (const c of ['1,0', '6,3', '5,1']) sign(c, 0.5);
  // backspace
  at(t); SND.hit('key_bottom', 0.7); at(t + 0.09); SND.hit('key_top', 0.8); at(t + 0.18); SND.hit('esc_click', 1); at(t + 0.28); SND.hit('finger', 0.25);
  t += 0.5;
  // new line: the lever's stroke with the ratchet, the carriage back over 40u, the margin stop, the lever back
  const tt = []; for (let i = 1; i <= 3; i++) tt.push(easeInv(0.3 + 0.6 * i / 3) * 220);
  at(t); SND.train('ratchet_ls', tt, 1); t += 0.22;
  const cc = []; for (let i = 1; i <= 40; i++) cc.push(easeInv(i / 40) * 300);
  at(t); SND.train('esc_click', cc, 0.6); SND.roll(300, 1.6); t += 0.3;
  at(t); SND.hit('margin', 1); t += 0.15; at(t); SND.hit('lever_stop', 1); t += 0.4;
  // winding, half a wind in 1.7 s
  const wc = []; for (let i = 1; i <= 70; i++) wc.push(easeInv(i / 70) * 1700);
  at(t); SND.train('wind_click', wc, 1); t += 1.8;
  for (const c of ['0,0', '4,1']) sign(c, 1.0);
  const buf = await octx.startRendering();
  return { y: Array.from(buf.getChannelData(0)), log, t };
}
"""


async def run(sound_json):
    S = json.load(open(sound_json, encoding='utf-8'))
    js = open(os.path.join(HERE, 'sound.js'), encoding='utf-8').read()
    async with async_playwright() as p:
        b = await p.chromium.launch()
        pg = await b.new_page()
        await pg.set_content('<html><body></body></html>')
        await pg.add_script_tag(content=js)
        r = await pg.evaluate(SCRIPT, S)
        await b.close()
    return r


def main(sound_json, out):
    r = asyncio.run(run(sound_json))
    y = np.array(r['y'], np.float32)
    pk = float(np.abs(y).max())
    yy = y / max(pk, 1e-9) * 0.9
    with wave.open(out, 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(SR)
        w.writeframes((yy * 32767).astype(np.int16).tobytes())
    print(f'{out}: {len(y) / SR:.1f} s, peak {pk:.2f} (normalised to 0.9)')
    for cell, t, T in r['log']:
        print(f'  {cell:6s} at {t:.3f} s, cycle {T:.0f} ms')


if __name__ == '__main__':
    main(*sys.argv[1:3])
