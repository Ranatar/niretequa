// rev. 0.16b: the sound of the machine, synthesised from the model and the physics (tools/web/sound.py -> C.SOUND).
// Nothing is recorded. A blow is the response of the parts that meet (their modes: damped sines, estimated from each
// part's mass, inertia and material) to a half-sine force pulse as long as the contact, plus the contact's own noise,
// passed partly through the body (base plate, frame and case: a convolution with their modes). Loudness goes as the
// square root of the blow's energy. The moments of a cycle (the blow, the feelers, the feed, the latch) and the shaft's
// angle against time come from stage 2b for the sign's cell at three winds; the page turns the cycle by that law.
// eslint-disable-next-line no-unused-vars
function TPM2_Sound(S) {
  'use strict';
  if (!S) return null;
  let ctx = null,
    out = null,
    dry = null,
    wet = null,
    on = false,
    vol = 0.7;
  const cache = new Map();
  const E_REF = 0.02; // J: the hammer's blow is the loudest ordinary sound

  // ---------------------------------------------------------------- the law of a cycle
  const WN = S.winds; // barrel torque at the end of wind, middle, full
  function lawOf(cell, frac) {
    // frac: the reserve over the full wind (1 full, 0 end); the spring's torque is linear in the wound turns
    const c = S.cyc[cell] || S.cyc.idle;
    const M = WN[0] + (WN[2] - WN[0]) * Math.max(0, Math.min(1, frac));
    let i = M <= WN[1] ? 0 : 1;
    const f = (M - WN[i]) / (WN[i + 1] - WN[i]);
    const a = c[S.wind_names[i]],
      b = c[S.wind_names[i + 1]];
    const T = a.T + (b.T - a.T) * f;
    const near = f < 0.5 ? a : b,
      k = T / near.T;
    const tab = near.tab.map(([ang, t]) => [ang, t * k]);
    const ev = near.ev.map(([kind, t, x]) => [kind, t * k, kind === 'roll' ? x * k : x]);
    return {
      T,
      tab,
      ev,
      phi(tm) {
        // shaft angle (deg) at tm (ms) from the trip
        if (tm <= 0) return 0;
        for (let j = 1; j < tab.length; j++)
          if (tm <= tab[j][1]) return tab[j - 1][0] + ((tab[j][0] - tab[j - 1][0]) * (tm - tab[j - 1][1])) / (tab[j][1] - tab[j - 1][1]);
        return 360;
      },
      omega(tm) {
        // rad/s
        for (let j = 1; j < tab.length; j++)
          if (tm <= tab[j][1]) return ((tab[j][0] - tab[j - 1][0]) * (Math.PI / 180)) / ((tab[j][1] - tab[j - 1][1]) / 1000);
        return 0;
      },
      feed: ev.find((e) => e[0] === 'roll') || null,
    };
  }

  // ---------------------------------------------------------------- audio graph
  function body() {
    // the body's response: its modes summed, 1.2 s
    const sr = ctx.sampleRate,
      n = Math.round(sr * 1.2),
      b = ctx.createBuffer(1, n, sr),
      y = b.getChannelData(0);
    let s = 12345;
    const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647) * 2 - 1;
    for (const [f, d, g] of S.body) {
      const w = 2 * Math.PI * f,
        ph = rnd() * Math.PI,
        sign = rnd() < 0 ? -1 : 1;
      const m = Math.min(n, Math.round(sr * d * 7));
      for (let i = 0; i < m; i++) y[i] += sign * g * Math.exp(-i / sr / d) * Math.sin((w * i) / sr + ph);
    }
    let pk = 0;
    for (let i = 0; i < n; i++) pk = Math.max(pk, Math.abs(y[i]));
    if (pk > 0) for (let i = 0; i < n; i++) y[i] /= pk * 6;
    y[0] += 1; // the direct path
    return b;
  }
  let base = null; // the offline check sets the moment of each call itself
  function init(given) {
    if (ctx && !given) return;
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC && !given) return;
    ctx = given || new AC();
    out = ctx.createGain();
    out.gain.value = vol;
    const comp = ctx.createDynamicsCompressor();
    comp.threshold.value = -10;
    comp.ratio.value = 4;
    out.connect(comp).connect(ctx.destination);
    dry = ctx.createGain();
    dry.gain.value = 0.45;
    dry.connect(out);
    const cv = ctx.createConvolver();
    cv.normalize = false;
    cv.buffer = body();
    wet = ctx.createGain();
    wet.gain.value = 0.55;
    wet.connect(cv).connect(out);
  }

  // ---------------------------------------------------------------- one blow
  const pulse = (f, tau) => {
    // the half-sine force pulse of length tau: its spectrum at f, 1 at f = 0
    const x = 2 * f * tau;
    if (Math.abs(1 - x * x) < 1e-6) return Math.PI / 4;
    return Math.abs(Math.cos((Math.PI * x) / 2) / (1 - x * x));
  };
  function render(kind, scale) {
    const key = kind + '|' + scale.toFixed(2);
    if (cache.has(key)) return cache.get(key);
    const K = S.K[kind],
      src = S.src[kind] || [];
    const sr = ctx.sampleRate,
      tau = K.tau,
      E = K.E * scale * scale,
      amp = Math.sqrt(E / E_REF);
    let dmax = 0.02;
    for (const p of src) for (const [, d] of S.modes[p]) dmax = Math.max(dmax, d);
    const n = Math.round(sr * Math.min(1.0, 5 * dmax + 3 * tau)),
      buf = ctx.createBuffer(1, n, sr),
      y = buf.getChannelData(0);
    let s = key.length * 7919 + 17;
    const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647) * 2 - 1;
    // the parts' modes, excited by the pulse
    const wp = 1 / Math.sqrt(Math.max(1, src.length));
    for (const p of src)
      for (const [f, d, g] of S.modes[p]) {
        const a = wp * g * pulse(f, tau) * 3.0,
          w = (2 * Math.PI * f) / sr,
          ph = rnd() * 0.3;
        if (a < 1e-4) continue;
        const m = Math.min(n, Math.round(sr * d * 7));
        for (let i = 0; i < m; i++) y[i] += a * Math.exp(-i / sr / d) * Math.sin(w * i + ph);
      }
    // the contact itself: noise under a half-sine of the contact's length, low-passed at about 1/tau
    const nc = Math.max(4, Math.round(sr * tau * 1.5)),
      lp = Math.exp((-2 * Math.PI * Math.min(0.45 * sr, 0.8 / tau)) / sr);
    let z = 0;
    for (let i = 0; i < nc && i < n; i++) {
      z = (1 - lp) * rnd() + lp * z;
      y[i] += 1.0 * z * Math.sin((Math.PI * i) / nc);
    }
    for (let i = 0; i < n; i++) y[i] *= amp;
    const fade = Math.min(n, Math.round(sr * 0.005));
    for (let i = 0; i < fade; i++) y[n - 1 - i] *= i / fade;
    cache.set(key, buf);
    return buf;
  }
  function blowAt(t, kind, scale) {
    if (!S.K[kind]) return;
    const b = ctx.createBufferSource();
    b.buffer = render(kind, Math.max(0.05, Math.min(2, scale)));
    b.connect(dry);
    b.connect(wet);
    b.start(t);
  }
  let noiseBuf = null;
  function noise() {
    if (noiseBuf) return noiseBuf;
    const n = ctx.sampleRate * 2;
    noiseBuf = ctx.createBuffer(1, n, ctx.sampleRate);
    const y = noiseBuf.getChannelData(0);
    for (let i = 0; i < n; i++) y[i] = Math.random() * 2 - 1;
    return noiseBuf;
  }
  function rollAt(t, dur, level) {
    // a carriage on its rails: rolling noise rising with the speed, cut at the stop
    const src = ctx.createBufferSource();
    src.buffer = noise();
    src.loop = true;
    const bp = ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.value = 1800;
    bp.Q.value = 0.8;
    const g = ctx.createGain();
    g.gain.setValueAtTime(0, t);
    g.gain.linearRampToValueAtTime(0.05 * level, t + dur);
    g.gain.linearRampToValueAtTime(0, t + dur + 0.004);
    src.connect(bp).connect(g);
    g.connect(dry);
    g.connect(wet);
    src.start(t);
    src.stop(t + dur + 0.01);
  }
  function whirr(t0, law, slow) {
    // the governor's fan (four blades, 32/8 above the shaft) and the gears' mesh, following the shaft's speed
    const dt = 0.004,
      Ts = (law.T / 1000) * slow,
      N = Math.max(2, Math.ceil(Ts / dt) + 1);
    const om = new Float32Array(N),
      fb = new Float32Array(N),
      gm = new Float32Array(N),
      gn = new Float32Array(N);
    const r = S.gov.ratio;
    for (let i = 0; i < N; i++) {
      const w = law.omega((i * dt * 1000) / slow) / slow; // rad/s of the shaft
      om[i] = w;
      fb[i] = Math.max(1, (S.gov.blades * r * w) / (2 * Math.PI));
      gm[i] = Math.max(1, (32 * w) / (2 * Math.PI));
      const x = Math.min(1.5, w / 25);
      gn[i] = 0.06 * x * x;
    }
    const src = ctx.createBufferSource();
    src.buffer = noise();
    src.loop = true;
    const bp = ctx.createBiquadFilter();
    bp.type = 'bandpass';
    bp.frequency.value = 1100;
    bp.Q.value = 0.6;
    const am = ctx.createGain();
    am.gain.value = 0.5;
    const lfo = ctx.createOscillator();
    lfo.frequency.setValueCurveAtTime(fb, t0, Ts);
    const lg = ctx.createGain();
    lg.gain.value = 0.5;
    lfo.connect(lg).connect(am.gain);
    const g = ctx.createGain();
    g.gain.setValueCurveAtTime(gn, t0, Ts);
    src.connect(bp).connect(am).connect(g);
    // the mesh: a soft triangle at the tooth frequency of the 32-tooth gear
    const tri = ctx.createOscillator();
    tri.type = 'triangle';
    tri.frequency.setValueCurveAtTime(gm, t0, Ts);
    const tg = ctx.createGain();
    const tgn = gn.map((v) => v * 0.25);
    tg.gain.setValueCurveAtTime(tgn, t0, Ts);
    const lp = ctx.createBiquadFilter();
    lp.type = 'lowpass';
    lp.frequency.value = 700;
    tri.connect(tg).connect(lp);
    for (const n of [g, lp]) {
      n.connect(dry);
      n.connect(wet);
    }
    for (const o of [src, lfo, tri]) {
      o.start(t0);
      o.stop(t0 + Ts + 0.02);
    }
  }

  // ---------------------------------------------------------------- what the page calls
  const now = () => (base === null ? ctx.currentTime : base) + 0.02;
  return {
    law: lawOf,
    get on() {
      return on;
    },
    setOn(v) {
      on = !!v;
      if (on) {
        init();
        if (ctx && ctx.state === 'suspended') ctx.resume();
      }
    },
    setVolume(v) {
      vol = v;
      if (out) out.gain.value = v;
    },
    cycle(law, slow) {
      // schedule a whole cycle from now: its blows at their moments, the carriage's run, the governor's whirr
      if (!on || !ctx) return;
      const t0 = now();
      for (const [kind, t, x] of law.ev) {
        const ts = t0 + (t / 1000) * slow;
        if (kind === 'roll') rollAt(ts, (x / 1000) * slow, 1);
        else blowAt(ts, kind, x);
      }
      whirr(t0, law, slow);
    },
    hit(kind, scale, delayMs) {
      if (!on || !ctx) return;
      blowAt(now() + (delayMs || 0) / 1000, kind, scale === undefined ? 1 : scale);
    },
    train(kind, times, scale) {
      // a run of clicks at the given moments (ms from now): ratchets
      if (!on || !ctx) return;
      const t0 = now();
      for (const t of times) blowAt(t0 + t / 1000, kind, scale === undefined ? 1 : scale);
    },
    roll(durMs, level, delayMs) {
      if (!on || !ctx) return;
      rollAt(now() + (delayMs || 0) / 1000, durMs / 1000, level);
    },
    teeth: { ls: S.ls_teeth, wind: S.wind_teeth },
    // for a check outside the browser (tools/web/sound_preview.js): the same synthesis into plain arrays
    _offline(octx) {
      init(octx);
      on = true;
      return { at: (t) => (base = t) };
    },
  };
}
