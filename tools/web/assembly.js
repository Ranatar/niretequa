// ТПМ-2, rev. 0.16b: the order of assembly, animated. The parts' shapes come from tpm2-model-data.js (the model's own
// page data: every part as the model has it), the order from tpm2-assembly-data.js (tools/assembly: facts.py, plan.py,
// verify.py, webdata.py). An operation moves one part, or a whole subassembly, from L mm off along its way d into its
// place; a turned part comes in turned and then turns about its axis into place. The steps of a subassembly are played
// where it is built: off the machine, at the start of its way in.
(async function () {
  'use strict';
  const T = window.TPM2_DATA,
    A = window.TPM2_ASM;
  const $ = (id) => document.getElementById(id);
  I18N.ready(); // rev. 0.16b: the language (i18n.js)
  if (!T || !A) {
    $('loading').textContent = I18N.t('a.err.data');
    return;
  }
  // ---------------------------------------------------------------- the shapes (as tools/web/viewer.js)
  const z = Uint8Array.from(atob(T.geom.join('')), (ch) => ch.charCodeAt(0));
  const buf = await new Response(new Blob([z]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer();
  const D = T.meta,
    P = D.parts,
    NP = P.length,
    deg = Math.PI / 180;
  function decodeShape(k) {
    const [off, nv, ni, wide] = D.geoms[k];
    const d = new Int16Array(buf, off, nv * 3),
      q = new Uint16Array(nv * 3);
    for (let c = 0; c < 3; c++) {
      let a = 0;
      for (let i = 0; i < nv; i++) {
        a = (a + d[c * nv + i]) & 0xffff;
        q[3 * i + c] = a;
      }
    }
    const io = Math.ceil((off + nv * 6) / 4) * 4;
    const zz = wide ? new Uint32Array(buf, io, ni) : new Uint16Array(buf, io, ni);
    const idx = new Uint32Array(ni);
    let a = 0;
    for (let i = 0; i < ni; i++) {
      const v = zz[i];
      a += v & 1 ? -((v + 1) / 2) : v / 2;
      idx[i] = a;
    }
    return [q, idx];
  }
  // smooth normals within a crease angle (round shafts look round, box edges stay sharp)
  function creased(pos, idx, angle) {
    const nt = idx.length / 3,
      nv = pos.length / 3,
      fn = new Float32Array(nt * 3),
      fa = new Float32Array(nt * 3);
    for (let t = 0; t < nt; t++) {
      const a = idx[3 * t] * 3,
        b = idx[3 * t + 1] * 3,
        c = idx[3 * t + 2] * 3;
      const ux = pos[b] - pos[a],
        uy = pos[b + 1] - pos[a + 1],
        uz = pos[b + 2] - pos[a + 2];
      const vx = pos[c] - pos[a],
        vy = pos[c + 1] - pos[a + 1],
        vz = pos[c + 2] - pos[a + 2];
      const x = uy * vz - uz * vy,
        y = uz * vx - ux * vz,
        w = ux * vy - uy * vx,
        l = Math.hypot(x, y, w) || 1;
      fa[3 * t] = x;
      fa[3 * t + 1] = y;
      fa[3 * t + 2] = w;
      fn[3 * t] = x / l;
      fn[3 * t + 1] = y / l;
      fn[3 * t + 2] = w / l;
    }
    const cnt = new Uint32Array(nv + 1);
    for (let i = 0; i < idx.length; i++) cnt[idx[i] + 1]++;
    for (let i = 0; i < nv; i++) cnt[i + 1] += cnt[i];
    const adj = new Uint32Array(idx.length),
      fp = cnt.slice(0, nv);
    for (let i = 0; i < idx.length; i++) adj[fp[idx[i]]++] = (i / 3) | 0;
    const cosA = Math.cos(angle * deg),
      Pp = new Float32Array(idx.length * 3),
      Nn = new Float32Array(idx.length * 3);
    for (let i = 0; i < idx.length; i++) {
      const v = idx[i],
        t = (i / 3) | 0;
      let x = 0,
        y = 0,
        w = 0;
      for (let j = cnt[v]; j < cnt[v + 1]; j++) {
        const f = adj[j];
        if (fn[3 * f] * fn[3 * t] + fn[3 * f + 1] * fn[3 * t + 1] + fn[3 * f + 2] * fn[3 * t + 2] >= cosA) {
          x += fa[3 * f];
          y += fa[3 * f + 1];
          w += fa[3 * f + 2];
        }
      }
      const l = Math.hypot(x, y, w) || 1;
      Pp[3 * i] = pos[3 * v];
      Pp[3 * i + 1] = pos[3 * v + 1];
      Pp[3 * i + 2] = pos[3 * v + 2];
      Nn[3 * i] = x / l;
      Nn[3 * i + 1] = y / l;
      Nn[3 * i + 2] = w / l;
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(Pp, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(Nn, 3));
    return g;
  }

  // ---------------------------------------------------------------- renderer, light
  const canvas = $('gl');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 5, 8000);
  camera.up.set(0, 0, 1);
  const controls = new THREE.OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.autoRotateSpeed = 0.7;
  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const isDark = () => (css('color-scheme') || '').includes('dark');
  function makeEnv(dark) {
    const c = document.createElement('canvas');
    c.width = 16;
    c.height = 256;
    const g = c.getContext('2d'),
      grd = g.createLinearGradient(0, 0, 0, 256);
    const stops = dark ? ['#5a6573', '#2a313a', '#1a1f25', '#0b0d10'] : ['#ffffff', '#c9d0d8', '#8e969f', '#4a5058'];
    [0, 0.48, 0.52, 1].forEach((p, i) => grd.addColorStop(p, stops[i]));
    g.fillStyle = grd;
    g.fillRect(0, 0, 16, 256);
    const tex = new THREE.CanvasTexture(c);
    tex.mapping = THREE.EquirectangularReflectionMapping;
    const pm = new THREE.PMREMGenerator(renderer);
    const env = pm.fromEquirectangular(tex).texture;
    tex.dispose();
    pm.dispose();
    return env;
  }
  function setTheme() {
    scene.background = new THREE.Color(css('--view') || '#dfe3e8').convertSRGBToLinear();
    scene.environment = makeEnv(isDark());
    dirty = true;
  }
  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6d6457, 0.45));
  const sun = new THREE.DirectionalLight(0xfff3e0, 1.25);
  sun.position.set(-380, -620, 900);
  sun.target.position.set(0, -120, 120);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -600, right: 600, top: 600, bottom: -600, near: 200, far: 2600 });
  sun.shadow.bias = -0.0006;
  sun.shadow.normalBias = 0.6;
  scene.add(sun, sun.target);
  const fill = new THREE.DirectionalLight(0xc8dcff, 0.35);
  fill.position.set(520, 600, 320);
  scene.add(fill);
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(5000, 5000), new THREE.ShadowMaterial({ opacity: 0.18 }));
  ground.position.z = -4.6;
  ground.receiveShadow = true;
  scene.add(ground);

  // ---------------------------------------------------------------- materials
  const METAL = /сталь|жесть|бронза|латунь/,
    ALU = /алюмин|Д16Т/;
  const mats = {};
  function matFor(p) {
    const cls = ALU.test(p.mt) ? 'alu' : METAL.test(p.mt) ? 'steel' : /резина/.test(p.mt) ? 'rubber' : 'plastic';
    const key = cls + p.c.join(',') + (/серебрист/.test(p.mt) ? 's' : '');
    if (!mats[key]) {
      const o = { color: new THREE.Color(p.c[0] / 255, p.c[1] / 255, p.c[2] / 255).convertSRGBToLinear(), side: THREE.DoubleSide };
      if (cls === 'steel') Object.assign(o, { metalness: 0.9, roughness: 0.32, envMapIntensity: 1.1 });
      else if (cls === 'alu') Object.assign(o, { metalness: 0.75, roughness: 0.42 });
      else if (cls === 'rubber') Object.assign(o, { metalness: 0, roughness: 0.92 });
      else if (/серебрист/.test(p.mt)) Object.assign(o, { metalness: 0.55, roughness: 0.34 });
      else Object.assign(o, { metalness: 0, roughness: 0.6, envMapIntensity: 0.6 });
      mats[key] = new THREE.MeshStandardMaterial(o);
    }
    return mats[key];
  }
  const ghostMat = new THREE.MeshStandardMaterial({
    color: 0x8f99a5,
    transparent: true,
    opacity: 0.13,
    depthWrite: false,
    roughness: 0.8,
    side: THREE.DoubleSide,
  });
  const HL = { move: css('--move') || '#c77a12', sub: css('--sub') || '#3c6a96', flex: css('--flex') || '#2f8f6b', bad: css('--bad') || '#b8321f' };
  const hlMats = {};
  function hlMat(base, kind) {
    const key = base.uuid + kind;
    if (!hlMats[key]) {
      const m = base.clone();
      m.emissive = new THREE.Color(HL[kind]).convertSRGBToLinear();
      m.emissiveIntensity = kind === 'sub' ? 0.35 : 0.55;
      m.transparent = true;
      hlMats[key] = m;
    }
    return hlMats[key];
  }

  // the part under the pointer (bright) and what it meets (faint); a ghost made a little more solid
  const tintMats = {};
  function tintMat(base, kind) {
    const key = base.uuid + kind;
    if (!tintMats[key]) {
      const m = base.clone();
      m.emissive = new THREE.Color(kind === 'hov' ? 0x2f7fd0 : 0x6aa8e0).convertSRGBToLinear();
      m.emissiveIntensity = kind === 'hov' ? 0.6 : 0.35;
      if (base === ghostMat) m.opacity = kind === 'hov' ? 0.6 : 0.4;
      tintMats[key] = m;
    }
    return tintMats[key];
  }

  // ---------------------------------------------------------------- meshes, one per part (the sheet is not built)
  const meshes = new Array(NP).fill(null),
    centers = new Array(NP);
  for (let i = 0; i < NP; i++) {
    const p = P[i];
    if (p.n === 'paper') continue;
    const hel = p.hg !== undefined, // rev. 0.16e: a spring is drawn as a helix
      o = hel ? p.ho : p.o;
    const [q, idx] = decodeShape(hel ? p.hg : p.geo);
    const pos = new Float32Array(q.length);
    for (let j = 0; j < q.length; j += 3) {
      pos[j] = o[0] + q[j] * D.Q;
      pos[j + 1] = o[1] + q[j + 1] * D.Q;
      pos[j + 2] = o[2] + q[j + 2] * D.Q;
    }
    const g = creased(pos, idx, hel ? 78 : 32); // rev. 0.26: a spring's wire has 5..8 sides
    g.computeBoundingBox();
    centers[i] = g.boundingBox.getCenter(new THREE.Vector3());
    const m = new THREE.Mesh(g, matFor(p));
    m.matrixAutoUpdate = false;
    m.castShadow = m.receiveShadow = true;
    m.visible = false;
    m.userData.base = m.material;
    scene.add(m);
    meshes[i] = m;
  }
  $('loading').remove();

  // ---------------------------------------------------------------- the plan
  const OPS = A.ops,
    SUBS = A.subs,
    NOPS = OPS.length;
  const placeOp = new Array(NP).fill(-1); // the operation that brings part i in
  const hidden = new Set(); // parts hidden by Ctrl+click
  let hov = -1, // the part under the pointer, and the parts it meets
    hovSet = new Set();
  const chain = new Array(NP); // the subassemblies a part is built into, innermost first
  OPS.forEach((op, k) => {
    if (op.k === 'p') for (const i of op.p) placeOp[i] = k;
  });
  for (let i = 0; i < NP; i++) {
    chain[i] = [];
    if (placeOp[i] < 0) continue;
    let s = OPS[placeOp[i]].sub;
    while (s >= 0) {
      chain[i].push(s);
      s = SUBS[s].parent;
    }
  }
  const nodeTitle = {};
  for (const n of A.nodes) nodeTitle[n.id] = n.title;
  const opNodes = OPS.map((op) => new Set(op.p.map((i) => P[i].g)));

  // ---------------------------------------------------------------- words
  const KIND = {
    get print() {
      return I18N.t('a.kind.print');
    },
    get buy() {
      return I18N.t('a.kind.buy');
    },
    get cut() {
      return I18N.t('a.kind.cut');
    },
    get inlay() {
      return I18N.t('a.kind.inlay');
    },
    get ref() {
      return I18N.t('a.kind.ref');
    },
  };
  function fromWhere(d) {
    const w = [];
    if (d[2] > 0.35) w.push(I18N.t('a.dir.top'));
    if (d[2] < -0.35) w.push(I18N.t('a.dir.bottom'));
    if (d[1] < -0.35) w.push(I18N.t('a.dir.front'));
    if (d[1] > 0.35) w.push(I18N.t('a.dir.back'));
    if (d[0] < -0.35) w.push(I18N.t('a.dir.left'));
    if (d[0] > 0.35) w.push(I18N.t('a.dir.right'));
    const ax = Math.max(Math.abs(d[0]), Math.abs(d[1]), Math.abs(d[2]));
    return (w.join(I18N.t('a.dir.join')) || I18N.t('a.dir.slant')) + (ax < 0.985 ? I18N.t('a.dir.slanted') : '');
  }
  const partName = (i) => P[i].n + (A.num[i] ? ` (№${A.num[i]})` : '');
  function opTitle(op) {
    if (op.k === 's') return I18N.tn('a.op.sub', op.p.length);
    return partName(op.p[0]);
  }
  function heldGap(op) {
    // how many steps later the part it stands on goes in
    const k = OPS.indexOf(op);
    for (let j = k + 1; j < OPS.length; j++) if (OPS[j].p.some((x) => P[x].n === op.held_by)) {
      const n = j - k;
      return n === 1 ? I18N.t('a.gap.next') : I18N.tn('a.gap.n', n);
    }
    return I18N.t('a.gap.later');
  }
  function opHow(op) {
    const way = () => (op.d0 ? I18N.t('a.how.then', { a: fromWhere(op.d0), b: fromWhere(op.d) }) : fromWhere(op.d));
    if (op.k === 's') return I18N.t('a.how.sub', { d: way() });
    const t = [];
    if (op.how === 'captive') {
      t.push(I18N.t('a.how.captive', { l: (op.stop || []).map((j) => P[j].n).join(', ') }));
      return t.join('; ');
    }
    if (op.place === 'inlay') t.push(I18N.t('a.how.inlay'));
    else if (op.place === 'bench') t.push(I18N.t('a.how.bench'));
    else if (op.how === 'bend') t.push(op.flex ? I18N.d(op.flex) : I18N.t('a.how.bend'));
    else if (op.turn) t.push(I18N.t('a.how.turn', { d: fromWhere(op.d), a: Math.abs(op.turn.deg) }));
    else t.push(way() + (op.flex ? ' · ' + I18N.d(op.flex) : ''));
    if (op.loose) t.push(op.held_by ? I18N.t('a.how.hold', { p: op.held_by, g: heldGap(op) }) : I18N.t('a.how.holdnext'));
    if (op.base) t.push(I18N.t('a.how.base'));
    return t.join('; ');
  }
  const kindOf = (op) => (op.how === 'captive' ? 'bad' : op.k === 's' ? 'sub' : op.how === 'bend' ? 'flex' : 'move');

  // ---------------------------------------------------------------- state
  let mode = 'all', // 'all' or a node id
    seq = [], // the operations played, in order (indices into OPS)
    m = 0, // the current operation is seq[m]; those before are in place
    f = 0, // how far the current one has come (0..1)
    playing = false,
    dirty = true;
  const speedSel = $('speed');
  function buildSeq() {
    seq = [];
    for (let k = 0; k < NOPS; k++) if (mode === 'all' || opNodes[k].has(mode)) seq.push(k);
  }
  const ease = (t) => (t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2);
  // rev. 0.20: the way in as a line of offsets, from far to home (tools/assembly/ways.py), a = 1 far .. 0 home
  function wayAt(o, a) {
    const W = o.way;
    if (!W) return [a * o.L * o.d[0], a * o.L * o.d[1], a * o.L * o.d[2]];
    let left = (1 - a) * o.L;
    for (let i = 0; i + 1 < W.length; i++) {
      const p = W[i],
        q = W[i + 1],
        l = Math.hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]);
      if (left <= l || i + 2 === W.length) {
        const s = l ? Math.min(1, left / l) : 1;
        return [0, 1, 2].map((j) => p[j] + (q[j] - p[j]) * s);
      }
      left -= l;
    }
    return [0, 0, 0];
  }
  const tmp = new THREE.Matrix4(),
    tmp2 = new THREE.Matrix4(),
    axisV = new THREE.Vector3();
  // the offset of part i when operation k is current at fraction f: subassemblies not yet put in stay at their
  // place of building; the moving operation adds its own way in
  function partMatrix(i, k, fr, out) {
    let x = 0,
      y = 0,
      w = 0;
    for (const s of chain[i]) {
      const S = SUBS[s],
        ins = S.end;
      let a = 0;
      if (ins > k) a = 1;
      else if (ins === k) a = 1 - ease(fr);
      if (!a) continue;
      const o = wayAt(S, a);
      x += o[0];
      y += o[1];
      w += o[2];
    }
    out.identity();
    if (placeOp[i] === k) {
      const op = OPS[k];
      if (op.turn) {
        const tA = 0.62;
        const tr = fr < tA ? 1 - ease(fr / tA) : 0,
          th = fr < tA ? op.turn.deg : op.turn.deg * (1 - ease((fr - tA) / (1 - tA)));
        const c = op.turn.c;
        axisV.set(op.turn.a[0], op.turn.a[1], op.turn.a[2]).normalize();
        out.makeTranslation(c[0], c[1], c[2]);
        out.multiply(tmp.makeRotationAxis(axisV, th * deg));
        out.multiply(tmp2.makeTranslation(-c[0], -c[1], -c[2]));
        x += tr * op.L * op.d[0];
        y += tr * op.L * op.d[1];
        w += tr * op.L * op.d[2];
      } else {
        const a = 1 - ease(fr);
        const o = wayAt(op, a);
        x += o[0];
        y += o[1];
        w += o[2];
      }
    }
    if (x || y || w) out.premultiply(tmp.makeTranslation(x, y, w));
    return out;
  }
  // which parts move with the current operation (the part, or every part of the subassembly)
  function movingParts(k) {
    const op = OPS[k];
    return op.p;
  }
  let lastK = -1;
  const ctxSel = $('t-ctx');
  function refresh() {
    const k = m < seq.length ? seq[m] : NOPS;
    const inNode = (i) => mode === 'all' || P[i].g === mode;
    const ctx = ctxSel.value;
    const moving = k < NOPS ? new Set(movingParts(k)) : new Set();
    const kind = k < NOPS ? kindOf(OPS[k]) : null;
    for (let i = 0; i < NP; i++) {
      const me = meshes[i];
      if (!me) continue;
      const pl = placeOp[i];
      let vis = pl >= 0 && pl <= k;
      // a part of a subassembly being built is shown even when its own placing op is later: no
      if (vis && !inNode(i) && ctx === 'hide') vis = false;
      if (vis && hidden.has(i)) vis = false;
      me.visible = vis;
      if (!vis) continue;
      let mat = me.userData.base;
      if (moving.has(i)) {
        mat = hlMat(me.userData.base, kind);
        mat.opacity = kind === 'flex' ? 0.25 + 0.75 * f : 1;
      }
      else if (!inNode(i) && ctx === 'ghost') mat = ghostMat;
      if (i === hov) mat = tintMat(mat, 'hov');
      else if (hovSet.has(i)) mat = tintMat(mat, 'nb');
      me.material = mat;
      me.castShadow = mat !== ghostMat;
      partMatrix(i, k, moving.has(i) ? f : 0, me.matrix);
    }
    lastK = k;
    dirty = true;
  }
  function animate() {
    const k = m < seq.length ? seq[m] : NOPS;
    if (k !== lastK) return refresh();
    if (k >= NOPS) return;
    const op = OPS[k];
    for (const i of movingParts(k)) if (meshes[i]) partMatrix(i, k, f, meshes[i].matrix);
    // a flexible part fades in as it comes
    if (op.how === 'bend') for (const i of op.p) if (meshes[i]) meshes[i].material.opacity = 0.25 + 0.75 * f;
    dirty = true;
  }

  // ---------------------------------------------------------------- panel
  const seek = $('seek'),
    count = $('count');
  function card(k) {
    const el = $('card');
    if (k >= NOPS) {
      el.innerHTML = `<div class="nm">${I18N.t('a.done')}</div><p class="flag">${mode === 'all' ? I18N.t('a.done.all', { n: A.counts.parts }) : I18N.t('a.done.node', { t: I18N.d(nodeTitle[mode]) })}</p>`;
      return;
    }
    const op = OPS[k];
    const esc = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]);
    let h = `<div class="nm">${esc(opTitle(op))}</div><dl>`;
    if (op.k === 'p') {
      const i = op.p[0],
        p = P[i];
      h += `<dt>${I18N.t('a.c.kind')}</dt><dd>${KIND[p.k] || p.k}${A.num[i] ? I18N.t('a.c.num', { n: A.num[i] }) : ''}</dd>`;
      if (p.mt) h += `<dt>${I18N.t('a.c.mat')}</dt><dd>${esc(I18N.d(p.mt))}</dd>`;
      if (A.bom[i]) h += `<dt>${I18N.t('a.c.bom')}</dt><dd><code>${esc(A.bom[i])}</code>${A.note[i] ? ' — ' + esc(A.note[i]) : ''}</dd>`;
    } else {
      const byKind = {};
      for (const i of op.p) byKind[P[i].k] = (byKind[P[i].k] || 0) + 1;
      h += `<dt>${I18N.t('a.c.of')}</dt><dd>${op.p.map((i) => esc(P[i].n)).join(', ')}</dd>`;
      h += `<dt>${I18N.t('a.c.parts')}</dt><dd>${Object.entries(byKind)
        .map(([kk, n]) => (KIND[kk] || kk) + ' — ' + n)
        .join(', ')}</dd>`;
    }
    h += `<dt>${I18N.t('a.c.node')}</dt><dd>${esc(I18N.d(nodeTitle[op.node]) || op.node)}</dd>`;
    if (op.sub >= 0) h += `<dt>${I18N.t('a.c.built')}</dt><dd>${I18N.tn('a.c.insub', SUBS[op.sub].parts.length)}</dd>`;
    h += `<dt>${I18N.t('a.c.how')}</dt><dd>${esc(opHow(op))}</dd></dl>`;
    if (op.how === 'captive') {
      const pr = A.problems.find((q) => q.ops.includes(k));
      if (pr) h += `<p class="flag bad">${esc(I18N.d(pr.why))}</p>`;
    }
    el.innerHTML = h;
  }
  function caption(k) {
    if (k >= NOPS) {
      $('c-nr').textContent = '';
      $('c-what').textContent = mode === 'all' ? I18N.t('a.done') : I18N.t('a.done.node2', { t: I18N.d(nodeTitle[mode]) });
      $('c-how').textContent = '';
      return;
    }
    const op = OPS[k];
    $('c-nr').textContent = I18N.t('a.cap.step', { k: k + 1, n: NOPS }) + (mode !== 'all' ? I18N.t('a.cap.innode', { k: m + 1, n: seq.length }) : '');
    $('c-what').textContent = opTitle(op);
    $('c-how').textContent = opHow(op);
    $('c-how').className = 'how' + (op.how === 'captive' ? ' bad' : '');
  }
  const list = $('steplist');
  let items = [];
  function buildList() {
    list.innerHTML = '';
    items = [];
    let lastNode = null;
    seq.forEach((k, j) => {
      const op = OPS[k];
      if (mode === 'all' && op.sub < 0 && op.node !== lastNode) {
        const hd = document.createElement('li');
        hd.className = 'stage';
        hd.textContent = I18N.d(nodeTitle[op.node]) || op.node;
        list.appendChild(hd);
        lastNode = op.node;
      }
      const li = document.createElement('li');
      li.innerHTML = `<span class="n">${k + 1}</span><span class="t"></span>`;
      li.querySelector('.t').textContent = opTitle(op) + (op.how === 'captive' ? I18N.t('a.li.captive') : '');
      li.className = (op.how === 'captive' ? 'bad ' : '') + (op.k === 's' ? 'sub ' : '') + (op.sub >= 0 ? 'insub' : '');
      li.addEventListener('click', () => go(j, true));
      list.appendChild(li);
      items.push(li);
    });
  }
  let lastItem = -1;
  function panel() {
    const k = m < seq.length ? seq[m] : NOPS;
    seek.max = seq.length;
    seek.value = m;
    count.textContent = `${Math.min(m + 1, seq.length)} / ${seq.length}` + I18N.t(mode === 'all' ? 'a.count.all' : 'a.count.node');
    card(k);
    caption(k);
    if (lastItem >= 0 && items[lastItem]) items[lastItem].classList.remove('cur');
    for (let j = 0; j < items.length; j++) items[j].classList.toggle('done', j < m);
    if (items[m]) {
      items[m].classList.add('cur');
      const box = $('steps'),
        r = items[m].offsetTop - box.offsetTop;
      if (r < box.scrollTop + 20 || r > box.scrollTop + box.clientHeight - 40) box.scrollTop = r - box.clientHeight / 3;
    }
    lastItem = m;
  }
  function go(j, stop) {
    m = Math.max(0, Math.min(seq.length, j));
    f = 0;
    if (stop) setPlay(false);
    refresh();
    panel();
    aim(true);
  }
  function setPlay(v) {
    playing = v && m < seq.length;
    $('play').textContent = I18N.t(playing ? 'a.pause' : 'a.play');
  }
  $('play').addEventListener('click', () => {
    if (m >= seq.length) go(0);
    setPlay(!playing);
  });
  $('b-prev').addEventListener('click', () => go(f > 0.01 ? m : m - 1, true));
  $('b-next').addEventListener('click', () => go(m + 1, true));
  $('b-first').addEventListener('click', () => go(0, true));
  $('b-last').addEventListener('click', () => go(seq.length, true));
  seek.addEventListener('input', () => go(+seek.value, true));
  ctxSel.addEventListener('change', refresh);
  $('t-spin').addEventListener('change', (e) => (controls.autoRotate = e.target.checked));
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'SELECT' || e.target.tagName === 'INPUT' && e.target.type !== 'range' && e.target.type !== 'checkbox') return;
    if (e.key === ' ') {
      e.preventDefault();
      $('play').click();
    } else if (e.key === 'ArrowRight') go(m + 1, true);
    else if (e.key === 'ArrowLeft') go(m - 1, true);
    else if (e.key === 'Home') go(0, true);
    else if (e.key === 'End') go(seq.length, true);
  });

  // nodes
  const nodesEl = $('nodes');
  function nodeButton(id, label, n) {
    const b = document.createElement('button');
    b.textContent = label;
    b.setAttribute('aria-pressed', id === mode ? 'true' : 'false');
    b.addEventListener('click', () => setMode(id));
    const c = document.createElement('span');
    c.className = 'c';
    c.textContent = n;
    nodesEl.append(b, c);
    b.dataset.id = id;
  }
  function nodeButtons() {
    nodesEl.innerHTML = '';
    nodeButton('all', I18N.t('a.node.all'), I18N.t('a.node.n', { n: A.counts.parts }));
    for (const n of A.nodes) nodeButton(n.id, I18N.d(n.title), I18N.t('a.node.n', { n: n.n }));
  }
  nodeButtons();
  function setMode(id, at) {
    mode = id;
    for (const b of nodesEl.querySelectorAll('button')) b.setAttribute('aria-pressed', b.dataset.id === id ? 'true' : 'false');
    buildSeq();
    buildList();
    nodeNote();
    lastItem = -1;
    go(at === undefined ? 0 : at, true);
  }

  function nodeNote() {
    $('node-note').textContent = I18N.t(mode === 'all' ? 'a.note.all' : 'a.note.node');
  }
  // problems and the check
  const prEl = $('problems');
  function problems() {
    prEl.innerHTML = '';
    if (!A.problems.length) prEl.innerHTML = `<p class="note">${I18N.t('a.pr.none')}</p>`;
    for (const q of A.problems) {
      const d = document.createElement('div');
      d.className = 'problem';
      d.innerHTML = '<b></b><p class="why"></p><p class="fix"></p><div class="row"></div>';
      d.querySelector('b').textContent = I18N.d(q.title);
      d.querySelector('.why').textContent = I18N.d(q.why);
      d.querySelector('.fix').textContent = q.fix ? I18N.t('a.pr.fix', { f: I18N.d(q.fix) }) : '';
      for (const k of q.ops) {
        const b = document.createElement('button');
        b.textContent = I18N.t('a.pr.step', { k: k + 1, p: P[OPS[k].p[0]].n });
        b.addEventListener('click', () => {
          if (mode !== 'all') setMode('all');
          go(seq.indexOf(k), true);
        });
        d.querySelector('.row').appendChild(b);
      }
      prEl.appendChild(d);
    }
  }
  problems();
  const V = A.verify,
    C = A.counts;
  function verText() {
    $('ver').textContent =
      I18N.t('a.ver', { n: C.parts, pr: C.print, inl: C.inlay, buy: C.buy, cut: C.cut, ref: C.ref, subs: C.subs, ok: V.ok, bend: V.bend, cap: V.captive }) +
      (V.bad.length ? I18N.t('a.ver.bad', { n: V.bad.length, l: V.bad.join('; ') }) : I18N.t('a.ver.ok'));
  }
  verText();

  // ---------------------------------------------------------------- camera
  const VIEW0 = [new THREE.Vector3(-620, -820, 640), new THREE.Vector3(0, -130, 150)];
  camera.position.copy(VIEW0[0]);
  controls.target.copy(VIEW0[1]);
  let aimTo = null,
    camTo = null;
  function aim(jump) {
    if (!$('t-follow').checked) return;
    const k = m < seq.length ? seq[m] : NOPS;
    if (k >= NOPS) {
      // all in: the whole machine again
      camTo = VIEW0[0].clone();
      aimTo = VIEW0[1].clone();
      return;
    }
    const c = new THREE.Vector3();
    let n = 0;
    for (const i of OPS[k].p)
      if (centers[i]) {
        c.add(centers[i]);
        n++;
      }
    if (n) aimTo = c.multiplyScalar(1 / n);
    if (jump && matchMedia('(prefers-reduced-motion: reduce)').matches && aimTo) {
      camera.position.add(aimTo.clone().sub(controls.target));
      controls.target.copy(aimTo);
    }
  }
  $('t-follow').addEventListener('change', (e) => {
    if (e.target.checked) aim(true);
    else aimTo = null;
  });
  function resize() {
    const r = canvas.parentElement.getBoundingClientRect();
    renderer.setSize(r.width, r.height, false);
    camera.aspect = r.width / Math.max(1, r.height);
    camera.updateProjectionMatrix();
    dirty = true;
  }
  window.addEventListener('resize', resize);
  try {
    window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', setTheme);
  } catch (e) {}
  controls.addEventListener('change', () => (dirty = true));
  resize();
  setTheme();
  setMode('all');

  // ---------------------------------------------------------------- the part under the pointer; Ctrl+click hides it
  const ray = new THREE.Raycaster(),
    ndc = new THREE.Vector2(),
    tip = $('tip');
  const escH = (s) => String(s).replace(/[&<>]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' })[c]);
  function pick(ev) {
    const r = canvas.getBoundingClientRect();
    ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ndc, camera);
    const hits = ray.intersectObjects(meshes.filter((me) => me && me.visible), false);
    if (!hits.length) return -1;
    // a part of the node being built before a ghost of another node in front of it
    const solid = hits.find((h) => h.object.userData.base === h.object.material || !h.object.material.transparent || h.object.material.opacity > 0.5);
    return meshes.indexOf((solid || hits[0]).object);
  }
  function names(list, max) {
    const out = list.slice(0, max).map((j) => escH(partName(j)));
    if (list.length > max) out.push(I18N.t('a.tip.more', { n: list.length - max }));
    return out.join(', ');
  }
  function tipHtml(i) {
    const me = placeOp[i],
      byOrder = (a, b) => placeOp[a] - placeOp[b];
    const con = A.con[i].filter((j) => meshes[j]).sort(byOrder),
      gap = A.gap[i].filter((j) => meshes[j]).sort(byOrder);
    const before = con.filter((j) => placeOp[j] < me),
      same = con.filter((j) => placeOp[j] === me),
      after = con.filter((j) => placeOp[j] > me);
    let h = `<b>${escH(partName(i))}</b><span class="tn">${escH(KIND[P[i].k] || P[i].k)} · ${escH(I18N.d(nodeTitle[P[i].g]) || P[i].g)}</span>`;
    if (before.length) h += `<div><i>${I18N.t('a.tip.before')}</i> ${names(before, 8)}</div>`;
    if (same.length) h += `<div><i>${I18N.t('a.tip.same')}</i> ${names(same, 8)}</div>`;
    if (after.length) h += `<div><i>${I18N.t('a.tip.after')}</i> ${names(after, 8)}</div>`;
    const wrk = (A.wrk ? A.wrk[i] : []).filter((j) => meshes[j]).sort(byOrder);
    if (gap.length) h += `<div><i>${I18N.t('a.tip.gap')}</i> ${names(gap, 6)}</div>`;
    if (wrk.length) h += `<div class="tg"><i>${I18N.t('a.tip.wrk')}</i> ${names(wrk, 6)}</div>`;
    if (!con.length && !gap.length && !wrk.length) h += `<div class="tg">${I18N.t('a.tip.none')}</div>`;
    h += `<div class="tg">${I18N.t('a.tip.hide')}</div>`;
    return h;
  }
  function setHover(i, ev) {
    if (i !== hov) {
      hov = i;
      hovSet = new Set(i >= 0 ? A.con[i].concat(A.gap[i]) : []);
      canvas.style.cursor = i >= 0 ? 'pointer' : '';
      if (i >= 0) tip.innerHTML = tipHtml(i);
      refresh();
    }
    if (i >= 0 && ev) {
      const r = canvas.parentElement.getBoundingClientRect();
      tip.style.display = 'block';
      const x = ev.clientX - r.left + 16,
        y = ev.clientY - r.top + 18;
      tip.style.left = Math.max(8, Math.min(x, r.width - tip.offsetWidth - 8)) + 'px';
      tip.style.top = (y + tip.offsetHeight > r.height - 8 ? Math.max(8, y - tip.offsetHeight - 30) : y) + 'px';
    } else tip.style.display = 'none';
  }
  function showHidden() {
    $('t-hidden').hidden = !hidden.size;
    $('n-hidden').textContent = hidden.size;
  }
  let down = null;
  canvas.addEventListener('pointerdown', (ev) => {
    down = { x: ev.clientX, y: ev.clientY };
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (ev.pointerType === 'mouse' && !ev.buttons) setHover(pick(ev), ev);
    else if (ev.buttons) setHover(-1);
  });
  canvas.addEventListener('pointerleave', () => setHover(-1));
  canvas.addEventListener('pointerup', (ev) => {
    const moved = down ? Math.hypot(ev.clientX - down.x, ev.clientY - down.y) : 99;
    down = null;
    if (moved > 5) return;
    const i = pick(ev);
    if ((ev.ctrlKey || ev.metaKey) && i >= 0) {
      hidden.add(i);
      setHover(-1);
      showHidden();
      refresh();
      setHover(pick(ev), ev); // what was behind it
    } else if (ev.pointerType !== 'mouse') setHover(i, ev); // a tap shows the hint
  });
  $('b-unhide').addEventListener('click', () => {
    hidden.clear();
    showHidden();
    refresh();
  });
  window.addEventListener('keydown', (ev) => {
    if (ev.key === 'Escape') setHover(-1);
  });

  // ---------------------------------------------------------------- the loop
  let t0 = performance.now();
  (function loop(now) {
    const dt = Math.min(0.1, (now - t0) / 1000);
    t0 = now;
    if (playing && m < seq.length) {
      const op = OPS[seq[m]];
      const dur = (op.k === 's' ? 1.7 : op.turn ? 1.6 : 1.0) / +speedSel.value;
      f += dt / dur;
      if (f >= 1) {
        f = 0;
        m++;
        if (m >= seq.length) setPlay(false);
        refresh();
        panel();
        aim(false);
      } else animate();
    }
    if (aimTo) {
      const d = aimTo.clone().sub(controls.target);
      if (d.length() < 0.5 && !camTo) aimTo = null;
      else {
        d.multiplyScalar(Math.min(1, dt * 3));
        controls.target.add(d);
        if (camTo) {
          const e = camTo.clone().sub(camera.position);
          camera.position.add(e.multiplyScalar(Math.min(1, dt * 3)));
          if (e.length() < 0.5 && d.length() < 0.5) camTo = aimTo = null;
        } else camera.position.add(d);
        dirty = true;
      }
    }
    controls.update();
    if (dirty || controls.autoRotate) {
      renderer.render(scene, camera);
      dirty = false;
    }
    requestAnimationFrame(loop);
  })(t0);
  // rev. 0.16b: the language changed: what the page drew in words is drawn again
  window.addEventListener('tpm2:lang', () => {
    nodeButtons();
    nodeNote();
    buildList();
    lastItem = -1;
    panel();
    problems();
    verText();
    setPlay(playing);
    tip.style.display = 'none';
    hov = -2;
  });
  window.__asm = { go, setMode, seq: () => seq, m: () => m, OPS, meshes, camera, controls, hidden, setHover, refresh, showHidden };
  window.__READY = true;
})();
