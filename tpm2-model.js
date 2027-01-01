// Transcription of Latin-letter Quenya and Sindarin, and of Russian (rev. 0.12), into the signs of the TPM-2 layout (tehta modes).
// The rules follow the descriptions of the classical mode (Quenya) and the general use of the Third Age (Sindarin)
// by Måns Björkman, Amanyë Tenceli (at.boktypografen.se), as also implemented in Glǽmscribe (glaemscrafu.jrrvf.com);
// this is an independent implementation limited to the signs on the shuttle.
// transcribe(text, mode) -> { items: [{k, src, warn}], warnings: [..] }; k: layout item (codepoint number or 'mark:…',
// 'combo:ára+…', ' ' for a space, '\n' for a new line).
const TPM2_TR = (function () {
  const TW = {
    tinco: 0xe000, parma: 0xe001, calma: 0xe002, quesse: 0xe003, ando: 0xe004, umbar: 0xe005, anga: 0xe006, ungwe: 0xe007,
    sule: 0xe008, formen: 0xe009, harma: 0xe00a, hwesta: 0xe00b, anto: 0xe00c, ampa: 0xe00d, anca: 0xe00e, unque: 0xe00f,
    numen: 0xe010, malta: 0xe011, noldo: 0xe012, nwalme: 0xe013, ore: 0xe014, vala: 0xe015, anna: 0xe016, vilya: 0xe017,
    romen: 0xe020, arda: 0xe021, lambe: 0xe022, alda: 0xe023, silme: 0xe024, silmen: 0xe025, esse: 0xe026, essen: 0xe027,
    hyarmen: 0xe028, hwestas: 0xe029, yanta: 0xe02a, ure: 0xe02b, halla: 0xe02d, telco: 0xe02e, sarince: 0xe058,
  };
  const WIDE = new Set(['ando', 'umbar', 'anga', 'ungwe', 'anto', 'ampa', 'anca', 'unque', 'numen', 'malta', 'noldo', 'nwalme']);
  const PUNCT = { ',': 0xe060, ';': 0xe060, ':': 0xe060, '·': 0xe060, '.': 0xe061, '!': 0xe065, '?': 0xe066,
    '(': 0xe067, ')': 0xe067, '«': 0xe06a, '“': 0xe06a, '„': 0xe06a, '»': 0xe06b, '”': 0xe06b };
  const VOW = 'aeiouy';
  const LONG = { á: 'a', é: 'e', í: 'i', ó: 'o', ú: 'u', ý: 'y' };

  function norm(s) {
    s = s.toLowerCase().normalize('NFC');
    const map = { ä: 'a', ë: 'e', ï: 'i', ö: 'o', ü: 'u', ÿ: 'y', â: 'á', ê: 'é', î: 'í', ô: 'ó', û: 'ú', ŷ: 'ý',
      ā: 'á', ē: 'é', ī: 'í', ō: 'ó', ū: 'ú', ȳ: 'ý', ŋ: 'ñ', 'ʒ': 'z', '’': "'", 'ð': 'đ' };
    s = s.replace(/[äëïöüÿâêîôûŷāēīōūȳŋʒ’ð]/g, (c) => map[c]);
    return s.replace(/aa/g, 'á').replace(/ee/g, 'é').replace(/ii/g, 'í').replace(/oo/g, 'ó').replace(/uu/g, 'ú');
  }
  const bar = (name, kind) => (name === 'lambe' || name === 'alda' ? (kind === 'dbl' ? 'mark:dblL' : 'mark:nas')
    : WIDE.has(name) ? `mark:${kind}W` : `mark:${kind}`);
  const tehta = (v) => (v === 'y' ? 'mark:ddota' : 'mark:' + v); // rev. 0.15: y -- two dots above (Shift+«-»)

  // units of a word: {c: [letters], m: [marks], after: [letters after the tehta]} or {v, long} or {d: diphthong}
  function units(w, table, diphs) {
    const out = [];
    let i = 0;
    while (i < w.length) {
      const ch = w[i];
      if (LONG[ch]) { out.push({ v: LONG[ch], long: true, src: ch }); i++; continue; }
      if (VOW.includes(ch) && !(ch === 'y' && table.yCons)) {
        const two = w.slice(i, i + 2);
        const vv = table.yCons ? 'aeiou' : VOW;
        if (diphs[two] && !(i + 2 < w.length && vv.includes(w[i + 2]) && two[1] !== 'w')) { out.push({ d: two, src: two }); i += 2; continue; }
        out.push({ v: ch, long: false, src: ch }); i++; continue;
      }
      let u = null, pat = '';
      for (const [p, f] of table.cons) {
        if (!w.startsWith(p, i)) continue;
        const r = f({ initial: i === 0, final: i + p.length >= w.length, next: w[i + p.length] || '' });
        if (r) { u = Object.assign({ src: p }, r); pat = p; break; }
      }
      if (!u) { out.push({ bad: ch, src: ch }); i++; continue; }
      i += pat.length;
      // palatalized consonant (Quenya): consonant + y + vowel -> two dots below
      if (table.palatal && u.pal !== false && w[i] === 'y' && 'aeiouáéíóú'.includes(w[i + 1] || '-')) {
        u.m = (u.m || []).concat('mark:ddotb'); u.src += 'y'; i++;
      }
      out.push(u);
    }
    return out;
  }
  const C = (c, m, extra) => Object.assign({ c: Array.isArray(c) ? c : [c], m: m || [] }, extra || {});

  // ------------------------------------------------------------------ Quenya, classical mode
  const Q = {
    palatal: true, yCons: true,
    cons: [
      ['lld', () => C('alda', [bar('alda', 'dbl')])], ['ll', () => C('lambe', [bar('lambe', 'dbl')])], ['ld', () => C('alda')],
      ['rrd', () => C('arda', [bar('arda', 'dbl')])], ['rr', () => C('romen', [bar('romen', 'dbl')])], ['rd', () => C('arda')],
      ['nnd', () => C('ando', [bar('ando', 'dbl')])], ['nnt', () => C('anto', [bar('anto', 'dbl')])],
      ['ngw', () => C('ungwe')], ['nqu', () => C('unque')], ['nq', () => C('unque')], ['nd', () => C('ando')], ['nt', () => C('anto')],
      ['nc', () => C('anca')], ['nk', () => C('anca')], ['ng', () => C('anga')], ['ñw', () => C('nwalme')], ['ñ', () => C('noldo')],
      ['nn', () => C('numen', [bar('numen', 'dbl')])], ['nw', (x) => (x.initial ? C('nwalme') : null)],
      ['n', () => C('numen')],
      ['mb', () => C('umbar')], ['mp', () => C('ampa')], ['mm', () => C('malta', [bar('malta', 'dbl')])], ['m', () => C('malta')],
      ['tt', () => C('tinco', [bar('tinco', 'dbl')])], ['ts', () => C('tinco', [], { sar: true, pal: false })],
      ['th', () => C('sule')], ['þ', () => C('sule')], ['t', () => C('tinco')],
      ['pp', () => C('parma', [bar('parma', 'dbl')])], ['ps', () => C('parma', [], { sar: true, pal: false })], ['p', () => C('parma')],
      ['cc', () => C('calma', [bar('calma', 'dbl')])], ['kk', () => C('calma', [bar('calma', 'dbl')])],
      ['cs', () => C('calma', [], { sar: true, pal: false })], ['ks', () => C('calma', [], { sar: true, pal: false })],
      ['x', () => C('calma', [], { sar: true, pal: false })], ['c', () => C('calma')], ['k', () => C('calma')],
      ['qu', () => C('quesse', [], { pal: false })], ['q', () => C('quesse', [], { pal: false })],
      ['hw', () => C('hwesta', [], { pal: false })], ['hy', () => C('hyarmen', ['mark:ddotb'], { pal: false })],
      ['hl', () => C(['halla', 'lambe'])], ['hr', () => C(['halla', 'romen'])],
      ['h', (x) => (x.initial && 'aeiouáéíóú'.includes(x.next) ? C('hyarmen', [], { pal: false }) : C('harma', [], { pal: false }))],
      ['χ', () => C('harma')], ['ff', () => C('formen', [bar('formen', 'dbl')])], ['f', () => C('formen')],
      ['gw', () => C('ungwe')], ['g', () => C('anga')], ['d', () => C('ando')], ['b', () => C('umbar')],
      ['v', () => C('vala')], ['w', () => C('vilya')], ['y', () => C('anna', ['mark:ddotb'], { pal: false })],
      ['ss', () => C('esse', [], { s: 'essen' })], ['z', () => C('esse', [], { s: 'essen' })], ['s', () => C('silme', [], { s: 'silmen' })],
      ['r', () => C('romen', [], { r: true })], ['l', () => C('lambe')], ["'", () => C([])],
    ],
  };
  const QDIPH = { ai: ['yanta', 'a'], au: ['ure', 'a'], eu: ['ure', 'e'], iu: ['ure', 'i'], oi: ['yanta', 'o'], ui: ['yanta', 'u'] };

  function quenyaWord(w) {
    const U = units(w, Q, QDIPH), out = [];
    for (let i = 0; i < U.length; i++) {
      const u = U[i], nx = U[i + 1];
      if (u.bad) { out.push({ k: null, src: u.bad, warn: ['tr.w.classical', { s: u.bad }] }); continue; }
      if (u.c) {
        if (!u.c.length) continue;
        let letters = u.c.slice();
        const vowelNext = nx && (nx.v || nx.d);
        if (u.r && !vowelNext) letters[letters.length - 1] = 'ore';
        const carries = nx && nx.v && !nx.long && nx.v !== 'y';
        if (u.s && carries) letters[letters.length - 1] = u.s;
        letters.forEach((L, j) => out.push({ k: TW[L], src: j === letters.length - 1 ? u.src : '' }));
        for (const m of u.m) out.push({ k: m, src: '' });
        if (carries) { out.push({ k: tehta(nx.v), src: nx.src }); i++; }
        if (u.sar) out.push({ k: TW.sarince, src: '' });
        continue;
      }
      if (u.d) { const [L, v] = QDIPH[u.d]; out.push({ k: TW[L], src: u.d }, { k: tehta(v), src: '' }); continue; }
      if (u.long) { out.push({ k: 'combo:ára+' + u.v, src: u.src }); continue; }
      out.push({ k: TW.telco, src: u.src }, { k: tehta(u.v), src: '' });
    }
    return out;
  }

  // ------------------------------------------------------------------ Sindarin, general use of the Third Age
  const S = {
    palatal: false, yCons: false,
    cons: [
      ['nth', () => C('sule', [bar('sule', 'nas')])], ['mph', () => C('formen', [bar('formen', 'nas')])],
      ['nch', () => C('hwesta', [bar('hwesta', 'nas')])], ['ngw', () => C('ungwe', [bar('ungwe', 'nas')], { lab: true })],
      ['nc', () => C('quesse', [bar('quesse', 'nas')])], ['nk', () => C('quesse', [bar('quesse', 'nas')])],
      ['nt', () => C('tinco', [bar('tinco', 'nas')])], ['mp', () => C('parma', [bar('parma', 'nas')])],
      ['mb', () => C('umbar', [bar('umbar', 'nas')])], ['nd', () => C('ando', [bar('ando', 'nas')])],
      ['ng', (x) => (x.initial || x.final ? C('nwalme') : C('ungwe', [bar('ungwe', 'nas')]))],
      ['nn', () => C('numen', [bar('numen', 'nas')])], ['mm', () => C('malta', [bar('malta', 'nas')])],
      ['ns', () => C('silmen', [bar('silmen', 'nas')])],
      ['th', () => C('sule')], ['þ', () => C('sule')], ['ph', () => C('formen')], ['ff', () => C('formen')],
      ['f', (x) => (x.final ? C('ampa') : C('formen'))], ['ch', () => C('hwesta')], ['dh', () => C('anto')], ['đ', () => C('anto')],
      ['bh', () => C('ampa')], ['v', () => C('ampa')], ['rh', (x) => (x.initial ? C('arda') : null)],
      ['lh', (x) => (x.initial ? C('alda') : null)], ['hw', () => C('hwestas')],
      ['ll', () => C('lambe', [bar('lambe', 'dbl')])], ['ss', () => C('esse', [], { s: 'essen' })],
      ['t', () => C('tinco')], ['p', () => C('parma')], ['c', () => C('quesse')], ['k', () => C('quesse')],
      ['gw', () => C('ungwe', [], { lab: true })], ['d', () => C('ando')], ['b', () => C('umbar')], ['g', () => C('ungwe')],
      ['n', () => C('numen')], ['m', () => C('malta')], ['r', (x) => C(x.final ? 'ore' : 'romen')], ['l', () => C('lambe')],
      ['w', () => C('vala')], ['s', () => C('silme', [], { s: 'silmen' })], ['h', () => C('hyarmen')], ['j', () => C('yanta')],
      ["'", () => C([])],
    ],
  };
  const SDIPH = { ai: ['anna', 'a'], ei: ['anna', 'e'], ui: ['anna', 'u'], ae: ['yanta', 'a'], oe: ['yanta', 'o'], au: ['vala', 'a'], aw: ['vala', 'a'] };

  function sindarinWord(w) {
    const U = units(w, S, SDIPH), out = [];
    let pend = null; // a short vowel waiting for the next consonant
    const flush = () => {
      if (!pend) return;
      out.push({ k: TW.telco, src: pend.src }, { k: tehta(pend.v), src: '' });
      pend = null;
    };
    for (let i = 0; i < U.length; i++) {
      const u = U[i];
      if (u.bad) { flush(); out.push({ k: null, src: u.bad, warn: ['tr.w.general', { s: u.bad }] }); continue; }
      if (u.c) {
        if (!u.c.length) continue;
        const letters = u.c.slice();
        if (pend && u.s) letters[letters.length - 1] = u.s;
        letters.forEach((L, j) => out.push({ k: TW[L], src: j === letters.length - 1 ? u.src : '' }));
        for (const m of u.m) out.push({ k: m, src: '' });
        if (pend) {
          out.push({ k: tehta(pend.v), src: pend.src });
          pend = null;
        }
        if (u.lab) out.push({ k: TW.vala, src: '', warn: ['tr.w.vala'] });
        continue;
      }
      flush();
      if (u.d) { const [L, v] = SDIPH[u.d]; out.push({ k: TW[L], src: u.d }, { k: tehta(v), src: '' }); continue; }
      if (u.long) {
        if (u.v === 'y') out.push({ k: 0xe02c, src: u.src }, { k: 'mark:ddota', src: '' }); // rev. 0.15: long y on the long carrier
        else out.push({ k: 'combo:ára+' + u.v, src: u.src });
        continue;
      }
      pend = u;
    }
    flush();
    return out;
  }

  // ------------------------------------------------------------------ Russian (rev. 0.12)
  // After the system of hex.pp.ua/tengwar.php (2011), corrected: the vowel's tehta stands over the preceding
  // consonant (as in the classical mode); a soft consonant before я, е, ё, ю takes two dots below, as Quenya writes ty,
  // ny (й = anna then stands only where it sounds: at the start of a word, after a vowel, after ь and ъ); е and э thus
  // differ (мер / мэр); ь is two dots below, ъ is vilya; ы is vilya with the dot; щ (a long soft ш) is harma with the
  // bar below, ц is tinco with the hook (sa-rincë); doubled consonants take the bar below (Tolkien's sign, not the
  // wavy line of Dan Smith's fonts), unless the pair is soft: then the consonant is written twice (two signs below
  // one letter do not fit). с and з turn their tail down under a tehta.
  const RC = { т: 'tinco', п: 'parma', ч: 'calma', к: 'quesse', д: 'ando', б: 'umbar', г: 'ungwe', ф: 'formen', ш: 'harma',
    х: 'hwesta', в: 'ampa', ж: 'anca', н: 'numen', м: 'malta', й: 'anna', р: 'romen', л: 'lambe', с: 'silme', з: 'esse',
    ц: 'tinco', щ: 'harma', ў: 'vala' };
  const NUQ = { silme: 'silmen', esse: 'essen' };
  const ALWAYS = new Set(['ж', 'ш', 'ц', 'ч', 'щ', 'й']);   // hard or soft by themselves: no dots before е, ё, ю, я
  const SOFTV = { я: 'a', е: 'e', ё: 'o', ю: 'u' };
  const HARDV = { а: 'a', э: 'e', о: 'o', у: 'u' };
  const isV = (c) => !!(c && (SOFTV[c] || HARDV[c] || c === 'и' || c === 'ы'));

  function russianWord(w) {
    const out = [];
    const U = [];
    let i = 0;
    while (i < w.length) {
      const ch = w[i];
      if (w.startsWith('дж', i)) { U.push({ c: 'anga', src: 'дж', l: 'дж', m: [] }); i += 2; continue; }
      if (RC[ch]) {
        const u = { c: RC[ch], src: ch, l: ch, m: [] };
        i++;
        if (w[i] === ch && ch !== 'й') {
          const after = w[i + 1];
          if (!(SOFTV[after] || after === 'ь') || ALWAYS.has(ch)) { u.dbl = true; u.src += ch; i++; }
        }
        if (ch === 'щ') u.m.push(bar('harma', 'dbl'));
        else if (u.dbl) u.m.push(bar(u.c, 'dbl'));
        if (w[i] === 'ь') {
          if (u.m.length) u.warn = ['tr.w.soft', { s: u.src }];
          else u.m.push('mark:ddotb');
          u.soft = true; u.src += 'ь'; i++;
        }
        if (ch === 'ц') u.sar = true;
        U.push(u);
        if (w[i] === 'ъ') { U.push({ c: 'vilya', src: 'ъ', l: 'ъ', m: [], sign: true }); i++; }
        continue;
      }
      if (ch === 'ь' || ch === 'ъ') {
        U.push(ch === 'ъ' ? { c: 'vilya', src: 'ъ', l: 'ъ', m: [], sign: true } : { note: ['tr.w.lonesoft'], src: 'ь' });
        i++; continue;
      }
      if (isV(ch)) { U.push({ v: ch, src: ch }); i++; continue; }
      U.push({ bad: ch, src: ch }); i++;
    }
    for (let j = 0; j < U.length; j++) {
      const u = U[j], nx = U[j + 1];
      if (u.bad) { out.push({ k: null, src: u.bad, warn: ['tr.w.russian', { s: u.bad }] }); continue; }
      if (u.note) { out.push({ k: null, src: u.src, warn: u.note }); continue; }
      if (u.c) {
        // does the next vowel sit on this consonant?
        let teh = null, dots = false;
        if (nx && nx.v && !u.soft && !u.sign) {
          const v = nx.v;
          if (HARDV[v]) teh = HARDV[v];
          else if (v === 'и') teh = 'i';
          else if (SOFTV[v]) { teh = SOFTV[v]; dots = !ALWAYS.has(u.l) && !u.dbl; }
          if (dots && u.m.length) dots = false;
        }
        let L = u.c;
        if (teh && NUQ[L] && !dots && !u.m.length) L = NUQ[L];      // the tail down only where nothing stands below
        out.push(u.warn ? { k: TW[L], src: u.src, warn: u.warn } : { k: TW[L], src: u.src });
        for (const m of u.m) out.push({ k: m, src: '' });
        if (dots) out.push({ k: 'mark:ddotb', src: '' });
        if (teh) { out.push({ k: tehta(teh), src: nx.src }); j++; }
        if (u.sar) out.push({ k: TW.sarince, src: '' });
        continue;
      }
      // a vowel with no consonant to sit on: at the start, after a vowel, after ь or ъ, or ы
      const pv = U[j - 1];
      const afterSign = pv && (pv.soft || pv.sign);          // ья, ьё, ьи, ьо, ъе: й sounds
      if (u.v === 'ы') { out.push({ k: TW.vilya, src: u.src }, { k: tehta('i'), src: '' }); continue; }
      if (SOFTV[u.v] || afterSign) {
        out.push({ k: TW.anna, src: u.src }, { k: tehta(SOFTV[u.v] || HARDV[u.v] || 'i'), src: '' });
        continue;
      }
      out.push({ k: TW.telco, src: u.src }, { k: tehta(u.v === 'и' ? 'i' : HARDV[u.v]), src: '' });
    }
    return out;
  }

  function transcribe(text, mode) {
    const word = mode === 'sindarin' ? sindarinWord : mode === 'russian' ? russianWord : quenyaWord;
    const s = norm(text), items = [];
    let buf = '';
    const pushWord = () => {
      if (!buf) return;
      const w = mode === 'quenya' ? buf.replace(/qu/g, 'q') : buf;
      for (const it of word(w)) items.push(it);
      buf = '';
    };
    for (const ch of s) {
      if (mode === 'russian' ? /[а-яёў]/.test(ch) : /[a-zá-ýñþχđ']/.test(ch) && ch !== '÷' && ch !== '×') { buf += ch; continue; }
      pushWord();
      if (ch === '\n') items.push({ k: '\n', src: '↵' });
      else if (/\s/.test(ch)) { if (items.length && items[items.length - 1].k !== ' ') items.push({ k: ' ', src: ' ' }); }
      else if (/[0-9]/.test(ch)) items.push({ k: 0xe070 + +ch, src: ch });
      else if (PUNCT[ch] !== undefined) items.push({ k: PUNCT[ch], src: ch });
      else if (ch === '-' || ch === '–' || ch === '—') continue;
      else items.push({ k: null, src: ch, warn: ['tr.w.nosign', { s: ch }] });
    }
    pushWord();
    while (items.length && items[items.length - 1].k === ' ') items.pop();
    // rev. 0.14: the two dots of y under lambe or alda stand inside the bowl (their own sign)
    let base = null;
    for (const it of items) {
      if (typeof it.k === 'number') base = it.k;
      else if (it.k === 'mark:ddotb' && (base === TW.lambe || base === TW.alda)) it.k = 'mark:ddotbL';
      else if (typeof it.k !== 'string' || !it.k.startsWith('mark:')) base = null;
    }
    return { items, warnings: items.filter((x) => x.warn).map((x) => x.warn) }; // warnings: [message key, params] (i18n.js)
  }
  return { transcribe, TW };
})();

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

// the model comes from tpm2-model-data.js: metadata as JSON and the shapes as one deflated binary
async function loadModel() {
  const T = window.TPM2_DATA;
  if (!T) throw new Error(I18N.t('v.err.data'));
  if (T.shapes) {
    // readable variant (build_page.py --plain): plain arrays per shape
    T.meta.plain = T.shapes;
    return T.meta;
  }
  const z = Uint8Array.from(atob(T.geom.join('')), (ch) => ch.charCodeAt(0));
  const stream = new Blob([z]).stream().pipeThrough(new DecompressionStream('deflate'));
  T.meta.buf = await new Response(stream).arrayBuffer();
  return T.meta;
}
(async function () {
  'use strict';
  // rev. 0.16b: the language (i18n.js); the numbers the static text quotes come from the build (C.NUM)
  const T0 = window.TPM2_DATA;
  I18N.setParams((T0 && T0.meta && T0.meta.C && T0.meta.C.NUM) || {});
  I18N.ready();
  let D;
  try {
    D = await loadModel();
  } catch (e) {
    const l = document.getElementById('loading');
    if (l) l.textContent = I18N.t('v.load_failed', { e: e.message });
    throw e;
  }
  const C = D.C,
    U = C.U,
    S_FONT = C.EM / 1000,
    MOTOR = C.MOTOR;
  const $ = (id) => document.getElementById(id);
  // rev. 0.16b: the sound (sound.js) and the law of the cycle from stage 2b: the shaft's angle against time for the
  // sign's cell at the present wind (without the sound data: a uniform turn in the average time, as before)
  const SND = typeof TPM2_Sound === 'function' ? TPM2_Sound(C.SOUND) : null;
  const windFrac = () => Math.max(0, Math.min(1, st.reserve / MOTOR.chars));
  function cycleLaw(cell) {
    if (SND) return SND.law(cell, windFrac());
    const T = 1000 * MOTOR.t_avg;
    return { T, phi: (tm) => (360 * tm) / T, feed: null, ev: [] };
  }
  const snd = (kind, scale, delay) => SND && SND.hit(kind, scale, delay);
  const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const deg = Math.PI / 180;

  // ---------------------------------------------------------------- renderer, light, environment
  const canvas = $('gl');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputEncoding = THREE.sRGBEncoding;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 5, 6000);
  camera.up.set(0, 0, 1);
  const controls = new THREE.OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.autoRotateSpeed = 0.7;

  // a gradient environment so that steel reads as steel without an HDR file
  function makeEnv(dark) {
    const c = document.createElement('canvas');
    c.width = 16;
    c.height = 256;
    const g = c.getContext('2d'),
      grd = g.createLinearGradient(0, 0, 0, 256);
    if (dark) {
      grd.addColorStop(0, '#5a6573');
      grd.addColorStop(0.48, '#2a313a');
      grd.addColorStop(0.52, '#1a1f25');
      grd.addColorStop(1, '#0b0d10');
    } else {
      grd.addColorStop(0, '#ffffff');
      grd.addColorStop(0.45, '#c9d0d8');
      grd.addColorStop(0.55, '#8e969f');
      grd.addColorStop(1, '#4a5058');
    }
    g.fillStyle = grd;
    g.fillRect(0, 0, 16, 256);
    const tex = new THREE.CanvasTexture(c);
    tex.mapping = THREE.EquirectangularReflectionMapping;
    const pm = new THREE.PMREMGenerator(renderer);
    pm.compileEquirectangularShader();
    const env = pm.fromEquirectangular(tex).texture;
    tex.dispose();
    pm.dispose();
    return env;
  }
  const isDark = () => (css('color-scheme') || '').includes('dark');
  function setTheme() {
    scene.background = new THREE.Color(css('--view') || '#dfe3e8').convertSRGBToLinear();
    scene.environment = makeEnv(isDark());
    drawCycle();
  }
  scene.add(new THREE.HemisphereLight(0xf2f5ff, 0x6d6457, 0.45));
  const sun = new THREE.DirectionalLight(0xfff3e0, 1.25);
  sun.position.set(-380, -620, 900);
  sun.target.position.set(0, -120, 120);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -460, right: 460, top: 460, bottom: -460, near: 200, far: 2400 });
  sun.shadow.bias = -0.0006;
  sun.shadow.normalBias = 0.6;
  scene.add(sun, sun.target);
  const fill = new THREE.DirectionalLight(0xc8dcff, 0.35);
  fill.position.set(520, 600, 320);
  scene.add(fill);
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(4000, 4000), new THREE.ShadowMaterial({ opacity: 0.18 }));
  ground.position.z = -0.6;
  ground.receiveShadow = true;
  scene.add(ground);

  // ---------------------------------------------------------------- meshes
  // smooth normals within a crease angle: round shafts look round, box edges stay sharp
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
        z = ux * vy - uy * vx,
        l = Math.hypot(x, y, z) || 1;
      fa[3 * t] = x;
      fa[3 * t + 1] = y;
      fa[3 * t + 2] = z;
      fn[3 * t] = x / l;
      fn[3 * t + 1] = y / l;
      fn[3 * t + 2] = z / l;
    }
    const cnt = new Uint32Array(nv + 1);
    for (let i = 0; i < idx.length; i++) cnt[idx[i] + 1]++;
    for (let i = 0; i < nv; i++) cnt[i + 1] += cnt[i];
    const adj = new Uint32Array(idx.length),
      fillp = cnt.slice(0, nv);
    for (let i = 0; i < idx.length; i++) adj[fillp[idx[i]]++] = (i / 3) | 0;
    const cosA = Math.cos(angle * deg),
      P = new Float32Array(idx.length * 3),
      N = new Float32Array(idx.length * 3);
    for (let i = 0; i < idx.length; i++) {
      const v = idx[i],
        t = (i / 3) | 0;
      let x = 0,
        y = 0,
        z = 0;
      for (let j = cnt[v]; j < cnt[v + 1]; j++) {
        const f = adj[j];
        if (fn[3 * f] * fn[3 * t] + fn[3 * f + 1] * fn[3 * t + 1] + fn[3 * f + 2] * fn[3 * t + 2] >= cosA) {
          x += fa[3 * f];
          y += fa[3 * f + 1];
          z += fa[3 * f + 2];
        }
      }
      const l = Math.hypot(x, y, z) || 1;
      P[3 * i] = pos[3 * v];
      P[3 * i + 1] = pos[3 * v + 1];
      P[3 * i + 2] = pos[3 * v + 2];
      N[3 * i] = x / l;
      N[3 * i + 1] = y / l;
      N[3 * i + 2] = z / l;
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(P, 3));
    g.setAttribute('normal', new THREE.BufferAttribute(N, 3));
    return g;
  }
  const METAL = /сталь|жесть|бронза/,
    ALU = /алюмин|Д16Т/;
  const mats = {};
  function matFor(p) {
    const cls = ALU.test(p.mt) ? 'alu' : METAL.test(p.mt) ? 'steel' : /резина/.test(p.mt) ? 'rubber' : 'plastic';
    const key = cls + p.c.join(',');
    if (!mats[key]) {
      const col = new THREE.Color(p.c[0] / 255, p.c[1] / 255, p.c[2] / 255).convertSRGBToLinear();
      const o = { color: col, side: THREE.DoubleSide };
      if (cls === 'steel') Object.assign(o, { metalness: 0.9, roughness: 0.32, envMapIntensity: 1.1 });
      else if (cls === 'alu') Object.assign(o, { metalness: 0.75, roughness: 0.42 });
      else if (cls === 'rubber') Object.assign(o, { metalness: 0, roughness: 0.92 });
      else if (/серебрист/.test(p.mt)) Object.assign(o, { metalness: 0.55, roughness: 0.34, envMapIntensity: 1.0 });
      else Object.assign(o, { metalness: 0, roughness: 0.6, envMapIntensity: 0.6 });
      mats[key] = new THREE.MeshStandardMaterial(o);
    }
    return mats[key];
  }
  // a shape from the data file: planar delta-coded vertices and zigzag delta-coded indices (see build_page.py)
  const shapes = [];
  function shape(k) {
    if (shapes[k]) return shapes[k];
    if (D.plain) {
      const p = D.plain[k];
      return (shapes[k] = [Uint16Array.from(p.v), p.v.length / 3 > 65535 ? Uint32Array.from(p.i) : Uint16Array.from(p.i)]);
    }
    return (shapes[k] = decodeShape(D.geoms, D.buf, k));
  }
  function decodeShape(geoms, buf, k) {
    const [off, nv, ni, wide] = geoms[k];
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
    const z = wide ? new Uint32Array(buf, io, ni) : new Uint16Array(buf, io, ni);
    const idx = nv > 65535 ? new Uint32Array(ni) : new Uint16Array(ni);
    let a = 0;
    for (let i = 0; i < ni; i++) {
      const v = z[i];
      a += v & 1 ? -((v + 1) / 2) : v / 2;
      idx[i] = a;
    }
    return [q, idx];
  }
  function partGeometry(o, q, idx, Q, round) {
    const pos = new Float32Array(q.length);
    for (let i = 0; i < q.length; i += 3) {
      pos[i] = o[0] + q[i] * Q;
      pos[i + 1] = o[1] + q[i + 1] * Q;
      pos[i + 2] = o[2] + q[i + 2] * Q;
    }
    return creased(pos, idx, round ? 78 : 32); // rev. 0.26: a spring's wire has 5..8 sides
  }
  const meshes = [],
    caps = {},
    deformed = [];
  let ribbonMesh = null,
    ribbonRest = null,
    ribbonLast = -1;
  for (const p of D.parts) {
    const hel = p.hg !== undefined; // rev. 0.16e: a spring is drawn as a helix
    const [q, idx] = shape(hel ? p.hg : p.geo);
    const g = partGeometry(hel ? p.ho : p.o, q, idx, D.Q, hel);
    let mat = matFor(p);
    if (p.n.startsWith('cap ')) mat = mat.clone(); // each key cap lights up on its own
    const m = new THREE.Mesh(g, mat);
    m.matrixAutoUpdate = false;
    m.userData = p;
    m.castShadow = true;
    m.receiveShadow = true;
    if (p.n === 'paper') m.visible = false; // the printed sheet below replaces it
    if (p.n.startsWith('sheath ')) m.visible = false; // rev. 0.25: the cords inside stay in sight; rev. 0.18c: the cables' housings are hidden until asked for (t-sheath)
    scene.add(m);
    meshes.push(m);
    // rev. 0.16a: parts whose shape the model rebuilds in each state (tapes, slotted levers): their vertices follow
    if (p.d || (p.m && p.m.t === 'wt' && (p.m.w === 'lev' || p.m.w === 'amp')))
      deformed.push({ mesh: m, rest: g.attributes.position.array.slice(), key: null });
    if (p.n.startsWith('cap ')) {
      g.computeBoundingBox();
      caps[p.m.n] = m;
    }
    if (p.n === 'ribbon') {
      ribbonMesh = m;
      ribbonRest = Float32Array.from(g.attributes.position.array);
    }
  }
  $('loading').remove();

  // printed sheet on the paper: a canvas texture moving with the carriage
  const sheet = $('sheet'),
    sctx = sheet.getContext('2d');
  const PX = sheet.width / 216; // px per mm
  // rev. 0.15: the sheet is a letter-size page put in with its top edge 25 mm over the first line; with each new line
  // the roller takes it up one line. rev. 0.16a: the sheet is laid along its path by its length from the top edge (the
  // path stays, the roller runs the sheet along it): above the nip the paper deflector (parts.deflector) turns it round
  // the feed roller to SHEET_WRAP, where it leaves the roller along the rest's slope, as parts.paper_path; past the
  // rest's end it bends down behind the machine (no part there: the sheet's own weight). Under the print line it goes
  // down to the paper guide and along it; past the guide's end (into the cassette) it is not drawn.
  const SHEET_H = sheet.height / PX,
    TOP_MARGIN = 25,
    NIP_Z = C.ROLLER[1];
  const tex = new THREE.CanvasTexture(sheet);
  tex.encoding = THREE.sRGBEncoding;
  tex.anisotropy = 4;
  const SHEET_Y = -0.12, // the sheet's face before the roller (the roller's front at y = ry - r)
    WRAP_R = C.ROLLER[0] - SHEET_Y, // radius of the sheet round the roller (tangent to the print plane at the nip)
    REST_A = 25 * deg, // the paper rest's slope
    WRAP_A = Math.PI / 2 - REST_A, // the sheet leaves the roller where its tangent has the rest's slope
    WRAP_L = WRAP_A * WRAP_R,
    WRAP_END = [C.ROLLER[0] - WRAP_R * Math.cos(WRAP_A), C.ROLLER[1] + WRAP_R * Math.sin(WRAP_A)],
    // to the rest's end (80 mm along the slope from the roller's top, as parts.py)
    REST_L = (C.ROLLER[0] - WRAP_END[0]) * Math.cos(REST_A) + (C.ROLLER[1] + C.ROLLER[2] - WRAP_END[1]) * Math.sin(REST_A) + 80,
    DROP_R = 25, // bend past the rest's end
    DROP_A = REST_A + Math.PI / 2, // the bend turns the sheet from the rest's slope to straight down
    // the paper guide (parts.py: a strip from y 1, z 150 down to y 24, z 135, r 0.8): the sheet on its upper face
    GUIDE_TOP = [SHEET_Y, 151.2],
    GUIDE_END = [24.45, 135.7],
    GUIDE_L = Math.hypot(GUIDE_END[0] - GUIDE_TOP[0], GUIDE_END[1] - GUIDE_TOP[1]),
    SHEET_ROWS = Math.ceil(SHEET_H) + 1;
  // point of the sheet's path at p mm past the nip (p < 0: below it) -> [y, z]
  function sheetPath(p) {
    const ry = C.ROLLER[0],
      rz = C.ROLLER[1];
    if (p <= 0) {
      const d = NIP_Z + p - GUIDE_TOP[1]; // over the guide's top: on the plane of the print line
      if (d >= 0) return [SHEET_Y, NIP_Z + p];
      const t = Math.min(-d / GUIDE_L, 1);
      return [GUIDE_TOP[0] + t * (GUIDE_END[0] - GUIDE_TOP[0]), GUIDE_TOP[1] + t * (GUIDE_END[1] - GUIDE_TOP[1])];
    }
    if (p <= WRAP_L) {
      const f = p / WRAP_R;
      return [ry - WRAP_R * Math.cos(f), rz + WRAP_R * Math.sin(f)];
    }
    let [y, z] = WRAP_END;
    p -= WRAP_L;
    const q = Math.min(p, REST_L);
    y += q * Math.cos(REST_A);
    z += q * Math.sin(REST_A);
    p -= q;
    if (p <= 0) return [y, z];
    const cy = y + DROP_R * Math.sin(REST_A),
      cz = z - DROP_R * Math.cos(REST_A); // centre of the bend (below the sheet)
    const b = Math.min(p / DROP_R, DROP_A);
    // the point at angle 90 deg + slope - b on the bend's circle, measured from +Y toward +Z
    y = cy + DROP_R * Math.cos(Math.PI / 2 + REST_A - b);
    z = cz + DROP_R * Math.sin(Math.PI / 2 + REST_A - b);
    p -= b * DROP_R;
    if (p <= 0) return [y, z];
    return [y, z - p];
  }
  const sheetGeo = new THREE.BufferGeometry();
  {
    const pos = new Float32Array(SHEET_ROWS * 2 * 3),
      uv = new Float32Array(SHEET_ROWS * 2 * 2),
      idx = [];
    for (let r = 0; r < SHEET_ROWS; r++) {
      const v = 1 - Math.min(r, SHEET_H) / SHEET_H;
      pos[r * 6] = -108;
      pos[r * 6 + 3] = 108;
      uv.set([0, v, 1, v], r * 4);
      if (r) idx.push(2 * r - 2, 2 * r - 1, 2 * r, 2 * r - 1, 2 * r + 1, 2 * r);
    }
    sheetGeo.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    sheetGeo.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    sheetGeo.setIndex(idx);
  }
  const sheetMesh = new THREE.Mesh(
    sheetGeo,
    new THREE.MeshBasicMaterial({ map: tex, side: THREE.DoubleSide, toneMapped: false }),
  );
  sheetMesh.frustumCulled = false;
  let sheetUp = 0; // mm the sheet has been taken up (lines fed), animated by newLine()
  const sheetTopZ = () => C.ZP - 0.18 * C.EM + TOP_MARGIN + sheetUp;
  let sheetLaid = NaN;
  // lays the strip along the path; top = length of the sheet past the nip at its top edge
  function laySheet(top) {
    if (top === sheetLaid) return;
    sheetLaid = top;
    const a = sheetGeo.attributes.position.array;
    for (let r = 0; r < SHEET_ROWS; r++) {
      const [y, z] = sheetPath(top - Math.min(r, SHEET_H));
      a[r * 6 + 1] = a[r * 6 + 4] = y;
      a[r * 6 + 2] = a[r * 6 + 5] = z;
    }
    sheetGeo.attributes.position.needsUpdate = true;
    sheetGeo.computeBoundingSphere();
  }
  sheetMesh.position.set(C.CAR0, 0, 0);
  laySheet(sheetTopZ() - NIP_Z);
  sheetMesh.receiveShadow = true;
  const sheetGroup = new THREE.Group();
  sheetGroup.add(sheetMesh);
  scene.add(sheetGroup);

  // ---------------------------------------------------------------- glyph legends (font units, y up)
  const keyByN = {};
  for (const k of D.keys) keyByN[k.n] = k;
  const isAdv = (it) => ['T', 'C', 'N', 'P'].includes(it.kind);
  // one legend = glyph pieces placed relative to the letter's anchor, plus a dotted carrier for dead marks
  function legend(it) {
    if (!it) return null;
    if (it.kind === 'C')
      return {
        parts: [
          [it.glyph, -it.ax],
          [it.mark, -it.max],
        ],
      };
    if (isAdv(it)) return { parts: [[it.glyph, 0]] };
    return { parts: [[it.glyph, -it.ax]], carrier: true };
  }
  function legendBox(L, f) {
    const BB = f ? FONTS[f].bbox : D.bbox;
    let x0 = 1e9,
      x1 = -1e9;
    for (const [g, dx] of L.parts) {
      const b = BB[g];
      if (!b) continue;
      x0 = Math.min(x0, b[0] + dx);
      x1 = Math.max(x1, b[2] + dx);
    }
    if (L.carrier) {
      x0 = Math.min(x0, -190);
      x1 = Math.max(x1, 190);
    }
    return [x0, x1];
  }
  const Y0 = -340,
    Y1 = 760; // fixed vertical frame: every legend at the same scale
  // rev. 0.16: f — the font set to draw the legend in (the on-screen keyboard follows the shuttle's set)
  function legendSvg(it, cls, f) {
    if (it && (it.missing || !it.glyph)) return `<svg class="${cls || ''} absent" viewBox="-250 ${-Y1} 500 ${Y1 - Y0}" aria-hidden="true"></svg>`;
    const L = legend(it);
    if (!L) return '';
    const PP = f ? FONTS[f].paths : D.paths;
    let [x0, x1] = legendBox(L, f);
    if (x0 > x1) [x0, x1] = [-250, 250];
    const w = Math.max(x1 - x0, 500),
      cx = (x0 + x1) / 2;
    let body = L.carrier ? `<circle class="carrier" cx="0" cy="${-200}" r="165"/>` : '';
    for (const [g, dx] of L.parts)
      if (PP[g]) body += `<path fill="currentColor" transform="translate(${dx},0) scale(1,-1)" d="${PP[g]}"/>`;
    return `<svg class="${cls || ''}" viewBox="${cx - w / 2} ${-Y1} ${w} ${Y1 - Y0}" aria-hidden="true">${body}</svg>`;
  }
  const pathCache = {};
  const path2d = (g) => pathCache[g] || (pathCache[g] = new Path2D(D.paths[g]));
  // rev. 0.11: font sets of the shuttle (tools/model/fontset.py). Alcarin's set is in the model; another set swaps
  // the 11 type blocks and the 11 code combs and brings its own codes, cell layout and outlines. The model's key caps
  // stay Alcarin's (they are the machine's, not the font's); the on-screen keyboard follows the set (rev. 0.16).
  const FONTS = { alcarin: { name: 'Alcarin Tengwar', paths: D.paths, bbox: D.bbox, layout: C.LAYOUT, keys: null, geo: {}, kbar: C.HB.KBAR } };
  let curFont = 'alcarin';
  const fontPaths = (f) => (FONTS[f || 'alcarin'] || FONTS.alcarin).paths;
  const fontPathCache = {};
  const fontPath2d = (f, g) => {
    const key = (f || 'alcarin') + '|' + g;
    return fontPathCache[key] || (fontPathCache[key] = new Path2D(fontPaths(f)[g]));
  };
  const fontLayout = () => FONTS[curFont].layout;
  function keyItem(k, tier) {
    if (curFont === 'alcarin') return tier ? k.up : k.lo;
    const e = FONTS[curFont].keys[k.n];
    return e ? (tier ? e.up : e.lo) : null;
  }
  async function loadFont(id) {
    if (FONTS[id]) return FONTS[id];
    const fm = (C.FONTS || []).find((f) => f.id === id);
    if (!fm) throw new Error(I18N.t('v.err.noset', { id }));
    window.TPM2_FONTS = window.TPM2_FONTS || {};
    if (!window.TPM2_FONTS[id])
      await new Promise((res, rej) => {
        const sc = document.createElement('script');
        sc.src = fm.file;
        sc.onload = res;
        sc.onerror = () => rej(new Error(I18N.t('v.err.nofile', { f: fm.file })));
        document.head.appendChild(sc);
      });
    const T = window.TPM2_FONTS[id];
    const z = Uint8Array.from(atob(T.geom.join('')), (ch) => ch.charCodeAt(0));
    const buf = await new Response(new Blob([z]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer();
    const F = T.meta;
    return (FONTS[id] = { name: F.name, paths: F.paths, bbox: F.bbox, layout: F.LAYOUT, keys: F.keys, parts: F.parts,
      geoms: F.geoms, Q: F.Q, buf, geo: {}, kbar: F.info && F.info.k_bar !== undefined ? F.info.k_bar : C.HB.KBAR });
  }
  // ---------------------------------------------------------------- legends on the model's key caps (one atlas)
  const ATL = 2048,
    CELL = 256,
    NCOL = ATL / CELL;
  const atlas = document.createElement('canvas');
  atlas.width = atlas.height = ATL;
  const actx = atlas.getContext('2d');
  const atlasTex = new THREE.CanvasTexture(atlas);
  atlasTex.encoding = THREE.sRGBEncoding;
  atlasTex.anisotropy = 8;
  const legendMat = new THREE.MeshStandardMaterial({
    map: atlasTex,
    transparent: true,
    roughness: 0.55,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
  let cell = 0;
  for (const k of D.keys) {
    const cap = caps[k.n];
    if (!cap) continue;
    const bb = cap.geometry.boundingBox,
      cx = (bb.min.x + bb.max.x) / 2,
      cy = (bb.min.y + bb.max.y) / 2;
    // rev. 0.14: the plane covers the whole cap top and the legend is painted from the model's own debossed contours
    // (D.keys[].leg, mm): the picture sits exactly in the recesses (before, the page laid the glyphs out by itself)
    const w = bb.max.x - bb.min.x,
      h = bb.max.y - bb.min.y;
    const ci = cell++,
      u0 = (ci % NCOL) * CELL,
      v0 = Math.floor(ci / NCOL) * CELL;
    const ch = Math.round(CELL * Math.min(1, h / w)); // used height of the cell (space bars are long)
    const ink = '#efe6cf',
      dead = '#b9d3ef';
    const sx = CELL / w,
      sy = ch / h;
    const paint = (polys, color) => {
      if (!polys || !polys.length) return;
      actx.fillStyle = color;
      actx.beginPath();
      for (const rings of polys)
        for (const ring of rings)
          ring.forEach(([x, y], i) => {
            const px = u0 + (x - bb.min.x) * sx,
              py = v0 + (bb.max.y - y) * sy;
            if (i) actx.lineTo(px, py);
            else actx.moveTo(px, py);
          });
      actx.fill('evenodd');
    };
    const L = k.leg || {};
    if (k.kind === 'char') {
      paint(L.lo, k.lo && !isAdv(k.lo) ? dead : ink);
      paint(L.up, k.up && !isAdv(k.up) ? dead : ink);
    } else paint(L.svc, ink);
    const g = new THREE.PlaneGeometry(w, h);
    const uv = g.attributes.uv; // plane uv (0..1) -> this cell; canvas y runs down, texture v up (flipY)
    for (let i = 0; i < uv.count; i++)
      uv.setXY(i, (u0 + uv.getX(i) * CELL) / ATL, 1 - (v0 + (1 - uv.getY(i)) * ch) / ATL);
    g.translate(cx, cy, bb.max.z + 0.05);
    const m = new THREE.Mesh(g, legendMat);
    m.matrixAutoUpdate = false;
    m.userData = { n: 'legend', g: 'keys', m: { t: 'keyz', n: k.n }, key: k.n };
    scene.add(m);
    meshes.push(m);
  }
  atlasTex.needsUpdate = true;

  // ---------------------------------------------------------------- machine state and motions
  const HOMEP = (C.NPOS - 1) / 2;
  const st = {
    f: {},
    frames: { R: 0, W: 0, B: 0, C: 0, O: 0, N: 0, Wr: 0, H: 0, T: 0 },
    feel: { W: 0, B: 0, C: 0, H: 0 }, // rev. 0.10: feeler travels (mm from rest); rev. 0.15: and H
    lockRead: 0, // rev. 0.11: read lock pin in (spaces; since 0.16 dead marks read their zero tabs)
    lockHammer: 0, // rev. 0.11: hammer lock pin in (spaces: the idle cycle)
    uIn: false, // rev. 0.11: U's finger in the teeth (the release)
    carRelease: 0, // rev. 0.11: carriage release key pressed (0..1)
    margL: C.CAR0, // rev. 0.11: carriage x at the left margin (line start) and at the right margin (line end)
    margR: C.CAREND,
    tier: 0,
    bits: {},
    pos: HOMEP,
    row: C.REST_ROW,
    slide: 0,
    detent: 0,
    hammer: 0,
    cock: 0,
    lock: 0,
    phi: 0,
    ncyc: 0,
    car: C.CAR0,
    mem: { b: 0, c: 0, w: 0, h: 0 },
    item: null,
    shift: false,
    shiftHeld: false,
    reserve: MOTOR.chars,
    wind: 0,
    explode: 0,
    msg: '',
  };
  function cyc(t) {
    t = Math.min(Math.max(t, 0), 1);
    return t - Math.sin(2 * Math.PI * t) / (2 * Math.PI);
  }
  function tab(R, a) {
    // rev. 0.14: a table by whole degrees of the cycle, interpolated
    a = ((a % 360) + 360) % 360;
    const i = Math.floor(a),
      f = a - i;
    return R[i] + (R[Math.min(i + 1, 360)] - R[i]) * f;
  }
  function camLift(kind, a) {
    const c = C.CYCLE;
    if (kind === 'out') {
      if (a < c.out[0]) return 0;
      if (a < c.out[1]) return cyc((a - c.out[0]) / (c.out[1] - c.out[0]));
      if (a < c.back[0]) return 1;
      if (a < c.back[1]) return 1 - cyc((a - c.back[0]) / (c.back[1] - c.back[0]));
      return 0;
    }
    if (kind === 'detent' || kind === 'ribbon') {
      // rev. 0.9c: ramps of 35 deg (detent) and 80 deg (ribbon)
      const d0 = c[kind][0],
        d1 = c[kind][1],
        rp = C.RAMP[kind];
      if (a < d0 - rp || a > d1 + rp) return 0;
      if (a < d0) return cyc((a - d0 + rp) / rp);
      if (a > d1) return 1 - cyc((a - d1) / rp);
      return 1;
    }
    if (kind === 'read') {
      // rev. 0.10: high at rest (feelers in); low while the feelers read
      const r0 = c.read[0],
        r1 = c.read[1],
        g0 = C.READ.RAMP[0],
        g1 = C.READ.RAMP[1];
      if (a < r0 - g0 || a > r1 + g1) return 1;
      if (a < r0) return 1 - cyc((a - r0 + g0) / g0);
      if (a <= r1) return 0;
      return cyc((a - r1) / g1);
    }
    if (kind === 'cock' || kind === 'strike') {
      // rev. 0.14: the cocking lever and the hammer (sear, free flight, the lip brings it home): the model's tables
      return tab(kind === 'cock' ? C.HAM.COCK : C.HAM.STRIKE, a);
    }
    return 0;
  }
  const lockAt = (a) => tab(C.LOCKT, a); // rev. 0.27: the face cam on the stop arm's hub
  const PROFILE = { lift: 'out', rotate: 'out', detent: 'detent', hammer: 'cock', ribbon: 'ribbon' };
  // whiffletrees (mirror of parts.tree_pose / tree_nodes): bits and drive phase follow the shuttle position
  function treePose(name) {
    const t = C.TREES[name],
      nb = t.bits.length;
    const raised = t.bits.map((b) => ((st.bits[b] || 0) > 0.5 ? 1 : 0)),
      any = raised.some((v) => v);
    let cb = 0;
    raised.forEach((v, i) => {
      cb |= v << i;
    });
    let c, f;
    if (name === 'rotate') {
      const d = st.pos - HOMEP;
      if (any && Math.abs(cb - HOMEP) > 1e-9) c = cb;
      else if (Math.abs(d) > 1e-9) c = d > 0 ? C.NPOS - 1 : 0;
      else c = cb;
      f = Math.abs(c - HOMEP) > 1e-9 ? d / (c - HOMEP) : st.phi ? camLift('out', st.phi) : 0; // rev. 0.11: a space (pos 5) still drives the tree
    } else {
      const d = st.row - C.REST_ROW;
      c = any || st.phi ? cb : d > 1e-9 ? C.NROWS - 1 : 0; // rev. 0.21: in a cycle no bits is row 0
      f = d / (c - C.REST_ROW);
    }
    f = Math.min(Math.max(f, 0), 1);
    return { bits: t.bits.map((_, i) => (c >> i) & 1), f };
  }
  let treeCache = null;
  function treeNodes(name) {
    if (treeCache && treeCache[name]) return treeCache[name];
    const t = C.TREES[name],
      p = treePose(name);
    const y = p.bits.map((b) => C.S * p.f * b),
      n = [y[0]];
    let acc = 1;
    for (let k = 1; k < y.length; k++) {
      const w = 2 ** k;
      n.push((acc * n[k - 1] + w * y[k]) / (acc + w));
      acc += w;
    }
    const yF = t.delta * p.f,
      yo = t.G * n[n.length - 1] + (1 - t.G) * yF;
    const r = { y, n, yF, yo, f: p.f };
    (treeCache = treeCache || {})[name] = r;
    return r;
  }
  // a slotted lever between two pins: rest pins (xa, y0), (xb, y0) -> (xa, ya), (xb, yb); stretched along its length
  function leverM(xa, xb, y0, ya, yb) {
    const L0 = xb - xa,
      dx = L0,
      dy = yb - ya,
      L = Math.hypot(dx, dy),
      sg = Math.sign(L0) || 1;
    const ux = dx / L0,
      uy = dy / L0,
      vx = (-dy / L) * sg,
      vy = (dx / L) * sg;
    const m = new M();
    m.set(ux, vx, 0, xa - ux * xa - vx * y0, uy, vy, 0, ya - uy * xa - vy * y0, 0, 0, 1, 0, 0, 0, 0, 1);
    return m;
  }
  function followAngle(b) {
    const F = C.FOLLOW[b] || C.FOLLOW;
    // a sector held by its pawl keeps its follower up: memory of B, C (units) and W (as w - 4)
    const mem = { B: st.mem.b || 0, C: st.mem.c || 0, W: 0 }[b] || 0; // rev. 0.10: sector W follows only frame W (the spaces)
    let s = Math.max(st.frames[b] || 0, mem);
    s = Math.min(s, b === 'O' || b === 'R' ? C.STOPS.O_CLAMP : 12);
    return (Math.asin((F.H0 + s) / F.r) * 180) / Math.PI - F.TH0;
  }
  const M = THREE.Matrix4;
  // rev. 0.8b: stops of the print unit (mirror of parts.mark_stops / o_link)
  function stopsM(m) {
    const S = C.STOPS, d = st.slide * U, sO = Math.min(st.frames.O || 0, S.O_CLAMP);
    const nsh = Math.min(S.N_SHIFT, S.N_OUT * Math.min(1, (st.frames.N || 0) / S.N_IN));
    const F = C.FOLLOW.O, dO = Math.asin((F.H0 + sO) / F.r) * 180 / Math.PI - F.TH0;
    const p = S.O_ARM * Math.sin(dO * deg), q = d * S.ROCKER[0] / S.ROCKER[1];
    switch (m.s) {
      case 'stopbc': return rZ(-Math.asin(Math.min(1, d / S.BC_R)), S.SBC[0], S.SBC[1]);
      case 'stopcar': return T(0, -d, 0);
      case 'stopfin': return T(-nsh, -d, 0);
      case 'nsel': return rY(-Math.asin(nsh / S.N_OUT), S.NSEL[0], S.NSEL[2]);
      case 'orodA':
      case 'orodAf':
      case 'orodS': {
        // rev. 0.16i: rod A is one link on two pins (mirror of parts.oA_pose): it rises with the pins and tilts; the
        // spring cartridge in the middle takes the difference of their travel
        const A = S.OA, ys = A.PR[0], za = A.PR[1], ry = A.PF[0], zl = A.PF[1];
        const hr = S.O_ARM * (1 - Math.cos(dO * deg)), hf = S.ROCKER[0] * (1 - Math.cos(Math.asin(Math.min(1, q / S.ROCKER[0]))));
        const Ly = ry - ys, Lz = zl - za, Dy = Ly + q - p, Dz = Lz + hf - hr;
        const sx = Math.sqrt(Dy * Dy + Dz * Dz - Lz * Lz) - Ly, t = Math.atan2(Dz, Dy) - Math.atan2(Lz, Ly + sx);
        if (m.s === 'orodAf') return new M().multiplyMatrices(T(0, q, hf), rX(t, ry, zl));
        const R = new M().multiplyMatrices(T(0, p, hr), rX(t, ys, za));
        if (m.s === 'orodA') return R;
        const k = (A.L + sx) / A.L, y0 = A.Y0;
        return R.multiply(new M().set(1, 0, 0, 0, 0, k, 0, y0 - k * y0, 0, 0, 1, 0, 0, 0, 0, 1));
      }
      case 'orock': return rX(Math.asin(Math.min(1, q / S.ROCKER[0])), S.OROCK[0], S.OROCK[1]);
      case 'orodB': return T(0, -d, 0);
      case 'obc': return rZ(-Math.asin(Math.min(1, d / S.O_BC_R)), S.OBC[0], S.OBC[1]);
    }
    return null;
  }
  // rev. 0.15: the height of the tehta (mirror of heightblock.py): sector H takes the larger of slide H (feeler H: h
  // of a letter, k_bar of a nasal bar -- rev. 0.16, read from the bar's cell) and what its pawl holds; frame O pulls the
  // carrier through a spring until the finger meets the step of the held value (or, with N, the zero stop); the rocker
  // lets the sheet down by k HU
  const kbarNow = () => FONTS[curFont].kbar;
  function hHeld() {
    return Math.max(st.mem.h || 0, Math.floor((st.frames.H || 0) / C.HB.DS + 1e-6));
  }
  function hSector() {
    const F = C.FOLLOW,
      s = Math.min(Math.max(st.frames.H || 0, (st.mem.h || 0) * C.HB.DS), C.HB.DS * C.HB.HMAX);
    return (Math.asin(Math.min(1, (F.H0 + s) / F.r)) * 180) / Math.PI - F.TH0;
  }
  function hGate() {
    const S = C.STOPS;
    return C.HB.NGATE * Math.min(1, Math.min(S.N_SHIFT, S.N_OUT * Math.min(1, (st.frames.N || 0) / S.N_IN)) / S.N_SHIFT);
  }
  function hPull() {
    const S = C.STOPS, F = C.FOLLOW.O, sO = Math.min(st.frames.O || 0, S.O_CLAMP);
    return C.HB.OARM2 * Math.sin(Math.asin((F.H0 + sO) / F.r) - F.TH0 * deg);
  }
  function hCarrier() {
    const pull = hPull();
    if (pull <= 0) return 0;
    const stop = hGate() >= C.HB.NGATE - 1e-6 ? C.HB.S0 : C.HB.S0 + C.HB.DS * hHeld();
    return Math.min(pull, stop);
  }
  const sheetShift = () => (Math.max(0, hCarrier() - C.HB.S0) / C.HB.DS) * C.HB.HU;
  // rev. 0.9c: the escapement (mirror of escape.py): B and K turn CCW (machine frame) to take the wheel back, U and M
  // CW with the width, the rockers about Y; the links are stretched between their two balls
  // rev. 0.17: the right stop's left end, the right margin's lock (0..1) and the bell's finger push (mm)
  function stopR() {
    return C.BELLV.x0 + (st.car - C.CAR0) - (st.margR - C.CAREND);
  }
  function marginLock() {
    const B = C.BELLV;
    return Math.min(1, Math.max(0, (B.ab + B.out - stopR()) / B.out));
  }
  function lockEff() {
    return Math.max(st.lock || 0, marginLock());
  }
  // rev. 0.27: the bell lever's turn, deg, by the finger's place over the dog (parts._bell_turn, every 0.05 mm from -1 mm)
  function bellCock() {
    const R = C.BELLV.turn,
      x = (C.BELLV.H[0] - stopR() + 1) / 0.05,
      i = Math.floor(x);
    if (i < 0 || i >= R.length - 1) return 0;
    if (R[i] > 1 && R[i + 1] === 0) return R[i]; // it drops off the step at once
    return R[i] + (R[i + 1] - R[i]) * (x - i);
  }
  // rev. 0.27: a part's pose from the model's own samples (webexport._poses)
  let rPrev = 0,
    rUp = false;
  function poseM(m) {
    let k = m.k,
      x;
    const fr = st.frames,
      down = Math.max(fr.R || 0, fr.O || 0);
    if (k === 'tier') x = st.tier;
    else if (k === 'idle') x = Math.max(st.f[-1] || 0, st.f[44] || 0, st.lockRead || 0, st.lockHammer || 0);
    else if (k === 'R') {
      x = fr.R || 0;
      if (rUp) k = 'Rup';
    } else if (st.phi > 0) {
      x = st.phi % 360;
      k = down > 15 ? 'cycD' : 'cycU';
    } else x = down;
    const P = C.POSE[k],
      X = P.x,
      R = P.m[m.n];
    let i = 0;
    while (i < X.length - 2 && x > X[i + 1]) i++;
    const f = Math.min(1, Math.max(0, (x - X[i]) / (X[i + 1] - X[i]))),
      v = R[i].map((a, j) => a + (R[i + 1][j] - a) * f);
    return new M().set(...v, 0, 0, 0, 1);
  }
  // rev. 0.17: the cycle's cam draws the holding dog out from the feed's start to 'dog'
  function dogOut() {
    return st.uIn && st.phi >= C.CYCLE.feed[0] && st.phi <= C.CYCLE.dog ? 1 : 0;
  }
  // rev. 0.17: the back link takes up its lost motion first (the switches are done meanwhile): B's turn by the key's
  // travel is a table (C.MSW.bb), it stops at M's zero stop
  const tabT = (a, t) => {
    const f = Math.min(1, Math.max(0, t)) * (a.length - 1),
      i = Math.min(a.length - 2, Math.floor(f));
    return a[i] + (a[i + 1] - a[i]) * (f - i);
  };
  function escB() {
    const E = C.ESC2,
      fb = st.f[46] || 0,
      fk = st.f[47] || 0;
    return Math.max(E.bksp * fb, Math.min(E.catch + 6 * (st.mem.w || 0) + E.play, tabT(C.MSW.bb, fk)));
  }
  // rev. 0.17: M's switches: the back key's switch (0..1), the fork's lift by the cam's wire or the key's, the sector's
  function backSw() {
    return Math.min(1, Math.max(0, (st.f[47] || 0) / C.MSW.fsw));
  }
  function forkLift() {
    return (C.MSW.lift + C.MSW.gap) * Math.max(st.uIn ? 1 : 0, backSw());
  }
  function sleeveT() {
    return Math.max(0, forkLift() - C.MSW.gap) / C.MSW.lift;
  }
  function sectorLift() {
    const r = C.CYCLE.m_reset,
      on = st.phi >= r[0] && st.phi <= r[1] ? 1 : 0;
    return C.MSW.sec * Math.max(on, backSw());
  }
  function rockerAt(key) {
    const R = C.ESC2.rock[key],
      f = Math.min(1, Math.max(0, st.f[key === 'bksp' ? 46 : 47] || 0)) * 20,
      i = Math.min(19, Math.floor(f)),
      t = f - i;
    const lerp = (a, b) => a + (b - a) * t;
    return { deg: lerp(R.deg[i], R.deg[i + 1]), A: [0, 1, 2].map((j) => lerp(R.A[i][j], R.A[i + 1][j])) };
  }
  function studAt(key, ang) {
    const E = C.ESC2,
      R = E.rock[key],
      a = (R.stud[1] - ang) * deg;
    return [-(E.c[0] + R.stud[0] * Math.cos(a)), E.c[1] + R.stud[0] * Math.sin(a), R.sz];
  }
  function stretch(A0, B0, A1, B1) {
    const v0 = new THREE.Vector3(B0[0] - A0[0], B0[1] - A0[1], B0[2] - A0[2]),
      v1 = new THREE.Vector3(B1[0] - A1[0], B1[1] - A1[1], B1[2] - A1[2]);
    const k = v1.length() / v0.length();
    const u0 = v0.clone().normalize(),
      u1 = v1.clone().normalize();
    const S = new M().makeScale(1, 1, 1);
    // scale along u0: I + (k - 1) u0 u0^T
    const e = S.elements;
    for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) e[c * 4 + r] += (k - 1) * u0.getComponent(r) * u0.getComponent(c);
    const R = new M().makeRotationFromQuaternion(new THREE.Quaternion().setFromUnitVectors(u0, u1));
    return T(A1[0], A1[1], A1[2]).multiply(R).multiply(S).multiply(T(-A0[0], -A0[1], -A0[2]));
  }
  function esc2M(m) {
    const E = C.ESC2,
      cx = E.c[0],
      cy = E.c[1],
      sW = Math.max(st.frames.W || 0, st.frames.Wr || 0); // rev. 0.10: frame W (spaces) or the W wire
    const beta = escB(),
      fk = (st.f[47] || 0) > 0;
    switch (m.s) {
      case 'dog': {
        const r = ((((st.car - C.CAR0) / 5.053 / deg) % E.pitch) + E.pitch) % E.pitch,
          i = Math.floor((r / E.pitch) * 24) % 24;
        // rev. 0.11: the release wire draws it out; rev. 0.17: so does the cycle's wire, for the feed
        return T(0, Math.max(E.dog[i], C.ESCSW.dog * st.carRelease, C.ESCSW.dog * dogOut()), 0);
      }
      case 'dogwr': // rev. 0.17: each wire's end moves only with its own pull
        return T(0, C.ESCSW.dog * st.carRelease, 0);
      case 'dogwc':
        return T(0, C.ESCSW.dog * dogOut(), 0);
      case 'guard': // rev. 0.17: U's finger guard comes down for the release
        return T(0, 0, -C.ESCSW.guard * (st.uIn ? 1 : 0));
      case 'U':
        return rZ(-6 * sW * deg, cx, cy);
      case 'Uf': {
        const inn = st.uIn ? 1 : 0; // rev. 0.11: in for the release only, as in the model
        return rZ(-6 * sW * deg, cx, cy).multiply(T(-3 * inn * E.uw[0], -3 * inn * E.uw[1], 0));
      }
      case 'B':
        return rZ(beta * deg, cx, cy);
      case 'K':
        return rZ(E.bksp * (st.f[46] || 0) * deg, cx, cy);
      case 'pawl': {
        const R = rZ(beta * deg, cx, cy);
        return beta < E.drop ? R : R.multiply(rZ(-E.lift * deg, E.pv[0], E.pv[1]));
      }
      case 'M':
      case 'wedge': {
        const coup = fk ? Math.max(0, beta - E.catch - E.play) : 0;
        const R = rZ(-(6 * (st.mem.w || 0) - coup) * deg, cx, cy);
        return m.s === 'wedge' && fk ? R.multiply(T(0, 0, -E.wedge)) : R;
      }
      case 'mwedge':
      case 'mlever':
      case 'msleeve':
      case 'mfork':
      case 'msector':
      case 'bsw':
        return mswM(m.s, beta, fk);
      case 'rock': {
        const R = E.rock[m.k];
        return rY(rockerAt(m.k).deg * deg, R.xa, R.z);
      }
      case 'link': {
        const R = E.rock[m.k],
          A1 = rockerAt(m.k).A,
          ang = m.k === 'bksp' ? E.bksp * (st.f[46] || 0) : beta;
        return stretch(R.A[0], studAt(m.k, 0), A1, studAt(m.k, ang));
      }
    }
    return null;
  }
  function mswM(s, beta, fk) {
    const E = C.ESC2,
      W = C.MSW,
      cx = E.c[0],
      cy = E.c[1];
    const coup = fk ? Math.max(0, beta - E.catch - E.play) : 0,
      Mr = rZ(-(6 * (st.mem.w || 0) - coup) * deg, cx, cy);
    switch (s) {
      case 'mwedge':
        return Mr.multiply(T(0, 0, tabT(W.wdz, sleeveT()) - W.wdz[0]));
      case 'mlever': {
        const a = -(tabT(W.lt, sleeveT()) - W.lt[0]) * deg,
          R = new M().makeRotationAxis(new THREE.Vector3(W.u[0], W.u[1], W.u[2]), a);
        return Mr.multiply(about(R, W.p[0], W.p[1], W.p[2]));
      }
      case 'msleeve':
        return T(0, 0, Math.max(0, forkLift() - W.gap));
      case 'mfork':
        return T(0, 0, forkLift());
      case 'msector':
        return T(0, 0, sectorLift());
      case 'bsw': {
        const k = Math.sin(0.5 * Math.PI * backSw());
        return rY(W.bsw.th * k * deg, W.bsw.xa, W.bsw.za);
      }
    }
    return null;
  }
  function about(rot, x, y, z) {
    return new M()
      .makeTranslation(x, y, z)
      .multiply(rot)
      .multiply(new M().makeTranslation(-x, -y, -z));
  }
  const rX = (a, y, z) => about(new M().makeRotationX(a), 0, y, z);
  const rY = (a, x, z) => about(new M().makeRotationY(a), x, 0, z);
  const rZ = (a, x, y) => about(new M().makeRotationZ(a), x, y, 0);
  const T = (x, y, z) => new M().makeTranslation(x, y, z);
  function colRise(c) {
    let f = 0;
    for (let n = 4 * c; n < 4 * c + 4; n++) f = Math.max(f, lugF(n, st.f[n] || 0));
    return C.SEL_RISE * f;
  }
  // rev. 0.27: how far (0..1) a key pressed by f has raised its selector bars: the lug on its lever's tail has a gap to take up first
  function lugF(n, f) {
    const L = C.LUG[n];
    if (!L || f <= 0) return L ? 0 : f;
    const x = Math.min(1, f) * (L.length - 1),
      i = Math.min(L.length - 2, Math.floor(x));
    return L[i] + (L[i + 1] - L[i]) * (x - i);
  }
  // a selector bar's rise: by the code being typed, and by the shift and the space levers, which have lugs of their own
  const bitNow = (b) =>
    Math.max(st.bits[b] || 0, ...(C.LUGB[b] || []).map((n) => lugF(n, keyF(n))));
  const keyF = (n) => (n === -5 ? Math.max(st.f[n] || 0, st.shift || st.shiftHeld ? 1 : 0) : st.f[n] || 0);

  function matrixFor(m) {
    const lift = (st.row - C.HOME_ROW) * C.RH,
      th = (st.pos - HOMEP) * C.STEP_DEG * deg;
    switch (m.t) {
      case 'spr': {
        // rev. 0.16e: a spring between two parts: its ends follow each its own part
        const pa = new THREE.Vector3(...m.a0).applyMatrix4(matrixFor(m.ma) || ID),
          pb = new THREE.Vector3(...m.b0).applyMatrix4(matrixFor(m.mb) || ID);
        return stretch(m.a0, m.b0, [pa.x, pa.y, pa.z], [pb.x, pb.y, pb.z]);
      }
      case 'lever':
        return rX(Math.atan2(C.KEY_TRAVEL * keyF(m.n), m.L), C.PIVOT[0], C.PIVOT[1]);
      case 'keyz':
        return T(0, 0, -C.KEY_TRAVEL * keyF(m.n));
      case 'pusher':
        return T(0, 0, colRise(m.c));
      case 'pusherS':
        return T(0, 0, C.SEL_RISE * lugF(m.n, st.f[m.n] || 0));
      case 'bit':
        return T(0, 0, C.SEL_RISE * bitNow(m.b));
      case 'bail':
        return T(0, C.TIER * st.tier, -st.frames[m.b]);
      case 'sector':
        return rX(3.6 * st.frames[m.b] * deg, C.SECT[0], C.SECT[1]);
      case 'unit': {
        const base = T(-st.slide * U, 0, 0);
        // the shuttle is exported in its rest pose (row REST_ROW, lift LIFT_MIN), like the collar under it
        if (m.s === 'shuttle') return base.multiply(T(0, 0, lift - C.LIFT_MIN)).multiply(rZ(th, 0, C.AXIS_Y));
        if (m.s === 'drum') return base.multiply(rZ(th, 0, C.AXIS_Y));
        if (m.s === 'tape') return base.multiply(T(0, -(st.pos - HOMEP) * C.TAPE, 0));
        if (m.s === 'tapeband') {
          // rev. 0.9.3: the band runs from the pulley (y0) to the clamp, which moves with the slider
          const [y0, y1] = C.TAPEBAND,
            k = (y1 - (st.pos - HOMEP) * C.TAPE - y0) / (y1 - y0);
          return base.multiply(T(0, y0, 0)).multiply(new M().makeScale(1, k, 1)).multiply(T(0, -y0, 0));
        }
        if (m.s === 'fork') return base.multiply(rY(-Math.asin(Math.min(1, (lift - C.LIFT_MIN) / C.FORK[2])), C.FORK[0], C.FORK[1]));
        if (m.s === 'collar') return base.multiply(T(0, 0, lift - C.LIFT_MIN));
        if (m.s === 'detent') return base.multiply(T(-3 * st.detent, 0, 0));
        if (m.s === 'detlink') return base.multiply(T(0, 0, C.DET_RISE * st.detent));
        if (m.s === 'hammer') return base.multiply(rX(18 * st.hammer * deg, C.HAMMER[0], C.HAMMER[1]));
        if (m.s === 'cock') return base.multiply(T(0, 0, C.COCK.lift * st.cock));
        if (m.s === 'cock_lever')
          return base.multiply(rX(Math.atan2(C.COCK.lift * st.cock, C.COCK.rc), C.HAMMER[0], C.HAMMER[1]));
        if (m.s === 'wspring') {
          // rev. 0.16a: the row wedge's spring: from the wedge's tail (moves with the wedge) to the fixed lug
          const d = st.detent,
            A = m.a0.map((v, i) => v + d * (m.a1[i] - v)),
            B = m.b0.map((v, i) => v + d * (m.b1[i] - v));
          return base.multiply(stretch(m.a0, m.b0, A, B));
        }
        if (m.s === 'rowwedge') {
          const a = C.ROWDET.dir * deg,
            d = C.ROWDET.stroke * st.detent;
          return base.multiply(T(-d * Math.cos(a), 0, -d * Math.sin(a)));
        }
        return base;
      }
      case 'wt': {
        const base = T(-st.slide * U, 0, 0),
          q = treeNodes(m.tr),
          sd = C.TREES[m.tr].dir,
          S = C.S;
        switch (m.w) {
          case 'bit':
            return base.multiply(T(0, sd * q.y[m.i], 0));
          case 'pin':
            return base.multiply(T(0, sd * q.y[m.i], C.SEL_RISE * bitNow(m.b))); // rev. 0.16: the pin rides on the rod's finger
          case 'node':
            return base.multiply(T(0, sd * q.n[m.i], 0));
          case 'rl': { // rev. 0.26: a stiff slotted lever: it rides on one pin and is turned by another
            const at = (v) => sd * (v.length > 1 ? q[v[0]][v[1]] : q[v[0]]),
              a = at(m.A),
              b = at(m.B);
            return base.multiply(T(0, a, 0)).multiply(rZ(Math.atan((b - a) / (m.x1 - m.p[0])), m.p[0], m.p[1]));
          }
          case 'fs':
            return base.multiply(T(0, sd * q.yF, 0));
          case 'bail':
            return base.multiply(T(0, sd * S * q.f, 0));
          case 'link':
            return base.multiply(T(0, -S * q.f, 0));
          case 'off': // rev. 0.26: the offset lever: the bail turns it about its post, it moves the fulcrum slide
            return base.multiply(rZ(Math.atan((sd * S * (q.f - 0.5)) / m.a) - Math.atan((sd * S * -0.5) / m.a), m.p[0], m.p[1]));
          case 'bc':
            return base.multiply(rX(Math.atan2(S * q.f, m.L) * (sd > 0 ? -1 : 1), m.p[0], m.p[1]));
          case 'out':
            return base.multiply(T(0, q.yo, 0));
          case 'obc':
            return base.multiply(rX(-Math.atan2(q.yo, m.h), m.p[0], m.p[1]));
          case 'push':
            return base.multiply(T(0, 0, q.yo));
        }
        return base;
      }
      case 'follow':
        return rX(followAngle(m.b) * deg, C.FOLLOW.AX[0], C.FOLLOW.AX[1]);
      case 'feel':
        return T(-st.slide * U, st.feel[m.ch] || 0, 0);
      case 'feelbar':
        return T(-st.slide * U, Math.max(st.feel.W, st.feel.B, st.feel.C) > 0 ? C.READ.TRAVEL : 0, 0);
      case 'rslide':
        return T(0, 0, -(st.frames[m.b] || 0));
      case 'lockpin': {
        const base = m.s === 'hammer' ? T(-st.slide * U, 0, 0) : new M();
        return base.multiply(T(m.d * (m.s === 'hammer' ? st.lockHammer : st.lockRead), 0, 0));
      }
      case 'locklever': {
        const f = m.s === 'hammer' ? st.lockHammer : st.lockRead;
        if (m.a === 'z') return rZ(m.ang * f * deg, m.p[0], m.p[1]);
        return T(-st.slide * U, 0, 0).multiply(rY(m.ang * f * deg, m.p[0], m.p[1]));
      }
      case 'sear': // rev. 0.14: the hammer's sear (exported at phi = 0, where it is in)
        return T(-st.slide * U, 0, 0).multiply(rX(tab(C.HAM.SEAR, st.phi) * deg, m.p[0], m.p[1]));
      case 'retrocker': // rev. 0.14: the balance beam of a positive cam drive
        return rY(tab(C.RET[m.k].ANG, st.phi) * deg, m.p[0], m.p[1]);
      case 'retrod':
        return T(0, 0, tab(C.RET[m.k].DZ, st.phi));
      case 'wlatch': // rev. 0.17: exported held up (lock out); the cycle's lock lets it drop onto the strip
        return rX(-m.a * lockEff() * deg, m.p[0], m.p[1]);
      case 'escfol': {
        // rev. 0.17: a follower of the escapement switches' cams, by whole degrees of the cycle (exported at phi = 0)
        const R = C.ESCF[m.k],
          a = ((st.phi % 360) + 360) % 360,
          i = Math.floor(a),
          f = a - i;
        return rX(-(R[i] + (R[Math.min(i + 1, 360)] - R[i]) * f) * deg, m.p[0], m.p[1]);
      }
      case 'readrocker': {
        // rev. 0.10: the model's rocker angle (roller on the cam's pitch curve) by whole degrees, interpolated
        // rev. 0.11: with the read lock in, the rocker stays where the cam leaves it at rest
        if (st.lockRead > 0.5) return new M();
        const R = C.READ.ROCK,
          a = ((st.phi % 360) + 360) % 360,
          i = Math.floor(a),
          f = a - i;
        return rX((R[i] + (R[Math.min(i + 1, 360)] - R[i]) * f - R[0]) * deg, m.p[0], m.p[1]); // exported at phi = 0
      }
      case 'escl': {
        const sW = Math.max(st.frames.W || 0, st.frames.Wr || 0), // rev. 0.10: frame W (spaces) or the W wire
          E = C.ESCL;
        if (m.s === 'rodY') return T(0, -sW, 0);
        if (m.s === 'rodX') return T(-sW, 0, 0);
        if (m.s === 'bc') return rZ(sW / E.ra, E.px, E.py);
        return rZ(-6 * sW * deg, E.wheel[0], E.wheel[1]);
      }
      case 'stops': return stopsM(m);
      case 'hsect': return rX(hSector() * deg, m.p[0], m.p[1]);
      case 'hslide': return T(0, 0, -(st.frames.H || 0));
      case 'hcar': return T(0, -hCarrier(), 0);
      case 'hdrv': return T(0, -hPull(), 0);     // rev. 0.24a: the cup of the drive spring goes with the O wire
      case 'hfin': return T(-hGate(), -hCarrier(), 0);
      case 'cxs': {          // rev. 0.16f: stretched along X between a fixed x0 and x1, which rides the carriage
        const k = (m.x1 + st.car - C.CAR0 - m.x0) / (m.x1 - m.x0);
        return new M().set(k, 0, 0, m.x0 - k * m.x0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);
      }
      case 'xs': {           // rev. 0.16f: stretched along X between a fixed x0 and x1, which moves d mm per unit of W
        const sW = Math.max(st.frames.W || 0, st.frames.Wr || 0),
          k = (m.x1 + m.d * sW - m.x0) / (m.x1 - m.x0);
        return new M().set(k, 0, 0, m.x0 - k * m.x0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1);
      }
      case 'hcarS': {        // the carrier's return spring stretches from its post to the carrier
        const k = (m.L + hCarrier()) / m.L, y1 = m.y1;
        return new M().set(1, 0, 0, 0, 0, k, 0, y1 - k * y1, 0, 0, 1, 0, 0, 0, 0, 1);
      }
      case 'roller':
        return T(st.car - C.CAR0, 0, 0).multiply(rX(sheetShift() / C.HB.ROLL_R - (m.lf ? lfTurn() * deg : 0), m.p[0], m.p[1]));
      case 'lsS': {          // rev. 0.16b: the return spring behind the rack, squeezed as the rack goes back
        const k = (m.L - lsStroke()) / m.L;
        return T(st.car - C.CAR0, 0, 0).multiply(new M().set(1, 0, 0, 0, 0, k, 0, m.y1 - k * m.y1, 0, 0, 1, 0, 0, 0, 0, 1));
      }
      case 'lsrack':
        return T(st.car - C.CAR0, lsStroke(), 0);
      case 'lspin':
        return T(st.car - C.CAR0, 0, 0).multiply(rX(-lsStroke() / C.LS.R, m.p[0], m.p[1]));
      case 'retlever': {
        // rev. 0.16b: about the vertical pin
        const th = Math.atan2(lsStroke(), m.d0), ax = C.CAR0 + m.a[0], ay = m.a[1];
        return T(st.car - C.CAR0, 0, 0).multiply(T(ax, ay, 0)).multiply(new M().makeRotationZ(th)).multiply(T(-ax, -ay, 0));
      }
      case 'rockS': {        // the rocker's spring: from the arm's end (turned with the roller) to the cable end
        const a = sheetShift() / C.HB.ROLL_R, ya = C.HB ? m.y0 - 2 + 2 * Math.cos(a) + m.L * Math.sin(a) : m.y0;
        const k = (m.y1 - ya) / (m.y1 - m.y0);
        return T(st.car - C.CAR0, 0, 0).multiply(new M().set(1, 0, 0, 0, 0, k, 0, m.y1 - k * m.y1, 0, 0, 1, 0, 0, 0, 0, 1));
      }
      case 'paper': // rev. 0.16a: the path stays, the roller runs the sheet along it (as the model)
        return T(st.car - C.CAR0, 0, 0);
      case 'esc2': return esc2M(m);
      case 'kspring': {      // rev. 0.14b: a key's return spring between its bar and the lever's underside
        const a = Math.atan2(C.KEY_TRAVEL * keyF(m.n), m.L), zt = m.zc + m.dy * Math.sin(a) + m.dz * Math.cos(a);
        const k = (zt - m.z0) / m.L0;
        return new M().set(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, k, m.z0 - k * m.z0, 0, 0, 0, 1);
      }
      case 'fspring': {      // a frame spring: compressed between the strip and the sleeve
        const k = (m.L - (st.frames[m.b] || 0)) / m.L, z0 = m.z0;
        const mm = new M().set(1, 0, 0, 0, 0, 1, 0, C.TIER * st.tier, 0, 0, k, z0 - k * z0, 0, 0, 0, 1);
        return mm;
      }
      case 'lock':
        return T(C.LOCK_SHIFT * lockEff(), 0, 0); // rev. 0.17: the right margin locks the keys too
      case 'bell': {
        // rev. 0.17: the dog on the right stop pushes the finger back, the lever turns about its axle
        const B = C.BELLV;
        return rZ(-bellCock() * deg, B.A[0], B.A[1]);
      }
      case 'mlock': {
        const B = C.BELLV,
          f = marginLock();
        if (m.s === 'pin') return T(-B.out * f, 0, 0);
        return rZ((-B.out * f) / (B.piv[1] - B.y), B.piv[0], B.piv[1]);
      }
      case 'pose':
        return poseM(m);
      case 'tier':
        return T(0, C.TIER * st.tier, 0);
      case 'ribbon':
        return m.s === 'vib' ? T(-st.slide * U, 0, C.RIB_DROP * (st.rib || 0)) : null; // the strip is bent in place
      case 'camrod':
        return T(0, 0, C.CAM_LIFT[m.k] * camLift(PROFILE[m.k], st.phi));
      case 'cyc':
        return rX(st.phi * deg, C.CYC[0], C.CYC[1]); // rev. 0.9.3: same sense as the model (was reversed)
      case 'car':
        return T(st.car - C.CAR0, 0, 0);
      case 'release': // rev. 0.11: the carriage release key turns about its axle
        return rX(m.ang * st.carRelease * deg, m.p[0], m.p[1]);
      case 'lssel': // rev. 0.17a: the line spacing selector's block: built at 1 line, moved along the guide
        return T(st.car - C.CAR0, C.LS.STROKES[String(lsN())] - C.LS.STROKES['1'], 0);
      case 'marg': // rev. 0.11: a margin stop: exported at the full line, moved by whole rack teeth (6u)
        return T(st.car - C.CAR0 - (m.s === 'L' ? st.margL - C.CAR0 : st.margR - C.CAREND), 0, 0);
      case 'esc':
        return rZ((st.car - C.CAR0) / 5.053, C.ESC[0], C.ESC[1]);
      case 'gov':
        return rX(-C.GOV * st.phi * deg, C.YD, C.CYC[1]); // rev. 0.21a: against its gear
      case 'rot':
      case 'wind': {
        // motor train: turns with the cycle shaft; winding side with the crank
        // rev. 0.9.3: the whole train turned the other way (with the cycle shaft, which turned backwards)
        // rev. 0.19: the arbors between the two springs in series turn with both (kw: the crank's part)
        const a = -(m.t === 'rot' ? (st.ncyc * 360 + st.phi) * m.k + st.wind * 360 * (m.kw || 0) : st.wind * 360 * m.k) * deg;
        return m.a === 'x' ? rX(a, m.p[0], m.p[1]) : rY(a, m.p[0], m.p[1]);
      }
      default:
        return null;
    }
  }
  // exploded view: each assembly moves off along its own direction
  const EXPL = {
    frame: [0, 0, -70],
    keys: [0, -110, 95],
    levers: [0, -110, 25],
    plates: [0, -80, -55],
    bails: [0, -40, -95],
    sectors: [0, 0, -120],
    select: [0, 30, 55],
    uframe: [0, 70, 120],
    shuttle: [0, 70, 170],
    hammer: [0, 70, 120],
    carriage: [0, 150, 170],
    paper: [0, 150, 170],
    esc: [0, 150, 170],
    ribbon: [0, 110, 230],
    drive: [170, 0, 30],
    case: [0, -60, 330], // rev. 0.12: the shell lifts off the machine
  };
  const ID = new M(),
    TMP = new M();
  let dirty = true;
  // the ribbon strip: its middle (between the vibrator fingers) rises with the vibrator, the ends stay at the guides
  function bendRibbon() {
    if (!ribbonMesh) return;
    const lz = C.RIB_DROP * (st.rib || 0),
      cx = -st.slide * U,
      key = lz * 1000 + cx;
    if (key === ribbonLast) return;
    ribbonLast = key;
    const p = ribbonMesh.geometry.attributes.position,
      a = p.array;
    for (let i = 0; i < a.length; i += 3) {
      const x = ribbonRest[i],
        d = Math.abs(x - cx);
      const w = d <= C.VIB_X ? 1 : Math.max(0, (150 - d) / (150 - C.VIB_X));
      a[i + 2] = ribbonRest[i + 2] + lz * w;
    }
    p.needsUpdate = true;
  }
  // rev. 0.16a: the vertices of the parts the model rebuilds in every state, by the model's own rules (webexport
  // takes the numbers from the model's meshes): the return run of the rotate tape follows the slider; the escapement
  // tape is wound round the U drum to its anchor, which turns with the drum; a slotted lever lies between its pins
  // (its pads keep their length, the pins keep their shape)
  function deformKey(u) {
    if (u.d && u.d.t === 'yband') return st.pos;
    if (u.d && u.d.t === 'arc') return Math.max(st.frames.W || 0, st.frames.Wr || 0);
    if (u.d && u.d.t === 'chain') return chainRun(u.d);
    if (u.d && u.d.t === 'cable') return cableEnds(u.d).map((q) => q.map((v) => v.toFixed(2)).join()).join(';');
    return u.m._d ? u.m._d.join(',') : '';
  }
  // rev. 0.25: a cable to a moving part: how far each moving end is from its place at rest ...
  function cableEnds(d) {
    return d.e.map(([m, p]) => {
      const v = new THREE.Vector3(...p).applyMatrix4(matrixFor(m));
      return [v.x - p[0], v.y - p[1], v.z - p[2]];
    });
  }
  // ... and how much of that each vertex takes: it fades out along the cable (sheaths.py, _weights)
  function cableWeights(d, r) {
    const n = d.p.length / 3,
      s = [0];
    for (let k = 1; k < n; k++) s.push(s[k - 1] + Math.hypot(d.p[3 * k] - d.p[3 * k - 3], d.p[3 * k + 1] - d.p[3 * k - 2], d.p[3 * k + 2] - d.p[3 * k - 1]));
    const L = s[n - 1],
      out = d.e.map(() => new Float32Array(r.length / 3));
    for (let i = 0; i < r.length; i += 3) {
      let best = 1e9,
        at = 0;
      for (let k = 1; k < n; k++) {
        const a = 3 * k - 3,
          ux = d.p[a + 3] - d.p[a],
          uy = d.p[a + 4] - d.p[a + 1],
          uz = d.p[a + 5] - d.p[a + 2],
          vx = r[i] - d.p[a],
          vy = r[i + 1] - d.p[a + 1],
          vz = r[i + 2] - d.p[a + 2],
          t = Math.max(0, Math.min(1, (vx * ux + vy * uy + vz * uz) / (ux * ux + uy * uy + uz * uz))),
          e = (vx - t * ux) ** 2 + (vy - t * uy) ** 2 + (vz - t * uz) ** 2;
        if (e < best) ((best = e), (at = s[k - 1] + t * (s[k] - s[k - 1])));
      }
      d.e.forEach(([, , end, fade, held], j) => {
        const w = Math.max(0, Math.min(1, 1 - ((end ? L - at : at) - held) / Math.min(fade, 0.6 * L)));
        out[j][i / 3] = w * w * (3 - 2 * w);
      });
    }
    return out;
  }
  // rev. 0.20: the winding chain. How far it has run, in pitches, by the turn of the arbors (as 'rot' above); its
  // links alternate, so the run is taken modulo two pitches
  function chainRun(d) {
    const turn = -((st.ncyc * 360 + st.phi) * d.k + st.wind * 360 * d.kw) / 360;
    return (((turn * d.z) % 2) + 2) % 2;
  }
  // pin t (a real number) of the loop, [y, z]: tools/model/parts.py chain_points
  function chainPin(d, t) {
    const L = Math.hypot(d.b[0] - d.a[0], d.b[1] - d.a[1]),
      u = [(d.b[0] - d.a[0]) / L, (d.b[1] - d.a[1]) / L],
      v = [-u[1], u[0]],
      s = (2 * Math.PI) / d.z,
      h = d.z / 2,
      l = (d.n - d.z) / 2,
      on = (c, w) => [c[0] + d.R * (Math.cos(w) * u[0] + Math.sin(w) * v[0]), c[1] + d.R * (Math.cos(w) * u[1] + Math.sin(w) * v[1])];
    t = ((t % d.n) + d.n) % d.n;
    if (t <= h) return on(d.a, Math.PI / 2 + t * s);
    if (t <= h + l) return [0, 1].map((i) => d.a[i] - d.R * v[i] + ((d.b[i] - d.a[i]) * (t - h)) / l);
    if (t <= 2 * h + l) return on(d.b, -Math.PI / 2 + (t - h - l) * s);
    return [0, 1].map((i) => d.b[i] + d.R * v[i] + ((d.a[i] - d.b[i]) * (t - 2 * h - l)) / l);
  }
  // each vertex on its link (the inner plates on the odd links, the outer on the even) or on its pin, with its place there
  function chainBind(d, r) {
    const P0 = [],
      out = new Float32Array((r.length / 3) * 4); // link, 1 plate / 0 pin, along, across
    for (let k = 0; k < d.n; k++) P0.push(chainPin(d, k));
    for (let i = 0, j = 0; i < r.length; i += 3, j += 4) {
      const w = Math.abs(r[i] - d.x),
        odd = w > 1.47 && w < 2.33 ? 1 : w > 2.47 && w < 3.33 ? 0 : -1;
      let best = 1e9;
      for (let k = 0; k < d.n; k++) {
        const p = P0[k],
          dy = r[i + 1] - p[0],
          dz = r[i + 2] - p[1];
        if (odd < 0) {
          const e = dy * dy + dz * dz;
          if (e < best) ((best = e), out.set([k, 0, dy, dz], j));
        } else if (k % 2 === odd) {
          const q = P0[(k + 1) % d.n],
            ey = q[0] - p[0],
            ez = q[1] - p[1],
            L = Math.hypot(ey, ez),
            a = (dy * ey + dz * ez) / L,
            b = (dz * ey - dy * ez) / L,
            o = Math.max(0, -a, a - L),
            e = o * o + b * b;
          if (e < best) ((best = e), out.set([k, 1, a, b], j));
        }
      }
    }
    return out;
  }
  function deformParts() {
    for (const df of deformed) {
      const u = df.mesh.userData,
        key = deformKey(u);
      if (key === df.key) continue;
      df.key = key;
      const pa = df.mesh.geometry.attributes.position,
        a = pa.array,
        r = df.rest;
      if (u.d && u.d.t === 'yband') {
        const d = u.d,
          k = (d.y1 - (st.pos - HOMEP) * C.TAPE - d.y0) / (d.y1 - d.y0);
        for (let i = 0; i < r.length; i += 3) {
          a[i] = r[i];
          a[i + 2] = r[i + 2];
          a[i + 1] = r[i] >= d.x && r[i + 1] >= d.y0 ? d.y0 + (r[i + 1] - d.y0) * k : r[i + 1];
        }
      } else if (u.d && u.d.t === 'cable') {
        const W = df.bind || (df.bind = cableWeights(u.d, r)),
          E = cableEnds(u.d);
        for (let i = 0; i < r.length; i++) {
          a[i] = r[i];
          for (let j = 0; j < E.length; j++) a[i] += W[j][(i / 3) | 0] * E[j][i % 3];
        }
      } else if (u.d && u.d.t === 'chain') {
        const d = u.d,
          B = df.bind || (df.bind = chainBind(d, r)),
          at = [],
          dir = [];
        for (let k = 0; k <= d.n; k++) at.push(chainPin(d, k + key));
        for (let k = 0; k < d.n; k++) {
          const ey = at[k + 1][0] - at[k][0],
            ez = at[k + 1][1] - at[k][1],
            L = Math.hypot(ey, ez);
          dir.push([ey / L, ez / L]);
        }
        for (let i = 0, j = 0; i < r.length; i += 3, j += 4) {
          const k = B[j],
            [cy, cz] = B[j + 1] ? dir[k] : [1, 0];
          a[i] = r[i];
          a[i + 1] = at[k][0] + B[j + 2] * cy - B[j + 3] * cz;
          a[i + 2] = at[k][1] + B[j + 2] * cz + B[j + 3] * cy;
        }
      } else if (u.d && u.d.t === 'arc') {
        const d = u.d,
          [cx, cy] = d.c,
          norm = (x) => ((((x + 180) % 360) + 360) % 360) - 180,
          S0 = norm(d.a0 - d.f),
          S = S0 + d.k * key;
        for (let i = 0; i < r.length; i += 3) {
          const x = r[i] - cx,
            y = r[i + 1] - cy,
            rho = Math.hypot(x, y);
          a[i] = r[i];
          a[i + 1] = r[i + 1];
          a[i + 2] = r[i + 2];
          if (rho < d.r[0] || rho > d.r[1]) continue;
          const dl = norm(Math.atan2(y, x) / deg - d.f);
          if (dl * S0 < 0 || Math.abs(dl) > Math.abs(S0) + 0.5) continue;
          const ps = (d.f + (dl * S) / S0) * deg;
          a[i] = cx + rho * Math.cos(ps);
          a[i + 1] = cy + rho * Math.sin(ps);
        }
      } else {
        const m = u.m,
          [dA, dB, dN] = m._d || [0, 0, 0],
          L0 = Math.abs(m.xb - m.xa),
          ex0 = Math.sign(m.xb - m.xa) || 1,
          A1 = [m.xa, m.y + dA],
          ux = m.xb - m.xa,
          uy = dB - dA,
          L1 = Math.hypot(ux, uy),
          e1 = [ux / L1, uy / L1],
          n1 = [-e1[1], e1[0]];
        // pins: lever -- at its two ends and at the node it carries; amplifier -- output and input
        const pins = m.w === 'lev' ? [[m.xa, dA], [m.xb, dB], [m.xn, dN]] : [[m.xo, dA], [m.xi, dN]];
        for (let i = 0; i < r.length; i += 3) {
          const x = r[i],
            y = r[i + 1];
          a[i + 2] = r[i + 2];
          let pin = null;
          for (const pp of pins) if ((x - pp[0]) ** 2 + (y - m.y) ** 2 <= 1.12 * 1.12) pin = pp;
          if (pin) {
            a[i] = x;
            a[i + 1] = y + pin[1];
            continue;
          }
          const uu = (x - m.xa) * ex0,
            v = (y - m.y) * ex0,
            u2 = uu <= 0 ? uu : uu >= L0 ? uu + (L1 - L0) : (uu * L1) / L0;
          a[i] = A1[0] + u2 * e1[0] + v * n1[0];
          a[i + 1] = A1[1] + u2 * e1[1] + v * n1[1];
        }
      }
      pa.needsUpdate = true;
      df.mesh.geometry.computeVertexNormals();
      df.mesh.geometry.computeBoundingSphere();
    }
  }
  // rev. 0.16a: the blow (parts.pressed): where the hammer has gone past the sheet's back, the sheet under it is carried
  // in front of it as a layer of its own thickness, and where that layer goes past the ribbon's back, the ribbon too
  const PR = C.PRESS,
    pressGeo = (y0, y1, x0, x1, z0, z1) => {
      const g = new THREE.BoxGeometry(x1 - x0, y1 - y0, z1 - z0);
      g.translate((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
      return g;
    };
  const pressMesh = {};
  for (const [n, col] of [['paper', 0xfbfaf6], ['ribbon', 0x2b2b33]]) {
    const pm = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshStandardMaterial({ color: col, roughness: 0.9 }));
    pm.userData = { n, g: n === 'paper' ? 'paper' : 'ribbon', press: true };
    pm.visible = false;
    scene.add(pm);
    pressMesh[n] = pm;
  }
  const hammerMesh = meshes.find((o) => o.userData.n === 'hammer');
  function pressParts() {
    pressMesh.paper.visible = pressMesh.ribbon.visible = false;
    if (!hammerMesh || !(st.hammer > 0.8)) return;
    hammerMesh.updateMatrixWorld(true);
    const pa = hammerMesh.geometry.attributes.position,
      v = new THREE.Vector3(),
      W = [];
    let ymin = Infinity;
    for (let i = 0; i < pa.count; i++) {
      v.fromBufferAttribute(pa, i).applyMatrix4(hammerMesh.matrixWorld);
      W.push(v.x, v.y, v.z);
      if (v.y < ymin) ymin = v.y;
    }
    const lay = (yb, t, n) => {
      // the part of the pusher (the hammer, shifted by t * n for the second layer) in front of yb, and the layer
      let x0 = Infinity, x1 = -Infinity, z0 = Infinity, z1 = -Infinity;
      for (let i = 0; i < W.length; i += 3)
        if (W[i + 1] <= yb + t * n) {
          x0 = Math.min(x0, W[i]); x1 = Math.max(x1, W[i]);
          z0 = Math.min(z0, W[i + 2]); z1 = Math.max(z1, W[i + 2]);
        }
      return [x0, x1, z0, z1];
    };
    if (ymin > PR.pb + 1e-6) return;
    const [x0, x1, z0, z1] = lay(PR.pb, PR.pt, 1);
    pressMesh.paper.geometry.dispose();
    pressMesh.paper.geometry = pressGeo(ymin - PR.pt, PR.pb, x0, x1, z0, z1);
    pressMesh.paper.visible = true;
    if (ymin - PR.pt > PR.rb + 1e-6) return;
    const [u0, u1, w0, w1] = lay(PR.rb, PR.pt + PR.rt, 1);
    pressMesh.ribbon.geometry.dispose();
    pressMesh.ribbon.geometry = pressGeo(ymin - PR.pt - PR.rt, PR.rb, u0, u1, w0, w1);
    pressMesh.ribbon.visible = true;
  }
  let bellPrev = 0; // rev. 0.17: the bell rings when its finger drops off the dog's step on the way left
  let bellCar = null;
  function applyState() {
    treeCache = null;
    const rNow = st.frames.R || 0;
    if (Math.abs(rNow - rPrev) > 1e-6) rUp = rNow < rPrev; // rev. 0.27: on its way up the reset's dog swings aside
    rPrev = rNow;
    const bc = bellCock();
    if (bellPrev > 1.0 && bc === 0 && bellCar !== null && st.car < bellCar) snd('bell', 1);
    bellPrev = bc;
    bellCar = st.car;
    bendRibbon();
    const e = st.explode;
    for (const mesh of meshes) {
      const mm = matrixFor(mesh.userData.m) || ID,
        ex = EXPL[mesh.userData.g];
      if (ex && e > 0) mesh.matrix.copy(TMP.makeTranslation(ex[0] * e, ex[1] * e, ex[2] * e)).multiply(mm);
      else mesh.matrix.copy(mm);
    }
    deformParts();
    pressParts();
    const ec = EXPL.carriage;
    sheetGroup.position.set(st.car - C.CAR0 + ec[0] * e, ec[1] * e, ec[2] * e);
    laySheet(sheetTopZ() - sheetShift() - NIP_Z); // rev. 0.15: the sheet let down; rev. 0.16a: drawn back over the roller
    dirty = true;
  }

  // ---------------------------------------------------------------- sheet and typed text
  const LS = 1.6 * C.EM; // line spacing, mm
  let lines = [[]],
    typed = '';
  function drawSheet() {
    sctx.fillStyle = '#fbfaf6';
    sctx.fillRect(0, 0, sheet.width, sheet.height);
    sctx.fillStyle = '#20232a';
    // rev. 0.17a: each line keeps the spacing it was fed by (ln.gap, lines: 0, 1, 1.5, 2): line k lies the sum of the
    // gaps of the lines after the first, down to it, under the first
    let down = 0;
    const ys = [];
    for (let k = lines.length - 1; k >= 0; k--) {
      if (k < lines.length - 1) down += lines[k].gap === undefined ? 1 : lines[k].gap;
      ys[k] = down;
    }
    lines.forEach((ln, k) => {
      const y = (TOP_MARGIN + ys[k] * LS) * PX; // the first line 25 mm under the top edge, the next ones under it
      for (const g of ln) {
        sctx.save();
        sctx.translate(g.x * PX, y - (g.y || 0) * PX); // rev. 0.15: a mark struck on the sheet let down lands higher
        sctx.scale(S_FONT * PX, -S_FONT * PX);
        sctx.fill(fontPath2d(g.f, g.g));
        sctx.restore();
      }
    });
    tex.needsUpdate = true;
  }
  function paperX(worldX) {
    return worldX - (st.car - 108);
  }
  // rev. 0.11: the code point of a sign: from the item (font sets) or from Alcarin's glyph name 'uniE050.wide' -> U+E050
  const cpOf = (it, mark) => {
    if (it.cps) return String.fromCodePoint(mark ? it.cps[1] : it.cps[0]);
    const g = mark ? it.mark : it.glyph;
    return g && g.startsWith('uni') ? String.fromCodePoint(parseInt(g.slice(3, 7), 16)) : '';
  };
  function underHammer(pos, row) {
    const m = Math.round(pos),
      r = Math.round(row);
    if (Math.abs(pos - m) > 0.02 || Math.abs(row - r) > 0.02) return null; // between positions: nothing prints
    const line = fontLayout()[r];
    return line ? line[m] : null;
  }
  function strike(it) {
    const hx = -st.slide * U; // hammer axis, world x
    if (it.missing || !it.glyph) return; // rev. 0.11: a sign the font lacks: an empty cell, nothing prints
    const f = curFont;
    if (isAdv(it)) {
      lines[0].push({ g: it.glyph, f, x: paperX(hx + it.a * U - it.ax * S_FONT) });
      typed += cpOf(it, false);
      if (it.kind === 'C' && it.mark) {
        lines[0].push({ g: it.mark, f, x: paperX(hx + it.a * U - it.max * S_FONT) });
        typed += cpOf(it, true);
      }
    } else {
      // rev. 0.15: on its type the mark stands dy over an ordinary letter (a bar k_bar lower); the sheet is down by
      // sheetShift() at the blow, so the mark lands that much higher on it
      lines[0].push({ g: it.glyph, f, x: paperX(hx + C.MARKREF * U - it.ax * S_FONT), y: (it.dy || 0) + sheetShift() });
      typed += cpOf(it, false);
    }
    drawSheet();
  }

  // ---------------------------------------------------------------- animation
  let slow = 1; // rev. 0.15: by default as fast as the machine
  // rev. 0.15: the finger's stroke and release, as on the machine (the key trips the cycle after ~35 ms, stage 2b)
  const T_PRESS = 40,
    T_REL = 80;
  function tween(ms, fn, scale) {
    return new Promise((res) => {
      const t0 = performance.now(),
        dur = Math.max(1, ms * (scale === false ? 1 : slow));
      function step(now) {
        const t = Math.min(1, (now - t0) / dur);
        fn(t);
        applyState();
        if (t < 1) requestAnimationFrame(step);
        else res();
      }
      requestAnimationFrame(step);
    });
  }
  const ease = (t) => (t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2);
  const easeInv = (y) => (y < 0.5 ? Math.sqrt(y / 2) : 1 - Math.sqrt((1 - y) * 2) / 2); // rev. 0.16b: when ease reaches y
  const clickTimes = (n, ms) => Array.from({ length: n }, (_, i) => easeInv((i + 1) / n) * ms);
  function lugs(it) {
    if (isAdv(it)) return { R: C.TP }; // rev. 0.10: W, B and C are read from the shuttle in the cycle
    const o = { O: C.TP };
    if (it.below) o.N = C.TP;
    return o;
  }
  async function carriageTo(x, ms) {
    const x0 = st.car;
    await tween(ms, (t) => {
      st.car = x0 + (x - x0) * ease(t);
    });
  }
  const LINES_MAX = Math.floor((SHEET_H - TOP_MARGIN - 20) / LS) + 1;
  // rev. 0.16: the return lever on the left end plate: first its rack turns the roller one line, then it takes the carriage
  // rev. 0.17a: the line spacing selector sets the rack's stroke (0, 1, 1.5, 2 lines); st.lever is 0..1 of that stroke
  const lsN = () => (st.lineSpace === undefined ? 1 : st.lineSpace);
  function lsStroke() {
    return (st.lever || 0) * C.LS.STROKES[String(lsN())];
  }
  function lfFrac() {
    return st.leverBack ? 0 : Math.max(0, Math.min(lsN(), (lsStroke() - C.LS.ENG) / C.LS.FEED));
  }
  function lfTurn() {
    return C.LS.LF_DEG * ((st.lfLines || 0) + lfFrac());
  }
  async function newLine() {
    const up0 = sheetUp,
      car0 = st.car,
      full = sheetUp + LS * lsN() > (LINES_MAX - 1) * LS;
    st.leverBack = false;
    if (full) {
      // the page is full: a fresh sheet
      lines = [[]];
      sheetUp = 0;
      st.msg = 'v.msg.sheet_new';
    } else {
      lines.unshift([]);
      lines[0].gap = lsN(); // rev. 0.17a: the spacing this line was fed by
    }
    drawSheet();
    if (SND) {
      // the line-space pawl over its ratchet while the lever turns the roller; the lever's stroke is eased
      const nt = Math.round((lsN() * C.LS.LF_DEG) / (360 / SND.teeth.ls)),
        f0 = C.LS.ENG / C.LS.STROKES[String(lsN())],
        f1 = (C.LS.ENG + C.LS.FEED * lsN()) / C.LS.STROKES[String(lsN())],
        tt = [];
      for (let i = 1; i <= nt; i++) tt.push(easeInv(f0 + ((f1 - f0) * i) / nt) * 220 * slow);
      SND.train('ratchet_ls', tt, 1);
    }
    await tween(220, (t) => {
      st.lever = ease(t);
      if (!full) sheetUp = up0 + LS * lfFrac();
    });
    st.lever = 1;
    st.lfLines = (st.lfLines || 0) + lsN();
    st.leverBack = true;
    if (!full) sheetUp = up0 + LS * lsN();
    if (SND) {
      // the carriage back to the left margin: it runs on its rails, the escapement's dog clicks over each tooth
      // (1u), and it stops on the margin stop
      const nu = Math.round(Math.abs(st.margL - car0) / U),
        tt = [];
      for (let i = 1; i <= nu; i++) tt.push(easeInv(i / nu) * 300 * slow);
      SND.train('esc_click', tt, 0.6);
      SND.roll(300 * slow, 1.6);
    }
    await tween(300, (t) => {
      st.car = car0 + (st.margL - car0) * ease(t);
    });
    st.car = st.margL;
    snd('margin', Math.min(1, Math.abs(st.margL - car0) / 60));
    await tween(150, (t) => {
      st.lever = 1 - ease(t);
    });
    snd('lever_stop', 1);
    st.lever = 0;
    st.leverBack = false;
    if (!full) typed += '\n';
  }
  async function tapKey(n) {
    // a service key: down and up, nothing else
    hit(n, true);
    await tween(90, (t) => {
      st.f[n] = ease(t);
    });
    snd('key_bottom', 0.7);
    await tween(90, (t) => {
      st.f[n] = 1 - ease(t);
    });
    snd('key_top', 0.8);
    hit(n, false);
  }
  async function backspace() {
    await tapKey(46);
    snd('esc_click', 1);
    await carriageTo(Math.min(C.CAR0, st.car + U), 100);
    snd('finger', 0.25);
  }
  async function backLetter() {
    await tapKey(47);
    const nu = Math.round(Math.min(C.CAR0 - st.car, (st.mem.w || 0) * U) / U);
    if (SND && nu > 0) SND.train('esc_click', clickTimes(nu, 120 * slow), 0.8);
    await carriageTo(Math.min(C.CAR0, st.car + (st.mem.w || 0) * U), 120);
    snd('finger', 0.3);
  }
  async function press(n, tier) {
    const k = keyByN[n];
    if (!k) return;
    if (k.kind === 'space') {
      if (st.reserve <= 0) {
        st.msg = 'v.msg.wind';
        flashWind();
        renderState();
        return;
      }
      // rev. 0.11: a space runs an idle cycle: its plate lifts R and W (w - 4), its pusher sets r1 + r4 (the shuttle
      // stays at position 5 and only drops to row 1), the read lock and the hammer lock go in; the carriage feeds w
      const w = k.id === 'space4' ? 4 : 6,
        wf = C.K * (w - C.WOFF);
      // the page returns the carriage when the feed would pass the right margin (on the machine: the typist, at the bell)
      if (st.car - w * U < st.margR - 1e-3) await newLine();
      hit(n, true);
      await tween(T_PRESS, (t) => {
        const f = ease(t);
        st.f[n] = f;
        st.frames.R = C.TP * f;
        st.frames.W = Math.max(0, C.TP * f - (C.TP - wf));
        st.lockRead = st.lockHammer = f;
        st.bits.r1 = st.bits.r4 = f;
      });
      snd('key_bottom', 0.8);
      const L = cycleLaw('idle'),
        car0 = st.car,
        carT = Math.max(st.car - w * U, st.margR);
      if (SND) SND.cycle(L, slow);
      await tween(L.T, (t) => {
        const tm = t * L.T;
        st.phi = L.phi(tm);
        if (L.feed && tm >= L.feed[1]) {
          // rev. 0.16b: the feed inside the cycle, as in stage 2b: the carriage spring takes it to U's finger
          const x = Math.min(1, (tm - L.feed[1]) / L.feed[2]);
          st.car = car0 + (carT - car0) * x * x;
        }
        const o = camLift('out', st.phi);
        st.pos = HOMEP;
        st.row = C.REST_ROW + (0 - C.REST_ROW) * o;
        st.detent = camLift('detent', st.phi);
        st.rib = camLift('ribbon', st.phi);
        st.hammer = 0;
        st.cock = camLift('cock', st.phi);
        st.lock = lockAt(st.phi);
        st.uIn = L.feed ? st.phi >= C.CYCLE.u_in[0] && st.phi <= C.CYCLE.u_in[1] : st.phi >= 300 && st.phi <= 350;
      });
      if (L.feed) st.car = carT;
      st.phi = 0;
      st.ncyc++;
      st.reserve--;
      st.cock = 0;
      st.lock = 0;
      st.mem = { b: 0, c: 0, w, h: 0 };
      const fr0 = Object.assign({}, st.frames);
      await tween(T_REL, (t) => {
        const f = 1 - ease(t);
        st.f[n] = f;
        for (const b of Object.keys(st.frames)) st.frames[b] = fr0[b] * f;
        st.lockRead = st.lockHammer = f;
        st.bits.r1 = st.bits.r4 = f;
      });
      for (const b of Object.keys(st.frames)) st.frames[b] = 0;
      snd('key_top', 1);
      snd('frame', 1, 2);
      snd('frame', 0.7, 4);
      st.lockRead = st.lockHammer = 0;
      if (!L.feed) {
        st.uIn = true;
        await carriageTo(Math.max(st.car - w * U, st.margR), 100);
      }
      st.uIn = false;
      typed += ' ';
      hit(n, false);
      return;
    }
    const it = keyItem(k, tier);
    if (!it) return;
    if (isAdv(it) && st.car - it.w * U < st.margR - 1e-3) await newLine();
    if (st.reserve <= 0) {
      st.msg = 'v.msg.wind';
      flashWind();
      renderState();
      return;
    }
    hit(n, true);
    st.item = it;
    st.tier = tier;
    st.msg = '';
    const target = lugs(it);
    const ret = isAdv(it) ? 0 : (it.below ? st.mem.c : st.mem.b) + C.MARKREF;
    const bits = {};
    for (const b of ['r1', 'r2', 'r4', 'r8']) bits[b] = (k.c >> { r1: 0, r2: 1, r4: 2, r8: 3 }[b]) & 1;
    const code = C.ROW_CODE[k.r]; // shuttle row code of this keyboard row (by frequency)
    bits.l1 = code & 1;
    bits.l2 = (code >> 1) & 1;
    bits.l4 = tier;
    // 1. key down: codes, selector bits, the print unit retracts for a mark
    await tween(T_PRESS, (t) => {
      const f = ease(t);
      st.f[n] = f;
      for (const b of Object.keys(st.frames))
        st.frames[b] = target[b] !== undefined ? Math.max(0, C.TP * f - (C.TP - target[b])) : 0;
      for (const b in bits) st.bits[b] = bits[b] * lugF(n, f);
      st.slide = ret * f;
    });
    // 2. one revolution of the cycle shaft, paid for by the spring
    const rowT = code + 4 * tier;
    let printed = false;
    snd('key_bottom', 1);
    const L = cycleLaw(k.c + ',' + rowT),
      adv0 = isAdv(it),
      car0 = st.car,
      carT = adv0 ? Math.max(st.car - it.w * U, st.margR) : st.car,
      inFeed = !!(L.feed && adv0);
    if (SND) SND.cycle(L, slow);
    // rev. 0.16f, fix: the machine's state at time tm of the cycle, as a function: the blow takes the sheet, the carriage,
    // the sheet's let-down and the feelers at the moment of the blow, not at the frame that passes it (on a slow
    // machine or a heavy page one frame may be 30-100 ms, and the feed starts only 28 ms after the blow)
    const stateAt = (tm) => {
      st.phi = L.phi(tm);
      if (inFeed && tm >= L.feed[1]) {
        // rev. 0.16b: the feed inside the cycle (stage 2b), after the blow: the spring takes the carriage to U's finger
        const x = Math.min(1, (tm - L.feed[1]) / L.feed[2]);
        st.car = car0 + (carT - car0) * x * x;
      }
      const o = camLift('out', st.phi);
      st.pos = HOMEP + (k.c - HOMEP) * o;
      st.row = C.REST_ROW + (rowT - C.REST_ROW) * o;
      st.detent = camLift('detent', st.phi);
      st.rib = camLift('ribbon', st.phi);
      st.hammer = camLift('strike', st.phi);
      st.cock = camLift('cock', st.phi);
      st.lock = lockAt(st.phi);
      st.uIn = isAdv(it) && (inFeed ? st.phi >= C.CYCLE.u_in[0] && st.phi <= C.CYCLE.u_in[1] : st.phi >= 300 && st.phi <= 350);
      {
        // rev. 0.10: the feelers go out to the tabs of this cell; the latch holds the W rod till 345 deg. rev. 0.16: a
        // dead mark reads too -- its W, B and C tabs are at zero (the memory keeps what it holds), its H tab at k_bar
        // for a nasal bar, else at zero
        const adv = isAdv(it),
          fr = 1 - camLift('read', st.phi),
          v = adv ? { W: it.w - C.WOFF, B: it.b, C: it.c, H: it.h || 0 } : { W: 0, B: 0, C: 0, H: it.bar ? kbarNow() : 0 };
        for (const ch of C.READ.CH) st.feel[ch] = Math.min(fr * C.READ.TRAVEL, C.READ.C0 + C.READ.K * v[ch]);
        st.frames.B = Math.max(0, st.feel.B - C.READ.C0);
        st.frames.C = Math.max(0, st.feel.C - C.READ.C0);
        st.frames.H = Math.max(0, st.feel.H - C.READ.C0);
        if (adv) {
          st.frames.Wr =
            st.phi >= C.CYCLE.read[0] && st.phi <= C.CYCLE.wlatch ? C.READ.K * v.W : Math.max(0, st.feel.W - C.READ.C0);
          if (st.phi > C.CYCLE.read[0]) st.mem = { b: it.b, c: it.c, w: it.w, h: it.h || 0 };
        } else if (st.frames.H >= C.HB.DS * v.H - 1e-6 && v.H > 0) st.mem.h = Math.max(st.mem.h || 0, v.H); // the ratchet keeps k_bar
      }
    };
    // the time of shaft angle a in this cycle (the law is monotone in time)
    const timeOf = (a) => {
      let lo = 0,
        hi = L.T;
      for (let j = 0; j < 40; j++) {
        const m = (lo + hi) / 2;
        if (L.phi(m) < a) lo = m;
        else hi = m;
      }
      return hi;
    };
    await tween(L.T, (t) => {
      const tm = t * L.T;
      if (!printed && L.phi(tm) >= C.CYCLE.strike) {
        printed = true;
        // rev. 0.9.2: the sheet gets what the shuttle presents under the hammer at this moment, found from the
        // shuttle's own turn and lift (block = pos, shuttle row = row + 1) -- not the item of the key pressed
        // (taken at the moment of the blow, not at this frame: a slow frame may jump past it). rev. 0.16f, fix: so are
        // the carriage, the slide and the sheet's let-down -- the state is set to the blow's moment first
        const aS = C.CYCLE.strike + 8,
          oS = camLift('out', aS);
        stateAt(timeOf(aS));
        const under = underHammer(HOMEP + (k.c - HOMEP) * oS, C.REST_ROW + (rowT - C.REST_ROW) * oS);
        if (under && camLift('ribbon', aS) > 0.99) strike(under);
        if (!under || under.glyph !== it.glyph || (under.mark || null) !== (it.mark || null))
          console.warn('ТПМ-2: под молотком не та литера', JSON.stringify({ key: it.glyph, under: under && under.glyph }));
      }
      stateAt(tm);
    });
    st.phi = 0;
    st.feel = { W: 0, B: 0, C: 0, H: 0 };
    st.frames.Wr = 0;
    st.ncyc++;
    st.reserve--;
    st.cock = 0;
    st.lock = 0;
    // 3. key up, memory, feed
    const fr0 = Object.assign({}, st.frames);
    await tween(T_REL, (t) => {
      const f = 1 - ease(t);
      st.f[n] = f;
      for (const b of Object.keys(st.frames)) st.frames[b] = fr0[b] * f;
      for (const b in bits) st.bits[b] = bits[b] * lugF(n, f);
      st.slide = ret * f;
    });
    let nf = 0;
    for (const b of Object.keys(st.frames)) {
      if (fr0[b] > 0.5) snd('frame', 1, 1 + 1.5 * nf++);
      st.frames[b] = 0;
    }
    snd('key_top', 1);
    st.lockRead = 0;
    st.tier = 0;
    if (isAdv(it)) {
      st.mem = { b: it.b, c: it.c, w: it.w, h: it.h || 0 };
      if (inFeed) st.car = carT;
      else {
        st.uIn = true;
        await carriageTo(carT, 110); // the right margin stop on the abutment
      }
      st.uIn = false;
    } else if (it.bar) st.mem.h = Math.max(st.mem.h || 0, kbarNow()); // rev. 0.15: the ratchet keeps k_bar for the tehta
    hit(n, false);
  }
  let queue = [],
    busy = false;
  async function pump() {
    if (busy) return;
    busy = true;
    while (queue.length) {
      const job = queue.shift();
      await job();
    }
    busy = false;
  }
  function enqueue(fn) {
    queue.push(fn);
    pump();
  }
  function type(n, tier) {
    enqueue(() => press(n, tier));
  }

  // winding: the crank turns the rear barrel (rev. 0.19)
  async function wind() {
    const need = 1 - st.reserve / MOTOR.chars;
    if (need <= 0.001) return;
    const r0 = st.reserve,
      w0 = st.wind,
      arbor = need * MOTOR.turns;
    if (SND) {
      // the crank's ratchet on the barrel's arbor (20 teeth)
      const dur = Math.min(3000, 400 + 2600 * need),
        nc = Math.round(arbor * SND.teeth.wind);
      SND.train('wind_click', clickTimes(nc, dur), 1);
    }
    await tween(
      Math.min(3000, 400 + 2600 * need),
      (t) => {
        const f = ease(t);
        st.wind = w0 + arbor * f;
        st.reserve = Math.round(r0 + (MOTOR.chars - r0) * f);
      },
      false,
    );
    st.reserve = MOTOR.chars;
    st.msg = '';
  }
  function flashWind() {
    const b = $('wind');
    b.animate([{ background: 'var(--accent-soft)' }, { background: 'var(--panel)' }], { duration: 900, iterations: 2 });
  }

  // ---------------------------------------------------------------- one entry point for every key
  function act(n) {
    const k = keyByN[n];
    if (!k) return;
    if (k.id === 'shift') {
      setShift(!st.shift);
      snd('key_bottom', 0.5);
      snd('key_top', 0.5, 90);
      return;
    }
    if (k.id === 'bksp') {
      enqueue(backspace);
      return;
    }
    if (k.id === 'back') {
      enqueue(backLetter);
      return;
    }
    if (k.kind === 'space') {
      type(n, 0);
      return;
    }
    const tier = st.shift || st.shiftHeld ? 1 : 0;
    if (!(tier ? k.up : k.lo)) return; // reserve slot: the key does nothing
    type(n, tier);
    setShift(false);
  }

  // ---------------------------------------------------------------- on-screen keyboard
  const kb = $('kb');
  const keyEls = {};
  for (let r = 0; r < 4; r++) {
    const row = document.createElement('div');
    row.className = 'kb-row r' + r;
    for (let c = 0; c < 11; c++) {
      const k = D.keys.find((x) => x.kind === 'char' && x.r === r && x.c === c);
      const b = document.createElement('button');
      b.addEventListener('click', () => act(k.n));
      keyEls[k.n] = b;
      row.appendChild(b);
    }
    kb.appendChild(row);
  }
  function keyLabel(k) {
    if (k.kind !== 'char') return k.label;
    const lat = D.legends[k.r][k.c].toUpperCase();
    const lo = keyItem(k, 0),
      up = keyItem(k, 1); // the sign's name from Alcarin's layout, its presence from the current set
    const nm = (it, f) => it.label + (f && (f.missing || !f.glyph) ? I18N.t('v.key.absent') : '');
    return `${lat}: ${k.lo ? nm(k.lo, lo) : I18N.t('v.key.reserve')}${k.up ? I18N.t('v.key.shift', { s: nm(k.up, up) }) : ''}`;
  }
  // rev. 0.16: the on-screen keyboard is drawn in the shuttle's current font set (the model's caps stay as engraved)
  function drawKbd() {
    for (const k of D.keys) {
      const b = keyEls[k.n];
      if (!b || k.kind !== 'char') continue;
      const lo = keyItem(k, 0),
        up = keyItem(k, 1);
      b.className = 'key' + (lo && !isAdv(lo) ? ' dead' : '') + (b.classList.contains('hit') ? ' hit' : '');
      b.innerHTML = legendSvg(lo, '', curFont) + (up ? legendSvg(up, 'up', curFont) : '') + `<span class="lat">${D.legends[k.r][k.c]}</span>`;
      b.setAttribute('aria-label', keyLabel(k));
      b.title = keyLabel(k);
    }
  }
  drawKbd();
  const svcEl = { '-5': 'k-shift', '-1': 'k-sp4', 44: 'k-sp6', 46: 'k-bk', 47: 'k-back' };
  const hits = new Set();
  function capLook(n) {
    const cap = caps[n];
    if (!cap) return;
    const m = cap.material;
    if (hits.has(n)) {
      m.emissive.set(0xb07a1c);
      m.emissiveIntensity = 0.8;
    } else if (hover === n) {
      m.emissive.set(0x3c6a96);
      m.emissiveIntensity = 0.55;
    } else {
      m.emissive.set(0x000000);
      m.emissiveIntensity = 0;
    }
    dirty = true;
  }
  function hit(n, on) {
    const el = keyEls[n] || (svcEl[n] && $(svcEl[n]));
    if (el && n !== -5) el.classList.toggle('hit', on);
    on ? hits.add(n) : hits.delete(n);
    capLook(n);
  }
  function setShift(v) {
    st.shift = v;
    $('k-shift').setAttribute('aria-pressed', v ? 'true' : 'false');
    applyState();
  }
  $('k-shift').addEventListener('click', () => act(-5));
  $('k-sp4').addEventListener('click', () => act(-1));
  $('k-sp6').addEventListener('click', () => act(44));
  $('k-bk').addEventListener('click', () => act(46));
  $('k-back').addEventListener('click', () => act(47));
  $('k-nl').addEventListener('click', () => enqueue(newLine));
  $('wind').addEventListener('click', () => enqueue(wind));
  // rev. 0.15: what one sign takes at 1x: the finger's stroke, the cycle (motor.py, average spring), the release, the feed
  const speedLabel = () =>
    ($('speed').options[0].text = I18N.t('v.speed.real', {
      s: +((T_PRESS + 1000 * MOTOR.t_avg + T_REL + 100) / 1000).toFixed(1),
      c: +MOTOR.t_avg.toFixed(2),
    }));
  speedLabel();
  $('speed').addEventListener('change', (e) => {
    slow = +e.target.value;
  });
  // rev. 0.16b: sound on and off, its volume (the browser lets sound start only after a click)
  if (SND) {
    $('snd').addEventListener('click', () => {
      SND.setOn(!SND.on);
      $('snd').setAttribute('aria-pressed', SND.on ? 'true' : 'false');
      $('snd').textContent = I18N.t(SND.on ? 'v.sound.on' : 'v.sound.off');
    });
    $('vol').addEventListener('input', (e) => SND.setVolume(+e.target.value));
  } else $('snd').disabled = true;
  $('clear').addEventListener('click', () =>
    enqueue(async () => {
      lines = [[]];
      sheetUp = 0;
      typed = '';
      drawSheet();
      await carriageTo(st.margL, 300);
    }),
  );
  const demoSel = $('demo');
  for (const name of Object.keys(D.demo)) {
    const o = document.createElement('option');
    o.value = name;
    o.textContent = name;
    demoSel.appendChild(o);
  }
  demoSel.addEventListener('change', () => {
    const seq = D.demo[demoSel.value];
    demoSel.value = '';
    if (!seq) return;
    enqueue(newLine);
    for (const [n, t] of seq) type(n, t);
  });
  // ---------------------------------------------------------------- rev. 0.11: margins (stops on the carriage rack)
  function setMargins() {
    const kl = Math.max(0, Math.round(+$('marg-l').value || 0)),
      kr = Math.max(0, Math.round(+$('marg-r').value || 0)),
      maxK = Math.floor((C.CAR0 - C.CAREND) / C.RACKP) - 4;
    const l = Math.min(kl, maxK), r = Math.min(kr, maxK - l);
    $('marg-l').value = l;
    $('marg-r').value = r;
    st.margL = C.CAR0 - l * C.RACKP;
    st.margR = C.CAREND + r * C.RACKP;
    margNote();
    dirty = true;
  }
  function margNote() {
    $('marg-note').textContent = I18N.t('v.marg.note', {
      u: +((st.margL - st.margR) / U).toFixed(0),
      mm: +(st.margL - st.margR).toFixed(1),
      p: +C.RACKP.toFixed(2),
    });
  }
  // rev. 0.11: the carriage release: the key down, the carriage by hand, the key up (the dog drops between two teeth)
  async function freeMove(du) {
    await tween(160, (t) => {
      st.carRelease = ease(t);
    });
    const target = Math.min(st.margL, Math.max(st.margR, st.car - du * U));
    await carriageTo(target, 60 + 6 * Math.abs(du));
    await tween(160, (t) => {
      st.carRelease = 1 - ease(t);
    });
    st.carRelease = 0;
  }
  for (const [id, sg] of [['free-l', -1], ['free-r', 1]]) {
    const b = $(id);
    if (b) b.addEventListener('click', () => enqueue(() => freeMove(sg * Math.max(1, Math.round(+$('free-n').value || 1)))));
  }
  if ($('line-space')) {
    // rev. 0.17a: the line spacing selector
    $('line-space').addEventListener('change', () =>
      enqueue(async () => {
        st.lineSpace = +$('line-space').value;
        dirty = true;
      })
    );
  }
  if ($('marg-l')) {
    $('marg-l').addEventListener('change', () => enqueue(async () => setMargins()));
    $('marg-r').addEventListener('change', () => enqueue(async () => setMargins()));
    setMargins();
  }
  // ---------------------------------------------------------------- rev. 0.11: the font set of the shuttle
  const fontSel = $('font'),
    fontNote = $('font-note');
  function fontInfo(id) {
    const f = (C.FONTS || []).find((x) => x.id === id);
    if (!f) return '';
    const i = f.info || {};
    const parts = [f.author ? f.name + ' — ' + f.author : f.name];
    if (id !== 'alcarin') parts.push(I18N.t('v.font.scale', { s: +(i.scale || 1).toFixed(3) }));
    parts.push('w ' + i.ranges.w.join('–') + ', b ' + i.ranges.b.join('–') + ', c ' + i.ranges.c.join('–') +
      (i.ranges.h ? I18N.t('v.font.h', { h: i.ranges.h[1] }) : '') + (i.k_bar !== undefined ? I18N.t('v.font.kbar', { k: i.k_bar }) : ''));
    parts.push(I18N.t('v.font.read', { r: i.read, s: i.strike }));
    if (i.shift) parts.push(I18N.t('v.font.shift', { n: i.shift }));
    if (i.pad) parts.push(I18N.t('v.font.pad', { n: i.pad }));
    if (i.shrunk && i.shrunk.length) parts.push(I18N.t('v.font.shrunk', { l: i.shrunk.join(', ') }));
    if (i.missing && i.missing.length) parts.push(I18N.t('v.font.missing', { l: i.missing.join(', ') }));
    return parts.join('; ') + '.';
  }
  async function setFont(id) {
    let F;
    try {
      F = id === 'alcarin' ? FONTS.alcarin : await loadFont(id);
    } catch (e) {
      fontNote.textContent = I18N.t('v.font.failed', { e: e.message });
      fontSel.value = curFont;
      return;
    }
    for (const m of meshes) {
      const n = m.userData.n;
      if (!(n.startsWith('type block ') || n.startsWith('code comb '))) continue;
      if (!FONTS.alcarin.geo[n]) FONTS.alcarin.geo[n] = m.geometry;
      if (!F.geo[n]) {
        const p = F.parts.find((pp) => pp.n === n);
        const [q, idx] = decodeShape(F.geoms, F.buf, p.geo);
        F.geo[n] = partGeometry(p.o, q, idx, F.Q);
      }
      m.geometry = F.geo[n];
    }
    curFont = id;
    drawKbd();
    fontNote.textContent = fontInfo(id);
    trUpdate(); // the transcription preview and its export follow the set
    dirty = true;
  }
  if (fontSel) {
    for (const f of C.FONTS || []) {
      const o = document.createElement('option');
      o.value = f.id;
      o.textContent = f.name;
      fontSel.appendChild(o);
    }
    fontSel.value = 'alcarin';
    fontNote.textContent = fontInfo('alcarin');
    // the swap waits for the keys typed before it: a set is changed with the machine at rest
    fontSel.addEventListener('change', () => enqueue(() => setFont(fontSel.value)));
  }
  // ---------------------------------------------------------------- rev. 0.9c: typing by transcription; pictures
  const itemOf = (k) => {
    const w = C.WHERE[String(k)];
    if (!w) return null;
    const kk = keyByN[w[0]];
    return kk ? (w[1] ? kk.up : kk.lo) : null;
  };
  // rev. 0.11a: the sign the shuttle's current font set has under a key (the key caps stay Alcarin's)
  const fontItemOf = (k) => {
    const w = C.WHERE[String(k)];
    if (!w) return null;
    const kk = keyByN[w[0]];
    return kk ? keyItem(kk, w[1]) : null;
  };
  // where the machine puts each sign: a dry run of press() -- an advancing letter is struck from the hammer axis and
  // moves the carriage by its width, a mark is struck with the unit retracted by the remembered b or c
  function compose(items) {
    let car = 0,
      mem = { b: 0, c: 0, w: 0, h: 0 };
    const out = [[]];
    for (const x of items) {
      const ln = out[out.length - 1];
      if (x.k === '\n') {
        out.push([]);
        car = 0;
        mem = { b: 0, c: 0, w: 0, h: 0 };
        continue;
      }
      if (x.k === ' ') {
        car -= 6 * U;
        mem = { b: 0, c: 0, w: 6, h: 0 };
        continue;
      }
      const it = x.k === null ? null : fontItemOf(x.k);
      if (!it || it.missing || !it.glyph) continue; // a sign the font lacks: the machine prints nothing
      const f = curFont;
      if (isAdv(it)) {
        ln.push({ g: it.glyph, f, x: it.a * U - it.ax * S_FONT - car });
        if (it.kind === 'C' && it.mark) ln.push({ g: it.mark, f, x: it.a * U - it.max * S_FONT - car });
        mem = { b: it.b, c: it.c, w: it.w, h: it.h || 0 };
        car -= it.w * U;
      } else {
        const slide = (it.below ? mem.c : mem.b) + C.MARKREF;
        // rev. 0.15: as the machine prints it: the sheet let down by the held height (0 under a mark below)
        if (it.bar) mem.h = Math.max(mem.h, kbarNow());
        const k = it.below ? 0 : mem.h;
        ln.push({ g: it.glyph, f, x: -slide * U + C.MARKREF * U - it.ax * S_FONT - car, y: (it.dy || 0) + k * C.HB.HU });
      }
    }
    return out;
  }
  // a picture of lines of signs (first line on top), sizes in mm
  function glyphSvg(ls, opts) {
    opts = opts || {};
    let x0 = Infinity,
      x1 = -Infinity;
    for (const ln of ls) for (const g of ln) (x0 = Math.min(x0, g.x)), (x1 = Math.max(x1, g.x));
    if (!isFinite(x0)) (x0 = 0), (x1 = 0);
    const m = opts.margin === undefined ? 4 : opts.margin;
    const vx = x0 - m,
      vw = x1 - x0 + 2 * m + 16 * U,
      vy = -0.95 * C.EM - m,
      vh = (ls.length - 1) * LS + 1.45 * C.EM + 2 * m;
    let body = '';
    ls.forEach((ln, j) => {
      for (const g of ln)
        body += `<path transform="translate(${g.x.toFixed(3)} ${(j * LS - (g.y || 0)).toFixed(3)}) scale(${S_FONT} ${-S_FONT})" d="${fontPaths(g.f)[g.g]}"/>`;
    });
    const bg = opts.bg ? `<rect x="${vx}" y="${vy}" width="${vw}" height="${vh}" fill="${opts.bg}"/>` : '';
    const size = opts.px ? '' : ` width="${vw.toFixed(2)}mm" height="${vh.toFixed(2)}mm"`;
    return {
      svg: `<svg xmlns="http://www.w3.org/2000/svg"${size} viewBox="${vx.toFixed(3)} ${vy.toFixed(3)} ${vw.toFixed(3)} ${vh.toFixed(3)}">${bg}<g fill="${opts.ink || '#20232a'}">${body}</g></svg>`,
      w: vw,
      h: vh,
    };
  }
  function download(blob, name) {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = name;
    document.body.appendChild(a);
    a.click();
    setTimeout(() => {
      URL.revokeObjectURL(a.href);
      a.remove();
    }, 1000);
  }
  function exportSvg(ls, name) {
    const P = glyphSvg(ls, { bg: '#ffffff' });
    download(new Blob(['<?xml version="1.0" encoding="UTF-8"?>\n' + P.svg], { type: 'image/svg+xml' }), name + '.svg');
  }
  function exportPng(ls, name) {
    const P = glyphSvg(ls, { bg: '#ffffff' }),
      dpmm = 600 / 25.4;
    const img = new Image(),
      url = URL.createObjectURL(new Blob([P.svg], { type: 'image/svg+xml' }));
    img.onload = () => {
      const cv = document.createElement('canvas');
      cv.width = Math.ceil(P.w * dpmm);
      cv.height = Math.ceil(P.h * dpmm);
      cv.getContext('2d').drawImage(img, 0, 0, cv.width, cv.height);
      URL.revokeObjectURL(url);
      cv.toBlob((b) => download(b, name + '.png'), 'image/png');
    };
    img.src = url;
  }
  const sheetLines = () => lines.slice().reverse().filter((ln, i, a) => ln.length || i < a.length - 1);
  let trRes = { items: [], warnings: [] };
  const trWarn = (w) => (Array.isArray(w) ? I18N.t(w[0], w[1]) : String(w)); // rev. 0.16b: a warning is [key, params]
  function trUpdate() {
    trRes = TPM2_TR.transcribe($('tr-in').value, $('tr-mode').value);
    const ls = compose(trRes.items);
    $('tr-prev').innerHTML = trRes.items.length ? glyphSvg(ls, { margin: 1.5, px: true }).svg : '';
    const keys = $('tr-keys');
    keys.innerHTML = '';
    for (const x of trRes.items) {
      const d = document.createElement('span');
      if (x.k === ' ' || x.k === '\n') {
        d.className = 'gap';
        keys.appendChild(d);
        continue;
      }
      const w = x.k === null ? null : C.WHERE[String(x.k)];
      if (!w) {
        d.className = 'tk bad';
        d.textContent = x.src || '?';
        d.title = x.warn ? trWarn(x.warn) : I18N.t('v.tr.nokey');
        keys.appendChild(d);
        continue;
      }
      const k = keyByN[w[0]],
        it = itemOf(x.k);
      const fi = fontItemOf(x.k),
        absent = !fi || fi.missing || !fi.glyph;
      d.className = 'tk' + (isAdv(it) ? '' : ' dead') + (absent ? ' bad' : '');
      d.innerHTML = legendSvg(fi || it, '', curFont) + `<span>${(w[1] ? '⇧' : '') + D.legends[k.r][k.c].toUpperCase()}</span>`;
      d.title =
        (x.src ? x.src + ': ' : '') + (it.label || '') + (x.warn ? ' — ' + trWarn(x.warn) : '') + (absent ? I18N.t('v.tr.absent') : '');
      if (absent) trRes.warnings.push(['v.tr.absent_in', { f: FONTS[curFont].name, s: it.label || x.src || '?' }]);
      keys.appendChild(d);
    }
    const ws = [...new Set(trRes.warnings.map(trWarn))];
    $('tr-warn').textContent = ws.length ? I18N.t('v.tr.wont', { l: ws.join('; ') }) : '';
  }
  $('tr-in').addEventListener('input', trUpdate);
  $('tr-mode').addEventListener('change', trUpdate);
  $('tr-print').addEventListener('click', () => {
    trUpdate();
    if (!trRes.items.length) return;
    if (lines[0].length) enqueue(newLine);
    for (const x of trRes.items) {
      if (x.k === ' ') type(44, 0);
      else if (x.k === '\n') enqueue(newLine);
      else if (x.k !== null && C.WHERE[String(x.k)]) type(...C.WHERE[String(x.k)]);
    }
  });
  $('tr-svg').addEventListener('click', () => trRes.items.length && exportSvg(compose(trRes.items), 'tengwar'));
  $('tr-png').addEventListener('click', () => trRes.items.length && exportPng(compose(trRes.items), 'tengwar'));
  $('sheet-svg').addEventListener('click', () => exportSvg(sheetLines(), 'tpm2-sheet'));
  $('sheet-png').addEventListener('click', () => exportPng(sheetLines(), 'tpm2-sheet'));
  $('tr-in').value = 'Elen síla lúmenn’ omentielvo';
  trUpdate();
  $('copy').addEventListener('click', async () => {
    const out = $('copied'),
      text = typed.replace(/^\n+/, '');
    if (!text) {
      out.textContent = I18N.t('v.copy.empty');
      return;
    }
    try {
      await navigator.clipboard.writeText(text);
      out.textContent = I18N.tn('v.copy.n', [...text].length);
    } catch (e) {
      const ta = document.createElement('textarea');
      ta.value = text;
      document.body.appendChild(ta);
      ta.select();
      let ok = false;
      try {
        ok = document.execCommand('copy');
      } catch (e2) {}
      ta.remove();
      out.textContent = I18N.t(ok ? 'v.copy.ok' : 'v.copy.denied');
    }
  });

  // physical keyboard
  const charMap = {};
  D.legends.forEach((row, r) => {
    for (let c = 0; c < row.length; c++) charMap[row[c].toLowerCase()] = { r, c };
  });
  function codeMap(code) {
    // physical position for non-latin layouts
    const rows = [
      'Digit1 Digit2 Digit3 Digit4 Digit5 Digit6 Digit7 Digit8 Digit9 Digit0 Minus',
      'KeyQ KeyW KeyE KeyR KeyT KeyY KeyU KeyI KeyO KeyP BracketLeft',
      'KeyA KeyS KeyD KeyF KeyG KeyH KeyJ KeyK KeyL Semicolon Quote',
      'KeyZ KeyX KeyC KeyV KeyB KeyN KeyM Comma Period Slash Backslash',
    ];
    for (let r = 0; r < 4; r++) {
      const c = rows[r].split(' ').indexOf(code);
      if (c >= 0) return { r, c };
    }
    return null;
  }
  window.addEventListener('keydown', (e) => {
    // rev. 0.14: keys typed into a text field (the transcriber, the margins) belong to the field, in any layout
    const tg = e.target;
    if (tg && (tg.tagName === 'TEXTAREA' || (tg.tagName === 'INPUT' && !['checkbox', 'radio', 'button', 'range'].includes(tg.type)) || tg.isContentEditable))
      return;
    if (tg.tagName === 'SELECT' || e.ctrlKey || e.metaKey || e.altKey || e.isComposing) return;
    if (e.key === 'Shift') {
      st.shiftHeld = true;
      applyState();
      return;
    }
    if (e.key === ' ') {
      e.preventDefault();
      act(44);
      return;
    }
    if (e.key === 'Enter') {
      enqueue(newLine);
      return;
    }
    if (e.key === 'Backspace') {
      e.preventDefault();
      act(47);
      return;
    }
    const pos = codeMap(e.code) || charMap[e.key.toLowerCase()];
    if (!pos) return;
    const k = D.keys.find((x) => x.kind === 'char' && x.r === pos.r && x.c === pos.c);
    if (k) {
      e.preventDefault();
      st.shiftHeld = e.shiftKey;
      act(k.n);
    }
  });
  window.addEventListener('keyup', (e) => {
    if (e.key === 'Shift') {
      st.shiftHeld = false;
      applyState();
    }
  });
  window.addEventListener('blur', () => {
    st.shiftHeld = false;
    applyState();
  });

  // ---------------------------------------------------------------- clicking the model's keys
  const ray = new THREE.Raycaster(),
    ndc = new THREE.Vector2(),
    tip = $('tip');
  const capList = Object.values(caps);
  let hover = null,
    down = null;
  // rev. 0.16: besides the keys, the machine's own controls: the return lever, the winding crank, the release key
  const CTL = {
    'return lever': 'lever',
    'return lever grip': 'lever',
    'winding crank': 'crank',
    'carriage release key': 'release',
  };
  const CTL_TIP = {
    get lever() {
      return I18N.t('v.tip.lever');
    },
    get crank() {
      return I18N.t('v.tip.crank');
    },
    get release() {
      return I18N.t('v.tip.release');
    },
  };
  const ctlList = meshes.filter((m) => CTL[m.userData.n]);
  function pick(ev) {
    const r = canvas.getBoundingClientRect();
    ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(ndc, camera);
    const vis = capList.concat(ctlList).filter((m) => m.visible);
    const hitp = ray.intersectObjects(vis, false)[0];
    if (!hitp) return null;
    const c = CTL[hitp.object.userData.n];
    return c ? 'ctl:' + c : hitp.object.userData.m.n;
  }
  const ctlMeshes = (c) => ctlList.filter((m) => CTL[m.userData.n] === c);
  function ctlLook(c, on) {
    for (const m of ctlMeshes(c)) {
      if (!m.userData.matOwn) {
        m.material = m.material.clone();
        m.userData.matOwn = true;
      }
      m.material.emissive.set(on ? 0x3c6a96 : 0x000000);
      m.material.emissiveIntensity = on ? 0.55 : 0;
    }
    dirty = true;
  }
  // a point of the model on the screen, px
  function toScreen(p) {
    const r = canvas.getBoundingClientRect(),
      q = p.clone().project(camera);
    return { x: r.left + ((q.x + 1) / 2) * r.width, y: r.top + ((1 - q.y) / 2) * r.height };
  }
  const isIdle = () => !busy && !queue.length;
  let drag = null; // the crank or the released carriage, dragged by the pointer
  function dragStart(c, ev) {
    if (!isIdle()) return null;
    if (c === 'crank') {
      const m = ctlMeshes('crank')[0],
        mm = m.userData.m;
      m.geometry.computeBoundingBox();
      const ax = new THREE.Vector3(m.geometry.boundingBox.min.x + 10, mm.p[0], mm.p[1]);
      const ctr = toScreen(ax),
        from = camera.position.x > ax.x ? 1 : -1; // looking at the crank from +X: on the screen CCW = +X
      return { c, ctr, from, a: Math.atan2(-(ev.clientY - ctr.y), ev.clientX - ctr.x), turned: 0 };
    }
    if (c === 'release') {
      st.carRelease = 1; // the key down: the dog leaves the wheel
      applyState();
      const p0 = new THREE.Vector3(st.car, 0, C.ZP),
        s0 = toScreen(p0),
        s1 = toScreen(p0.clone().add(new THREE.Vector3(10, 0, 0)));
      const dx = (s1.x - s0.x) / 10,
        dy = (s1.y - s0.y) / 10; // px per mm of the carriage along X
      return { c, x: ev.clientX, y: ev.clientY, car0: st.car, dx, dy, n2: dx * dx + dy * dy || 1 };
    }
    return null;
  }
  function dragMove(ev) {
    if (drag.c === 'crank') {
      const a = Math.atan2(-(ev.clientY - drag.ctr.y), ev.clientX - drag.ctr.x);
      let da = a - drag.a;
      if (da > Math.PI) da -= 2 * Math.PI;
      if (da < -Math.PI) da += 2 * Math.PI;
      drag.a = a;
      const rot = drag.from * da; // the crank's turn about +X, rad
      // the crank winds turning -X (its pinion drives the arbor's gear 1:3); the other way its ratchet slips
      if (rot < 0 && st.reserve < MOTOR.chars) {
        const arbor = -rot / (2 * Math.PI) / 3;
        const add = (arbor / MOTOR.turns) * MOTOR.chars;
        st.wind += arbor;
        drag.res = Math.min(MOTOR.chars, (drag.res === undefined ? st.reserve : drag.res) + add);
        st.reserve = Math.floor(drag.res);
        drag.turned += -rot;
        st.msg = '';
        applyState();
      }
      return;
    }
    if (drag.c === 'release') {
      const ux = ev.clientX - drag.x,
        uy = ev.clientY - drag.y;
      const mm = (ux * drag.dx + uy * drag.dy) / drag.n2;
      st.car = Math.min(st.margL, Math.max(st.margR, drag.car0 + mm));
      applyState();
    }
  }
  function dragEnd() {
    const d = drag;
    drag = null;
    controls.enabled = true;
    if (d.c === 'release')
      enqueue(async () => {
        // the dog drops between two teeth: the carriage stands on a whole unit
        const k = Math.round((C.CAR0 - st.car) / U);
        await carriageTo(Math.min(st.margL, Math.max(st.margR, C.CAR0 - k * U)), 80);
        await tween(160, (t) => {
          st.carRelease = 1 - ease(t);
        });
        st.carRelease = 0;
      });
    return d;
  }
  function setHover(n, ev) {
    if (n !== hover) {
      const old = hover;
      hover = n;
      if (old !== null) typeof old === 'string' ? ctlLook(old.slice(4), false) : capLook(old);
      if (n !== null) typeof n === 'string' ? ctlLook(n.slice(4), true) : capLook(n);
      canvas.style.cursor = n !== null ? (n === 'ctl:crank' ? 'grab' : n === 'ctl:release' ? 'ew-resize' : 'pointer') : '';
    }
    if (n !== null && ev) {
      const r = canvas.parentElement.getBoundingClientRect();
      tip.textContent = typeof n === 'string' ? CTL_TIP[n.slice(4)] : keyLabel(keyByN[n]);
      tip.style.display = 'block';
      tip.style.left = Math.min(ev.clientX - r.left + 14, r.width - tip.offsetWidth - 8) + 'px';
      tip.style.top = ev.clientY - r.top + 16 + 'px';
    } else tip.style.display = 'none';
  }
  canvas.addEventListener('pointerdown', (ev) => {
    down = { x: ev.clientX, y: ev.clientY, n: ev.button === 0 ? pick(ev) : null };
    if (down.n === 'ctl:crank' || down.n === 'ctl:release') {
      drag = dragStart(down.n.slice(4), ev);
      if (drag) {
        controls.enabled = false; // the view stays put while the crank or the carriage is dragged
        setHover(null);
      }
    }
    try {
      canvas.setPointerCapture(ev.pointerId);
    } catch (e) {} // the release is seen even off the canvas
  });
  canvas.addEventListener('pointercancel', () => {
    down = null;
    if (drag) dragEnd();
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (drag) return dragMove(ev);
    if (ev.pointerType === 'mouse' && !ev.buttons) setHover(pick(ev), ev);
    else if (ev.buttons) setHover(null);
  });
  canvas.addEventListener('pointerleave', () => setHover(null));
  canvas.addEventListener('pointerup', (ev) => {
    const moved = down ? Math.hypot(ev.clientX - down.x, ev.clientY - down.y) : 99;
    if (drag) {
      const d = dragEnd();
      if (d.c === 'crank' && moved < 6 && d.turned < 0.2) enqueue(wind); // a click on the crank: wind it up
      down = null;
      return;
    }
    if (down && down.n !== null && moved < 6) {
      const n = pick(ev);
      if (n === down.n) {
        if (n === 'ctl:lever') enqueue(newLine);
        else if (n === 'ctl:crank') enqueue(wind);
        else if (typeof n === 'number') act(n);
      }
    }
    down = null;
  });

  // ---------------------------------------------------------------- instruments
  const f1 = (x) => (I18N.lang === 'ru' ? x.toFixed(1).replace('.', ',') : x.toFixed(1));
  let stateT = 0;
  function renderState() {
    const it = st.item;
    const phase =
      st.hammer > 0.95
        ? I18N.t('v.ph.blow')
        : st.detent > 0.5
          ? I18N.t('v.ph.detent')
          : st.phi > C.CYCLE.out[0] && st.phi < C.CYCLE.out[1]
            ? I18N.t('v.ph.out')
            : st.phi > C.CYCLE.back[0] && st.phi < C.CYCLE.back[1]
              ? I18N.t('v.ph.back')
              : '';
    const rows = [
      [I18N.t('v.st.letter'), it ? it.label : '—'],
      [
        I18N.t('v.st.code'),
        it
          ? isAdv(it)
            ? `w ${it.w}  b ${it.b}  c ${it.c}  h ${it.h || 0}`
            : it.below
              ? I18N.t('v.st.below')
              : I18N.t('v.st.above')
          : '—',
      ],
      [I18N.t('v.st.memory'), `b ${st.mem.b}  c ${st.mem.c}  w ${st.mem.w}  h ${hHeld()}`],
      [I18N.t('v.st.shift'), I18N.t(st.shift || st.shiftHeld ? 'v.st.upper' : 'v.st.lower')],
      [I18N.t('v.st.slide'), I18N.t('v.st.slide_v', { u: f1(st.slide), mm: f1(st.slide * U) })],
      [I18N.t('v.st.sheet'), I18N.t('v.st.sheet_v', { s: +(sheetShift() / C.HB.HU).toFixed(1), mm: +sheetShift().toFixed(2) })],
      [I18N.t('v.st.shuttle'), I18N.t('v.st.shuttle_v', { p: f1(st.pos + 1), r: f1(st.row + 1) })],
      [I18N.t('v.st.shaft'), `${Math.round(st.phi)}°${phase}`],
      [I18N.t('v.st.carriage'), I18N.t('v.st.carriage_v', { u: f1((C.CAR0 - st.car) / U) })],
      [I18N.t('v.st.typed'), String(st.ncyc)],
    ];
    if (st.msg) rows.push(['', I18N.t(st.msg)]);
    $('state').innerHTML = rows
      .map(([a, b]) => `<dt>${a}</dt><dd${a === '' ? ' class="warn"' : ''}>${b}</dd>`)
      .join('');
    const pct = st.reserve / MOTOR.chars;
    const meter = $('meter');
    meter.firstElementChild.style.width = (100 * pct).toFixed(1) + '%';
    meter.classList.toggle('low', pct < 0.1);
    meter.setAttribute('aria-valuenow', Math.round(100 * pct));
    const left = (1 - pct) * MOTOR.crank;
    $('windlbl').textContent =
      I18N.t('v.wind.left', { r: st.reserve, n: MOTOR.chars }) +
      (st.reserve >= MOTOR.chars
        ? I18N.t('v.wind.full')
        : I18N.t('v.wind.more', { t: left < 1 ? I18N.t('v.wind.lt1') : I18N.t('v.wind.turns', { t: Math.round(left) }) }));
    drawCycle();
  }
  // timing diagram of the cycle cams
  const cv = $('cyc'),
    cx2 = cv.getContext('2d');
  function drawCycle() {
    const W = cv.width,
      H = cv.height,
      L = 128,
      R = W - 12,
      top = 12,
      bot = H - 34;
    const X = (a) => L + ((R - L) * a) / 360;
    const ink = css('--ink'),
      mut = css('--muted'),
      line = css('--line'),
      acc = css('--accent'),
      stl = css('--steel'),
      warn = css('--warn');
    cx2.clearRect(0, 0, W, H);
    cx2.font = '20px "IBM Plex Mono", monospace';
    cx2.textBaseline = 'middle';
    const c = C.CYCLE;
    cx2.fillStyle = line;
    cx2.globalAlpha = 0.5;
    cx2.fillRect(X(c.feed[0]), top, X(c.feed[1]) - X(c.feed[0]), bot - top);
    cx2.globalAlpha = 1;
    const lanes = [
      [I18N.t('v.cy.shuttle'), (a) => camLift('out', a), acc],
      [I18N.t('v.cy.detent'), (a) => camLift('detent', a), stl],
      [I18N.t('v.cy.feelers'), (a) => 1 - camLift('read', a), acc],
      [I18N.t('v.cy.hammer'), (a) => camLift('strike', a), warn],
    ];
    const lh = (bot - top) / lanes.length;
    lanes.forEach(([name, f, col], i) => {
      const y0 = top + lh * (i + 1) - 6,
        amp = lh - 14;
      cx2.strokeStyle = line;
      cx2.lineWidth = 1;
      cx2.beginPath();
      cx2.moveTo(L, y0);
      cx2.lineTo(R, y0);
      cx2.stroke();
      cx2.strokeStyle = col;
      cx2.lineWidth = 3;
      cx2.beginPath();
      for (let a = 0; a <= 360; a += 2) {
        const y = y0 - amp * f(a);
        a ? cx2.lineTo(X(a), y) : cx2.moveTo(X(a), y);
      }
      cx2.stroke();
      cx2.fillStyle = mut;
      cx2.textAlign = 'right';
      cx2.fillText(name, L - 10, y0 - amp / 2);
    });
    cx2.fillStyle = mut;
    cx2.textAlign = 'center';
    for (const a of [0, 90, 180, 270, 360]) cx2.fillText(a + '°', X(a), H - 16);
    cx2.save();
    cx2.translate((X(c.feed[0]) + X(c.feed[1])) / 2, (top + bot) / 2);
    cx2.rotate(-Math.PI / 2);
    cx2.fillText(I18N.t('v.cy.feed'), 0, 0);
    cx2.restore();
    cx2.strokeStyle = ink;
    cx2.lineWidth = 2;
    cx2.beginPath();
    cx2.moveTo(X(st.phi), top - 4);
    cx2.lineTo(X(st.phi), bot + 4);
    cx2.stroke();
  }

  // ---------------------------------------------------------------- views and toggles
  const VIEWS = {
    'v-all': [
      [-620, -820, 640],
      [0, -130, 150],
    ],
    'v-kb': [
      [0, -640, 470],
      [0, -285, 75],
    ],
    'v-unit': [
      [300, 260, 380],
      [10, -40, 170],
    ],
    'v-code': [
      [-300, -560, -260],
      [0, -280, 40],
    ],
    'v-drive': [
      [560, -520, 380],
      [150, -140, 40],
    ],
    'v-sheet': [
      [40, -360, 470],
      [0, 0, 270],
    ],
    'v-eye': [[0, -720, 460], [0, 0, C.ZP + 15], 20],
  };
  // camera moves smoothly between views (idea from the drafting-machine model); the eye view also narrows the lens
  let camTween = 0;
  function setView(id, instant) {
    const [e, t, fov] = VIEWS[id];
    for (const k of Object.keys(VIEWS)) $(k).setAttribute('aria-pressed', k === id ? 'true' : 'false');
    const p0 = camera.position.clone(),
      t0 = controls.target.clone(),
      f0 = camera.fov,
      f1 = fov || 32;
    const p1 = new THREE.Vector3(...e),
      t1 = new THREE.Vector3(...t);
    if (instant || matchMedia('(prefers-reduced-motion: reduce)').matches) {
      camera.position.copy(p1);
      controls.target.copy(t1);
      camera.fov = f1;
      camera.updateProjectionMatrix();
      controls.update();
      dirty = true;
      return;
    }
    const my = ++camTween,
      T0 = performance.now(),
      dur = 650;
    (function step(now) {
      if (my !== camTween) return;
      const k = ease(Math.min(1, (now - T0) / dur));
      camera.position.lerpVectors(p0, p1, k);
      controls.target.lerpVectors(t0, t1, k);
      camera.fov = f0 + (f1 - f0) * k;
      camera.updateProjectionMatrix();
      controls.update();
      dirty = true;
      if (k < 1) requestAnimationFrame(step);
    })(T0);
  }
  for (const id of Object.keys(VIEWS)) $(id).addEventListener('click', () => setView(id));
  function toggle(id, test) {
    $(id).addEventListener('change', (e) => {
      for (const m of meshes) if (test(m.userData)) m.visible = !e.target.checked && m.userData.n !== 'paper';
      if (id === 't-car') sheetGroup.visible = !e.target.checked;
      if (id === 't-keys') setHover(null);
    });
  }
  toggle('t-car', (p) => p.g === 'carriage' || p.g === 'paper' || p.g === 'esc');
  toggle('t-keys', (p) => p.g === 'keys');
  // rev. 0.18c: the cables' housings: hidden by default, shown on demand
  if ($('t-sheath'))
    $('t-sheath').addEventListener('change', (e) => {
      for (const m of meshes) if (m.userData.n.startsWith('sheath ')) m.visible = e.target.checked;
      dirty = true;
    });
  // ghost frame: the frame, beams and posts become translucent glass
  const ghostMat = new THREE.MeshStandardMaterial({
    color: 0x9fb0c4,
    transparent: true,
    opacity: 0.13,
    depthWrite: false,
    roughness: 0.2,
    side: THREE.DoubleSide,
  });
  $('t-ghost').addEventListener('change', (e) => {
    for (const m of meshes)
      if (m.userData.g === 'frame') {
        if (!m.userData.mat0) m.userData.mat0 = m.material;
        m.material = e.target.checked ? ghostMat : m.userData.mat0;
        m.castShadow = !e.target.checked;
      }
    dirty = true;
  });
  // rev. 0.14: the owner's device is a relief insert; the page paints it with the decal's picture, projected from above
  // (the colours it is to be painted in). rev. 0.12a: a decal on a flat plaque.
  if (C.DEVICE_TEX)
    for (const m of meshes)
      if (m.userData.n === 'case device relief') {
        const g = m.geometry;
        g.computeBoundingBox();
        const bb = g.boundingBox, P = g.attributes.position, uv = new Float32Array(P.count * 2);
        for (let i = 0; i < P.count; i++) {
          uv[2 * i] = (P.getX(i) - bb.min.x) / (bb.max.x - bb.min.x);
          uv[2 * i + 1] = (P.getY(i) - bb.min.y) / (bb.max.y - bb.min.y);
        }
        g.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
        const tex = new THREE.TextureLoader().load(C.DEVICE_TEX, () => (dirty = true));
        if ('colorSpace' in tex) tex.colorSpace = THREE.SRGBColorSpace;
        else tex.encoding = THREE.sRGBEncoding;
        tex.anisotropy = 8;
        m.material = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.45, metalness: 0.1 });
        m.userData.mat0 = m.material;
      }
  // rev. 0.12: the case shown, as glass, or hidden
  const caseGlass = new THREE.MeshStandardMaterial({
    color: 0x6f86c8,
    transparent: true,
    opacity: 0.16,
    depthWrite: false,
    roughness: 0.15,
    side: THREE.DoubleSide,
  });
  function setCase(v) {
    for (const m of meshes)
      if (m.userData.g === 'case') {
        if (!m.userData.mat0) m.userData.mat0 = m.material;
        m.visible = v !== 'hide';
        m.material = v === 'glass' ? caseGlass : m.userData.mat0;
        m.castShadow = v === 'show';
      }
    dirty = true;
  }
  if ($('t-case')) $('t-case').addEventListener('change', (e) => setCase(e.target.value));
  $('t-expl').addEventListener('change', (e) => {
    const e0 = st.explode,
      e1 = e.target.checked ? 1 : 0;
    tween(
      700,
      (t) => {
        st.explode = e0 + (e1 - e0) * ease(t);
      },
      false,
    );
  });
  $('t-spin').addEventListener('change', (e) => {
    controls.autoRotate = e.target.checked;
  });
  controls.addEventListener('start', () => {
    camTween++; // a drag takes over from a running view transition
    if (controls.autoRotate) {
      controls.autoRotate = false;
      $('t-spin').checked = false;
    }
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
  resize();
  setView('v-all', true);
  setTheme();
  drawSheet();
  applyState();
  renderState();
  controls.addEventListener('change', () => {
    dirty = true;
  });
  (function loop(now) {
    controls.update();
    if (dirty || controls.autoRotate) {
      renderer.render(scene, camera);
      dirty = false;
    }
    if (!stateT || now - stateT > 90) {
      renderState();
      stateT = now || 1;
    }
    requestAnimationFrame(loop);
  })();

  // hooks for automated checks
  window.__tpm = {
    st,
    act,
    keys: D.keys,
    caps,
    camera,
    controls,
    pickAt: (x, y) => pick({ clientX: x, clientY: y }),
    compose: (items) => compose(items),
    tr: () => trRes,
    lines: () => lines,
    idle: () => !busy && !queue.length,
    typed: () => typed,
    setView,
    scene,
    apply: applyState,
  };
  // rev. 0.16b: the language changed: what the page drew in words is drawn again
  window.addEventListener('tpm2:lang', () => {
    speedLabel();
    margNote();
    fontNote.textContent = fontInfo(curFont);
    drawKbd();
    trUpdate();
    if (SND) $('snd').textContent = I18N.t(SND.on ? 'v.sound.on' : 'v.sound.off');
    renderState();
    dirty = true;
  });
  window.__READY = true;
})();
