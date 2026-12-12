// ТПМ-2, rev. 0.16b: the language of the pages (the model, the order of assembly): Russian or English. After the
// interface of Quettamin (Ranatar/quettamin, app/i18n.js).
// The catalog (tools/web/messages.json, written into tpm2-i18n.js by build_page.py as window.TPM2_MESSAGES) maps a key
// to {ru, en}; a plural entry has {ru: {one, few, many}, en: {one, other}}; placeholders are {name}. The section '@data'
// maps a Russian text of the data (titles of the nodes, materials, how a flexible part goes in) to its English.
// The notes of the parts (the design's own words, in the model's data) are not translated.
// The language comes from the address (#lang=en), else from the last choice, else from the browser. A change
// translates the static markup again (data-i18n, data-i18n-html, data-i18n-attr="attr:key;...") and sends the event
// 'tpm2:lang' (window): the parts of a page that draw themselves listen to it. Numbers quoted in the static text come
// from I18N.params (set by the page) as {name}.
(function () {
  'use strict';
  const MESSAGES = window.TPM2_MESSAGES || {};
  const DATA = MESSAGES['@data'] || {};
  const LANGS = ['ru', 'en'];
  const KEY = 'tpm2-lang';
  let params = {};

  function stored() {
    try {
      return localStorage.getItem(KEY);
    } catch (_e) {
      return null;
    }
  }
  function store(v) {
    try {
      localStorage.setItem(KEY, v);
    } catch (_e) {
      /* storage unavailable */
    }
  }
  function fromHash() {
    let raw = location.hash.slice(1);
    try {
      raw = decodeURIComponent(raw);
    } catch (_e) {
      /* as is */
    }
    const m = /(?:^|&)lang=(ru|en)(?:&|$)/.exec(raw);
    return m ? m[1] : null;
  }
  function initial() {
    const h = fromHash();
    if (h) {
      store(h);
      return h;
    }
    const s = stored();
    if (LANGS.includes(s)) return s;
    const nav = (navigator.languages && navigator.languages[0]) || navigator.language || 'ru';
    return /^(ru|uk|be|kk)\b/i.test(nav) ? 'ru' : 'en';
  }
  let lang = initial();
  document.documentElement.lang = lang;

  const fmtNum = (v) => (typeof v === 'number' && lang === 'ru' ? String(v).replace('.', ',') : String(v));
  function fill(text, p) {
    const all = Object.assign({}, params, p || {});
    return text.replace(/\{(\w+)\}/g, (m, k) => (all[k] != null ? fmtNum(all[k]) : m));
  }
  function entry(key) {
    const e = MESSAGES[key];
    if (!e) {
      console.warn('i18n: no message', key);
      return null;
    }
    return e;
  }
  // t('view.all'), t('step.of', {k: 3, n: 680})
  function t(key, p) {
    const e = entry(key);
    if (!e) return key;
    const text = e[lang] != null ? e[lang] : e.ru;
    return fill(typeof text === 'string' ? text : text.other || text.many || '', p);
  }
  function category(n) {
    if (lang === 'ru') {
      const a = Math.abs(n) % 100,
        b = a % 10;
      if (a > 10 && a < 20) return 'many';
      if (b === 1) return 'one';
      if (b >= 2 && b <= 4) return 'few';
      return 'many';
    }
    return Math.abs(n) === 1 ? 'one' : 'other';
  }
  // tn('n.parts', 3) -> "3 детали" / "3 parts"; the number is {n}
  function tn(key, n, p) {
    const e = entry(key);
    if (!e) return `${n} ${key}`;
    const forms = e[lang] || e.ru;
    const text = typeof forms === 'string' ? forms : forms[category(n)] || forms.other || forms.many;
    return fill(text, Object.assign({ n }, p));
  }
  // a text of the data, written in Russian: its English from '@data', if there is one
  function d(ru) {
    if (lang === 'ru' || ru == null) return ru;
    return DATA[ru] != null ? DATA[ru] : ru;
  }
  function translate(root) {
    for (const el of root.querySelectorAll('[data-i18n]')) el.textContent = t(el.dataset.i18n);
    for (const el of root.querySelectorAll('[data-i18n-html]')) el.innerHTML = t(el.dataset.i18nHtml);
    for (const el of root.querySelectorAll('[data-i18n-attr]')) {
      for (const pair of el.dataset.i18nAttr.split(';')) {
        const [attr, key] = pair.split(':');
        if (attr && key) el.setAttribute(attr.trim(), t(key.trim()));
      }
    }
    for (const b of root.querySelectorAll('.lang-toggle')) {
      // rev. 0.16g: an EN/RU switch in the panel's corner -- the active language lit, a click goes to the other
      b.dataset.lang = lang;
      b.title = lang === 'ru' ? 'English version of the page' : 'Русская версия страницы';
      b.setAttribute('aria-label', lang === 'ru' ? 'Язык страницы: русский; переключить на английский' : 'Page language: English; switch to Russian');
    }
    for (const a of root.querySelectorAll('a[data-keep-lang]')) {
      const u = a.getAttribute('href').split('#')[0];
      a.setAttribute('href', lang === 'en' ? u + '#lang=en' : u);
    }
  }
  function setLang(v) {
    if (!LANGS.includes(v) || v === lang) return;
    lang = v;
    store(v);
    document.documentElement.lang = v;
    let raw = location.hash.slice(1);
    try {
      raw = decodeURIComponent(raw);
    } catch (_e) {
      /* as is */
    }
    const ps = new URLSearchParams(raw.includes('=') ? raw : '');
    if (ps.has('lang')) {
      ps.set('lang', v);
      try {
        history.replaceState(null, '', '#' + ps.toString());
      } catch (_e) {
        /* file:// in some browsers */
      }
    }
    translate(document);
    window.dispatchEvent(new CustomEvent('tpm2:lang', { detail: v }));
  }
  function setParams(p) {
    params = Object.assign({}, p || {});
  }
  // the page is shown once its static text is in the chosen language (the page hides it until then)
  function ready() {
    translate(document);
    for (const b of document.querySelectorAll('.lang-toggle'))
      // rev. 0.16g: a click on EN or RU picks that language, elsewhere on the switch (or from the keyboard) -- the other
      b.addEventListener('click', (e) => {
        const s = e.target.closest && e.target.closest('span[lang]');
        setLang(s ? s.getAttribute('lang') : lang === 'ru' ? 'en' : 'ru');
      });
    document.documentElement.classList.remove('i18n-wait');
  }
  window.addEventListener('storage', (e) => {
    if (e.key === KEY && LANGS.includes(e.newValue) && e.newValue !== lang) setLang(e.newValue);
  });
  window.I18N = {
    get lang() {
      return lang;
    },
    t,
    tn,
    d,
    translate,
    setLang,
    setParams,
    ready,
    LANGS,
  };
})();
