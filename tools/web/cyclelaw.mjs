// rev. 0.16f: the cycle's law as the model's page has it (from the page's data file): for each cell -- the cycle's
// time, the time of the blow and the start and length of the carriage's feed, at the three points of the wind.
// The page must take the blow's state at the blow: the gap between the blow and the feed is the frame a page may
// take before the printing went wrong (before the fix of 0.16f).
// Usage: node tools/web/cyclelaw.mjs [gen/web/tpm2-model-data.js] [CELL ...]   (cells as 'pos,row', 'idle'; default:
// all, summarised)
import fs from 'fs';
const args = process.argv.slice(2);
const file = args[0] && args[0].endsWith('.js') ? args.shift() : 'gen/web/tpm2-model-data.js';
const w = {};
new Function('window', fs.readFileSync(file, 'utf8'))(w);
const find = (o, k, d = 0) => {
  if (!o || typeof o !== 'object' || d > 5) return null;
  if (k in o) return o;
  for (const v of Object.values(o)) { const r = find(v, k, d + 1); if (r) return r; }
  return null;
};
const S = find(w.TPM2_DATA, 'cyc'), CY = find(w.TPM2_DATA, 'u_in');
const timeAt = (tab, a) => {
  for (let j = 1; j < tab.length; j++)
    if (tab[j][0] >= a) { const [a0, t0] = tab[j - 1], [a1, t1] = tab[j]; return t0 + ((t1 - t0) * (a - a0)) / (a1 - a0); }
  return null;
};
const cells = args.length ? args : Object.keys(S.cyc);
let minGap = Infinity, worst = null;
for (const cell of cells) {
  const c = S.cyc[cell];
  if (!c) { console.log(cell, 'no such cell'); continue; }
  for (const wn of S.wind_names) {
    const a = c[wn], ts = timeAt(a.tab, CY.strike), roll = a.ev.find((e) => e[0] === 'roll');
    const gap = roll ? roll[1] - ts : null;
    if (gap !== null && gap < minGap) { minGap = gap; worst = `${cell} ${wn}`; }
    if (args.length)
      console.log(`${cell} ${wn}: T ${a.T.toFixed(0)} ms, blow (${CY.strike} deg) at ${ts.toFixed(1)} ms` +
        (roll ? `, feed from ${roll[1].toFixed(1)} ms for ${roll[2].toFixed(1)} ms, ${gap.toFixed(1)} ms after the blow` : ', no feed'));
  }
}
console.log(`${cells.length} cells; the least time from the blow to the feed: ${minGap.toFixed(1)} ms (${worst})`);
