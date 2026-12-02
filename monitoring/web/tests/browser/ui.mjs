// The page on demo data: node tests/browser/ui.mjs
import { browser, check, summary, sleep } from './lib.mjs';
const V = `file://${process.cwd()}/web/index.html`;
const b = await browser();
// ---- the report: rounds, not flights
const r = await b.open(`${V}?demo=report&theme=dark`, { width: 1600, height: 900, wait: 5000 });
const rq = (js) => r.eval(js);
const top = JSON.parse(await rq(`JSON.stringify({ title: rTitle.textContent, picks: [...document.querySelectorAll('#rRoundSeg button')].map((x) => x.textContent), flight: rFlight.hidden, text: document.getElementById('report').textContent.match(/Flight \\d/g) })`));
console.log(top);
check('the picker lists rounds', top.picks[0] === 'All rounds' && top.picks.length >= 3 && /^1 · /.test(top.picks[1]), top.picks);
check('the word "Flight 1" is nowhere', top.text === null, top.text);
check('one recorded flight: no flight picker', top.flight === true);
await r.click('#rRoundSeg button[data-v="2"]'); await sleep(500);
check('a round alone: its name is the title', /^Round 2: /.test(await rq('rTitle.textContent')), await rq('rTitle.textContent'));
await r.close();
// ---- the flight screen: perspective view large, double click sends
const p = await b.open(`${V}?demo=1&theme=dark`, { width: 1600, height: 900, wait: 2500 });
const q = (js) => p.eval(js);
await q(`Object.defineProperty(DW.app.checklist, 'complete', { get: () => true }); window.__sent = []; const r = DW.app.ros, pub = r.publish.bind(r); r.publish = (t, m) => { __sent.push(m.data); return pub(t, m); }; DW.app.show('flight'); 1`); await sleep(600);
check('the perspective view is the large one', await q(`document.querySelector('#slot0 .view').dataset.view === 'scene'`), await q(`document.querySelector('#slot0 .view').dataset.view`));
const at = (sel) => q(`(() => { const e = document.querySelector(${JSON.stringify(sel)}); const r = e.getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2 }; })()`);
const mouse = async (pt, n) => { for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) await p.send('Input.dispatchMouseEvent', { type, ...pt, button: 'left', clickCount: n }); await sleep(90); };
const dbl = async (sel) => { const pt = await at(sel); await mouse(pt, 1); await mouse(pt, 2); await sleep(400); };
const state = (s) => q(`DW.app.model.setSwarm('${s}', performance.now()/1000); for (const d of DW.app.model.drones.values()) d.flight = '${s === 'PREFLIGHT' ? 'READY_DISARMED' : s === 'ARMED' ? 'READY_ARMED' : s}'; 1`).then(() => sleep(350));
const sent = () => q(`__sent.filter((x) => x !== 'STATUS').join(' | ')`);
for (const [word, from, line] of [['ARM', 'PREFLIGHT', 'ARM'], ['TAKEOFF', 'ARMED', 'TAKEOFF'], ['FORMATION', 'HOVER', 'FORMATION 4 circle'], ['WAVE', 'HOVER', 'WAVE'], ['LAND', 'HOVER', 'LAND']]) {
  await state(from); await q('__sent.length = 0'); await sleep(600);
  await dbl(`[data-cmd="${word}"]`);
  check(`double click ${word} sends ${line}`, (await sent()) === line && !(await q('cmdDialog.open')), await sent());
}
// ---- rounds are for the report: the flight screen's header names the phase
await q(`DW.app.show('flight'); 1`);
for (const [state, expect] of [['PREFLIGHT', 'Before take-off'], ['HOVER', 'Hover'], ['FORMATION_MAKING_CIRCLE', 'Formation: Circle'], ['WAVE', 'Wave'], ['LANDING', 'Landing']]) {
  await q(`DW.app.model.setSwarm('${state}', performance.now()/1000); for (const d of DW.app.model.drones.values()) d.flight = '${state === 'PREFLIGHT' ? 'READY_DISARMED' : state}'; 1`); await sleep(500);
  const text = await q(`phaseRound.textContent`);
  check(`${state}: the header says "${expect}", never a round`, text === expect && !/Round/.test(await q(`document.getElementById('flight').textContent.slice(0, 600)`)), text);
}
// ---- the abort test of the checklist does not leave the page on the flight screen
await q(`DW.app.show('preflight'); 1`); await state('PREFLIGHT');
await q(`Object.defineProperty(DW.app.checklist, 'testing', { get: () => window.__testing === true, configurable: true }); window.__testing = true; 1`);
await state('ARMED'); await sleep(700);
check('during the test the page stays on pre-flight', await q(`document.documentElement.dataset.screen === 'preflight'`));
await q(`window.__testing = false; 1`); await sleep(700);
check('also while the drones are still armed right after it', await q(`document.documentElement.dataset.screen === 'preflight'`));
await state('PREFLIGHT'); await sleep(700);
check('and after it', await q(`document.documentElement.dataset.screen === 'preflight'`));
// armed from elsewhere with no test: the flight screen opens by itself, and goes back when the swarm is disarmed again
await q(`window.__quiet = 1; 1`);
check('no errors', !p.errors.length && !r.errors.length, [...p.errors, ...r.errors].slice(0, 3));
await p.close(); b.stop(); summary();
