// The keyboard shortcuts on demo data: node tests/browser/keys.mjs
import { browser, check, summary, sleep } from './lib.mjs';
const V = `file://${process.cwd()}/web/index.html`;
const b = await browser();
const p = await b.open(`${V}?demo=1&theme=dark`, { width: 1600, height: 900, wait: 2500 });
const q = (js) => p.eval(js);
await q(`Object.defineProperty(DW.app.checklist, 'complete', { get: () => true }); window.__sent = []; const r = DW.app.ros, pub = r.publish.bind(r); r.publish = (t, m) => { __sent.push(m.data); return pub(t, m); }; DW.app.show('flight'); 1`); await sleep(600);
const state = (s) => q(`DW.app.model.setSwarm('${s}', performance.now()/1000); for (const d of DW.app.model.drones.values()) d.flight = '${s === 'PREFLIGHT' ? 'READY_DISARMED' : s === 'ARMED' ? 'READY_ARMED' : s}'; 1`).then(() => sleep(350));
const press = async (key) => { const named = key.length > 1; for (const type of ['keyDown', 'keyUp']) await p.send('Input.dispatchKeyEvent', { type, key, ...(named ? { code: key, windowsVirtualKeyCode: 27 } : { text: type === 'keyDown' ? key : undefined }) }); await sleep(250); };
const sent = () => q(`__sent.filter((x) => x !== 'STATUS').join(' | ')`);
const reset = async () => { await q('__sent.length = 0'); await q('document.activeElement && document.activeElement.blur(); 1'); };
for (const [key, word, from, line] of [['a', 'ARM', 'PREFLIGHT', 'ARM'], ['t', 'TAKEOFF', 'ARMED', 'TAKEOFF'], ['c', 'FORMATION', 'HOVER', 'FORMATION 4 circle'], ['n', 'FORMATION', 'HOVER', 'FORMATION 4 line'], ['w', 'WAVE', 'HOVER', 'WAVE'], ['l', 'LAND', 'HOVER', 'LAND']]) {
  await state(from); await reset(); await sleep(500);
  await press(key);
  check(`${key}: popup of ${word} opens, nothing sent`, (await q('cmdDialog.open')) && (await sent()) === '', await sent());
  await press(key);
  check(`${key} again: ${line} sent, popup closed`, (await sent()) === line && !(await q('cmdDialog.open')), await sent());
}
await state('HOVER'); await reset(); await press('c'); await press('n');
check('n after c switches the popup to line, nothing sent', (await q('cmdDialog.open')) && (await sent()) === '', await sent());
await press('n'); check('n again sends the line', (await sent()) === 'FORMATION 4 line', await sent());
await state('WAVE'); await reset(); await press('s');
check('s sends STOP at once', (await sent()) === 'STOP', await sent());
await reset(); await press('Escape'); await press('g');
check('g opens Go to; Escape closes it', (await q('cmdDialog.open')) === true && (await sent()) === '');
await press('Escape');
check('Escape closed the popup', (await q('cmdDialog.open')) === false);
// Abort: K asks, K again confirms; digits pick one drone
await reset(); await press('2');
check('2 selects drone 2 for Abort', /Abort D2/.test(await q(`document.querySelector('#flight .js-abort').textContent`)), await q(`document.querySelector('#flight .js-abort').textContent`));
await press('k');
check('k asks first, sends nothing', (await q('dialog.open')) === true && (await sent()) === '', await sent());
await press('k'); await sleep(300);
check('k again sends KILL 2', /KILL 2/.test(await sent()), await sent());
await reset(); await press('k'); await press('Escape'); await sleep(200);
check('Escape answers the Abort question with no', (await q('dialog.open')) === false && (await sent()) === '', await sent());
// typing in a field must not trigger anything
await state('HOVER'); await reset(); await press('g');
await q(`document.querySelector('#cmdFields input') && document.querySelector('#cmdFields input').focus(); 1`);
await press('l');
check('a letter typed into a field sends nothing', (await sent()) === '', await sent());
check('no page errors', b && p.errors.length === 0, p.errors);
await p.close(); b.stop(); summary();
