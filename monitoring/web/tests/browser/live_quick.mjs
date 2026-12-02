// Gazebo, 2 drones, started from the page: the abort test returns to pre-flight; double click arms, takes off and lands.
import { browser, check, summary, sleep } from './lib.mjs';
const b = await browser();
const p = await b.open('http://localhost:8000/', { width: 1600, height: 900, wait: 3500 });
const q = (js) => p.eval(js);
const until = async (js, s) => { for (let i = 0; i < s * 2; i++) { try { if (await q(js)) return true; } catch (e) { /* loading */ } await sleep(500); } return false; };
const at = (sel) => q(`(() => { const e = document.querySelector(${JSON.stringify(sel)}); const r = e.getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2 }; })()`);
const mouse = async (pt, n) => { for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) await p.send('Input.dispatchMouseEvent', { type, ...pt, button: 'left', clickCount: n }); await sleep(90); };
const dbl = async (sel) => { const pt = await at(sel); await mouse(pt, 1); await mouse(pt, 2); await sleep(300); };
const screens = []; let on = true;
(async () => { while (on) { try { const s = await q(`document.documentElement.dataset.screen + ':' + DW.app.model.swarm.state`); if (screens[screens.length - 1] !== s) screens.push(s); } catch (e) { /* loading */ } await sleep(150); } })();
await p.click('#drone_1'); await p.click('#drone_2');; await p.click('#window_off'); await p.click('#launchStart');
check('ready', await until(`document.documentElement.dataset.screen === 'preflight' && DW.app.model.swarm.state === 'PREFLIGHT'`, 240));
await sleep(5000);
await p.click('#runChecks');
for (let i = 0; i < 240; i++) {
  if (await q(`!startSwarm.hidden`)) break;
  if (await q(`!ask.hidden && !askConfirm.hidden`)) { await sleep(600); await p.click('#askConfirm'); }
  await sleep(500);
}
check('checklist passes', await q(`!startSwarm.hidden`));
await sleep(6000);
check('after the abort test the page is still on pre-flight, the swarm in PREFLIGHT', await q(`document.documentElement.dataset.screen === 'preflight' && DW.app.model.swarm.state === 'PREFLIGHT'`), screens);
console.log(screens);
check('the abort test never opened the flight screen', !screens.some((s) => s.startsWith('flight:')), screens);
await p.click('#startSwarm'); await sleep(800);
check('Arm is on', await until(`!document.querySelector('[data-cmd="ARM"]').disabled`, 20));
await dbl('[data-cmd="ARM"]'); check('double click Arm arms', await until(`DW.app.model.swarm.state === 'ARMED'`, 30), await q('DW.app.model.swarm.state'));
await sleep(2000);
await dbl('[data-cmd="TAKEOFF"]'); check('double click Takeoff takes off', await until(`DW.app.model.swarm.state === 'TAKING_OFF' || DW.app.model.swarm.state === 'HOVER'`, 30), await q('DW.app.model.swarm.state'));
check('hover', await until(`DW.app.model.swarm.state === 'HOVER'`, 120));
check('the perspective view is the large one', await q(`document.querySelector('#slot0 .view').dataset.view === 'scene'`));
await sleep(2500);
await dbl('[data-cmd="LAND"]'); check('double click Land lands', await until(`DW.app.model.swarm.state === 'PREFLIGHT' || DW.app.model.swarm.state === 'LANDED'`, 90), await q('DW.app.model.swarm.state'));
await sleep(3000); await p.click('#seeReport'); await sleep(2500);
const rep = await q(`JSON.stringify([...document.querySelectorAll('#rRoundSeg button')].map((x) => x.textContent))`);
check('the report offers the rounds', JSON.parse(rep).join('/') === 'All rounds/1 · Arm, take-off, hover/2 · Landing', rep);
on = false;
check('no errors', !p.errors.length, p.errors.slice(0, 3));
await p.close(); b.stop(); summary();
