// Gazebo with drones 1 and 4, started from "another PC" (this laptop's network address and the access code), then flown from the page:
// the abort test leaves the drones normal, the header names no round, the desired path exists during take-off.
import os from 'node:os';
import { readFileSync } from 'node:fs';
import { browser, check, summary, sleep } from './lib.mjs';
const lan = Object.values(os.networkInterfaces()).flat().find((a) => a.family === 'IPv4' && !a.internal && !a.address.startsWith('172.'));
const base = `http://${lan.address}:8000`;
const code = readFileSync(`${os.homedir()}/.cache/drona-console/access_code`, 'utf8').trim();
const call = (body, token) => fetch(`${base}/api/launch`, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Drona-Console': '1', ...(token ? { 'X-Drona-Token': token } : {}) }, body: JSON.stringify(body) }).then(async (r) => [r.status, await r.json()]);
const status = (token) => fetch(`${base}/api/launch`, { headers: token ? { 'X-Drona-Token': token } : {} }).then((r) => r.json());
check('from another address: no control without the code', (await status()).control === false && (await status()).local === false);
check('with the code: control', (await status(code)).control === true);
console.log(await call({ action: 'start', useCase: 'gazebo_camera', drones: [1, 4] }));
const [s1, b1] = await call({ action: 'start', useCase: 'gazebo_camera', drones: [1, 4] });
check('start without a code is refused', s1 === 403 && /access code/.test(b1.error), [s1, b1]);
const [s2, b2] = await call({ action: 'start', useCase: 'gazebo_camera', drones: [1, 4] }, 'wrong');
check('start with a wrong code is refused', s2 === 403 && b2.error === 'wrong access code', [s2, b2]);
const [s3, b3] = await call({ action: 'start', useCase: 'gazebo_camera', drones: [1, 4], gui: false }, code);
check('start with the code, drones 1 and 4, from the other address', s3 === 200 && b3.ok === true, [s3, b3]);

const b = await browser();
const p = await b.open('http://localhost:8000/', { width: 1600, height: 900, wait: 3500 });
const q = (js) => p.eval(js);
const until = async (js, s) => { for (let i = 0; i < s * 2; i++) { try { if (await q(js)) return true; } catch (e) { /* loading */ } await sleep(500); } return false; };
const at = (sel) => q(`(() => { const e = document.querySelector(${JSON.stringify(sel)}); const r = e.getBoundingClientRect(); return { x: r.left + r.width / 2, y: r.top + r.height / 2 }; })()`);
const mouse = async (pt, n) => { for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) await p.send('Input.dispatchMouseEvent', { type, ...pt, button: 'left', clickCount: n }); await sleep(90); };
const dbl = async (sel) => { const pt = await at(sel); await mouse(pt, 1); await mouse(pt, 2); await sleep(300); };
check('the page, opened while it starts, shows the start screen with progress', await q(`document.documentElement.dataset.screen === 'launch'`));
check('running -> pre-flight, with drones 1 and 4 on every screen', await until(`document.documentElement.dataset.screen === 'preflight' && DW.app.model.swarm.state === 'PREFLIGHT'`, 240) &&
  await q(`String(DW.config.drones) === '1,4' && document.querySelectorAll('#linkCards > *').length === 2 && document.querySelectorAll('#cards .card').length === 2`), await q('String(DW.config.drones)'));
await sleep(5000);
await p.click('#runChecks');
for (let i = 0; i < 240; i++) {
  if (await q(`!startSwarm.hidden`)) break;
  if (await q(`!ask.hidden && !askConfirm.hidden`)) { await sleep(600); await p.click('#askConfirm'); }
  await sleep(500);
}
check('checklist passes (incl. the abort test)', await q(`!startSwarm.hidden`));
await sleep(8000);
// after the abort test the drones are as in pre-flight
await q(`DW.app.show('flight'); 1`); await sleep(600);
const after = await q(`JSON.stringify({ faults: [...DW.app.model.drones.values()].map((d) => d.fault), flights: [...DW.app.model.drones.values()].map((d) => d.flight), cards: [...document.querySelectorAll('#cards .state')].map((e) => e.textContent), red: document.querySelectorAll('#cards .card.critical').length, header: phaseRound.textContent, cls: phaseRound.parentElement.className, events: DW.app.model.events.filter((e) => /killed/.test(e.text)).length })`);
console.log(after);
const A = JSON.parse(after);
check('after the abort test: no fault, ready and disarmed', A.faults.every((f) => f === 'NONE') && A.flights.every((f) => f === 'READY_DISARMED') && A.red === 0, A);
check('after the abort test: the header is the grey "Before take-off"', A.header === 'Before take-off' && /idle/.test(A.cls) && !/ab/.test(A.cls), A);
check('after the abort test: nothing killed in the events', A.events === 0);
await p.shot('remote_after_test.png');
await dbl('[data-cmd="ARM"]'); check('double click Arm', await until(`DW.app.model.swarm.state === 'ARMED'`, 30));
await sleep(2000);
// the desired path from the first moment of take-off
await dbl('[data-cmd="TAKEOFF"]');
const samples = [];
for (let i = 0; i < 40; i++) {
  samples.push(await q(`JSON.stringify({ s: DW.app.model.swarm.state, des: [...DW.app.model.drones.values()].map((d) => d.desired.length), tj: document.querySelectorAll('#scene .tj').length, h: phaseRound.textContent, z: [...DW.app.model.drones.values()].map((d) => d.odom && +d.odom.z.toFixed(2)) })`));
  if (JSON.parse(samples[samples.length - 1]).s === 'HOVER') break;
  await sleep(500);
}
console.log(samples.filter((x, i) => i % 3 === 0).join('\n'));
const during = samples.map((x) => JSON.parse(x)).filter((x) => x.s === 'TAKING_OFF');
check('during take-off the set point arrives', during.length > 0 && during.some((x) => x.des.every((n) => n > 5)), during.slice(0, 3));
check('during take-off the green desired line is drawn', during.some((x) => x.tj >= 2), during.map((x) => x.tj).join());
check('the header says Take-off, then Hover; no round', during.every((x) => x.h === 'Take-off') && !samples.some((x) => /Round/.test(x)), [...new Set(samples.map((x) => JSON.parse(x).h))]);
await p.shot('remote_takeoff.png');
check('hover', await until(`DW.app.model.swarm.state === 'HOVER'`, 120));
await sleep(2500);
await dbl('[data-cmd="LAND"]'); check('land', await until(`DW.app.model.swarm.state === 'PREFLIGHT' || DW.app.model.swarm.state === 'LANDED'`, 90));
await sleep(3000);
// stop from the other PC
const [s4, b4] = await call({ action: 'stop' }, code);
check('stop with the code, from the other address', s4 === 200, [s4, b4]);
let idle = false;
for (let i = 0; i < 90 && !idle; i++) { idle = (await status(code)).phase === 'idle'; await sleep(1000); }
check('stopped', idle);
check('no page errors', !p.errors.length, p.errors.slice(0, 3));
await p.close(); b.stop(); summary();
