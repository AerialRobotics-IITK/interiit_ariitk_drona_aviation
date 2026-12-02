// A whole flight from the page against Gazebo (./run.sh running, ROS domain as you like): the rounds in the report must be
// the ones the commands made; the flight screen shows phases only.
import { browser, check, summary, sleep } from './lib.mjs';
const b = await browser();
const p = await b.open('http://localhost:8000/', { width: 1600, height: 900, wait: 3500 });
const q = (js) => p.eval(js);
const t0 = Date.now(); const clock = () => `[${Math.round((Date.now() - t0) / 1000)}s]`;
const until = async (js, s) => { for (let i = 0; i < s * 2; i++) { try { if (await q(js)) return true; } catch (e) { /* loading */ } await sleep(500); } return false; };
const swarm = () => q('DW.app.model.swarm.state');
const header = () => q(`phaseRound.textContent + ' | ' + (phaseSep.hidden ? '' : phaseTitle.textContent)`);
const seen = []; let sampling = true;
(async () => { while (sampling) { try { const h = await header(); if (seen[seen.length - 1] !== h) seen.push(h); } catch (e) { /* reloading */ } await sleep(250); } })();
const given = [];
async function command(word, fill, ready, name) {
  if (!(await until(`!document.querySelector('[data-cmd="${word}"]').disabled`, 40))) return check(`${name}: offered`, false, await q(`document.querySelector('[data-cmd="${word}"]').title`));
  await sleep(1500);
  await p.click(`[data-cmd="${word}"]`);
  if (fill) await q(fill);
  await p.click('#cmdSend');
  given.push(await q(`DW.app.model.swarm.command ? DW.app.model.swarm.command.text : '?'`));
  const ok = await until(ready, 120);
  check(`${name}`, ok, await swarm());
  console.log(clock(), name, await swarm());
  return ok;
}
// the choice is saved between runs: press only the buttons that are not already as wanted (drones 1, 2, 3 of Gazebo)
await p.click('#case_gazebo_camera');
for (const k of [1, 2, 3, 4]) {
  const on = await q(`document.querySelector('#drone_${k}').getAttribute('aria-pressed') === 'true'`);
  if (on !== (k <= 3)) await p.click(`#drone_${k}`);
}
await p.click('#window_off'); await p.click('#launchStart');
check('ready', await until(`document.documentElement.dataset.screen === 'preflight' && DW.app.model.swarm.state === 'PREFLIGHT'`, 240));
await sleep(5000);
await p.click('#runChecks');
for (let i = 0; i < 240; i++) {
  if (await q(`!startSwarm.hidden`)) break;
  if (await q(`!ask.hidden && !askConfirm.hidden`)) { await sleep(600); await p.click('#askConfirm'); }
  await sleep(500);
}
check('checklist passes', await q(`!startSwarm.hidden`));
await p.click('#startSwarm'); await sleep(800);
console.log(clock(), 'header before ARM:', await header());
const hover = `DW.app.model.swarm.state === 'HOVER'`;
await command('ARM', null, `DW.app.model.swarm.state === 'ARMED'`, 'Arm');
console.log(clock(), 'header armed:', await header());
await command('TAKEOFF', null, hover, 'Takeoff');
console.log(clock(), 'header in hover:', await header());
await sleep(3000);
await command('FORMATION', null, `/^FORMATION/.test(DW.app.model.swarm.state)`, 'Formation circle');
await until(hover, 90); await sleep(2500);
await command('WAVE', null, `DW.app.model.swarm.state === 'WAVE'`, 'Wave');
await sleep(9000);
await p.click('[data-cmd="STOP"]'); await until(hover, 90); await sleep(2500);
await p.click('[data-cmd="FORMATION"]'); await p.click('#cmdDialog [data-key="shape"][data-value="line"]');
await q(`for (const [k, v] of [['gap', '0.6'], ['angle', '0']]) { const e = document.querySelector('#cmdField_' + k); e.value = v; e.dispatchEvent(new Event('input', { bubbles: true })); }`);
await p.click('#cmdSend'); console.log(clock(), 'formation line given');
await until(`DW.app.model.swarm.state === 'FORMATION_MAKING_LINEAR'`, 30); await until(hover, 90); await sleep(2500);
await command('LAND', null, `DW.app.model.swarm.state === 'PREFLIGHT' || DW.app.model.swarm.state === 'LANDED'`, 'Land');
await sleep(4000); sampling = false;
console.log('header over time:', seen);
const rounds = await q(`JSON.stringify(DW.metrics.flightRounds(DW.app.recorder.latest).map((r) => [r.number, r.name, +r.from.toFixed(1), +r.to.toFixed(1), r.hover === null ? null : +r.hover.toFixed(1)]))`);
console.log('rounds:', rounds);
console.log('commands recorded:', await q(`JSON.stringify(DW.app.recorder.latest.commands.map((c) => c.t.toFixed(1) + ' ' + c.text))`));
console.log('phases recorded:', await q(`JSON.stringify(DW.app.recorder.latest.phases.map((x) => x.t.toFixed(1) + ' ' + x.state))`));
const r = JSON.parse(rounds);
check('round 1 starts at ARM and is arm, take-off, hover', r[0][1] === 'Arm, take-off, hover' && r[0][2] === 0);
check('the last round is the landing', r[r.length - 1][1] === 'Landing');
check('the rounds in between are the formations and the wave that were given', r.slice(1, -1).map((x) => x[1]).join('/') === 'Circle formation/Wave/Line formation', r.map((x) => x[1]).join('/'));
check('the header names phases, never rounds', !seen.some((h) => /Round/.test(h)), seen);
await p.click('#seeReport'); await sleep(3000);
const rep = await q(`JSON.stringify({ scopes: [...document.querySelectorAll('#rScopeSeg button')].map((x) => x.textContent), blocks: [...document.querySelectorAll('#eBlocks h3')].map((x) => x.textContent), when: [...document.querySelectorAll('#eBlocks .sub2')].map((x) => x.textContent) })`);
console.log(rep);
check('the report lists the same rounds', JSON.parse(rep).blocks.join('/') === r.map((x) => `Round ${x[0]}: ${x[1]}`).join('/'), JSON.parse(rep).blocks);
await p.shot('rounds_report.png', true);
check('no page errors', !p.errors.length, p.errors.slice(0, 3));
await p.close(); b.stop(); summary();
