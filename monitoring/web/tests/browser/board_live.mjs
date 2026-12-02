// Gazebo, 2 drones from the page: the topic checklist of the swarm_up pane is on the start screen while the swarm starts.
import { browser, check, summary, sleep } from './lib.mjs';
const b = await browser();
const p = await b.open('http://localhost:8000/', { width: 1600, height: 900, wait: 3500 });
const q = (js) => p.eval(js);
await p.click('#drone_1'); await p.click('#drone_2');; await p.click('#window_off'); await p.click('#launchStart');
const frames = []; let shot = false;
for (let i = 0; i < 300; i++) {
  const s = await fetch('http://localhost:8000/api/launch').then((r) => r.json());
  if (s.board) {
    const line = s.board.groups.map((g) => `${g.title} ${g.count}/${g.of}`).join(' | ');
    if (frames[frames.length - 1] !== line) { frames.push(line); console.log(`[${i}s]`, line, '| missing:', s.board.missing.length); }
    if (!shot && s.board.groups.some((g) => g.title === 'DRONES' && g.count === g.of) && s.phase === 'starting') { shot = true; await sleep(1500); await p.shot('board_starting.png'); }
  }
  if (s.phase === 'running' || s.phase === 'failed') break;
  await sleep(1000);
}
const s = await fetch('http://localhost:8000/api/launch').then((r) => r.json());
check('the checklist was sent while starting', frames.length >= 3, frames);
check('it names the groups of the swarm_up pane', ['CAMERA', 'DRONES', 'EKF', 'ODOM'].every((t) => s.board && s.board.groups.some((g) => g.title === t)), s.board && s.board.groups.map((g) => g.title));
check('the camera group lists the ArUco ids in view', s.board.groups[0].ids !== null && Object.keys(s.board.groups[0].ids).length === 2, s.board.groups[0].ids);
check('the swarm is up and the checklist is all true', s.phase === 'running' && s.board.missing.length === 0, s.phase);
await sleep(4000);
await q(`DW.app.show('launch'); 1`); await sleep(1500);
check('the start screen shows the rows', await q(`document.querySelectorAll('#launchBoard .brow').length === 4`), await q(`document.querySelectorAll('#launchBoard .brow').length`));
await p.shot('board_running.png');
const stopped = (await fetch('http://localhost:8000/api/launch').then((r) => r.json())).board;
check('no stale frames after the swarm is up are mistaken for live ones (age grows)', stopped && stopped.age > 3, stopped && stopped.age);
check('no errors', !p.errors.length, p.errors.slice(0, 3));
await p.close(); b.stop(); summary();
