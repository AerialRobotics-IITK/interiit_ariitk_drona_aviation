const test = require('node:test');
const assert = require('node:assert');
require('../web/js/launch.js');

const L = globalThis.DW.launch;

test('a choice is completed and wrong saved values are dropped', () => {
  assert.deepStrictEqual(L.cleanChoice(null), { useCase: 'gazebo_camera', ids: [1, 2], listed: true, gui: true });
  assert.deepStrictEqual(L.cleanChoice({ useCase: 'rm -rf', ids: [3, 3, 7, '1', 1], listed: true, gui: false }),
    { useCase: 'gazebo_camera', ids: [1, 3], listed: true, gui: false });
  // a choice saved when the simulation took "how many": the first n drones
  assert.deepStrictEqual(L.cleanChoice({ useCase: 'gazebo_camera', count: 3, ids: [1] }).ids, [1, 2, 3]);
  assert.deepStrictEqual(L.cleanChoice({ ids: [4, 1], listed: true }).ids, [1, 4]);
});

test('simulation: any of the drones, and the Gazebo window', () => {
  const p = L.plan(L.cleanChoice({ ids: [4, 1, 3], listed: true, gui: false }));
  assert.strictEqual(p.command, './docker/scripts/swarm_up.sh gazebo_camera 1,3,4 GUI=false');
  assert.deepStrictEqual(p.request, { action: 'start', useCase: 'gazebo_camera', drones: [1, 3, 4], gui: false });
});

test('real drones: the chosen ids, no Gazebo setting, at least one', () => {
  const p = L.plan(L.cleanChoice({ useCase: 'real_camera', ids: [3, 1], listed: true }));
  assert.strictEqual(p.command, './docker/scripts/swarm_up.sh real_camera 1,3');
  assert.strictEqual(L.plan(L.cleanChoice({ useCase: 'real_mocap', ids: [], listed: true })).error, 'Choose at least one drone');
});

test('the page reloads only for another experiment', () => {
  const mine = { useCase: 'gazebo-camera', drones: [1, 2], domain: 21 };
  assert.strictEqual(L.stale(mine, null), false);
  assert.strictEqual(L.stale(mine, { ...mine }), false);
  assert.strictEqual(L.stale(mine, { ...mine, drones: [1] }), true);
  assert.strictEqual(L.stale(mine, { ...mine, useCase: 'real-camera' }), true);
  assert.strictEqual(L.stale(mine, { ...mine, domain: 37 }), true);
});

test('buttons by phase, armed drones and where the browser is', () => {
  const s = (phase, extra) => ({ phase, local: true, found: null, linked: false, ...extra });
  assert.deepStrictEqual(L.buttons(s('idle'), false), { form: true, start: true, connect: false, stop: false, open: false });
  const found = L.buttons(s('idle', { found: {} }), false);
  assert.deepStrictEqual([found.start, found.connect, found.stop], [false, true, true]);
  assert.strictEqual(L.buttons(s('starting'), false).stop, true);
  assert.strictEqual(L.buttons(s('stopping'), false).stop, false);
  assert.strictEqual(L.buttons(s('running', { linked: true }), false).open, true);
  assert.strictEqual(L.buttons(s('running'), true).stop, false, 'never stop while a drone is armed');
  const away = L.buttons(s('idle', { local: false, found: {} }), false);
  assert.deepStrictEqual([away.start, away.connect, away.stop], [false, false, false]);
});

test('profile names of the drone repository', () => {
  assert.strictEqual(L.idOfProfile('real-vision-test'), 'vision_test');
  assert.strictEqual(L.idOfProfile('real-mocap-camera'), 'real_mocap_camera');
});

test('the state in the header', () => {
  const steps = [{ state: 'done' }, { state: 'active' }, { state: 'pending' }, { state: 'pending' }];
  assert.deepStrictEqual(L.chipOf({ phase: 'starting', steps }), ['Starting 2 of 4', 'warn']);
  assert.deepStrictEqual(L.chipOf({ phase: 'idle', steps, found: {} }), ['A swarm is running', 'warn']);
  assert.deepStrictEqual(L.chipOf({ phase: 'running', steps }), ['Running', 'ok']);
});

test('the page shows the drones that are chosen, then those the laptop runs', () => {
  const choice = L.cleanChoice({ ids: [1, 2, 3], listed: true });
  const s = (phase, extra) => ({ phase, local: true, found: null, linked: false, drones: [], ...extra });
  assert.deepStrictEqual(L.shownDrones(s('idle'), choice), [1, 2, 3]);
  assert.deepStrictEqual(L.shownDrones(s('failed'), L.cleanChoice({ useCase: 'real_camera', ids: [4, 2], listed: true })), [2, 4]);
  assert.strictEqual(L.shownDrones(s('idle'), L.cleanChoice({ useCase: 'real_camera', ids: [], listed: true })), undefined);
  assert.deepStrictEqual(L.shownDrones(s('starting', { drones: [1, 2, 3, 4] }), choice), [1, 2, 3, 4]);
  assert.strictEqual(L.shownDrones(s('starting'), choice), undefined, 'connecting: not known yet');
  assert.strictEqual(L.shownDrones(s('starting', { linked: true, drones: [1] }), choice), null);
  assert.strictEqual(L.shownDrones(s('running'), choice), null);
  assert.strictEqual(L.shownDrones(s('idle', { found: {} }), choice), null);
  assert.strictEqual(L.shownDrones(s('idle', { local: false }), choice), null);
  assert.strictEqual(L.shownDrones(null, choice), undefined);
});

test('the topic checklist is shown as the swarm_up pane has it', () => {
  assert.strictEqual(L.boardRows(null), null);
  const b = L.boardRows({ age: 1, missing: ['DRONES drone2'], groups: [
    { title: 'CAMERA', count: 4, of: 4, ok: true, note: '', ids: { 1: 100, 2: 96 }, members: [{ name: 'clock', ok: true, optional: false }, { name: 'tof', ok: false, optional: true }] },
    { title: 'DRONES', count: 1, of: 2, ok: false, note: 'MSP connected', ids: null, members: [{ name: 'drone1', ok: true, optional: false }, { name: 'drone2', ok: false, optional: false }] }] });
  assert.deepStrictEqual(b.rows[0].ids, ['id 1: 100%', 'id 2: 96%']);
  assert.deepStrictEqual(b.rows[0].members.map((m) => m.state), ['on', 'opt']);
  assert.deepStrictEqual(b.rows[1].members.map((m) => m.state), ['on', 'off']);
  assert.deepStrictEqual([b.old, b.missing], [false, ['DRONES drone2']]);
  assert.strictEqual(L.boardRows({ age: 9, groups: [] }).old, true);
});
