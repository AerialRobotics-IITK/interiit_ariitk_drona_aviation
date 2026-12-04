// node --test tests/   The command popups: the exact line sent, and when the controller would take it.
const test = require('node:test');
const assert = require('node:assert');
require('../web/js/config.js');
require('./limits.js');
require('../web/js/model.js');
const DW = require('../web/js/commands.js');

const drones = [1, 2, 3];
const cmd = (word) => DW.commands.find((c) => c.word === word);
// what the popup sends when `typed` is entered
const sent = (word, typed = {}) => {
  const { values } = DW.commandForm(cmd(word), drones, typed);
  const out = cmd(word).build(values, drones);
  return out.line || `error: ${out.error}`;
};

test('every command but KILL has a button; STOP needs no popup', () => {
  assert.deepStrictEqual(DW.commands.map((c) => c.word), ['ARM', 'TAKEOFF', 'FORMATION', 'WAVE', 'GOTO', 'STOP', 'LAND']);
  assert.deepStrictEqual(DW.commands.filter((c) => !c.popup).map((c) => c.word), ['STOP']);
});

test('commands without values', () => {
  for (const word of ['ARM', 'STOP', 'LAND']) assert.strictEqual(sent(word), word);
});

test('TAKEOFF with and without a height', () => {
  assert.strictEqual(sent('TAKEOFF'), 'TAKEOFF');
  assert.strictEqual(sent('TAKEOFF', { h: ' 1,2 ' }), 'TAKEOFF 1.2');
  assert.match(sent('TAKEOFF', { h: '0' }), /^error/);
  assert.match(sent('TAKEOFF', { h: 'abc' }), /^error/);
});

test('FORMATION circle and line', () => {
  assert.strictEqual(sent('FORMATION'), 'FORMATION 3 circle');
  assert.strictEqual(sent('FORMATION', { n: '2', radius: '0.4' }), 'FORMATION 2 circle 0.4');
  assert.strictEqual(sent('FORMATION', { shape: 'line' }), 'FORMATION 3 line 0.5 0'); // default: 0.5 m along +x
  assert.strictEqual(sent('FORMATION', { shape: 'line', gap: '0.6' }), 'FORMATION 3 line 0.6 0');
  assert.strictEqual(sent('FORMATION', { shape: 'line', gap: '0.6', angle: '-45' }), 'FORMATION 3 line 0.6 -45');
  assert.strictEqual(sent('FORMATION', { shape: 'line', angle: '90' }), 'FORMATION 3 line 0.5 90');
  // both fields emptied: the controller's own spacing and axis
  assert.strictEqual(sent('FORMATION', { shape: 'line', gap: '', angle: '' }), 'FORMATION 3 line');
  assert.strictEqual(sent('FORMATION', { shape: 'line', gap: '0.6', angle: '' }), 'FORMATION 3 line 0.6');
  assert.strictEqual(sent('FORMATION', { shape: 'line', gap: '', angle: '90' }), 'FORMATION 3 line 0 90');
  // the number of drones is picked from buttons, so a wrong one is replaced by the default; the line is still checked
  for (const n of ['1', '4', '2.5']) {
    assert.strictEqual(sent('FORMATION', { n }), 'FORMATION 3 circle');
    assert.ok(cmd('FORMATION').build({ shape: 'circle', n }, drones).error);
  }
  assert.deepStrictEqual(cmd('FORMATION').fields(drones, {})[1].options.map((o) => o[0]), ['2', '3']);
  assert.match(cmd('FORMATION').build(DW.commandForm(cmd('FORMATION'), [1], {}).values, [1]).error, /at least 2/);
  assert.match(sent('FORMATION', { shape: 'line', gap: '0' }), /^error/);
});

test('WAVE of the formation and of one drone: later values need the earlier ones', () => {
  assert.strictEqual(sent('WAVE'), 'WAVE');
  assert.strictEqual(sent('WAVE', { k: '2' }), 'WAVE 2');
  assert.strictEqual(sent('WAVE', { k: '2', v: '0.8' }), 'WAVE 2 0.8');
  assert.match(sent('WAVE', { v: '0.8' }), /^error: Give k/);
  assert.strictEqual(sent('WAVE', { kind: 'bob' }), 'WAVE bob');
  assert.strictEqual(sent('WAVE', { kind: 'bob', size: '0.2', time: '4', count: '3' }), 'WAVE bob 0.2 4 3');
  assert.strictEqual(sent('WAVE', { kind: 'circle', size: '0.5' }), 'WAVE circle 0.5');
  assert.match(sent('WAVE', { kind: 'circle', time: '8' }), /^error: Give the radius/);
  assert.match(sent('WAVE', { kind: 'bob', size: '0.2', time: '4', count: '1.5' }), /^error/);
  assert.strictEqual(sent('WAVE', { kind: 'spin' }), 'WAVE spin');
  assert.strictEqual(sent('WAVE', { kind: 'spin', v: '0.8' }), 'WAVE spin 0.8');
  assert.strictEqual(sent('WAVE', { kind: 'spin', v: '1', laps: '2' }), 'WAVE spin 1 2');
  assert.match(sent('WAVE', { kind: 'spin', laps: '2' }), /^error: Give the speed factor/);
  assert.match(sent('WAVE', { kind: 'spin', v: '1', laps: '1.5' }), /^error/);
  assert.match(sent('WAVE', { kind: 'spin', v: '0' }), /^error/);
});

test('GOTO a point or another drone', () => {
  assert.match(sent('GOTO'), /^error: Give x, y and z/);
  assert.strictEqual(sent('GOTO', { drone: '2', x: '-1.1', y: '0', z: '1' }), 'GOTO 2 -1.1 0 1');
  assert.strictEqual(sent('GOTO', { drone: '1', to: 'drone', other: '3' }), 'GOTO 1 3');
  // the other drone can never be the drone itself
  assert.strictEqual(sent('GOTO', { drone: '2', to: 'drone', other: '2' }), 'GOTO 2 1');
});

test('each command is offered in the states the controller takes it', () => {
  const m = new DW.Model({ ...DW.config, drones }, DW.limits);
  const offered = (state, flight = null) => {
    m.swarm.state = state;
    for (const d of m.drones.values()) d.flight = flight;
    return DW.commands.filter((c) => c.why(m) === '').map((c) => c.word).join(' ');
  };
  assert.strictEqual(offered(null), '');
  assert.strictEqual(offered('PREFLIGHT', 'READY_DISARMED'), 'ARM');
  assert.strictEqual(offered('ARMED', 'READY_ARMED'), 'TAKEOFF');
  assert.strictEqual(offered('TAKING_OFF', 'TAKING_OFF'), 'LAND');
  assert.strictEqual(offered('HOVER', 'HOVER'), 'FORMATION WAVE GOTO LAND');
  assert.strictEqual(offered('FORMATION_MAKING_CIRCLE', 'FORMATION_MAKING_CIRCLE'), 'FORMATION WAVE GOTO STOP LAND');
  assert.strictEqual(offered('WAVE', 'WAVE'), 'FORMATION WAVE GOTO STOP LAND');
  assert.strictEqual(offered('LANDING', 'LANDING'), '');
});
