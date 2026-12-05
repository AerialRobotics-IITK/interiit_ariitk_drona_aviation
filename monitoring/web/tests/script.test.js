const test = require('node:test');
const assert = require('node:assert');
const DW = require('../web/js/script.js');
const data = (global.DW = DW, require('../web/js/scripts.js'));

const model = { swarm: { state: 'PREFLIGHT' } };
const make = () => {
  const sent = [];
  const said = [];
  const runner = DW.createScriptRunner({ model, send: (l) => (sent.push(l), true), say: (t) => said.push(t) });
  return { sent, said, runner };
};

test('the three scripts and the default', () => {
  assert.strictEqual(DW.scripts.default, 'combined');
  assert.deepStrictEqual(Object.keys(DW.scripts.scripts), ['line', 'circle', 'combined']);
  const lines = (k) => DW.scriptPlan(DW.scripts.scripts[k], 3).map((s) => s.line);
  assert.deepStrictEqual(lines('line'), ['ARM', 'TAKEOFF', 'FORMATION 3 line', 'WAVE', 'LAND']);
  assert.deepStrictEqual(lines('circle'), ['ARM', 'TAKEOFF', 'FORMATION 3 circle', 'WAVE spin', 'WAVE', 'LAND']);
  assert.deepStrictEqual(lines('combined'), ['ARM', 'TAKEOFF', 'FORMATION 3 line', 'WAVE', 'FORMATION 3 circle', 'WAVE spin', 'WAVE', 'LAND']);
});

test('a script sends a step only after the swarm reached the one before', () => {
  model.swarm.state = 'PREFLIGHT';
  const { sent, runner } = make();
  runner.start('line', DW.scripts.scripts.line, 3, 0);
  assert.deepStrictEqual(sent, ['ARM']);
  runner.tick(1);
  assert.deepStrictEqual(sent, ['ARM']); // nothing happened yet
  model.swarm.state = 'ARMING'; runner.tick(2);
  assert.deepStrictEqual(sent, ['ARM']);
  model.swarm.state = 'ARMED'; runner.tick(3);
  assert.deepStrictEqual(sent, ['ARM', 'TAKEOFF']);
  model.swarm.state = 'TAKING_OFF'; runner.tick(4);
  model.swarm.state = 'HOVER'; runner.tick(5);
  assert.strictEqual(sent[sent.length - 1], 'FORMATION 3 line');
  // formation: HOVER -> FORMATION -> HOVER
  runner.tick(6);
  assert.strictEqual(sent.length, 3);
  model.swarm.state = 'FORMATION_MAKING_LINEAR'; runner.tick(7);
  model.swarm.state = 'HOVER'; runner.tick(8);
  assert.strictEqual(sent[sent.length - 1], 'WAVE');
});

test('a command the controller does not take stops the script', () => {
  model.swarm.state = 'PREFLIGHT';
  const { sent, said, runner } = make();
  runner.start('line', DW.scripts.scripts.line, 3, 0);
  runner.tick(11);
  assert.strictEqual(runner.running, false);
  assert.match(said[0], /did not take ARM/);
  assert.deepStrictEqual(sent, ['ARM']);
});
