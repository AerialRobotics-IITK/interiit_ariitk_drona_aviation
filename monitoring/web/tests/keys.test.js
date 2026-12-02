// node --test tests/   The keyboard shortcuts: which key means what, on which screen.
const test = require('node:test');
const assert = require('node:assert');
require('../web/js/config.js');
require('./limits.js');
require('../web/js/model.js');
const DW = require('../web/js/commands.js');
const keys = require('../web/js/keys.js');

const r = (k, screen = 'flight', drones = [1, 2, 3]) => keys.resolve(k, DW.commands, screen, drones);

test('every command has its own letter, and none is K', () => {
  const letters = DW.commands.flatMap((c) => (c.keyShapes ? Object.keys(c.keyShapes) : [c.key]));
  assert.strictEqual(new Set(letters).size, letters.length);
  assert.ok(letters.every((k) => /^[A-Z]$/.test(k) && k !== 'K'));
});

test('the letters of the flight screen', () => {
  assert.deepStrictEqual(r('a'), { cmd: 'ARM' });
  assert.deepStrictEqual(r('W'), { cmd: 'WAVE' });
  assert.deepStrictEqual(r('l'), { cmd: 'LAND' });
  assert.deepStrictEqual(r('s'), { cmd: 'STOP' });
  assert.deepStrictEqual(r('t'), { cmd: 'TAKEOFF' });
});

test('C is Formation circle, N is Formation line', () => {
  assert.deepStrictEqual(r('c'), { cmd: 'FORMATION', shape: 'circle' });
  assert.deepStrictEqual(r('N'), { cmd: 'FORMATION', shape: 'line' });
  assert.strictEqual(r('f'), null);
});

test('commands only on the flight screen; Abort on every screen', () => {
  assert.strictEqual(r('a', 'preflight'), null);
  assert.strictEqual(r('l', 'launch'), null);
  for (const s of ['launch', 'preflight', 'flight', 'report']) assert.deepStrictEqual(r('k', s), { abort: true });
});

test('digits choose the drone Abort stops, only for drones that exist', () => {
  assert.deepStrictEqual(r('2'), { target: 2 });
  assert.deepStrictEqual(r('0'), { target: 'all' });
  assert.strictEqual(r('4'), null);
  assert.strictEqual(r('Enter'), null);
  assert.strictEqual(r('ArrowUp'), null);
});
