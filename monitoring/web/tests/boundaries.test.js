// node --test tests/   The boundaries as the running controller reports them.
const test = require('node:test');
const assert = require('node:assert');
require('./limits.js');
const DW = require('../web/js/boundaries.js');

const B = DW.boundaries;
const dbl = (v) => ({ type: 3, double_value: v });
const bool = (v) => ({ type: 1, bool_value: v });
const arr = (v) => ({ type: 8, double_array_value: v });
const none = { type: 0 };

// the roof camera of the simulation: 3 m above the floor centre, looking straight down, 1920 x 1080, fx 1360.9
const view = (extra = {}) => ({
  'safety.camera_view.enabled': bool(true), 'safety.camera_view.pose_loaded': bool(true), 'safety.camera_view.position': arr([0, 0, 3]),
  'safety.camera_view.R_wc': arr([1, 0, 0, 0, -1, 0, 0, 0, -1]), 'safety.camera_view.fx': dbl(1360.9), 'safety.camera_view.fy': dbl(1360.9),
  'safety.camera_view.cx': dbl(959.5), 'safety.camera_view.cy': dbl(539.5), 'safety.camera_view.width': dbl(1920),
  'safety.camera_view.height': dbl(1080), 'safety.camera_view.margin_px': dbl(90), 'safety.camera_view.stop_margin': dbl(0.1),
  ...extra,
});
const answer = (map) => { // what get_parameters sends back for B.NAMES
  return B.NAMES.map((n) => map[n] || none);
};
const limits = () => JSON.parse(JSON.stringify(DW.limits));

test('the values of a parameter message are decoded; a parameter the controller does not have is left out', () => {
  const p = B.parameters(answer({ ...view(), 'swarm.arena_min': arr([-1, -1, 0]) }));
  assert.deepStrictEqual(p['swarm.arena_min'], [-1, -1, 0]);
  assert.strictEqual(p['safety.camera_view.enabled'], true);
  assert.ok(!('safety.geofence.enabled' in p));
});

test('the camera view at the height the drones fly at', () => {
  const L = limits();
  B.apply(L, B.patch(B.parameters(answer(view()))));
  const at1 = B.viewCorners(L.cameraView, 1);
  const x = at1.map((c) => c[0]);
  const y = at1.map((c) => c[1]);
  // (959.5 - 90) / 1360.9 * (3 - 1) m and (539.5 - 90) / 1360.9 * 2 m
  assert.ok(Math.abs(Math.max(...x) - 1.278) < 0.005 && Math.abs(Math.min(...x) + 1.278) < 0.005, x.join());
  assert.ok(Math.abs(Math.max(...y) - 0.661) < 0.005 && Math.abs(Math.min(...y) + 0.661) < 0.005, y.join());
  // higher drones, smaller view
  assert.ok(B.viewCorners(L.cameraView, 2)[1][0] < at1[1][0]);
  const out = B.describe(L, 1);
  assert.deepStrictEqual([out.warn, out.held, out.source], [false, ['view'], 'the running controller']);
  assert.strictEqual(out.value, '2.6×1.3');
  assert.match(out.unit, /at 1 m/);
});

test('a controller without a camera pose holds nothing, and the page says so', () => {
  const L = limits();
  B.apply(L, B.patch(B.parameters(answer(view({ 'safety.camera_view.pose_loaded': bool(false) })))));
  assert.strictEqual(B.viewCorners(L.cameraView, 1), null);
  const out = B.describe(L, 1);
  assert.deepStrictEqual([out.warn, out.held, out.headline, out.value], [true, [], 'No boundary is held in flight', 'none']);
  assert.ok(out.rows.find((r) => r.id === 'view').warn);
  // and with the measure switched off
  const off = limits();
  B.apply(off, B.patch(B.parameters(answer(view({ 'safety.camera_view.enabled': bool(false) })))));
  assert.match(B.describe(off, 1).rows.find((r) => r.id === 'view').text, /switched off/);
});

test('the arena is for arming only, unless the controller has the geofence fault', () => {
  const L = limits();
  B.apply(L, B.patch(B.parameters(answer({ ...view(), 'swarm.arena_min': arr([-3, 1, 0]), 'swarm.arena_max': arr([-1, 3, 4]) }))));
  assert.strictEqual(L.arena.enabled, false);
  assert.deepStrictEqual(L.arena.min, [-3, 1, 0]);
  assert.match(B.describe(L, 1).rows.find((r) => r.id === 'arm').text, /x -3 … -1 · y 1 … 3 m to arm/);
  const old = limits();
  B.apply(old, B.patch(B.parameters(answer({ 'swarm.arena_min': arr([-1, -1, 0]), 'swarm.arena_max': arr([1, 1, 2]), 'safety.geofence.enabled': bool(true) }))));
  const out = B.describe(old, 1);
  assert.deepStrictEqual([out.held, out.value], [['fence'], '2×2']);
});

test('the height: the flying drones, else every drone with a position, else the take-off height', () => {
  const L = limits();
  const drone = (flight, z) => ({ flight, odom: { z } });
  const model = (list) => ({ limits: { ...L, takeoffHeight: 1.2 }, drones: new Map(list.map((d, i) => [i + 1, d])) });
  assert.strictEqual(B.altitude(model([drone('READY_ARMED', 0.1), drone('LANDED', 0.3)])), 0.2); // on the floor: their own height
  assert.strictEqual(B.altitude(model([{ flight: 'READY_ARMED' }])), 1.2); // no position yet
  assert.strictEqual(B.altitude(model([drone('HOVER', 1.0), drone('WAVE', 1.4), drone('LANDED', 0)])), 1.2);
});

test('before the controller has answered nothing is claimed', () => {
  const out = B.describe(limits(), 1);
  assert.deepStrictEqual([out.warn, out.held, out.value], [false, [], '—']);
});
