// node --test tests/
const test = require('node:test');
const assert = require('node:assert');
require('../web/js/config.js');
require('./limits.js'); // fixed limits: web/js/limits.js follows the drone repo
require('../web/js/model.js');
const DW = require('../web/js/checklist.js');

// a model with everything healthy, fed up to time `now`; change(drone id, time) alters what one drone sends:
// { x, y, z, fcu: {...} | null (nothing sent), odom: false, marker: false, camera: false (id null) }
function feed(m, t, change = () => ({})) {
  for (const k of m.config.drones) {
    const c = change(k, t) || {};
    if (c.odom !== false) {
      const position = { x: c.x ?? 0.2 * k - 0.5, y: c.y ?? 0, z: c.z ?? 0.03 };
      const h = ((c.yaw ?? 0) * Math.PI) / 360; // half the yaw in radians
      m.onOdom(k, { pose: { pose: { position, orientation: { x: 0, y: 0, z: Math.sin(h), w: Math.cos(h) } } }, twist: { twist: { linear: { x: 0, y: 0, z: 0 } } } }, t);
    }
    if (c.imu !== false) {
      const r = Math.PI / 180;
      m.onImu(k, { angular_velocity: { x: 0.01, y: 0, z: (c.gyroZ ?? 1) * r }, linear_acceleration: { x: 0.05, y: 0, z: c.accel ?? 9.7 } }, t);
    }
    if (c.volt !== false) m.onBattery(k, { voltage: c.volt ?? 3.9, percentage: 0.7 }, t);
    if (c.fcu !== null) m.onFcu(k, { connected: true, armed: false, low_battery: false, ...c.fcu }, t);
  }
  if ((change(null, t) || {}).camera === false) return;
  m.onCamera(t);
  m.onMarkers({ markers: m.config.drones.filter((id) => (change(id, t) || {}).marker !== false).map((id) => ({ id })) }, t);
}

function world(config = DW.config, change) {
  const model = new DW.Model(config, DW.limits);
  model.connected = true;
  for (let i = 0; i <= 40; i++) feed(model, 96 + i / 10, change);
  return { model, t: 100, change };
}

const ctx = { controllerUp: true, cameraInfo: { width: 1920, height: 1080 } };

// lets `seconds` pass in steps of 0.2 s, as the page draws; tick: the operator confirms what asks for it (true, or
// a function of the step id)
function pass(list, w, seconds, { tick = false, context = ctx } = {}) {
  const end = w.t + seconds;
  while (w.t < end - 1e-6) {
    w.t += 0.2;
    feed(w.model, w.t - 0.1, w.change);
    feed(w.model, w.t, w.change);
    list.update(w.model, w.t, context);
    const step = list.steps[list.next - 1];
    if (tick && step && list.results[list.next - 1].status === 'confirm' && (tick === true || tick(step.id))) {
      list.confirm(step.id);
      list.update(w.model, w.t, context);
    }
  }
  return list.results;
}
const statuses = (list) => list.results.map((r) => r.status);

// a checklist whose ARM and abort act on the made-up drones. sim.deaf: they do not arm; sim.stuck: they stay armed
function rig(config = DW.config, change) {
  const sim = { armed: false, deaf: false, stuck: false, sent: [] };
  const w = world(config, (id, t) => {
    const c = (change && change(id, t)) || {};
    return c.fcu === null ? c : { ...c, fcu: { armed: sim.armed, ...c.fcu } };
  });
  w.model.setSwarm('PREFLIGHT', 99);
  const list = new DW.Checklist(config, {
    arm: () => {
      sim.sent.push(['ARM', w.t]);
      if (!sim.deaf) {
        sim.armed = true;
        w.model.setSwarm('ARMED', w.t);
      }
      return true;
    },
    abort: () => {
      sim.sent.push(['ABORT', w.t]);
      if (!sim.stuck) {
        sim.armed = false;
        w.model.setSwarm('PREFLIGHT', w.t);
      }
    },
  });
  return { list, w, sim };
}
const words = (sim) => sim.sent.map((s) => s[0]);
// drone 2 will not hold still while `on()` is true
const shaky = (on) => (id, t) => (id === 2 && on() ? { x: -0.1 + 0.05 * Math.sin(t * 17) } : {});
const STEPS = 9;

test('nothing is checked before Run, and steps pass in order', () => {
  const { list, w, sim } = rig();
  assert.strictEqual(list.update(w.model, w.t, ctx).filter((r) => r.status !== 'pending').length, 0);
  assert.strictEqual(list.confirm('arena'), false);
  list.run();
  assert.deepStrictEqual(list.update(w.model, w.t, ctx).slice(0, 3).map((r) => r.status), ['confirm', 'pending', 'pending']);
  assert.strictEqual(list.confirm('failsafe'), false); // not reached yet
  assert.strictEqual(list.confirm('abort'), false);
  assert.strictEqual(list.next, 1);
  assert.deepStrictEqual(sim.sent, []);
});

test('the steps: no geofence and no marker-id check; only the fail safe test and the visual checks are manual', () => {
  const list = new DW.Checklist(DW.config);
  assert.deepStrictEqual(list.steps.map((s) => s.id),
    ['arena', 'props', 'controller', 'drones', 'battery', 'camera', 'lock', 'failsafe', 'abort']);
  assert.deepStrictEqual(list.steps.filter((s) => s.manual).map((s) => s.id), ['arena', 'props', 'failsafe']);
  assert.strictEqual(list.steps[6].title, 'Stable position fix');
  assert.strictEqual(list.steps[8].test, true);
});

test('a live check has to hold for a moment before its step passes', () => {
  const { list, w } = rig();
  list.run();
  pass(list, w, 0.4, { tick: true }); // the two manual steps
  assert.deepStrictEqual([list.next, list.results[2].status], [3, 'waiting']);
  pass(list, w, 0.8);
  assert.strictEqual(list.results[2].status, 'pass');
});

test('a healthy swarm completes the list; the test arms, reads every sensor for 3 s, aborts and checks', () => {
  const { list, w, sim } = rig();
  list.run();
  const results = pass(list, w, 14, { tick: true });
  assert.deepStrictEqual(statuses(list), Array(STEPS).fill('pass'));
  assert.strictEqual(list.complete, true);
  assert.strictEqual(list.testing, false);
  assert.strictEqual(results[5].detail, 'SIM CAM | 10 fps | 1920×1080');
  assert.match(results[4].detail, / battery OK - 3\.9V$/);
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']);
  const armedFor = sim.sent[1][1] - sim.sent[0][1];
  assert.ok(armedFor >= 3 && armedFor < 4, `aborted after ${armedFor} s`);
  assert.match(results[8].detail, /no value out of range.*4 \/ 4 disarmed/);
  assert.strictEqual(results[8].force, undefined);
  assert.strictEqual(sim.armed, false);
});

test('the abort test sends nothing unless the swarm is in pre-flight with every drone disarmed', () => {
  const { list, w, sim } = rig();
  list.run();
  pass(list, w, 14, { tick: (id) => id !== 'abort' });
  assert.strictEqual(list.results[8].status, 'confirm');
  w.model.setSwarm('HOVER', w.t);
  assert.strictEqual(list.confirm('abort'), true);
  pass(list, w, 0.2);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.match(list.results[8].detail, /not in pre-flight.*Nothing was sent/);
  assert.deepStrictEqual(sim.sent, []);
});

test('drones that do not arm are aborted anyway and the test fails', () => {
  const { list, w, sim } = rig();
  sim.deaf = true;
  list.run();
  pass(list, w, 24, { tick: (id) => id !== 'abort' });
  list.confirm('abort');
  pass(list, w, 8);
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.match(list.results[8].detail, /^Did not arm: D1, D2, D3, D4/);
  assert.strictEqual(list.rerun('abort'), true);
  pass(list, w, 0.2);
  assert.strictEqual(list.results[8].status, 'confirm'); // asks again before arming
  assert.strictEqual(sim.sent.length, 2);
});

test('a drone that stays armed after the abort fails the test', () => {
  const { list, w, sim } = rig();
  sim.stuck = true;
  list.run();
  pass(list, w, 14, { tick: (id) => id !== 'abort' });
  list.confirm('abort');
  pass(list, w, 9);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.match(list.results[8].detail, /Not confirmed disarmed: D1, D2, D3, D4.*KILL pane/);
  assert.strictEqual(list.complete, false);
});

test('a flight commanded during the abort test: the page sends no abort', () => {
  const { list, w, sim } = rig();
  list.run();
  pass(list, w, 14, { tick: (id) => id !== 'abort' });
  list.confirm('abort');
  pass(list, w, 0.6);
  w.model.setSwarm('TAKING_OFF', w.t);
  pass(list, w, 4);
  assert.deepStrictEqual(words(sim), ['ARM']);
  assert.match(list.results[8].detail, /flight was commanded/);
});

test('Reset while the drones are armed by the test disarms them', () => {
  const { list, w, sim } = rig();
  list.run();
  pass(list, w, 14, { tick: (id) => id !== 'abort' });
  list.confirm('abort');
  pass(list, w, 0.6);
  assert.strictEqual(sim.armed, true);
  list.reset();
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']);
  assert.deepStrictEqual([sim.armed, list.testing], [false, false]);
});

test('a check that does not pass stops the run with its reason; Rerun step carries on', () => {
  let lost = true;
  const { list, w } = rig(DW.config, (id) => (id === 2 && lost ? { odom: false } : {}));
  list.run();
  pass(list, w, 6, { tick: true });
  assert.deepStrictEqual([list.next, list.results[6].status, list.results[7].status], [7, 'waiting', 'pending']);
  pass(list, w, 12);
  assert.deepStrictEqual([list.results[6].status, list.running], ['fail', false]);
  assert.match(list.results[6].detail, /No steady position yet: D2/);
  assert.deepStrictEqual(list.results[6].bad, [2]);
  lost = false; // good data alone does not restart the run
  pass(list, w, 5);
  assert.deepStrictEqual([list.results[6].status, list.results[7].status], ['fail', 'pending']);
  assert.match(list.results[6].detail, /^Passes now/);
  assert.strictEqual(list.rerun('battery'), false); // not failed
  assert.strictEqual(list.rerun('lock'), true);
  assert.strictEqual(list.tries.lock, 1);
  pass(list, w, 12, { tick: true });
  assert.strictEqual(list.complete, true);
});

test('a position over the jitter limit asks whether the error is acceptable; accepted, the run carries on', () => {
  let moving = true;
  const { list, w } = rig(DW.config, shaky(() => moving));
  list.run();
  pass(list, w, 6, { tick: (id) => id !== 'lock' });
  assert.deepStrictEqual([list.next, list.results[6].status], [7, 'waiting']);
  pass(list, w, 12, { tick: (id) => id !== 'lock' });
  assert.deepStrictEqual([list.results[6].status, list.running], ['confirm', true]); // asked, not failed
  assert.match(list.results[6].detail, /Over the limit of 2 cm: D2 moves .* cm\. Accept this error and continue\?/);
  assert.deepStrictEqual(list.results[6].bad, [2]);
  assert.strictEqual(list.confirm('lock'), true);
  pass(list, w, 0.2);
  assert.strictEqual(list.results[6].status, 'pass');
  assert.match(list.results[6].detail, /^Accepted by operator: D2 moves/);
  pass(list, w, 12, { tick: true });
  assert.strictEqual(list.complete, true); // stays passed while only the jitter is over
});

test('asked about the jitter, good data passes the step by itself; Hold stops the run there', () => {
  let moving = true;
  const { list, w } = rig(DW.config, shaky(() => moving));
  list.run();
  pass(list, w, 18, { tick: (id) => id !== 'lock' });
  assert.strictEqual(list.results[6].status, 'confirm');
  moving = false;
  pass(list, w, 5, { tick: (id) => id !== 'lock' });
  assert.strictEqual(list.results[6].status, 'pass');
  assert.match(list.results[6].detail, /stable/);

  const held = rig(DW.config, shaky(() => true));
  held.list.run();
  pass(held.list, held.w, 18, { tick: (id) => id !== 'lock' });
  assert.strictEqual(held.list.hold('lock'), true);
  pass(held.list, held.w, 0.4);
  assert.deepStrictEqual([held.list.results[6].status, held.list.running], ['held', false]);
});

test('an accepted jitter does not cover a lost position', () => {
  let lost = false;
  const { list, w } = rig(DW.config, (id, t) => (id === 2 ? (lost ? { odom: false } : shaky(() => true)(id, t)) : {}));
  list.run();
  pass(list, w, 18, { tick: true });
  assert.match(list.results[6].detail, /^Accepted by operator/);
  lost = true;
  pass(list, w, 4);
  assert.strictEqual(list.results[6].status, 'fail');
  assert.match(list.results[6].detail, /No steady position yet: D2/);
});

// drone 2 wobbles with this 3D rms (cm) while `on()` is true
const wobble = (cm, on) => (id, t) => (id === 2 && on() ? { x: -0.1 + ((cm / 100) * Math.SQRT2) * Math.sin(t * 17) } : {});

test('a passed position step is held to a wider limit: a reading between the two does not flip it', () => {
  let rms = 0;
  const { list, w } = rig(DW.config, (id, t) => (rms ? wobble(rms, () => true)(id, t) : {}));
  list.run();
  pass(list, w, 14, { tick: true });
  assert.strictEqual(list.complete, true);
  const lim = DW.config.checklist.jitterCm;
  rms = lim * 1.25; // over the limit that passes a step, under the one that keeps it
  pass(list, w, 8);
  assert.strictEqual(list.results[6].status, 'pass');
  assert.strictEqual(list.complete, true);
  rms = lim * 2.5; // over both
  pass(list, w, 8);
  assert.strictEqual(list.results[6].status, 'fail');
  assert.match(list.results[6].detail, new RegExp(`Not steady: D2 moves [\\d.]+ cm \\(limit ${lim * DW.config.checklist.jitterHoldFactor} cm\\)`));
  rms = 0; // good data again: passes again by itself
  pass(list, w, 6);
  assert.strictEqual(list.complete, true);
});

test('a step that has not passed yet still needs the plain limit', () => {
  const { list, w } = rig(DW.config, wobble(DW.config.checklist.jitterCm * 1.25, () => true));
  list.run();
  pass(list, w, 6, { tick: (id) => id !== 'lock' });
  assert.strictEqual(list.results[6].status, 'waiting');
  assert.match(list.results[6].detail, new RegExp(`Not steady: D2 moves [\\d.]+ cm \\(limit ${DW.config.checklist.jitterCm} cm\\)`));
});

test('a short gap in the positions does not drop a passed position step; a long one does', () => {
  let lost = false;
  const { list, w } = rig(DW.config, (id) => (id === 2 && lost ? { odom: false } : {}));
  list.run();
  pass(list, w, 14, { tick: true });
  assert.strictEqual(list.complete, true);
  lost = true;
  const keep = DW.config.checklist.jitterKeepS;
  pass(list, w, 1.2); // the data counts as missing after noDataS, then the step is kept for jitterKeepS
  pass(list, w, keep - 0.4);
  assert.deepStrictEqual([list.results[6].status, list.complete], ['pass', true]);
  lost = false; // the positions are back in time
  pass(list, w, 3);
  assert.deepStrictEqual([list.results[6].status, list.complete], ['pass', true]);
  assert.strictEqual(list.dips.size, 0);
  lost = true;
  pass(list, w, 1 + keep + 0.6); // missing for good
  assert.strictEqual(list.results[6].status, 'fail');
  assert.match(list.results[6].detail, /No steady position yet: D2/);
  assert.strictEqual(list.complete, false);
});

test('the time a passed step has been failing starts again after a pause of the page, Reset and Rerun', () => {
  let lost = false;
  const { list, w } = rig(DW.config, (id) => (id === 2 && lost ? { odom: false } : {}));
  list.run();
  pass(list, w, 14, { tick: true });
  lost = true;
  pass(list, w, 2.4); // failing for a while, still shown as passed
  assert.strictEqual(list.dips.size, 1);
  w.t += 5; // another screen was open: no update for a long time
  list.update(w.model, w.t, ctx);
  assert.strictEqual(list.results[6].status, 'pass'); // the clock of the dip starts again
  list.reset();
  assert.strictEqual(list.dips.size, 0);
});

test('Hold stops the run at a manual step; Rerun step or Resume asks again', () => {
  const { list, w } = rig();
  assert.strictEqual(list.hold('arena'), false);
  list.run();
  pass(list, w, 0.2);
  assert.strictEqual(list.hold('props'), false); // not reached yet
  assert.strictEqual(list.hold('arena'), true);
  pass(list, w, 2, { tick: true });
  assert.deepStrictEqual([list.results[0].status, list.results[1].status, list.running], ['held', 'pending', false]);
  assert.strictEqual(list.confirm('arena'), false); // held: it has to be run again first
  list.run(); // Resume
  pass(list, w, 0.2);
  assert.strictEqual(list.results[0].status, 'confirm');
  assert.strictEqual(list.tries.arena, 1);
});

test('a step that goes bad later fails again and the list is no longer complete', () => {
  let low = false;
  const { list, w } = rig(DW.config, (id) => ({ fcu: { low_battery: id === 3 && low } }));
  list.run();
  pass(list, w, 14, { tick: true });
  low = true;
  pass(list, w, 0.4);
  assert.strictEqual(list.results[4].status, 'fail');
  assert.strictEqual(list.results[4].detail, 'Low battery: D3');
  assert.strictEqual(list.results[8].status, 'pass'); // the later ticks and the abort test stay
  assert.strictEqual(list.complete, false);
  assert.strictEqual(list.next, 5);
  low = false; // good data again: it passes again by itself
  pass(list, w, 0.4);
  assert.strictEqual(list.complete, true);
  low = true;
  pass(list, w, 0.4);
  assert.strictEqual(list.rerun('battery'), true); // checked again from the start, with the time limit
  low = false;
  pass(list, w, 0.2);
  assert.strictEqual(list.results[4].status, 'waiting');
  pass(list, w, 1);
  assert.strictEqual(list.complete, true);
  list.reset();
  assert.deepStrictEqual([list.passed, list.running, list.resets], [0, false, 1]);
  assert.deepStrictEqual(list.update(w.model, w.t, ctx).map((r) => r.status), Array(STEPS).fill('pending'));
});

test('a step that goes bad while the operator is asked blocks the list until it is good again', () => {
  let lost = false;
  const { list, w } = rig(DW.config, (id) => (id === 1 && lost ? { fcu: null } : {}));
  list.run();
  pass(list, w, 12, { tick: (id) => id !== 'failsafe' });
  assert.strictEqual(list.results[7].status, 'confirm');
  lost = true;
  pass(list, w, 3);
  assert.deepStrictEqual([list.next, list.results[3].status, list.results[7].status], [4, 'fail', 'pending']);
  assert.strictEqual(list.confirm('failsafe'), false);
  lost = false;
  pass(list, w, 4);
  assert.deepStrictEqual([list.next, list.results[7].status], [8, 'confirm']);
});

test('time spent on another screen does not fail the running step', () => {
  const { list, w } = rig(DW.config, shaky(() => true));
  list.run();
  pass(list, w, 6, { tick: true });
  assert.strictEqual(list.results[6].status, 'waiting');
  w.t += 60;
  for (let i = 40; i >= 0; i--) feed(w.model, w.t - i / 10, w.change);
  list.update(w.model, w.t, ctx);
  assert.strictEqual(list.results[6].status, 'waiting');
});

test('the controller step says why it does not pass', () => {
  const { list, w } = rig();
  list.run();
  pass(list, w, 12, { tick: true, context: { ...ctx, controllerUp: false } });
  assert.deepStrictEqual([list.next, list.results[2].status], [3, 'fail']);
  assert.match(list.results[2].detail, /not running/);
  assert.strictEqual(list.steps[2].action, 'Reconnect');
});

test('without a camera the camera step is about the mocap', () => {
  const config = { ...DW.config, camera: null, position: 'mocap' };
  const { list, w } = rig(config);
  assert.strictEqual(list.steps[5].title, 'Connection with mocap feed');
  list.run();
  assert.strictEqual(pass(list, w, 14, { tick: true }).filter((r) => r.status === 'pass').length, STEPS);
});

// ---------------------------------------------------------------- the sensor check of the arm, sensor and abort test

// a rig whose drone 2 spins its yaw at `rate` deg/s while `on()` is true
const spinning = (on, rate = 800) => (id, t) => (id === 2 && on() ? { yaw: (t * rate) % 360 } : {});
const upTo = (list, w, tick = (id) => id !== 'abort') => { list.run(); pass(list, w, 14, { tick }); };

test('a yaw changing at 800 deg/s while armed: the drones are disarmed at once and the test fails with the reason', () => {
  let on = false;
  const { list, w, sim } = rig(DW.config, spinning(() => on));
  upTo(list, w);
  list.confirm('abort');
  pass(list, w, 0.6);
  assert.strictEqual(sim.armed, true);
  on = true;
  pass(list, w, 1.2);
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']);
  assert.ok(sim.sent[1][1] - sim.sent[0][1] < 3, 'aborted before the 3 s were over');
  pass(list, w, 1.5);
  assert.strictEqual(sim.armed, false);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.match(list.results[8].detail, /Sensor readings out of range: D2: yaw changes at \d+ °\/s \(limit 200\).*every drone reports disarmed/);
  assert.match(list.results[8].force, /D2: yaw changes/);
  assert.strictEqual(list.complete, false);
});

test('Force continue counts the failed sensor test as passed and the list completes', () => {
  let on = false;
  const { list, w, sim } = rig(DW.config, spinning(() => on));
  upTo(list, w);
  list.confirm('abort');
  pass(list, w, 0.6);
  on = true;
  pass(list, w, 3);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.strictEqual(list.force('arena'), false); // another step
  on = false;
  assert.strictEqual(list.force('abort'), true);
  pass(list, w, 0.4);
  assert.strictEqual(list.results[8].status, 'pass');
  assert.match(list.results[8].detail, /^Forced by the operator: D2: yaw changes/);
  assert.strictEqual(list.complete, true);
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']); // forcing sends nothing
  assert.strictEqual(list.force('abort'), false);
});

test('Run test again after a failed sensor test arms again, and a healthy run passes', () => {
  let on = true;
  const { list, w, sim } = rig(DW.config, spinning(() => on));
  upTo(list, w);
  list.confirm('abort');
  pass(list, w, 4);
  assert.strictEqual(list.results[8].status, 'fail');
  on = false;
  assert.strictEqual(list.rerun('abort'), true);
  assert.strictEqual(list.force('abort'), false); // rerun withdrew the force
  pass(list, w, 0.4);
  assert.strictEqual(list.results[8].status, 'confirm');
  list.confirm('abort');
  pass(list, w, 6);
  assert.strictEqual(list.results[8].status, 'pass');
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT', 'ARM', 'ABORT']);
});

test('each sensor on its own: gyro, accelerometer, tilt, battery voltage', () => {
  const cases = [
    [{ gyroZ: 900 }, /D2: gyro reads 900 °\/s/],
    [{ accel: 2 }, /D2: accelerometer reads 2\.\d m\/s²/],
    [{ accel: 30 }, /D2: accelerometer reads 30\.\d m\/s²/],
    [{ volt: 1.2 }, /D2: battery reads 1\.20 V/],
  ];
  for (const [change, expect] of cases) {
    let on = false;
    const { list, w } = rig(DW.config, (id) => (id === 2 && on ? change : {}));
    upTo(list, w);
    list.confirm('abort');
    pass(list, w, 0.6);
    on = true;
    pass(list, w, 4.5);
    assert.strictEqual(list.results[8].status, 'fail', JSON.stringify(change));
    assert.match(list.results[8].detail, expect);
  }
});

test('a drone with no IMU or no battery reading fails the test when the time is up, and nothing else is flagged', () => {
  let on = false;
  const { list, w, sim } = rig(DW.config, (id) => (id === 3 && on ? { imu: false, volt: false } : {}));
  upTo(list, w);
  list.confirm('abort');
  pass(list, w, 0.4);
  on = true;
  pass(list, w, 8);
  assert.deepStrictEqual(words(sim), ['ARM', 'ABORT']);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.match(list.results[8].detail, /D3: only \d IMU messages.*D3: no battery voltage/);
  assert.doesNotMatch(list.results[8].detail, /D[124]:/);
});

test('a failure to arm cannot be forced: only a sensor failure with every drone disarmed can', () => {
  const { list, w, sim } = rig();
  sim.deaf = true;
  upTo(list, w);
  list.confirm('abort');
  pass(list, w, 8);
  assert.strictEqual(list.results[8].status, 'fail');
  assert.strictEqual(list.results[8].force, '');
  assert.strictEqual(list.force('abort'), false);
});

test('DW.sensorProblems: a healthy window has none; yaw wraps around 180 degrees', () => {
  const { model } = world(DW.config, (id, t) => ({ yaw: 179 + (t % 0.2 < 0.1 ? 0 : 2) }));
  assert.deepStrictEqual(DW.sensorProblems(model, 97, 100, true), []);
});
