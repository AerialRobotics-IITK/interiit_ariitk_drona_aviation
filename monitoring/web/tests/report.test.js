// node --test tests/   A made-up flight with known errors, recorded the way the page records a real one.
const test = require('node:test');
const assert = require('node:assert');
require('../web/js/config.js');
require('./limits.js'); // fixed limits: web/js/limits.js follows the drone repo
require('../web/js/model.js');
require('../web/js/recorder.js');
const DW = require('../web/js/metrics.js');

const quat = { x: 0, y: 0, z: 0, w: 1 };
const odom = (m, id, p, t) => m.onOdom(id, { pose: { pose: { position: { x: p[0], y: p[1], z: p[2] }, orientation: quat } }, twist: { twist: { linear: { x: 0, y: 0, z: 0 } } } }, t);

// two drones: take-off at t=1000, hover at 1005, wave from 1010 to 1030, landing 1032, landed 1036.
// Drone 1 is 8 cm off for 0.3 s at 1007; the wave of drone 2 lags 0.2 s; the closest approach is 0.5 m.
function fly({ drift = 0.3, lag = 0.2, spacing = 0.5, away = 0.08 } = {}) {
  const m = new DW.Model({ ...DW.config, drones: [1, 2] }, DW.limits);
  m.connected = true;
  const rec = new DW.Recorder([1, 2], { wallClock: () => 1234 });
  m.sink = rec;
  const states = [[1000, 'TAKING_OFF'], [1005, 'HOVER'], [1010, 'WAVE'], [1030, 'HOVER'], [1032, 'LANDING'], [1036, 'LANDED']];
  const z = (t) => (t >= 1010 && t <= 1030 ? 1 + 0.15 * Math.sin((2 * Math.PI * (t - 1010)) / 5) : 1);
  for (let i = 0; i <= 900; i++) {
    const t = 1000 + i * 0.04;
    while (states.length && states[0][0] <= t + 1e-9) m.setSwarm(states.shift()[1], t);
    for (const id of [1, 2]) {
      const ref = [id === 1 ? 0 : spacing, 0, z(t)];
      const off = id === 1 && t >= 1007 && t < 1007 + drift ? away : 0.01;
      const actual = [ref[0] + off, ref[1], id === 2 ? z(t - lag) : ref[2]];
      odom(m, id, actual, t);
      m.onTracking(id, { data: [t - 900, ...ref, ...actual, 0, 0, 0, 0, 0, 0, 0, 0] }, t);
    }
  }
  return rec;
}

test('a round runs from take-off until the swarm is down', () => {
  const rec = fly();
  assert.strictEqual(rec.active, null);
  assert.strictEqual(rec.rounds.length, 1);
  assert.strictEqual(rec.number, 2);
  const r = rec.rounds[0];
  assert.deepStrictEqual(r.phases.map((p) => p.state), ['TAKING_OFF', 'HOVER', 'WAVE', 'HOVER', 'LANDING']);
  assert.ok(Math.abs(r.duration - 36) < 0.1);
  assert.strictEqual(r.fromStart, true);
});

test('the error, the slowest wave lag and the closest pair are found', () => {
  const r = fly().rounds[0];
  const out = DW.metrics.report(r, DW.config, DW.limits);
  assert.strictEqual(out.run, 'Wave');
  assert.ok(Math.abs(out.from - 5) < 0.1 && Math.abs(out.to - 32) < 0.1);
  // 8 cm for 0.3 s of a 27 s flight window barely moves the rms (limit 8 cm)
  assert.strictEqual(out.formation.verdict, 'pass');
  assert.ok(out.formation.drones[0].rms > 1 && out.formation.drones[0].rms < 2, `rms ${out.formation.drones[0].rms}`);
  assert.ok(out.formation.drones[1].rms >= 1 && out.formation.drones[1].rms < 3); // its height lags in the wave
  assert.ok(Math.abs(out.formation.average - (out.formation.drones[0].rms + out.formation.drones[1].rms) / 2) < 1e-9);
  assert.strictEqual(out.formation.peak.id, 1);
  assert.ok(Math.abs(out.formation.peak.value - 8) < 0.01);
  assert.ok(Math.abs(out.wave.peak.ms - 200) <= 20, `lag ${out.wave.peak.ms}`);
  assert.strictEqual(out.wave.peak.id, 2);
  assert.strictEqual(out.wave.verdict, 'fail');
  // drone 1 drifts 7 cm further towards drone 2 than its usual 1 cm
  assert.ok(Math.abs(out.separation.min.value - 0.43) < 0.01);
  assert.strictEqual(out.separation.verdict, 'pass');
  assert.deepStrictEqual([out.verdict, out.summary], ['FAILED', '1 limit exceeded.']);
});

test('a clean flight passes; close drones fail', () => {
  const clean = DW.metrics.report(fly({ drift: 0, lag: 0.05 }).rounds[0], DW.config, DW.limits);
  assert.strictEqual(clean.verdict, 'PASSED');
  const bad = DW.metrics.report(fly({ drift: 1.2, lag: 0.05, spacing: 0.2 }).rounds[0], DW.config, DW.limits);
  assert.strictEqual(bad.separation.verdict, 'fail');
  assert.strictEqual(bad.summary, '1 limit exceeded.');
  assert.ok(!('drift' in bad), 'the drift correction card is gone');
  const away = DW.metrics.report(fly({ drift: 10, lag: 0.05, away: 0.2 }).rounds[0], DW.config, DW.limits);
  assert.deepStrictEqual([away.formation.verdict, away.formation.drones[0].rms > DW.config.report.rmsCm], ['fail', true]);
});

// ---------------------------------------------------------------- formations and the closest pair

test('the rounds of a flight: arm to hover, one per command given in hover, landing', () => {
  const at = (list) => list.map(([t, state]) => ({ t, state }));
  const flight = {
    zero: 'arm', duration: 60,
    phases: at([[0, 'ARMED'], [2, 'TAKING_OFF'], [7, 'HOVER'], [9, 'FORMATION_MAKING_LINEAR'], [16, 'HOVER'], [20, 'WAVE'], [30, 'HOVER'],
      [33, 'FORMATION_MAKING_CIRCLE'], [41, 'HOVER'], [44, 'LANDING']]),
    commands: [{ t: 0, text: 'ARM' }, { t: 2, text: 'TAKEOFF' }, { t: 9, text: 'FORMATION 4 line' }, { t: 17, text: 'STATUS' },
      { t: 19.5, text: 'WAVE' }, { t: 31, text: 'GOTO 1 0 0 1' }, { t: 33, text: 'FORMATION 4 circle' },
      { t: 35, text: 'WAVE' } /* typed during the formation: part of its round */, { t: 44, text: 'LAND' }],
  };
  const out = DW.metrics.flightRounds(flight);
  assert.deepStrictEqual(out.map((r) => [r.number, r.name, r.from, r.to, r.hover]), [
    [1, 'Arm, take-off, hover', 0, 9, 7],
    [2, 'Line formation', 9, 19.5, 16],
    [3, 'Wave', 19.5, 31, 30],
    [4, 'Go to', 31, 33, null],
    [5, 'Circle formation', 33, 44, 41],
    [6, 'Landing', 44, 60, null],
  ]);
  assert.deepStrictEqual(out[2].waves, [20]);
  assert.deepStrictEqual(out.map((r) => DW.metrics.roundLabel(r)).slice(0, 2), ['Round 1: Arm, take-off, hover', 'Round 2: Line formation']);
  // a wave that runs behind a formation is in the formation's round
  const queued = { ...flight, commands: flight.commands.filter((c) => c.text !== 'GOTO 1 0 0 1' && c.t !== 19.5) };
  assert.deepStrictEqual(DW.metrics.flightRounds(queued).map((r) => r.name), ['Arm, take-off, hover', 'Line formation + wave', 'Circle formation', 'Landing']);
  // a flight without a command (the page did not hear the command topic): the states say where the rounds begin
  const quiet = { ...flight, commands: [] };
  assert.deepStrictEqual(DW.metrics.flightRounds(quiet).map((r) => [r.name, r.from]), [
    ['Arm, take-off, hover', 0], ['Line formation', 9], ['Wave', 20], ['Circle formation', 33], ['Landing', 44]]);
  // a flight that never left take-off, one landed at once, and one the page joined in the air
  const short = (phases, more) => DW.metrics.flightRounds({ zero: 'arm', duration: 20, commands: [], phases: at(phases), ...more }).map((r) => r.name);
  assert.deepStrictEqual(short([[0, 'ARMED'], [2, 'TAKING_OFF']]), ['Arm, take-off, hover']);
  assert.deepStrictEqual(short([[0, 'ARMED'], [2, 'TAKING_OFF'], [5, 'LANDING']]), ['Arm, take-off, hover', 'Landing']);
  assert.deepStrictEqual(short([[0, 'HOVER'], [9, 'LANDING']], { zero: 'joined', fromStart: false }), ['Joined in flight', 'Landing']);
});

test('the report of one round counts only that round', () => {
  const flight = fly().rounds[0]; // take-off 0 s, hover 5 s, wave 10 to 30 s, landing at 32 s (no commands recorded)
  const rounds = DW.metrics.flightRounds(flight);
  assert.deepStrictEqual(rounds.map((r) => r.name), ['Take-off, hover', 'Wave', 'Landing']);
  const first = DW.metrics.report(flight, DW.config, DW.limits, 1);
  assert.deepStrictEqual([first.part.name, first.from, Math.round(first.to)], ['Take-off, hover', 0, 10]);
  const landing = DW.metrics.report(flight, DW.config, DW.limits, 3);
  assert.deepStrictEqual([landing.verdict, landing.formation.average, landing.shown.length], ['NO DATA', null, 1]);
  assert.match(landing.summary, /^Not judged/);
  // a fault counts in the round it happened in
  flight.events.push({ t: 33, id: 1, fault: 'F2_EMERGENCY_STOP', cause: 'KILL_SWITCH' });
  assert.strictEqual(DW.metrics.report(flight, DW.config, DW.limits, 1).summary.includes('aborted'), false);
  assert.match(DW.metrics.report(flight, DW.config, DW.limits, 3).summary, /1 drone aborted/);
  assert.strictEqual(DW.metrics.report(flight, DW.config, DW.limits).verdict, 'FAILED');
});


test('the closest pair is a list of stretches; a flicker shorter than 0.3 s is not shown', () => {
  const rows = [];
  for (let i = 0; i <= 60; i++) {
    const t = i / 10;
    const pair = t < 2 ? [1, 2] : t > 2.95 && t < 3.15 ? [1, 3] : t < 4 ? [3, 4] : [2, 4];
    rows.push([t, 0.5, ...pair]);
  }
  const out = DW.metrics.leaders(rows);
  assert.deepStrictEqual(out.map((l) => `${l.a}-${l.b}`), ['1-2', '3-4', '2-4']);
  assert.ok(Math.abs(out[0].to - out[1].from) < 1e-9 && Math.abs(out[1].from - 2) < 1e-9);
  assert.ok(Math.abs(out[2].from - 4) < 1e-9 && Math.abs(out[2].to - 6) < 1e-9);
});

test('a kill fails the round even inside the limits, and a refused take-off is no round', () => {
  const rec = fly({ drift: 0, lag: 0.05 });
  const r = rec.rounds[0];
  r.events.push({ t: 20, id: 2, fault: 'F2_EMERGENCY_STOP', cause: 'KILL_SWITCH' });
  assert.deepStrictEqual([DW.metrics.report(r, DW.config, DW.limits).verdict, DW.metrics.report(r, DW.config, DW.limits).summary], ['FAILED', '1 drone aborted.']);
  rec.state('TAKING_OFF', 2000);
  rec.state('PREFLIGHT', 2001);
  assert.strictEqual(rec.rounds.length, 1);
});

test('a landing because two drones came too close fails the round', () => {
  const m = new DW.Model({ ...DW.config, drones: [1, 2] }, DW.limits);
  const rec = new DW.Recorder([1, 2], { wallClock: () => 1 });
  m.sink = rec;
  m.onLog('[FSM] ARMED -> TAKING_OFF (TAKEOFF command)', 10);
  for (let i = 0; i < 20; i++) for (const id of [1, 2]) odom(m, id, [id / 2, 0, 1], 10 + i * 0.1);
  m.onLog('ERROR [SAFETY] PROXIMITY: drone1 and drone2 are 24.0 cm apart (limit 30 cm): landing', 12);
  m.onLog('[FSM] LANDING -> LANDED (every drone is down)', 15);
  const r = rec.rounds[0];
  assert.deepStrictEqual(r.events.map((e) => [e.id, e.fault]), [[1, 'PROXIMITY'], [2, 'PROXIMITY']]);
  assert.strictEqual(DW.metrics.report(r, DW.config, DW.limits).verdict, 'FAILED');
});

test('a lost connection keeps the round open; a restarted controller ends it', () => {
  const m = new DW.Model({ ...DW.config, drones: [1] }, DW.limits);
  const rec = new DW.Recorder([1], { wallClock: () => 1 });
  m.sink = rec;
  m.onLog('[FSM] ARMED -> TAKING_OFF (TAKEOFF command)', 10);
  for (let i = 0; i < 20; i++) odom(m, 1, [0, 0, 1], 10 + i * 0.1);
  m.resetController({ keepRound: true });
  assert.ok(rec.active);
  m.onLog('[STATUS] swarm HOVER  t=40.20 s  (in state 3.1 s)', 20);
  assert.ok(rec.active);
  m.onLog('[STATE] >>> INIT STARTED   t=0.00 s', 30);
  assert.strictEqual(rec.active, null);
  assert.strictEqual(rec.rounds.length, 1);
});

// ---------------------------------------------------------------- recording from ARM

// one drone: armed at 100, take-off at 105, hover at 108, landed at 115
function armedFlight({ fly: takesOff = true, fault = false } = {}) {
  const m = new DW.Model({ ...DW.config, drones: [1] }, DW.limits);
  m.connected = true;
  const rec = new DW.Recorder([1], { wallClock: () => 99 });
  m.sink = rec;
  m.setSwarm('PREFLIGHT', 98);
  rec.command('ARM', 99.8);
  const states = takesOff
    ? [[100, 'ARMED'], [105, 'TAKING_OFF'], [108, 'HOVER'], [113, 'LANDING'], [115, 'LANDED']]
    : [[100, 'ARMED'], [104, 'PREFLIGHT']];
  for (let i = 0; i <= 400; i++) {
    const t = 100 + i * 0.04;
    while (states.length && states[0][0] <= t + 1e-9) {
      const [, s] = states.shift();
      if (s === 'TAKING_OFF') rec.command('TAKEOFF', t);
      m.setSwarm(s, t);
    }
    if (fault && i === 25) rec.event(1, 'F1_FALLBACK', 'ODOM_LOST');
    odom(m, 1, [0, 0, 1], t);
    if (t >= 105 && t < 115) m.onTracking(1, { data: [t, 0, 0, 1, 0, 0, 1, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0, 0] }, t);
  }
  return rec;
}

test('a round is recorded from ARM, with the command markers and both velocities', () => {
  const rec = armedFlight();
  assert.strictEqual(rec.rounds.length, 1);
  const r = rec.rounds[0];
  assert.deepStrictEqual(r.phases.map((p) => p.state), ['ARMED', 'TAKING_OFF', 'HOVER', 'LANDING']);
  assert.ok(Math.abs(r.takeoffT - 5) < 0.1);
  assert.deepStrictEqual(r.commands.map((c) => c.text), ['ARM', 'TAKEOFF']);
  assert.ok(r.drones[1].odom[0][0] < 0.1, 'armed time is in the round');
  assert.strictEqual(r.drones[1].odom[0].length, 11);
  assert.deepStrictEqual(r.drones[1].track[0].slice(9), [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
});

test('arming and disarming without a flight makes no round', () => {
  const rec = armedFlight({ fly: false });
  assert.deepStrictEqual([rec.rounds.length, rec.active, rec.pending, rec.number], [0, null, null, 1]);
});

test('a fault seen while armed is kept but does not fail the round', () => {
  const r = armedFlight({ fault: true }).rounds[0];
  assert.strictEqual(r.events.length, 1);
  assert.strictEqual(r.events[0].before, true);
  const out = DW.metrics.report(r, { ...DW.config, drones: [1] }, DW.limits);
  assert.doesNotMatch(out.summary, /fault/i);
});

test('a round stored by an older page (no velocities, no commands) still gives a report and an overview', () => {
  const r = JSON.parse(JSON.stringify(armedFlight().rounds[0]));
  delete r.v; delete r.takeoffT; delete r.commands; delete r.zero; delete r.ended;
  for (const d of Object.values(r.drones)) {
    d.odom = d.odom.map((row) => row.slice(0, 8));
    d.track = d.track.map((row) => row.slice(0, 9));
  }
  assert.doesNotThrow(() => DW.metrics.report(r, { ...DW.config, drones: [1] }, DW.limits));
  assert.doesNotThrow(() => DW.metrics.overview(r, 1));
});
