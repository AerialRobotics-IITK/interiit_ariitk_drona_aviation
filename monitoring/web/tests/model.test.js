// node --test tests/   The log lines are written the way magis_swarm_control prints them.
const test = require('node:test');
const assert = require('node:assert');
require('../web/js/config.js');
require('./limits.js'); // fixed limits: web/js/limits.js follows the drone repo
const DW = require('../web/js/model.js');

const fresh = () => {
  const m = new DW.Model(DW.config, DW.limits);
  m.connected = true;
  return m;
};
const feed = (m, lines, t = 10) => lines.forEach((l) => m.onLog(l, t));
const odom = (m, id, t, roll = 0) => {
  const a = (roll * Math.PI) / 360;
  m.onOdom(id, {
    pose: { pose: { position: { x: 0.1, y: 0.2, z: 1 }, orientation: { x: Math.sin(a), y: 0, z: 0, w: Math.cos(a) } } },
    twist: { twist: { linear: { x: 0.3, y: 0.4, z: 0 } } },
  }, t);
};
const track = (m, id, t, errMetres) => m.onTracking(id, { data: [t, errMetres, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0] }, t);

test('odometry gives position, speed and angles', () => {
  const m = fresh();
  odom(m, 1, 5, 13);
  const o = m.drones.get(1).odom;
  assert.ok(Math.abs(o.speed - 0.5) < 1e-9);
  assert.ok(Math.abs(o.roll - 13) < 1e-6);
});

test('swarm and drone states follow the FSM and STATE lines', () => {
  const m = fresh();
  feed(m, ['[FSM] drone2: READY_DISARMED -> READY_ARMED (arm accepted)', '[FSM] ARMING -> ARMED (all drones armed)']);
  assert.strictEqual(m.swarm.state, 'ARMED');
  assert.strictEqual(m.drones.get(2).flight, 'READY_ARMED');
  feed(m, ['[STATE] >>> TAKING_OFF STARTED   t=12.00 s',
    '        drones         : drone1 TAKING_OFF | drone2 TAKING_OFF | drone3 TAKING_OFF | drone4 TAKING_OFF']);
  assert.strictEqual(m.swarm.state, 'TAKING_OFF');
  assert.strictEqual(m.drones.get(4).flight, 'TAKING_OFF');
  feed(m, ['        next state     : HOVER']);
  assert.strictEqual(m.swarm.state, 'HOVER');
});

test('a STATUS table brings a late page up to date', () => {
  const m = fresh();
  feed(m, ['[STATUS] swarm FORMATION_MAKING_LINEAR  t=40.20 s  (in state 3.1 s)  stage=SETTLE  queued: LAND',
    '         drone1  HOVER  fault=NONE  ctrl=ACTIVE  armed=1  odom=fresh age=0.01s  pos=(0.00, 0.10, 1.00)',
    '         drone3  LANDED  fault=F2_EMERGENCY_STOP  ctrl=IDLE  armed=0  odom=fresh age=0.01s  pos=(0.00, 0.10, 0.00)']);
  assert.strictEqual(m.swarm.state, 'FORMATION_MAKING_LINEAR');
  assert.strictEqual(m.swarm.stage, 'SETTLE');
  assert.deepStrictEqual(m.swarm.queued, ['LAND']);
  assert.strictEqual(m.drones.get(3).fault, 'F2_EMERGENCY_STOP');
});

test('wave progress from each of the controller\'s [WAVE] lines', () => {
  const linear = DW.parseWave('[WAVE] linear: A=0.15 m, period 6.0 s, 8 cycles, phase step 0.785 rad, ramp 2.0 s, max speed 0.40 m/s');
  assert.deepStrictEqual(linear, { period: 6, cycles: 8, unit: 'wave', ramp: 2 });
  const ring = DW.parseWave('[WAVE] circular ring (equations): N=4, R=0.600 m, omega 0.314 rad/s (20.0 s per lap, 2 lap(s)), xy phase 2 pi / N = 1.571 rad, A=0.10 m at omega_z = (N/2) omega = 0.628 rad/s (period 10.0 s), z phase step 3.142 rad, peak speed xy 0.19 / z 0.06 m/s, ramp 3.0 s, whole wave 46.0 s');
  assert.deepStrictEqual(ring, { period: 20, cycles: 2, unit: 'lap', ramp: 3 });
  const bob = DW.parseWave('[WAVE] drone2 alone, bob: 0.10 m up and down (z 0.90 to 1.10 m), 4.0 s per cycle, 3 cycle(s), 0.16 m/s, 16 s in total');
  assert.deepStrictEqual(bob, { period: 4, cycles: 3, unit: 'cycle', ramp: 2 });
  const circle = DW.parseWave('[WAVE] drone1 alone, circle: radius 0.25 m, 6.0 s per lap, 2 lap(s), 0.26 m/s, centre (0.00, 0.00), height 1.00 m, 16 s in total');
  assert.deepStrictEqual(circle, { period: 6, cycles: 2, unit: 'lap', ramp: 2 });
  assert.strictEqual(DW.parseWave('[WAVE] z speed 0.50 m/s is above what althold can ask for'), null);
});

test('the progress bar names the formation and what comes next', () => {
  const m = fresh();
  feed(m, ['[FSM] PREFLIGHT -> ARMING (ARM command)']);
  assert.deepStrictEqual([m.phase(10).title, m.phase(10).next, m.phase(10).names[4]], ['Pre-flight', 'Armed', 'Formation']);
  feed(m, ['[FORMATION] existing formation: circle with 4 drones (WAVE follows it)', '[FSM] FORMATION_MAKING_CIRCLE -> HOVER (formation complete)']);
  assert.deepStrictEqual([m.phase(10).names[4], m.phase(10).next], ['Formation: Circle', 'Formation: Circle']);
  feed(m, ['queued: WAVE (runs once the swarm is back in HOVER)']);
  assert.strictEqual(m.phase(10).next, 'WAVE');
});

test('the formation phase is named after the commanded shape, until the next flight', () => {
  const m = fresh();
  const names = () => m.phase(10).names[4];
  feed(m, ['[FSM] ARMING -> ARMED (all drones armed)', '[FSM] ARMED -> TAKING_OFF (TAKEOFF command)',
    '[FSM] TAKING_OFF -> HOVER (every drone steady at h)']);
  assert.strictEqual(names(), 'Formation');
  // already while it is being made, before the controller names the shape in a stage line
  feed(m, ['[FSM] HOVER -> FORMATION_MAKING_LINEAR (FORMATION command)']);
  assert.deepStrictEqual([names(), m.phase(10).title], ['Formation: Line', 'Formation: Line']);
  feed(m, ['[STAGE] FORMATION_MAKING_LINEAR: PLANNING (4 drones, shape line)', '[FSM] FORMATION_MAKING_LINEAR -> HOVER (formation complete)',
    '[FSM] HOVER -> FORMATION_MAKING_CIRCLE (FORMATION command)']);
  assert.deepStrictEqual([names(), m.phase(10).title], ['Formation: Circle', 'Formation: Circle']);
  // the formation is forgotten when the drones land; the bar keeps what was flown
  feed(m, ['[FSM] FORMATION_MAKING_CIRCLE -> HOVER (formation complete)', '[FSM] HOVER -> LANDING (LAND command)',
    '[FORMATION] existing formation (circle, 4 drones) cleared: drone1 is no longer a hovering, controlled, healthy drone']);
  assert.deepStrictEqual([names(), m.swarm.shape], ['Formation: Circle', null]);
  feed(m, ['[FSM] LANDING -> LANDED (every drone is down)', '[FSM] LANDED -> PREFLIGHT (every drone landed and reconnected)']);
  assert.strictEqual(names(), 'Formation');
  assert.deepStrictEqual(['HOVER', 'FORMATION_MAKING_CIRCLE', 'FORMATION_MAKING_LINEAR', 'TAKING_OFF'].map(DW.phaseName),
    ['Hover', 'Formation: Circle', 'Formation: Line', 'Take-off']);
});

test('link quality, jitter and camera rate from what arrives', () => {
  const m = fresh();
  const d = m.drones.get(1);
  assert.strictEqual(m.linkQuality(d, 10), null);
  for (let t = 0; t <= 10; t += 0.1) m.onFcu(1, { connected: true }, t);
  assert.strictEqual(m.linkQuality(d, 10), 100);
  assert.ok(m.linkQuality(d, 15) < 60);
  assert.strictEqual(m.jitterCm(d, 10), null);
  for (let i = 0; i <= 30; i++) {
    m.onOdom(1, { pose: { pose: { position: { x: i % 2 ? 0.003 : -0.003, y: 0, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } }, twist: { twist: { linear: { x: 0, y: 0, z: 0 } } } }, 10 + i * 0.1);
  }
  assert.ok(Math.abs(m.jitterCm(d, 13) - 0.3) < 0.02);
  for (let i = 0; i < 10; i++) m.onCamera(20 + i * 0.2);
  assert.strictEqual(m.cameraFps(21.9), 5);
  m.onMarkers({ markers: [{ id: 1 }, { id: 40 }] }, 22);
  assert.strictEqual(d.marker, 22);
});

test('formation, wave progress and phase text', () => {
  const m = fresh();
  feed(m, ['[FSM] HOVER -> FORMATION_MAKING_CIRCLE (FORMATION command)',
    '[STAGE] FORMATION_MAKING_CIRCLE: PLANNING (4 drones, shape circle)',
    '[STAGE] FORMATION_MAKING_CIRCLE: PRECHECK -> FLY_MOVE_GROUP (precheck clear)']);
  assert.strictEqual(m.phase(11).detail, 'Circle formation · fly move group');
  feed(m, ['[FORMATION] existing formation: circle with 4 drones (WAVE follows it)',
    '[FSM] FORMATION_MAKING_CIRCLE -> HOVER (formation complete)']);
  assert.strictEqual(m.phase(11).detail, 'Circle formation held');
  feed(m, ['[FSM] HOVER -> WAVE (WAVE command)',
    '[STAGE] WAVE: CHECK (4 drones, circular wave on the existing circle formation)',
    '[WAVE] circular (the ring turns while the drones bob): A=0.15 m, period 4.0 s, 3 cycles, phase step 0.785 rad, 1 lap(s) in the wave time 16.0 s, radius 0.354 m, ramp 2.0 s, max speed 0.40 m/s',
  ], 100);
  assert.strictEqual(m.waveText(101), 'ramping up');
  assert.strictEqual(m.waveText(107), 'wave 2 of 3');
  assert.strictEqual(m.waveText(115), 'ramping down');
  assert.strictEqual(m.ongoing(), 'WAVE · circle formation');
});

test('faults and kill are the controller\'s decisions', () => {
  const m = fresh();
  odom(m, 1, 10);
  feed(m, ['WARN [SAFETY] FAULT drone1: GEOFENCE (x = 1.40 m > arena max 1.30 m)']);
  assert.deepStrictEqual([m.status(m.drones.get(1), 10).level, m.status(m.drones.get(1), 10).label], ['critical', 'Fault GEOFENCE']);
  feed(m, ['[SAFETY] drone1: cause cleared (back inside)']);
  assert.strictEqual(m.drones.get(1).fault, 'NONE');
  feed(m, ['ERROR KILL: drone1 disarmed (F2_EMERGENCY_STOP, KILL command)']);
  assert.strictEqual(m.status(m.drones.get(1), 10).label, 'Killed');
  feed(m, ['[FAULT] drone1: F2_EMERGENCY_STOP cleared by the ARM command']);
  assert.strictEqual(m.drones.get(1).fault, 'NONE');
});

test('safety events show for a while', () => {
  const m = fresh();
  const d = m.drones.get(2);
  const label = (t) => m.status(d, t).label;
  odom(m, 2, 10);
  feed(m, ['[SAFETY] barrier ON drone2: too close to drone3 (gap 12.0 cm), braking to stop at 4.0 cm']);
  assert.strictEqual(label(10), 'Braking for ID3');
  odom(m, 2, 20);
  assert.strictEqual(label(20), 'Braking for ID3'); // still braking: no OFF yet
  feed(m, ['[SAFETY] barrier OFF drone2: clear of its neighbours'], 20);
  assert.notStrictEqual(label(20), 'Braking for ID3');
  // a short braking stays readable for a moment
  feed(m, ['[SAFETY] barrier ON drone2: too close to drone3 (gap 12.0 cm), braking to stop at 4.0 cm', '[SAFETY] barrier OFF drone2: clear of its neighbours'], 20);
  assert.strictEqual(label(20), 'Braking for ID3');
  odom(m, 2, 24);
  assert.notStrictEqual(label(24), 'Braking for ID3');
  feed(m, ['[SAFETY] geofence profile ON drone2: 4 cm beyond the rest line, braking at 0.32 m/s2 to stop 10 cm further out'], 30);
  odom(m, 2, 30);
  assert.strictEqual(label(30), 'Limit: wall');
  feed(m, ['[SAFETY] boundary limit on drone2: its outward speed is cut by the geofence pyramid (stop 15 cm inside, now 10 cm inside), so it can stop inside (the faults are at 0 cm)'], 30);
  assert.strictEqual(label(30), 'Limit: wall + pyramid');
  odom(m, 2, 40);
  assert.strictEqual(label(40), 'Limit: wall');
  feed(m, ['[SAFETY] geofence profile OFF drone2: back inside the rest line'], 40);
  assert.notStrictEqual(label(40), 'Limit: wall');
  feed(m, ['[SAFETY] collision retreat: drone2 held 1.0 s against drone3 (0.31 m apart), hold point moves to (0.10, 0.00, 1.00)'], 45);
  odom(m, 2, 45);
  assert.strictEqual(label(45), 'Retreating');
  feed(m, ['WARN [SAFETY] move frozen: OFF_PATH: drone2 is 0.310 m from its planned path (> tol_path 0.30 m) (replan after 5.0 s)'], 50);
  odom(m, 2, 50);
  assert.strictEqual(label(50), 'Frozen OFF_PATH');
  feed(m, ['[SAFETY] freeze released: the cause cleared, the move group continues'], 51);
  assert.strictEqual(d.frozen, null);
  feed(m, ['WARN [SAFETY] move frozen: TOO_CLOSE: drone1 and drone2 are 0.250 m apart in xy (< d_stop 0.28 m) and less than dz_layer 0.30 m apart in z (replan after 5.0 s)'], 52);
  assert.deepStrictEqual([m.drones.get(1).frozen, d.frozen], ['TOO_CLOSE', 'TOO_CLOSE']);
  feed(m, ['WARN [SAFETY] freeze too long: move dropped'], 58);
  assert.strictEqual(d.frozen, null);
  feed(m, ['WARN [SAFETY] geofence: drone2 reached the stop line during the wave: the wave ends, all drones hover where they are'], 60);
  odom(m, 2, 60);
  assert.deepStrictEqual([label(60), m.swarm.notice.level], ['Limit: wall', 'caution']);
  assert.match(m.swarm.notice.text, /^geofence: drone2 reached the stop line/);
});

test('drones too close: both are warned, they land, and it stays shown until they are ready again', () => {
  const m = fresh();
  const events = [];
  m.sink = { state() {}, odom() {}, track() {}, raw() {}, event: (...e) => events.push(e) };
  const [a, b] = [m.drones.get(1), m.drones.get(2)];
  m.onFcu(1, { connected: true, armed: true }, 10);
  odom(m, 1, 10);
  feed(m, ['ERROR [SAFETY] PROXIMITY: drone1 and drone2 are 24.0 cm apart (limit 30 cm): landing',
    'ERROR drone1: LANDING due to PROXIMITY: 24.0 cm from drone2', '[FSM] drone1: HOVER -> LANDING (PROXIMITY: 24.0 cm from drone2)',
    'ERROR drone2: LANDING due to PROXIMITY: 24.0 cm from drone1', '[FSM] drone2: HOVER -> LANDING (PROXIMITY: 24.0 cm from drone1)']);
  assert.deepStrictEqual(a.proximity, { t: 10, other: 2, cm: 24, limitCm: 30 });
  assert.strictEqual(b.proximity.other, 1);
  assert.deepStrictEqual([m.status(a, 10).level, m.status(a, 10).label], ['critical', 'Too close to ID2']);
  assert.strictEqual(m.swarm.notice.text, 'drone1 and drone2 too close: 24.0 cm (limit 30 cm), landing');
  assert.deepStrictEqual(m.alerts(a, 10).map((x) => [x.kind, x.level]), [['proximity', 'critical'], ['landing', 'critical']]);
  assert.deepStrictEqual([a.landing.code, a.landing.reason], ['PROXIMITY', 'PROXIMITY: 24.0 cm from drone2']);
  assert.deepStrictEqual(events, [[1, 'PROXIMITY', '24.0 cm from drone2'], [2, 'PROXIMITY', '24.0 cm from drone1']]);
  feed(m, ['[FSM] drone1: LANDING -> LANDED (disarmed)'], 15);
  assert.ok(a.proximity);
  feed(m, ['[FSM] drone1: LANDED -> READY_DISARMED (reconnected)'], 20);
  assert.deepStrictEqual([a.proximity, a.landing], [null, null]);
  assert.deepStrictEqual(m.alerts(a, 20), []);
  assert.ok(b.proximity);
  m.resetController();
  assert.strictEqual(b.proximity, null);
});

test('the geofence pyramid fault and a landing the controller decides on', () => {
  const m = fresh();
  const d = m.drones.get(3);
  odom(m, 3, 10);
  feed(m, ['WARN [SAFETY] FAULT drone3: GEOFENCE_PYRAMID (detected by the odometry position: (1.00, 0.00, 2.90) m is 0.05 m outside the geofence pyramid)']);
  assert.deepStrictEqual([m.status(d, 10).level, m.status(d, 10).label], ['critical', 'Fault GEOFENCE_PYRAMID']);
  feed(m, ['ERROR drone3: LANDING due to GEOFENCE_PYRAMID (fault persisted)'], 14);
  assert.deepStrictEqual([d.landing.code, d.landing.reason], ['GEOFENCE_PYRAMID', 'GEOFENCE_PYRAMID (fault persisted)']);
  assert.deepStrictEqual([m.swarm.notice.text, m.swarm.notice.level], ['drone3 landing: GEOFENCE_PYRAMID (fault persisted)', 'critical']);
  assert.deepStrictEqual(m.alerts(d, 14).map((x) => x.kind), ['fault', 'landing']);
});

test('display warnings: data age, off path, roll', () => {
  const m = fresh();
  const d = m.drones.get(4);
  odom(m, 4, 10);
  assert.strictEqual(m.status(d, 10.25).label, 'Data age 0.25 s');
  assert.strictEqual(m.status(d, 12).level, 'critical');
  track(m, 4, 10, 0.164);
  assert.strictEqual(m.status(d, 10).label, 'Off path 16.4 cm');
  for (const passing of ['TAKING_OFF', 'LANDING']) { // the set point is far away by design
    const was = d.flight;
    d.flight = passing;
    assert.notStrictEqual(m.status(d, 10).label, 'Off path 16.4 cm');
    d.flight = was;
  }
  track(m, 4, 10, 0.02);
  assert.strictEqual(m.status(d, 10).label, 'On path');
  odom(m, 4, 10, 13);
  assert.strictEqual(m.status(d, 10).label, 'Roll over limit');
});

test('refused commands become a notice, a controller restart clears everything', () => {
  const m = fresh();
  feed(m, ['WARN TAKEOFF refused: swarm is in PREFLIGHT, TAKEOFF needs ARMED']);
  assert.match(m.swarm.notice.text, /^TAKEOFF refused/);
  feed(m, ['queued: LAND (runs once the swarm is back in HOVER)']);
  assert.deepStrictEqual(m.swarm.queued, ['LAND']);
  feed(m, ['[STATE] >>> INIT STARTED   t=0.00 s']);
  assert.strictEqual(m.swarm.state, 'INIT');
  assert.deepStrictEqual(m.swarm.queued, []);
});

test('accuracy test: camera against the drone mocap body, eval error preferred', () => {
  const m = new DW.Model({ ...DW.config, kind: 'vision', drones: [2], bodyOffset: [0.1, 0, 0] }, DW.limits);
  m.connected = true;
  const d = m.drones.get(2);
  assert.strictEqual(m.phase(10).detail, 'Waiting for the mocap');
  // body turned 90 degrees about z: the offset along its x axis points along y
  const a = Math.PI / 4;
  m.onMocapVelocity(2, { twist: { linear: { x: 0.3, y: 0.4, z: 0 } } }, 10);
  m.onMocapPose(2, { pose: { position: { x: 0.1, y: 0.1, z: 1 }, orientation: { x: 0, y: 0, z: Math.sin(a), w: Math.cos(a) } } }, 10);
  assert.ok(Math.abs(d.truth.x - 0.1) < 1e-9 && Math.abs(d.truth.y - 0.2) < 1e-9);
  assert.ok(Math.abs(d.truth.speed - 0.5) < 1e-9);
  m.onCamera(10);
  m.onFcu(2, { connected: true, armed: false }, 10);
  odom(m, 2, 10); // 0.1, 0.2, 1
  assert.ok(m.errorCm(d, 10) < 1e-6);
  assert.strictEqual(m.status(d, 10).label, 'Matches mocap');
  assert.strictEqual(m.phase(10).detail, 'Camera against mocap · latest values');
  m.onEvalError(2, { vector: { x: 0.06, y: 0.08, z: 0 } }, 10);
  assert.ok(Math.abs(m.errorCm(d, 10) - 10) < 1e-9);
  assert.strictEqual(m.status(d, 10).label, 'Off mocap 10.0 cm');
  assert.strictEqual(m.phase(10).detail, 'Camera against mocap · eval running');
  m.onFcu(2, { connected: true, armed: true }, 10);
  assert.strictEqual(m.status(d, 10).level, 'critical');
  assert.strictEqual(m.ongoing(), 'Accuracy test · no flight');
});

test('a silent controller and a disarm it cannot report are shown', () => {
  const m = fresh();
  const d = m.drones.get(1);
  feed(m, ['[FSM] drone1: TAKING_OFF -> HOVER (steady)', '[FSM] TAKING_OFF -> HOVER (every drone steady at h)'], 10);
  m.onFcu(1, { connected: true, armed: true }, 10);
  odom(m, 1, 10);
  track(m, 1, 10, 0.01);
  assert.strictEqual(m.controllerSilent(10.5), false);
  m.onFcu(1, { connected: true, armed: true }, 13);
  odom(m, 1, 13);
  assert.strictEqual(m.controllerSilent(13), true);
  assert.strictEqual(m.status(d, 13).label, 'No controller');
  m.onFcu(1, { connected: true, armed: false }, 13);
  assert.strictEqual(m.status(d, 13).label, 'Disarmed');
  m.resetController();
  m.onFcu(1, { connected: true, armed: true }, 13);
  assert.strictEqual(m.status(d, 13).label, 'Armed, no state');
});

test('the camera view: edge warning, return to the origin, back again', () => {
  const m = fresh();
  feed(m, ['camera view force field ON: usable view at z = 1.0 m is x -1.65..1.91, y -1.24..0.70 m (picture shrunk by 90 px); field 35 cm wide'], 10);
  assert.strictEqual(m.swarm.cameraView, true);
  const d = m.drones.get(2);
  feed(m, ['[SAFETY] camera view: drone2 is at the edge of the usable view (4 cm inside): its outward speed is cut, the force field pushes it back in'], 10);
  assert.strictEqual(m.limitedBy(d, 11), 'camera view');
  assert.strictEqual(m.limitedBy(d, 60), '');
  feed(m, ['[SAFETY] camera view: drone2 has been 0.20 m outside the usable view for 1.0 s (at 2.10, 0.00, 1.00): RETURN TO ORIGIN (0.00, 0.00), the mission for this drone is overridden until it is back'], 20);
  assert.ok(m.alerts(d, 40).some((a) => a.kind === 'view' && a.level === 'critical'));
  odom(m, 2, 40);
  assert.strictEqual(m.status(d, 40).label, 'Returning to origin');
  feed(m, ['[SAFETY] camera view: drone2 is back at the origin (0.10 m from the origin, 0.50 m inside the view): the mission has it back'], 41);
  assert.strictEqual(d.viewReturn, null);
  feed(m, ['camera view force field OFF: enabled in config/safety.yaml, but no camera pose was loaded (swarm_control.launch.py cameras_file:=...)'], 42);
  assert.strictEqual(m.swarm.cameraView, false);
});

test('the SPREAD stage before planning is shown, with its shape', () => {
  const m = fresh();
  feed(m, [
    '[FSM] HOVER -> FORMATION_MAKING_CIRCLE (FORMATION command)',
    '[SPREAD] starts too close for the planner (closest drone1-drone2, margin 0.010 m < ds 0.050 m): pushed apart',
    '[STAGE] FORMATION_MAKING_CIRCLE: SPREAD (4 drones, shape circle)',
  ]);
  assert.deepStrictEqual([m.swarm.stage, m.swarm.formation], ['SPREAD', 'circle']);
  assert.match(m.swarm.notice.text, /pushed apart/);
  feed(m, ['[STAGE] FORMATION_MAKING_CIRCLE: SPREAD -> PLANNING (starts clear)']);
  assert.strictEqual(m.swarm.stage, 'PLANNING');
});

test('an aborted formation move leaves no formation', () => {
  const m = fresh();
  feed(m, ['[FSM] HOVER -> FORMATION_MAKING_LINEAR (FORMATION command)',
    '[STAGE] FORMATION_MAKING_LINEAR: PLANNING (4 drones, shape line)']);
  assert.strictEqual(m.swarm.shape, 'line');
  feed(m, ['WARN formation aborted: drone1 is faulty (the others hold where they are)',
    '[FSM] FORMATION_MAKING_LINEAR -> HOVER (fault in formation)']);
  assert.deepStrictEqual([m.swarm.state, m.swarm.shape], ['HOVER', null]);
});

// ---------------------------------------------------------------- a lost controller, events

const flying = () => {
  const m = fresh();
  feed(m, ['[FSM] ARMED -> TAKING_OFF (TAKEOFF command)', '[FSM] drone1: TAKING_OFF -> HOVER (take-off finished)', '[FSM] TAKING_OFF -> HOVER (take-off finished)']);
  m.connected = true;
  return m;
};

test('a controller that goes away leaves the last states, marked as lost', () => {
  const m = flying();
  const d = m.drone(1);
  assert.strictEqual(m.swarm.state, 'HOVER');
  m.lose('controller', 50);
  assert.strictEqual(m.swarm.state, 'HOVER', 'what was known stays');
  assert.strictEqual(d.flight, 'HOVER');
  const st = m.status(d, 50);
  assert.deepStrictEqual([st.level, st.label], ['critical', 'Controller lost']);
  assert.ok(m.events.some((e) => e.text.includes('controller is lost')));
  // it speaks again: no longer lost
  feed(m, ['[STATUS] swarm HOVER  t=40.2 s  (in state 3.1 s)']);
  assert.strictEqual(m.swarm.lost, null);
  // a controller that was never there leaves nothing to keep
  const none = fresh();
  none.lose('controller', 1);
  assert.strictEqual(none.swarm.lost, null);
});

test('a flying drone is red when the page loses the connection, a drone on the ground is just disconnected', () => {
  const m = flying();
  m.connected = false;
  m.lose('connection', 60);
  assert.deepStrictEqual([m.status(m.drone(1), 60).level, m.status(m.drone(1), 60).label], ['critical', 'No link to the page']);
  m.drone(1).flight = 'READY_ARMED';
  assert.strictEqual(m.status(m.drone(1), 60).level, 'idle');
  // after a reconnect the controller is asked where it is
  m.needsStatus = true;
  feed(m, ['[STATUS] swarm HOVER  t=1.0 s  (in state 3.1 s)']);
  assert.strictEqual(m.needsStatus, false);
});

test('refusals and faults are kept in the list of events', () => {
  const m = flying();
  feed(m, ['ERROR WAVE refused: no formation (FORMATION <n> circle|line first)', 'ERROR KILL: drone1 disarmed (F2_EMERGENCY_STOP, KILL command)']);
  assert.deepStrictEqual(m.events.map((e) => e.level), ['critical', 'critical']);
  assert.match(m.events[0].text, /WAVE refused/);
  assert.match(m.events[1].text, /D1: killed/);
  assert.strictEqual(m.swarm.notice.hold, 15, 'a refusal stays in the header long enough to be read');
  // the same text again at once is one entry
  feed(m, ['ERROR WAVE refused: no formation (FORMATION <n> circle|line first)']);
  const n = m.events.length;
  feed(m, ['ERROR WAVE refused: no formation (FORMATION <n> circle|line first)']);
  assert.strictEqual(m.events.length, n);
});

test('the kills of the checklist\'s abort test leave the drones as in pre-flight', () => {
  const m = fresh();
  feed(m, ['[FSM] PREFLIGHT -> ARMING (ARM command)', '[FSM] drone1: READY_DISARMED -> READY_ARMED (arm accepted)']);
  m.quiet = true; // the test runs
  feed(m, ['ERROR KILL: drone1 disarmed (F2_EMERGENCY_STOP, KILL command)', '[FSM] drone1: READY_ARMED -> READY_DISARMED (KILL)',
    '[FSM] ARMED -> PREFLIGHT (KILL command)', '        issues         : drone1 F2_EMERGENCY_STOP (KILL_SWITCH)']);
  const d = m.drone(1);
  assert.deepStrictEqual([d.fault, d.flight], ['NONE', 'READY_DISARMED']);
  assert.notStrictEqual(m.status(d, 10).label, 'Killed');
  assert.ok(!m.events.some((e) => /killed/.test(e.text)), 'no abort in the list of events');
  // a later ARM prints the latched kill again: it does not paint the drone red
  m.quiet = false;
  feed(m, ['[STATE] >>> ARMING STARTED   t=70.00 s', '        issues         : drone1 F2_EMERGENCY_STOP (KILL_SWITCH)']);
  assert.strictEqual(d.fault, 'NONE');
  // a real abort is shown
  feed(m, ['ERROR KILL: drone1 disarmed (F2_EMERGENCY_STOP, KILL command)']);
  assert.strictEqual(d.fault, 'F2_EMERGENCY_STOP');
});

test('settle: an error shows only after tShowS, known constant ones at once', () => {
  const m = fresh();
  const d = m.drones.get(4);
  const ok = { level: 'ok', label: 'On path', text: 'On path' };
  const bad = { level: 'caution', label: 'Off path 20.0 cm', text: 'Off path 20.0 cm' };
  assert.strictEqual(DW.config.tShowS, 1);
  assert.strictEqual(m.settle(d, ok, 0), ok);
  assert.strictEqual(m.settle(d, bad, 1), ok); // just started: still the good status
  assert.strictEqual(m.settle(d, bad, 1.6), ok);
  assert.strictEqual(m.settle(d, ok, 1.8), ok); // gone before a second: never shown
  assert.strictEqual(m.settle(d, bad, 2), ok); // and the clock starts again
  assert.strictEqual(m.settle(d, bad, 3.01), bad); // persistent for 1 s: shown
  const killed = { level: 'critical', label: 'Killed', text: 'Killed' };
  assert.strictEqual(m.settle(d, ok, 4), ok);
  assert.strictEqual(m.settle(d, killed, 4.01), killed); // kill: at once
  const low = { level: 'caution', label: 'Low battery', text: 'Low battery' };
  assert.strictEqual(m.settle(d, ok, 5), ok);
  assert.strictEqual(m.settle(d, low, 5.01), low);
});
