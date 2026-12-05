// The pre-flight checklist. Steps run in order. A step with live data checks itself: it passes once its check has held
// for a moment, and stops the run (Failed, with the reason) if it has not passed within its time limit. A step that
// has passed is checked all the time and fails again when its data goes bad (a step with `keep`: when it has been
// bad that many seconds; the position step also gets a wider limit once passed). The other steps are ticked by the
// operator, who can also hold the run. Only the abort test sends anything: when the operator starts it, it arms the
// drones, reads every sensor of every drone together for a few seconds, aborts (disarms) and checks that every drone is
// disarmed. If the sensors gave readings no standing drone can give, the test fails after the disarm and the operator
// may force it to continue. No DOM here (tested with node).
(function (root) {
  const DW = (root.DW = root.DW || {});

  const SETTLE_S = 0.6; // a check has to hold this long before its step passes
  const WAIT_S = 6; // a check that has not passed after this long stops the run (a step may set its own `wait`)
  const GAP_S = 2; // not updated for this long (another screen was open): the clocks of the running step start again
  // the abort test
  const ARM_WAIT_S = 6; // every drone has to report armed within this (the controller's arm_timeout is 5 s)
  // armed this long with every sensor read (config.checklist.sensors.senseS), then abort
  const DISARM_WAIT_S = 5; // every drone has to report disarmed within this after the abort
  const REPEATS_S = 0.8; // app.js sends KILL again 0.2 and 0.5 s after the first

  const range = (ids) => DW.droneRange(ids);
  const wrap = (a) => ((a + 540) % 360) - 180; // an angle difference in degrees, -180 to 180
  const names = (list) => list.map((d) => `D${d.id}`).join(', ');
  const idsOf = (list) => list.map((d) => d.id);

  // ---------------------------------------------------------------- the sensor check

  // Every sensor of every drone read together over [from, now]: position messages (yaw, roll and pitch rates, tilt, speed,
  // jumps), the IMU (angular rate, length of the acceleration) and the battery voltage. Returns the drones' problems as
  // [{ id, kind, text }], one per drone and kind. final = the time is up: too few messages is a problem too (before that
  // only a reading that is not possible counts, so the drones are disarmed at once).
  function sensorProblems(model, from, now, final) {
    const L = model.config.checklist.sensors;
    const out = [];
    for (const d of model.drones.values()) {
      const add = (kind, text) => { if (!out.some((p) => p.id === d.id && p.kind === kind)) out.push({ id: d.id, kind, text: `D${d.id}: ${text}` }); };
      const odom = d.actual.filter((p) => p.t >= from - 1e-6 && p.t <= now + 1e-6);
      const imu = d.imuLog.filter((p) => p.t >= from - 1e-6 && p.t <= now + 1e-6);
      const bad = (v) => !Number.isFinite(v);
      if (odom.some((p) => ['x', 'y', 'z', 'roll', 'pitch', 'yaw', 'speed'].some((k) => bad(p[k])))) add('odom', 'position data is not a number');
      for (let i = 1; i < odom.length; i++) {
        const a = odom[i - 1];
        const b = odom[i];
        const dt = b.t - a.t;
        if (dt < 0.04) continue;
        const yaw = Math.abs(wrap(b.yaw - a.yaw)) / dt;
        const tilt = Math.max(Math.abs(wrap(b.roll - a.roll)), Math.abs(wrap(b.pitch - a.pitch))) / dt;
        if (yaw > L.yawRateDps) add('yaw', `yaw changes at ${Math.round(yaw)} °/s (limit ${L.yawRateDps})`);
        if (tilt > L.tiltRateDps) add('tiltrate', `roll or pitch changes at ${Math.round(tilt)} °/s (limit ${L.tiltRateDps})`);
        const jump = Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
        if (jump > L.jumpM) add('jump', `position jumps ${jump.toFixed(2)} m between two messages (limit ${L.jumpM})`);
      }
      const tilt = Math.max(0, ...odom.map((p) => Math.max(Math.abs(p.roll), Math.abs(p.pitch))));
      if (tilt > L.tiltDeg) add('tilt', `tilted ${Math.round(tilt)}° on the ground (limit ${L.tiltDeg})`);
      const speed = Math.max(0, ...odom.map((p) => p.speed));
      if (speed > L.speedMps) add('speed', `moves at ${speed.toFixed(1)} m/s on the ground (limit ${L.speedMps})`);
      if (imu.some((p) => ['gx', 'gy', 'gz', 'ax', 'ay', 'az'].some((k) => bad(p[k])))) add('imu', 'IMU data is not a number');
      const gyro = Math.max(0, ...imu.map((p) => Math.max(Math.abs(p.gx), Math.abs(p.gy), Math.abs(p.gz))));
      if (gyro > L.gyroDps) add('gyro', `gyro reads ${Math.round(gyro)} °/s (limit ${L.gyroDps})`);
      const lengths = imu.map((p) => Math.hypot(p.ax, p.ay, p.az)).filter(Number.isFinite);
      const lo = Math.min(Infinity, ...lengths);
      const hi = Math.max(-Infinity, ...lengths);
      if (lengths.length && (lo < L.accelMin || hi > L.accelMax)) {
        add('accel', `accelerometer reads ${(lo < L.accelMin ? lo : hi).toFixed(1)} m/s² at rest (expected ${L.accelMin} to ${L.accelMax})`);
      }
      const volts = d.battery && d.battery.voltage > 0 && now - d.battery.t <= 1.5 ? d.battery.voltage : null; // the battery is sent about twice a second
      if (volts !== null && (volts < L.voltMin || volts > L.voltMax)) add('volt', `battery reads ${volts.toFixed(1)} V (expected ${L.voltMin} to ${L.voltMax})`);
      if (final) {
        if (odom.length < L.minOdom) add('nodata', `only ${odom.length} position messages in ${L.senseS} s (need ${L.minOdom})`);
        if (imu.length < L.minImu) add('noimu', `only ${imu.length} IMU messages in ${L.senseS} s (need ${L.minImu})`);
        if (volts === null) add('novolt', 'no battery voltage');
      }
    }
    return out;
  }

  // ---------------------------------------------------------------- the steps

  // each check(model, now, ctx) -> { ok, detail, bad }: detail is shown when passed, or says what is missing; bad
  // lists the drones that are the reason. { ask, detail, accepted }: nothing to test, the operator has to accept what
  // the detail says. A failed check may carry accept: { detail, accepted }: when its time is up the operator is asked
  // (detail) whether the error is acceptable, instead of the run stopping; once confirmed it passes (accepted) for as
  // long as the check fails only in that way. action: the label of the button that runs a failed step again.
  function steps(config) {
    const mocap = !config.camera;
    const all = (m) => [...m.drones.values()];
    const count = (m, good) => {
      const list = all(m);
      const bad = list.filter((d) => !good(d));
      return { ok: bad.length === 0, bad, n: list.length - bad.length, of: list.length };
    };
    const fcuFresh = (m, d, now) => Boolean(d.fcu) && d.fcu.connected && now - d.fcu.t <= Math.max(m.limits.linkTimeoutS, 1.5);
    const odomFresh = (m, d, now) => m.connected && m.odomAge(d, now) <= m.config.noDataS;
    const offline = { ok: false, detail: 'The page is not connected to rosbridge', bad: [] };

    return [
      { id: 'arena', title: 'Arena clear of people', sub: 'Operator visual', manual: true },
      { id: 'props', title: 'Propeller check', sub: 'Check all drones', manual: true },
      {
        id: 'controller', title: 'Connection with controller', sub: 'Swarm controller on the laptop', action: 'Reconnect', wait: 8,
        check: (m, now, ctx) => {
          if (!m.connected) return offline;
          if (ctx.controllerUp === true) {
            return { ok: true, detail: `${m.config.controllerNode}${m.swarm.state ? ` | ${m.swarm.state}` : ''}` };
          }
          return {
            ok: false,
            detail: ctx.controllerUp === false ? 'Swarm controller not running: start ./docker/scripts/swarm_controller.sh'
              : 'No answer about the swarm controller yet',
          };
        },
      },
      {
        id: 'drones', title: 'Connection with drones', sub: 'Drone state messages', action: 'Retry pairing',
        check: (m, now) => {
          if (!m.connected) return offline;
          const c = count(m, (d) => fcuFresh(m, d, now));
          return { ok: c.ok, detail: c.ok ? `${c.n} / ${c.of} paired` : `No link: ${names(c.bad)}`, bad: idsOf(c.bad) };
        },
      },
      {
        id: 'battery', title: 'Battery OK', sub: 'No drone reports a low battery',
        check: (m, now) => {
          if (!m.connected) return offline;
          const c = count(m, (d) => fcuFresh(m, d, now) && !d.fcu.low_battery);
          if (c.ok) {
            // the voltage each drone reports (one decimal); the lowest one is shown when they differ
            const volts = all(m).map((d) => (d.battery && d.battery.voltage > 0 ? d.battery.voltage : null));
            const known = volts.filter((v) => v !== null);
            const shown = known.length ? `${Math.min(...known).toFixed(1)}V` : 'no voltage reading';
            return { ok: true, detail: `${range(config.drones)} battery OK - ${shown}` };
          }
          const low = c.bad.filter((d) => fcuFresh(m, d, now));
          const unknown = c.bad.filter((d) => !fcuFresh(m, d, now));
          const why = [low.length && `Low battery: ${names(low)}`, unknown.length && `No battery state: ${names(unknown)}`];
          return { ok: false, detail: why.filter(Boolean).join('. '), bad: idsOf(c.bad) };
        },
      },
      mocap ? {
        id: 'camera', title: 'Connection with mocap feed', sub: 'Motion capture positions', wait: 8,
        check: (m, now) => {
          if (!m.connected) return offline;
          const c = count(m, (d) => odomFresh(m, d, now));
          return { ok: c.ok, detail: c.ok ? `Mocap | ${c.n} / ${c.of} bodies` : `No position: ${names(c.bad)}`, bad: idsOf(c.bad) };
        },
      } : {
        id: 'camera', title: 'Connection with camera feed', sub: 'Overhead tracking camera', action: 'Retry camera', wait: 8,
        check: (m, now, ctx) => {
          if (!m.connected) return offline;
          const ok = m.cameraFps(now) > 0;
          const size = ctx.cameraInfo && ctx.cameraInfo.width ? ` | ${ctx.cameraInfo.width}×${ctx.cameraInfo.height}` : '';
          return { ok, detail: ok ? `${config.camera.name} | ${Math.round(m.cameraFps(now))} fps${size}` : `No picture from ${config.camera.name}` };
        },
      },
      {
        id: 'lock', title: 'Stable position fix', sub: 'Every position holds still', wait: 8, keep: config.checklist.jitterKeepS,
        check: (m, now, ctx, seen) => {
          if (!m.connected) return offline;
          // a step that has passed is held to a wider limit: a reading at the limit does not flip it back and forth
          const lim = m.config.checklist.jitterCm * (seen ? m.config.checklist.jitterHoldFactor : 1);
          const jitter = new Map(all(m).map((d) => [d.id, m.jitterCm(d, now)]));
          const c = count(m, (d) => jitter.get(d.id) !== null && jitter.get(d.id) < lim);
          if (c.ok) return { ok: true, detail: `${c.n} / ${c.of} stable | jitter ${Math.max(...jitter.values()).toFixed(1)} cm` };
          const moving = c.bad.filter((d) => jitter.get(d.id) !== null);
          const unknown = c.bad.filter((d) => jitter.get(d.id) === null);
          const steadiness = moving.map((d) => `D${d.id} moves ${jitter.get(d.id).toFixed(1)} cm`).join(', ');
          const why = [moving.length && `Not steady: ${steadiness} (limit ${lim} cm)`,
            unknown.length && `No steady position yet: ${names(unknown)}`];
          const out = { ok: false, detail: why.filter(Boolean).join('. '), bad: idsOf(c.bad) };
          // every drone has a position, only the jitter is over the limit: after the time limit the operator is asked
          // whether that error is acceptable, instead of the run stopping
          if (!unknown.length) {
            out.accept = {
              detail: `Over the limit of ${lim} cm: ${steadiness}. Accept this error and continue?`,
              accepted: `Accepted by operator: ${steadiness} (limit ${lim} cm)`,
            };
          }
          return out;
        },
      },
      { id: 'failsafe', title: 'Fail safe test', sub: 'Link loss → auto-land triggers', manual: true },
      {
        id: 'abort', title: 'Arm, sensor and abort test', test: true, action: 'Run test again',
        sub: `Arms, reads every sensor for ${config.checklist.sensors.senseS} s, aborts and checks that every drone disarms`,
      },
    ];
  }

  // ---------------------------------------------------------------- the run

  class Checklist {
    // actions: { arm(): sends ARM, false if it could not; abort(): sends the abort to every drone }
    constructor(config, actions = {}) {
      this.actions = actions;
      this.test = null; // the abort test while it runs: { id, phase, since, failure }
      this.steps = steps(config);
      this.senseS = config.checklist.sensors.senseS;
      this.resets = -1; // how often the operator pressed Reset
      this.reset();
    }

    reset() {
      this.resets += 1;
      this.started = false; // Run was pressed: passed steps are checked all the time
      this.running = false; // the first open step is being checked, or waits for the operator
      this.cancel(); // a running abort test disarms first
      this.tested = new Map(); // the abort test once it has passed or been forced: id -> detail
      this.forceable = new Map(); // a test that failed only on its sensor readings, drones disarmed: id -> { detail, accepted }
      this.testDetail = ''; // why it failed
      this.confirmed = new Set(); // steps ticked by the operator
      this.seen = new Set(); // steps that have passed: they stay checked
      this.stop = null; // { id, why: 'held' | 'timeout' }: the step that stopped the run
      this.tries = {}; // how often each step was run again
      this.clock = null; // { id, since, okSince } of the step being checked
      this.dips = new Map(); // id -> since when a passed step (one with `keep`) has been failing
      this.last = -Infinity; // time of the last update
      this.results = this.steps.map(() => ({ status: 'pending', detail: '' }));
    }

    // Run or Resume: a failed or held step is run again
    run() {
      const step = this.next ? this.steps[this.next - 1] : null;
      if (step && this.rerun(step.id)) return;
      this.started = true;
      this.running = true;
    }

    // runs a failed or held step again, then carries on from there
    rerun(id) {
      const i = this.steps.findIndex((s) => s.id === id);
      if (i < 0 || !['fail', 'held'].includes(this.results[i].status)) return false;
      this.seen.delete(id);
      this.confirmed.delete(id); // an accepted error is asked about again
      this.forceable.delete(id);
      if (this.stop && this.stop.id === id) this.stop = null;
      this.tries[id] = (this.tries[id] || 0) + 1;
      this.clock = null;
      this.dips.delete(id);
      this.running = true;
      return true;
    }

    // ticks a step that is waiting for the operator
    confirm(id) {
      if (!this.waitsForOperator(id)) return false;
      if (this.steps.find((s) => s.id === id).test) {
        if (this.test) return false;
        this.test = { id, phase: 'start', since: 0, failure: '' };
        return true;
      }
      this.confirmed.add(id);
      return true;
    }

    // the operator forces a test that failed on its sensor readings to count as passed (the drones are disarmed)
    force(id) {
      const f = this.forceable.get(id);
      if (!f || !this.stop || this.stop.id !== id) return false;
      this.tested.set(id, f.accepted);
      this.forceable.delete(id);
      this.stop = null;
      return true;
    }

    // true while the abort test runs: the page stays on this screen and keeps calling tick()
    get testing() {
      return Boolean(this.test);
    }

    // stops a running test; drones it may have armed are disarmed
    cancel() {
      const t = this.test;
      this.test = null;
      if (t && (t.phase === 'arming' || t.phase === 'armed') && this.actions.abort) this.actions.abort();
    }

    // one step of the abort test (safe to call often). ctx: { controllerUp }
    tick(model, now, ctx = {}) {
      const t = this.test;
      if (!t) return;
      const list = [...model.drones.values()];
      const swarm = model.swarm.state;
      const said = (d, after) => Boolean(d.fcu) && d.fcu.connected && d.fcu.t > after; // a state message newer than `after`
      const end = (passed, detail, force = null) => {
        this.test = null;
        if (passed) this.tested.set(t.id, detail);
        else {
          if (force) this.forceable.set(t.id, force);
          this.testDetail = detail;
          this.stop = { id: t.id, why: 'timeout' };
          this.running = false;
        }
      };
      const abort = (failure) => {
        Object.assign(t, { phase: 'disarming', since: now, failure });
        this.actions.abort();
      };
      if (t.phase === 'start') {
        const unready = list.filter((d) => !(d.fcu && d.fcu.connected && now - d.fcu.t <= 1.5 && !d.fcu.armed));
        const why = !model.connected ? 'The page is not connected' : ctx.controllerUp === false ? 'The swarm controller is not running'
          : swarm !== 'PREFLIGHT' ? `The swarm is not in pre-flight (${swarm || 'no state yet'})`
            : unready.length ? `Not linked and disarmed: ${names(unready)}` : '';
        if (why) end(false, `${why}. Nothing was sent`);
        else if (!this.actions.arm || !this.actions.arm()) end(false, 'ARM could not be sent');
        else Object.assign(t, { phase: 'arming', since: now });
        return;
      }
      if (!model.connected) {
        end(false, t.phase === 'disarming' ? 'Connection lost after the abort: check that every drone is disarmed'
          : 'Connection lost during the test: drones may be armed. Use the KILL pane of ./docker/scripts/swarm_commands.sh');
        return;
      }
      // someone commanded a flight during the test: cutting the motors now could drop drones
      if (t.phase !== 'disarming' && (swarm === 'TAKING_OFF' || swarm === 'LANDING' || DW.flown(swarm))) {
        end(false, 'A flight was commanded during the test: the page sends nothing more. Use Abort or the KILL pane');
        return;
      }
      if (t.phase === 'arming') {
        const waiting = list.filter((d) => !(said(d, t.since) && d.fcu.armed));
        if (!waiting.length) Object.assign(t, { phase: 'armed', since: now });
        else if (now - t.since >= ARM_WAIT_S) {
          const note = model.swarm.notice && model.swarm.notice.t >= t.since ? ` Controller: ${model.swarm.notice.text}.` : '';
          abort(`Did not arm: ${names(waiting)}.${note}`);
        }
      } else if (t.phase === 'armed') {
        // every sensor of every drone, together: a reading no standing drone can give disarms them at once
        const S = model.config.checklist.sensors;
        const done = now - t.since >= S.senseS - 1e-6;
        const found = sensorProblems(model, t.since, now, done);
        if (found.length) {
          t.sensors = found.map((p) => p.text);
          abort('');
        } else if (done) abort('');
      } else {
        const armed = list.filter((d) => !(said(d, t.since) && !d.fcu.armed));
        const controllerArmed = swarm === 'ARMING' || swarm === 'ARMED';
        // the abort repeats its command for half a second: the test ends only after that
        if (!armed.length && !controllerArmed && now - t.since >= REPEATS_S) {
          const S = model.config.checklist.sensors;
          if (t.failure) end(false, `${t.failure} Aborted: every drone reports disarmed`);
          else if (t.sensors) {
            const why = t.sensors.join('; ');
            end(false, `Sensor readings out of range: ${why}. Aborted: every drone reports disarmed`,
              { detail: why, accepted: `Forced by the operator: ${why}` });
          } else end(true, `Armed; sensors read for ${S.senseS} s, no value out of range; aborted: ${list.length} / ${list.length} disarmed in ${(now - t.since).toFixed(1)} s`);
        } else if (now - t.since >= DISARM_WAIT_S) {
          end(false, armed.length ? `Not confirmed disarmed: ${names(armed)}. Use the KILL pane of ./docker/scripts/swarm_commands.sh`
            : `Every drone is disarmed, but the controller still says ${swarm}`);
        }
      }
    }

    // what the running test is doing
    testText(now) {
      const t = this.test;
      if (!t) return '';
      if (t.phase === 'armed') return `Armed: reading every sensor, aborting in ${Math.max(0, this.senseS - (now - t.since)).toFixed(1)} s`;
      return t.phase === 'disarming' ? 'Abort sent: checking that every drone is disarmed' : 'Arming the drones';
    }

    // the operator holds the run at a step that waits for a tick
    hold(id) {
      if (!this.waitsForOperator(id)) return false;
      this.stop = { id, why: 'held' };
      this.running = false;
      return true;
    }

    waitsForOperator(id) {
      const i = this.steps.findIndex((s) => s.id === id);
      return this.running && i >= 0 && this.results[i].status === 'confirm';
    }

    // status of every step: pending | waiting (being checked) | confirm (for the operator) | pass | fail | held
    update(model, now, ctx) {
      if (!this.started) return this.results;
      this.tick(model, now, ctx);
      if (now - this.last > GAP_S) {
        this.clock = null;
        this.dips.clear();
      }
      this.last = now;
      let open = false; // a step before this one has not passed
      this.results = this.steps.map((step) => {
        const current = !open;
        const seen = this.seen.has(step.id);
        if (!current && !seen) return { status: 'pending', detail: '' };
        const out = this.check(step, model, now, ctx, current, seen);
        if (out.status === 'pass') this.seen.add(step.id);
        else open = true;
        return out;
      });
      if (!open) this.running = false;
      return this.results;
    }

    // one step: current = it is the first open one; seen = it has passed before
    check(step, model, now, ctx, current, seen) {
      if (step.test) {
        if (this.test) return { status: 'waiting', detail: this.testText(now) };
        if (this.tested.has(step.id)) return { status: 'pass', detail: this.tested.get(step.id) };
        if (current && this.stop !== null && this.stop.id === step.id) {
          this.running = false;
          const force = this.forceable.get(step.id);
          return this.stop.why === 'held' ? { status: 'held', detail: step.sub }
            : { status: 'fail', detail: this.testDetail, force: force ? force.detail : '' };
        }
        return { status: current && this.running ? 'confirm' : 'pending', detail: step.sub };
      }
      const r = step.manual ? null : step.check(model, now, ctx, seen);
      const stopped = current && this.stop !== null && this.stop.id === step.id;
      if (!r || r.ask) {
        if (this.confirmed.has(step.id)) return { status: 'pass', detail: r ? r.accepted : 'Confirmed by operator' };
        const detail = r ? r.detail : step.sub;
        if (stopped) {
          this.running = false;
          return { status: 'held', detail };
        }
        return { status: current && this.running ? 'confirm' : 'pending', detail };
      }
      const out = (status, detail = r.detail) => ({ status, detail, bad: r.ok ? [] : r.bad || [] });
      const accepted = !r.ok && Boolean(r.accept) && this.confirmed.has(step.id);
      if (accepted && (seen || (current && this.running))) return { status: 'pass', detail: r.accept.accepted, bad: [] };
      if (seen) { // passed before: it follows the data
        if (r.ok) {
          this.dips.delete(step.id);
          return out('pass');
        }
        // a step with `keep` fails again only when the data has been bad that long: a late message does not drop it
        if (step.keep) {
          if (!this.dips.has(step.id)) this.dips.set(step.id, now);
          const before = this.results[this.steps.indexOf(step)];
          if (before.status === 'pass' && now - this.dips.get(step.id) < step.keep - 1e-6) return { status: 'pass', detail: before.detail, bad: [] };
        }
        return out('fail');
      }
      if (stopped) {
        this.running = false;
        if (this.stop.why === 'held') return out('held');
        return out('fail', r.ok ? `Passes now: ${r.detail}` : r.detail);
      }
      if (!current || !this.running) return out('pending');
      if (!this.clock || this.clock.id !== step.id) this.clock = { id: step.id, since: now, okSince: null };
      const clock = this.clock;
      if (r.ok) {
        if (clock.okSince === null) clock.okSince = now;
        if (now - clock.okSince >= SETTLE_S - 1e-6) return out('pass');
      } else {
        clock.okSince = null;
        if (now - clock.since >= (step.wait || WAIT_S) - 1e-6) {
          if (r.accept) return out('confirm', r.accept.detail); // the operator decides; good data still passes it
          this.stop = { id: step.id, why: 'timeout' };
          this.running = false;
          return out('fail');
        }
      }
      return out('waiting');
    }

    get passed() {
      return this.results.filter((r) => r.status === 'pass').length;
    }

    get complete() {
      return this.passed === this.steps.length;
    }

    // number (1-based) of the first step that has not passed, 0 when all have
    get next() {
      return this.results.findIndex((r) => r.status !== 'pass') + 1;
    }
  }

  DW.sensorProblems = sensorProblems;
  DW.Checklist = Checklist;
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
