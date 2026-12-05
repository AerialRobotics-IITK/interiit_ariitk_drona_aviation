// What the page knows. Telemetry comes from topics; states, stages, faults and safety events come from the
// controller's own log lines on /rosout, so the page shows the same decisions as the terminal.
// All times are the browser's clock in seconds. No DOM here (tested with node).
(function (root) {
  const DW = (root.DW = root.DW || {});

  const GROUND = ['DISCONNECTED', 'NOT_READY', 'READY_DISARMED', 'LANDED'];
  const IMMEDIATE = /^(Killed|Fault|Crash|Disarmed|Low battery|Controller lost|Landing|Landed|Disconnected|No link to the page|Outside pyramid|Geofence)/;
  const PASSING = ['TAKING_OFF', 'LANDING']; // the set point is far from the drone by design: no "Off path" warning
  // states in which the controller flies the drones and publishes their tracking topic all the time
  const flown = (s) => Boolean(s) && (s === 'HOVER' || s === 'WAVE' || s.startsWith('FORMATION'));
  const HOLD = { collision: 3, boundary: 5, retreat: 3, notice: 8 }; // s an event stays visible
  // flight states after which an earlier proximity or error landing of a drone is history
  const RECOVERED = ['READY_DISARMED', 'READY_ARMED', 'TAKING_OFF', 'HOVER'];

  const nice = (s) => {
    if (!s) return '';
    const t = s.replace(/_/g, ' ').toLowerCase();
    return t[0].toUpperCase() + t.slice(1);
  };

  // 'circle' -> 'Formation: Circle', 'line' / 'linear' -> 'Formation: Line', none -> 'Formation'
  const formationName = (shape) => {
    const s = String(shape || '').toLowerCase();
    return s === 'circle' ? 'Formation: Circle' : s === 'line' || s === 'linear' ? 'Formation: Line' : 'Formation';
  };

  // the name of a swarm state as the phase bar shows it (also for the phases of a recorded round)
  const PHASES = { INIT: 'Pre-flight', PREFLIGHT: 'Pre-flight', ARMING: 'Pre-flight', ARMED: 'Armed', TAKING_OFF: 'Take-off',
    HOVER: 'Hover', WAVE: 'Wave', LANDING: 'Landing', LANDED: 'Landed' };
  const phaseName = (state) => {
    const m = String(state || '').match(/^FORMATION_MAKING_(\w+)$/);
    return m ? formationName(m[1]) : PHASES[state] || 'Unknown';
  };

  // roll, pitch, yaw in degrees from a quaternion (ENU, same formulas as the controller)
  function eulerDeg(q) {
    const { x, y, z, w } = q;
    const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
    const pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
    const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    const k = 180 / Math.PI;
    return { roll: roll * k, pitch: pitch * k, yaw: yaw * k };
  }

  function emptyDrone(id) {
    return {
      id, odom: null, track: null, fcu: null, battery: null, imu: null, imuLog: [],
      flight: null, fault: 'NONE', cause: '', truth: null, mocapSpeed: null, evalError: null,
      // safety events from the log: frozen (reason), collision { t, other, on }, wallLimit { t, on },
      // pyramidLimit { t }, retreat { t }, proximity { t, other, cm, limitCm }, landing { t, code, reason }
      frozen: null, collision: null, wallLimit: null, pyramidLimit: null, viewLimit: null, viewReturn: null, retreat: null, proximity: null, landing: null,
      actual: [], desired: [],
      linkLog: [], // { t, up }: the drone state messages of the last seconds, for the link quality
      marker: -Infinity, // when the camera last saw this drone's marker
    };
  }

  // the vector v turned by the quaternion q
  function rotate(q, [x, y, z]) {
    const tx = 2 * (q.y * z - q.z * y);
    const ty = 2 * (q.z * x - q.x * z);
    const tz = 2 * (q.x * y - q.y * x);
    return [x + q.w * tx + q.y * tz - q.z * ty, y + q.w * ty + q.z * tx - q.x * tz, z + q.w * tz + q.x * ty - q.y * tx];
  }

  class Model {
    constructor(config, limits) {
      this.config = config;
      this.limits = limits;
      this.drones = new Map(config.drones.map((id) => [id, emptyDrone(id)]));
      this.connected = false;
      this.controllerSeen = false;
      this.cameraSeen = -Infinity;
      this.cameraFrames = [];
      this.sink = null; // the flight recorder: { state, odom, track, raw, event }
      this.events = []; // what happened, newest last: [{ t, at, level, text }]
      this.needsStatus = false; // the page (re)connected: ask the controller where it is
      this.quiet = false; // the checklist's abort test runs (or has just run): its kills are not aborts
      this.resetSwarm();
    }

    resetSwarm() {
      // shape: the formation that exists now; formation: the last shape commanded since the swarm armed (phase bar)
      this.swarm = { state: null, since: 0, stage: null, shape: null, formation: null, wave: null, queued: [], notice: null, command: null, lost: null };
    }

    // The controller or the connection went away. What was known stays on the screen, marked as lost: a flying drone must
    // never be shown as "no state" or in a calm colour. kind: 'controller' | 'connection'
    lose(kind, now) {
      if (!this.swarm.state) return;
      if (!this.swarm.lost || this.swarm.lost.kind !== kind) {
        this.swarm.lost = { kind, t: now };
        this.addEvent(kind === 'controller' ? 'The swarm controller is lost' : 'The page lost the connection', 'critical', now);
      }
    }

    // keepRound: only the connection was lost, so a flight being recorded is not over
    resetController({ keepRound = false } = {}) {
      if (this.sink && this.swarm.state && !keepRound) this.sink.state(null, this.clock);
      this.resetSwarm();
      for (const d of this.drones.values()) {
        Object.assign(d, { flight: null, fault: 'NONE', cause: '', frozen: null, collision: null, wallLimit: null,
          pyramidLimit: null, viewLimit: null, viewReturn: null, retreat: null, proximity: null, landing: null, track: null });
      }
    }

    // ---------------------------------------------------------------- topics

    trim(list, now) {
      const keep = this.config.windowS + 1;
      while (list.length && now - list[0].t > keep) list.shift();
    }

    onOdom(id, msg, now) {
      const d = this.drones.get(id);
      if (!d) return;
      const p = msg.pose.pose.position;
      const v = msg.twist.twist.linear;
      // vx, vy, vz: the velocity in the world frame, as the controller uses it (flight report)
      const o = { t: now, x: p.x, y: p.y, z: p.z, speed: Math.hypot(v.x, v.y, v.z), vx: v.x, vy: v.y, vz: v.z, ...eulerDeg(msg.pose.pose.orientation) };
      d.odom = o;
      d.actual.push(o);
      this.trim(d.actual, now);
      if (this.sink) this.sink.odom(id, o);
    }

    // the camera's single-frame pose, before the filter (flight report only)
    onRawOdom(id, msg, now) {
      if (!this.drones.get(id) || !this.sink) return;
      const p = msg.pose.pose.position;
      this.sink.raw(id, { t: now, x: p.x, y: p.y, z: p.z });
    }

    // [t, ref xyz, pos xyz, ref v, v, ref yaw, yaw]
    onTracking(id, msg, now) {
      const d = this.drones.get(id);
      const a = msg.data;
      if (!d || !a || a.length < 15) return;
      const s = {
        t: now, x: a[1], y: a[2], z: a[3],
        speed: Math.hypot(a[7], a[8], a[9]), vx: a[7], vy: a[8], vz: a[9],
        errCm: 100 * Math.hypot(a[1] - a[4], a[2] - a[5], a[3] - a[6]),
      };
      d.track = s;
      d.desired.push(s);
      this.trim(d.desired, now);
      // ct: the controller's own time of this sample; the position is the one it compared with the set point,
      // svx.. and vx.. the set velocity and the velocity it compared it with
      if (this.sink) {
        this.sink.track(id, { ...s, ct: a[0], px: a[4], py: a[5], pz: a[6],
          svx: a[7], svy: a[8], svz: a[9], vx: a[10], vy: a[11], vz: a[12] });
      }
    }

    // ---- vision accuracy test: the mocap truth is drawn where a flight draws the desired path

    // the drone's own mocap body, moved to base_link as ./docker/scripts/vision_compare.sh does it
    onMocapPose(id, msg, now) {
      const d = this.drones.get(id);
      if (!d) return;
      const p = msg.pose.position;
      const [ox, oy, oz] = rotate(msg.pose.orientation, this.config.bodyOffset);
      const v = d.mocapSpeed;
      const moving = v && now - v.t < 0.5;
      d.truth = { t: now, x: p.x + ox, y: p.y + oy, z: p.z + oz, speed: moving ? v.speed : 0,
        ...(moving ? { vx: v.vx, vy: v.vy, vz: v.vz } : {}) };
      d.desired.push(d.truth);
      this.trim(d.desired, now);
    }

    onMocapVelocity(id, msg, now) {
      const d = this.drones.get(id);
      const v = msg.twist.linear;
      const speed = Math.hypot(v.x, v.y, v.z);
      if (d && Number.isFinite(speed)) d.mocapSpeed = { t: now, speed, vx: v.x, vy: v.y, vz: v.z };
    }

    // /eval/error/ekf/droneK/position: camera estimate minus mocap, metres
    onEvalError(id, msg, now) {
      const d = this.drones.get(id);
      const v = msg.vector;
      const errCm = 100 * Math.hypot(v.x, v.y, v.z);
      if (d && Number.isFinite(errCm)) d.evalError = { t: now, errCm };
    }

    onCamera(now) {
      this.cameraSeen = now;
      this.cameraFrames.push(now);
      while (this.cameraFrames.length && now - this.cameraFrames[0] > 2) this.cameraFrames.shift();
    }

    cameraFps(now) {
      return this.cameraFrames.filter((t) => now - t < 2).length / 2;
    }

    onMarkers(msg, now) {
      for (const m of msg.markers || []) {
        const d = this.drones.get(m.id);
        if (d) d.marker = now;
      }
    }

    onFcu(id, msg, now) {
      const d = this.drones.get(id);
      if (!d) return;
      d.fcu = { ...msg, t: now };
      d.linkLog.push({ t: now, up: Boolean(msg.connected) });
      while (d.linkLog.length && now - d.linkLog[0].t > 10) d.linkLog.shift();
    }

    // share of the half-second slots of the last 10 s (or since the first message) with a connected drone state, %
    linkQuality(d, now) {
      if (!this.connected || !d.linkLog.length) return null;
      const span = Math.min(10, Math.max(0.5, now - d.linkLog[0].t));
      const slots = Math.max(1, Math.round(span / 0.5));
      const hit = new Set();
      for (const m of d.linkLog) {
        const i = Math.floor((now - m.t) / 0.5);
        if (m.up && i < slots) hit.add(i);
      }
      return Math.round((100 * hit.size) / slots);
    }

    // how much the position reading moves (root mean square distance from its mean), cm; null until enough data
    jitterCm(d, now) {
      const w = this.config.checklist.jitterWindowS;
      const list = d.actual.filter((p) => now - p.t <= w);
      if (list.length < 8 || list[list.length - 1].t - list[0].t < w / 2 || now - list[list.length - 1].t > this.config.noDataS) return null;
      const mean = ['x', 'y', 'z'].map((k) => list.reduce((a, p) => a + p[k], 0) / list.length);
      const sq = list.reduce((a, p) => a + (p.x - mean[0]) ** 2 + (p.y - mean[1]) ** 2 + (p.z - mean[2]) ** 2, 0);
      return 100 * Math.sqrt(sq / list.length);
    }

    // the IMU of the flight controller: angular rate in deg/s, acceleration in m/s^2 (kept for the sensor check)
    onImu(id, msg, now) {
      const d = this.drones.get(id);
      if (!d || !msg) return;
      const w = msg.angular_velocity || {};
      const a = msg.linear_acceleration || {};
      const k = 180 / Math.PI;
      d.imu = { t: now, gx: w.x * k, gy: w.y * k, gz: w.z * k, ax: a.x, ay: a.y, az: a.z };
      d.imuLog.push(d.imu);
      this.trim(d.imuLog, now);
    }

    onBattery(id, msg, now) {
      const d = this.drones.get(id);
      if (d) d.battery = { voltage: msg.voltage, percentage: msg.percentage, t: now };
    }

    onCommand(text, now) {
      const t = String(text).trim().toUpperCase();
      if (!t || t === 'STATUS') return;
      this.swarm.command = { text: t, t: now };
      if (this.sink && this.sink.command) this.sink.command(t, now); // optional: a recorder may keep the commands
    }

    // ---------------------------------------------------------------- controller log

    drone(n) {
      return this.drones.get(Number(n));
    }

    setSwarm(state, now) {
      const s = this.swarm;
      if (s.state === state) return;
      s.state = state;
      s.since = now;
      s.stage = null;
      if (state !== 'WAVE') s.wave = null;
      if (!state.startsWith('FORMATION')) {
        for (const d of this.drones.values()) d.frozen = null;
      }
      const commanded = state.match(/^FORMATION_MAKING_(\w+)$/);
      if (commanded) s.formation = commanded[1] === 'LINEAR' ? 'line' : 'circle';
      else if (['INIT', 'PREFLIGHT', 'ARMING', 'TAKING_OFF'].includes(state)) s.formation = null; // a new flight
      if (this.sink) this.sink.state(state, now);
    }

    // the flight state of one drone
    setFlight(d, flight) {
      d.flight = flight;
      if (RECOVERED.includes(flight)) Object.assign(d, { proximity: null, landing: null });
      if (GROUND.includes(flight)) d.viewReturn = null; // down: nothing is flying it back any more
    }

    setFault(d, fault, cause) {
      // The abort test of the checklist kills the drones on purpose and the controller keeps that latched until the next
      // ARM: for the page it is no abort, the drones stay as in pre-flight (ready, disarmed)
      if (this.quiet && fault === 'F2_EMERGENCY_STOP') return;
      if (this.sink && d.fault !== fault && fault !== 'NONE') this.sink.event(d.id, fault, cause);
      if (fault !== 'NONE' && d.fault !== fault) {
        this.addEvent(`D${d.id}: ${fault === 'F2_EMERGENCY_STOP' ? 'killed' : `fault ${cause || ''}`.trim()}`, 'critical', this.clock);
      }
      d.fault = fault;
      d.cause = fault === 'NONE' ? '' : cause || d.cause;
    }

    // hold: seconds the notice stays in the header
    notice(text, level, now, hold = 8) {
      this.swarm.notice = { text, level, t: now, hold };
      this.addEvent(text, level, now);
    }

    // the list of the flight screen; the same text again within 2 s is one entry
    addEvent(text, level, now) {
      const last = this.events[this.events.length - 1];
      if (last && last.text === text && now - last.t < 2) return;
      this.events.push({ t: now, at: typeof Date === 'function' ? Date.now() : 0, level, text });
      if (this.events.length > 300) this.events.shift();
    }

    onLog(line, now) {
      this.controllerSeen = true;
      this.clock = now;
      const s = this.swarm;
      s.lost = null; // the controller speaks
      let m;
      if (/^\[STATE\] >>> INIT STARTED/.test(line)) {
        this.resetController();
        this.setSwarm('INIT', now);
      } else if ((m = line.match(/^\[FSM\] drone(\d+): \w+ -> (\w+) \(/))) {
        const d = this.drone(m[1]);
        if (d) this.setFlight(d, m[2]);
      } else if ((m = line.match(/^\[FSM\] \w+ -> (\w+) \(/))) {
        // a formation move that ends otherwise (a fault, STOP) leaves no formation
        if (/^\[FSM\] FORMATION_MAKING_\w+ -> HOVER \((?!formation complete\))/.test(line)) s.shape = null;
        this.setSwarm(m[1], now);
      } else if ((m = line.match(/^\[STATE\] >>> (\w+) STARTED/))) {
        this.setSwarm(m[1], now);
        s.queued = [];
      } else if ((m = line.match(/^\s+next state\s*:\s*(\w+)/))) {
        this.setSwarm(m[1], now);
      } else if ((m = line.match(/^\s+drones\s*:\s*(.*)$/))) {
        for (const part of m[1].matchAll(/drone(\d+) (\w+)/g)) {
          const d = this.drone(part[1]);
          if (d) this.setFlight(d, part[2]);
        }
      } else if ((m = line.match(/^\s+queued\s*:\s*(.*)$/))) {
        s.queued = m[1].split(', ');
      } else if (/^\s+issues\s*:/.test(line)) {
        // a kill is shown when it happens (ERROR KILL) or in the status table; this summary only repeats the one that the
        // controller keeps until the next ARM, which would paint the drones red again at every new state
        for (const f of line.matchAll(/drone(\d+) (F1_FALLBACK) \((\w+)\)/g)) {
          const d = this.drone(f[1]);
          if (d) this.setFault(d, f[2], f[3]);
        }
      } else if ((m = line.match(/^queued: (.+?) \(runs/))) {
        s.queued.push(m[1]);
      } else if ((m = line.match(/^running queued command: (.+)$/))) {
        s.queued.shift();
        s.command = { text: m[1], t: now };
      } else if ((m = line.match(/^\[STAGE\] WAVE: CHECK \(drone(\d+) alone, (\w+)\)/))) {
        s.stage = 'CHECK';
        s.shape = null;
      } else if ((m = line.match(/^\[STAGE\] FORMATION_MAKING_\w+: (PLANNING|SPREAD) \(\d+ drones, shape (\w+)\)/))) {
        s.stage = m[1];
        s.shape = m[2];
        s.formation = m[2];
      } else if ((m = line.match(/^\[STAGE\] WAVE: CHECK \(\d+ drones, \w+ wave on the existing (\w+) formation\)/))) {
        s.stage = 'CHECK';
        s.shape = m[1];
        s.formation = m[1];
      } else if (/^\[STAGE\] \w+: \w+ -> \w+ \(drone\d+:/.test(line)) {
        // one drone's own sub-stage: not the stage of the swarm
      } else if ((m = line.match(/^\[STAGE\] \w+: \w+ -> (\w+) \(/))) {
        s.stage = m[1];
        if (m[1] !== 'FLY_MOVE_GROUP') for (const d of this.drones.values()) d.frozen = null;
      } else if (/^\[WAVE\] /.test(line)) {
        const w = parseWave(line);
        if (w) s.wave = { start: now, ...w };
      } else if ((m = line.match(/^\[FORMATION\] existing formation: (\w+) with/))) {
        s.shape = m[1];
        s.formation = m[1];
      } else if (/^\[FORMATION\] existing formation \(.*\) cleared/.test(line)) {
        if (!s.state || !s.state.startsWith('FORMATION')) s.shape = null;
      } else if ((m = line.match(/^WARN \[SAFETY\] FAULT drone(\d+): (\w+)/))) {
        const d = this.drone(m[1]);
        if (d && d.fault !== 'F2_EMERGENCY_STOP') this.setFault(d, 'F1_FALLBACK', m[2]);
        this.notice(`drone${m[1]} fault: ${m[2]}`, 'critical', now);
      } else if ((m = line.match(/^\[SAFETY\] drone(\d+): cause cleared/)) ||
                 (m = line.match(/^\[FAULT\] drone(\d+): F\d_\w+.*? cleared/))) {
        const d = this.drone(m[1]);
        if (d) this.setFault(d, 'NONE');
      } else if ((m = line.match(/^ERROR KILL: drone(\d+) disarmed/))) {
        const d = this.drone(m[1]);
        if (d) this.setFault(d, 'F2_EMERGENCY_STOP', 'KILL_SWITCH');
      } else if ((m = line.match(/^WARN \[SAFETY\] move frozen: (\w+): (.*)$/))) {
        for (const who of m[2].matchAll(/drone(\d+)/g)) {
          const d = this.drone(who[1]);
          if (d) d.frozen = m[1];
        }
        this.notice(`Move group frozen: ${m[1]}`, 'caution', now);
      } else if (/^\[SAFETY\] freeze released|^WARN \[SAFETY\] freeze too long/.test(line)) {
        for (const d of this.drones.values()) d.frozen = null;
      } else if ((m = line.match(/^ERROR \[SAFETY\] PROXIMITY: drone(\d+) and drone(\d+) are ([\d.]+) cm apart(?: \(limit ([\d.]+) cm\))?/))) {
        // two airborne drones too close: the controller lands both
        const [a, b, cm, limitCm] = [Number(m[1]), Number(m[2]), Number(m[3]), m[4] === undefined ? null : Number(m[4])];
        for (const [id, other] of [[a, b], [b, a]]) {
          const d = this.drone(id);
          if (!d) continue;
          d.proximity = { t: now, other, cm, limitCm };
          if (this.sink) this.sink.event(id, 'PROXIMITY', `${m[3]} cm from drone${other}`);
        }
        this.notice(`drone${a} and drone${b} too close: ${m[3]} cm${limitCm === null ? '' : ` (limit ${m[4]} cm)`}, landing`, 'critical', now);
      } else if ((m = line.match(/^ERROR drone(\d+): LANDING due to (.+)$/))) {
        // a landing the controller decided on (not the LAND command): "GEOFENCE (…)", "PROXIMITY: …"
        const d = this.drone(m[1]);
        const code = (m[2].match(/^([A-Z][A-Z0-9_]+)\b/) || [])[1] || null;
        if (d) d.landing = { t: now, code, reason: m[2] };
        // the PROXIMITY line before it already says more
        if (code !== 'PROXIMITY') this.notice(`drone${m[1]} landing: ${m[2]}`, 'critical', now);
      } else if ((m = line.match(/^\[SAFETY\] geofence profile (ON|OFF) drone(\d+):/))) {
        // braking at an arena wall; after OFF it stays visible only while the ON is recent
        const d = this.drone(m[2]);
        if (d && m[1] === 'ON') d.wallLimit = { t: now, on: true };
        else if (d && d.wallLimit) d.wallLimit.on = false;
      } else if ((m = line.match(/^\[SAFETY\] boundary limit on drone(\d+):.*geofence pyramid/))) {
        const d = this.drone(m[1]);
        if (d) d.pyramidLimit = { t: now };
      } else if ((m = line.match(/^WARN \[SAFETY\] (geofence: drone(\d+) reached the stop line.*)$/))) {
        const d = this.drone(m[2]);
        if (d) d.wallLimit = { t: now, on: Boolean(d.wallLimit && d.wallLimit.on) };
        this.notice(m[1], 'caution', now);
      } else if ((m = line.match(/^\[SAFETY\] barrier ON drone(\d+): too close to drone(\d+)/))) {
        const d = this.drone(m[1]);
        if (d) d.collision = { t: now, other: Number(m[2]), on: true };
      } else if ((m = line.match(/^\[SAFETY\] barrier OFF drone(\d+):/))) {
        const d = this.drone(m[1]);
        if (d && d.collision) d.collision.on = false;
      } else if ((m = line.match(/^\[SAFETY\] collision retreat: drone(\d+) held/))) {
        const d = this.drone(m[1]);
        if (d) d.retreat = { t: now };
      } else if ((m = line.match(/^\[SAFETY\] boundary limit on drone(\d+):.*camera (cone|view)/))) {
        const d = this.drone(m[1]);
        if (d) d.viewLimit = { t: now, what: `camera ${m[2]}` };
      } else if ((m = line.match(/^\[SAFETY\] camera view: drone(\d+) is at the edge of the usable view/))) {
        const d = this.drone(m[1]);
        if (d) d.viewLimit = { t: now, what: 'camera view' };
      } else if ((m = line.match(/^\[SAFETY\] camera view: drone(\d+) has been .*RETURN TO ORIGIN/))) {
        // outside the usable view: the controller overrides the mission and flies this drone back
        const d = this.drone(m[1]);
        if (d) d.viewReturn = { t: now };
        this.notice(`drone${m[1]} left the camera view: returning to the origin`, 'critical', now);
      } else if ((m = line.match(/^\[SAFETY\] camera view: drone(\d+) (is back at the origin|return TIMED OUT)/))) {
        const d = this.drone(m[1]);
        if (d) d.viewReturn = null;
        const back = m[2] === 'is back at the origin';
        this.notice(`drone${m[1]} camera view: ${back ? 'back at the origin' : 'return timed out'}`, 'caution', now);
      } else if (/^camera view force field (ON|OFF)\b/.test(line)) {
        s.cameraView = line.startsWith('camera view force field ON');
      } else if (/^\[SPREAD\] starts too close/.test(line)) {
        this.notice('Starts too close: drones are pushed apart before planning', 'caution', now);
      } else if (/^WARN \[SPREAD\] /.test(line)) {
        this.notice(line.replace(/^WARN /, ''), 'caution', now);
      } else if ((m = line.match(/^\[STATUS\] swarm (\w+)/))) {
        this.needsStatus = false;
        this.setSwarm(m[1], now);
        const stage = line.match(/stage=(\w+)/);
        if (stage) s.stage = stage[1];
        const queued = line.match(/queued: (.*)$/);
        s.queued = queued ? queued[1].split(', ') : [];
      } else if ((m = line.match(/^\s+drone(\d+)\s+(\w+)\s+fault=(\w+)\s+ctrl=\w+/))) {
        const d = this.drone(m[1]);
        if (d) {
          this.setFlight(d, m[2]);
          this.setFault(d, m[3]);
        }
      } else if (/^(WARN|ERROR) .*(refused|aborted|replan|max_replans|timeout|failed|not confirmed)/i.test(line)) {
        // a refusal stays long enough to be read
        this.notice(line.replace(/^(WARN|ERROR) /, ''), line.startsWith('ERROR') ? 'critical' : 'caution', now, line.startsWith('ERROR') ? 15 : 8);
      } else if ((m = line.match(/^\[STOP\] (.*)$/))) {
        this.notice(m[1], 'caution', now);
      }
    }

    // ---------------------------------------------------------------- derived

    odomAge(d, now) {
      return d.odom ? now - d.odom.t : Infinity;
    }

    linked(d, now) {
      const fcuOk = !d.fcu || (d.fcu.connected && now - d.fcu.t <= Math.max(this.limits.linkTimeoutS, 1.5));
      return this.connected && this.odomAge(d, now) <= this.config.noDataS && fcuOk;
    }

    // tracking error is only meaningful while the controller flies the drone (the topic stops otherwise)
    // In the accuracy test: the distance between the camera estimate and the mocap. Time aligned while `make eval`
    // runs, else between the latest values of both (as in ./docker/scripts/vision_compare.sh).
    errorCm(d, now) {
      if (this.config.kind === 'vision') {
        if (this.evalRunning(d, now)) return d.evalError.errCm;
        const a = d.odom;
        const b = d.truth;
        if (!a || !b || now - a.t > 0.5 || now - b.t > 0.5) return null;
        return 100 * Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
      }
      return d.track && now - d.track.t < 0.6 ? d.track.errCm : null;
    }

    // true when the controller should be sending tracking data but nothing arrives: its states may be out of date
    controllerSilent(now) {
      const s = this.swarm;
      if (!this.connected || !this.limits.trackingPublished || !flown(s.state) || now - s.since < 1.5) return false;
      const mine = [...this.drones.values()].filter((d) => d.fault === 'NONE' && flown(d.flight));
      return mine.length > 0 && mine.every((d) => !d.track || now - d.track.t > 1.5);
    }

    // an event stays visible while the controller says it is on, else for a few seconds
    recent(event, key, now) {
      return Boolean(event) && (event.on === true || now - event.t < HOLD[key]);
    }

    // 'wall', 'pyramid', 'wall + pyramid' while a limit of the controller acts on the drone, else ''
    limitedBy(d, now) {
      return [this.recent(d.wallLimit, 'boundary', now) && 'wall', this.recent(d.pyramidLimit, 'boundary', now) && 'pyramid',
        this.recent(d.viewLimit, 'boundary', now) && d.viewLimit.what]
        .filter(Boolean).join(' + ');
    }

    // every open warning and fault of one drone from the controller's log, most severe first:
    // [{ kind, level: 'critical' | 'caution', text, other?, cm?, code?, reason? }]
    // kind: kill | fault | proximity | landing | frozen | retreat | collision | limit
    alerts(d, now) {
      const out = [];
      const add = (kind, level, text, more) => out.push({ kind, level, text, ...more });
      if (d.fault === 'F2_EMERGENCY_STOP') add('kill', 'critical', 'Killed');
      if (d.fault === 'F1_FALLBACK') add('fault', 'critical', `Fault ${d.cause}`, { code: d.cause });
      if (d.proximity) add('proximity', 'critical', `Too close to ID${d.proximity.other}`, { other: d.proximity.other, cm: d.proximity.cm });
      if (d.viewReturn) add('view', 'critical', 'Returning to origin');
      if (d.landing) add('landing', 'critical', `Landing: ${d.landing.reason}`, { code: d.landing.code, reason: d.landing.reason });
      if (d.frozen) add('frozen', 'caution', `Frozen ${d.frozen}`, { code: d.frozen });
      if (this.recent(d.retreat, 'retreat', now)) add('retreat', 'caution', 'Retreating');
      if (this.recent(d.collision, 'collision', now)) add('collision', 'caution', `Braking for ID${d.collision.other}`, { other: d.collision.other });
      const limit = this.limitedBy(d, now);
      if (limit) add('limit', 'caution', `Limit: ${limit}`);
      return out;
    }

    // { level: ok | caution | critical | idle, label (badge), text (card) }
    status(d, now) {
      if (this.config.kind === 'vision') return this.visionStatus(d, now);
      const c = this.config.caution;
      const phase = d.flight && d.flight.startsWith('FORMATION') ? 'Formation' : nice(d.flight);
      const make = (level, label) => {
        const flying = phase && !GROUND.includes(d.flight);
        return {
          level, label, phase: flying ? phase : '',
          text: flying ? `${phase} · ${label[0].toLowerCase()}${label.slice(1)}` : label,
        };
      };
      const flying = Boolean(d.flight) && !GROUND.includes(d.flight) && !['READY_ARMED', 'READY_DISARMED', 'NOT_READY'].includes(d.flight);
      if (!this.connected) return make(flying ? 'critical' : 'idle', flying ? 'No link to the page' : 'Disconnected');
      if (d.fault === 'F2_EMERGENCY_STOP') return { level: 'critical', label: 'Killed', text: 'Killed' };
      if (flying && this.swarm.lost && this.swarm.lost.kind === 'controller') return make('critical', 'Controller lost');
      if (d.fault === 'F1_FALLBACK') return make('critical', `Fault ${d.cause}`);
      const age = this.odomAge(d, now);
      if (!d.odom) return make('idle', 'No data');
      if (age > this.config.noDataS) return make('critical', `No data ${age.toFixed(1)} s`);
      if (d.fcu && (!d.fcu.connected || now - d.fcu.t > Math.max(this.limits.linkTimeoutS, 1.5))) {
        return make('critical', 'Link lost');
      }
      if (d.fcu && d.fcu.crash) return make('critical', 'Crash');
      if (d.fcu && d.fcu.signal_loss) return make('critical', 'Signal loss');
      if (d.proximity) return make('critical', `Too close to ID${d.proximity.other}`);
      if (d.viewReturn) return make('critical', 'Returning to origin');
      // the firmware says disarmed while the last known state is flying (seen when the controller cannot say it itself)
      if (d.fcu && !d.fcu.armed && (flown(d.flight) || d.flight === 'TAKING_OFF')) {
        return { level: 'critical', label: 'Disarmed', text: 'Disarmed' };
      }
      if (this.controllerSilent(now)) return make('caution', 'No controller');
      if (age > c.dataAgeS) return make('caution', `Data age ${age.toFixed(2)} s`);
      if (d.frozen) return make('caution', `Frozen ${d.frozen}`);
      if (this.recent(d.retreat, 'retreat', now)) return make('caution', 'Retreating');
      if (this.recent(d.collision, 'collision', now)) return make('caution', `Braking for ID${d.collision.other}`);
      const limit = this.limitedBy(d, now);
      if (limit) return make('caution', `Limit: ${limit}`);
      if (d.fcu && d.fcu.low_battery) return make('caution', 'Low battery');
      // a drone on the ground has no path to be on, even while the last tracking message is still fresh. Taking off and
      // landing are not judged either: the set point jumps to the target height at once, so the climb itself reads as
      // an error (up to 89 cm in flight 20261202_160613), the same as the flight report, which judges only real flight
      const err = GROUND.includes(d.flight) || PASSING.includes(d.flight) ? null : this.errorCm(d, now);
      if (err !== null && err > c.offPathCm) return make('caution', `Off path ${err.toFixed(1)} cm`);
      const tilt = this.tiltWarning(d);
      if (tilt) return make('caution', tilt);
      if (err !== null) return make('ok', 'On path');
      if (!d.flight && d.fcu && d.fcu.armed) return { level: 'caution', label: 'Armed, no state', text: 'Armed, no state' };
      if (!d.flight) return { level: 'idle', label: 'No state', text: 'Waiting for state' };
      return { level: 'ok', label: nice(d.flight), text: nice(d.flight) };
    }

    // The status as the screens show it. An error (amber or red) that comes and goes within config.tShowS seconds is not
    // shown: the card keeps its last good status until the error has been there, without a break, for tShowS. Errors
    // that are known to stay (kill, low battery, fault, crash, landing, disarmed, controller lost) show at once.
    // channel: one memory per screen (their raw statuses differ).
    settle(d, st, now, channel = 'card') {
      const mem = (d.shown = d.shown || {});
      const m = (mem[channel] = mem[channel] || { since: null, good: null });
      if (st.level !== 'critical' && st.level !== 'caution') {
        m.since = null;
        m.good = st;
        return st;
      }
      if (m.since === null) m.since = now;
      if (IMMEDIATE.test(st.label) || now - m.since >= (this.config.tShowS ?? 1) - 1e-9 || !m.good) return st;
      return m.good;
    }

    evalRunning(d, now) {
      return Boolean(d.evalError) && now - d.evalError.t < 1;
    }

    visionStatus(d, now) {
      const c = this.config.caution;
      const make = (level, label) => ({ level, label, text: label });
      if (!this.connected) return make('idle', 'Disconnected');
      const age = this.odomAge(d, now);
      const fcu = d.fcu;
      if (fcu && (!fcu.connected || now - fcu.t > Math.max(this.limits.linkTimeoutS, 1.5))) return make('critical', 'Link lost');
      if (fcu && fcu.armed) return make('critical', 'Armed'); // nothing flies in this test
      if (!d.odom) return make('idle', 'No data');
      if (age > this.config.noDataS) return make('critical', `No data ${age.toFixed(1)} s`);
      if (age > c.dataAgeS) return make('caution', `Data age ${age.toFixed(2)} s`);
      if (fcu && fcu.low_battery) return make('caution', 'Low battery');
      const err = this.errorCm(d, now);
      if (err === null) return make('idle', 'No mocap');
      if (err > c.offMocapCm) return make('caution', `Off mocap ${err.toFixed(1)} cm`);
      return make('ok', 'Matches mocap');
    }

    // the steps of the accuracy test in their start order; the bar stops at the first one with no data
    visionPhase(now) {
      const names = ['Mocap', 'Camera', 'Drone', 'Filter', 'Compare'];
      const all = [...this.drones.values()];
      const fresh = (t, limit = 2) => this.connected && now - t < limit;
      const have = [
        all.every((d) => d.truth && fresh(d.truth.t)),
        fresh(this.cameraSeen),
        all.every((d) => d.fcu && d.fcu.connected && fresh(d.fcu.t)),
        all.every((d) => d.odom && fresh(d.odom.t, this.config.noDataS)),
        all.every((d) => this.errorCm(d, now) !== null),
      ];
      const waiting = ['Waiting for the mocap', 'Waiting for the camera', 'Waiting for the drone',
        'Waiting for the position filter', 'No fresh pair to compare'];
      const missing = have.indexOf(false);
      const index = missing < 0 ? names.length - 1 : missing;
      const how = all.every((d) => this.evalRunning(d, now)) ? 'eval running' : 'latest values';
      return { names, index, title: 'Vision test', detail: missing < 0 ? `Camera against mocap · ${how}` : waiting[missing] };
    }

    tiltWarning(d) {
      if (!d.odom) return null;
      const lim = this.config.caution.tiltDeg;
      if (Math.abs(d.odom.roll) > lim) return 'Roll over limit';
      if (Math.abs(d.odom.pitch) > lim) return 'Pitch over limit';
      return null;
    }

    waveText(now) {
      const w = this.swarm.wave;
      if (!w) return this.swarm.stage === 'HOLD' ? 'holding' : 'checking';
      if (this.swarm.stage === 'HOLD') return 'holding';
      const t = now - w.start;
      if (t < w.ramp) return 'ramping up';
      const n = Math.floor((t - w.ramp) / w.period) + 1;
      return n > w.cycles ? 'ramping down' : `wave ${n} of ${w.cycles}`;
    }

    waveCount(now) {
      const w = this.swarm.wave;
      if (this.swarm.stage === 'HOLD') return { text: 'holding' };
      if (!w) return { text: 'checking' };
      const t = now - w.start;
      if (t < w.ramp) return { text: 'ramping up' };
      const n = Math.floor((t - w.ramp) / w.period) + 1;
      return n > w.cycles ? { text: 'ramping down' } : { n, of: w.cycles, text: `${w.unit} ${n} of ${w.cycles}` };
    }

    waveText(now) {
      return this.waveCount(now).text;
    }

    // progress bar and its texts: { names, index, title, detail, over, next }
    phase(now) {
      if (this.config.kind === 'vision') return this.visionPhase(now);
      const s = this.swarm;
      const form = formationName(s.formation);
      const names = ['Pre-flight', 'Armed', 'Take-off', 'Hover', form, 'Wave', 'Landing'];
      const held = s.shape ? `${nice(s.shape)} formation` : '';
      const over = s.shape ? `over ${s.shape}` : '';
      const table = {
        INIT: [0, 'Waiting for drones'], PREFLIGHT: [0, 'Ready for ARM'], ARMING: [0, 'Arming'],
        ARMED: [1, 'Ready for take-off'], TAKING_OFF: [2, 'Climbing'],
        HOVER: [3, held ? `${held} held` : 'Holding position'],
        FORMATION_MAKING_CIRCLE: [4, `Circle formation · ${nice(s.stage).toLowerCase()}`],
        FORMATION_MAKING_LINEAR: [4, `Line formation · ${nice(s.stage).toLowerCase()}`],
        WAVE: [5, nice(this.waveText(now))],
        LANDING: [6, 'Descending'], LANDED: [6, 'All drones down'],
      };
      const row = table[s.state];
      if (!row) return { names, index: -1, title: 'Unknown', detail: 'Waiting for the controller', over: '', next: '' };
      const title = s.state === 'LANDED' ? 'Landed' : names[row[0]];
      // what comes next: a command waiting in the queue, else the usual next step
      const usual = ['Armed', 'Take-off', 'Hover', form, 'Wave', 'Landing', ''];
      const next = s.queued.length ? s.queued[0] : s.state === 'LANDED' ? '' : usual[row[0]];
      return { names, index: row[0], title, detail: row[1], over: s.state === 'WAVE' ? over : '', next };
    }

    ongoing() {
      if (this.config.kind === 'vision') return 'Accuracy test · no flight';
      const s = this.swarm;
      const all = [...this.drones.values()];
      if (all.every((d) => d.fault === 'F2_EMERGENCY_STOP')) return 'KILL · all drones disarmed';
      const formation = s.shape ? ` · ${s.shape} formation` : '';
      const text = {
        ARMING: 'ARM', ARMED: 'ARM · done', TAKING_OFF: 'TAKEOFF', WAVE: `WAVE${formation}`,
        FORMATION_MAKING_CIRCLE: 'FORMATION · circle', FORMATION_MAKING_LINEAR: 'FORMATION · line',
        LANDING: 'LAND', LANDED: 'LAND · done', HOVER: `Hover${formation}`,
        INIT: 'No command running', PREFLIGHT: 'No command running',
      }[s.state];
      return text || 'Waiting for the controller';
    }
  }

  // period, number of cycles (or laps) and ramp time of a wave, from the controller's [WAVE] line
  function parseWave(line) {
    const num = (re) => {
      const m = line.match(re);
      return m ? Number(m[1]) : null;
    };
    const ramp = num(/ramp ([\d.]+) s/);
    const solo = line.match(/^\[WAVE\] drone\d+ alone, \w+:.*?([\d.]+) s per (lap|cycle), (\d+) (?:lap|cycle)\(s\).*?([\d.]+) s in total/);
    if (solo) {
      const [period, unit, cycles, total] = [Number(solo[1]), solo[2], Number(solo[3]), Number(solo[4])];
      return { period, cycles, unit, ramp: Math.max(0, (total - cycles * period) / 2) };
    }
    const ring = line.match(/circular ring.*?\(([\d.]+) s per lap, (\d+) lap\(s\)\)/);
    if (ring && ramp !== null) return { period: Number(ring[1]), cycles: Number(ring[2]), unit: 'lap', ramp };
    const period = num(/period ([\d.]+) s/);
    const cycles = num(/(\d+) cycles/);
    if (period === null || cycles === null || ramp === null) return null;
    return { period, cycles, unit: 'wave', ramp };
  }

  // "D1–D4" for drones in a row, else "D1, D3"
  DW.droneRange = (ids) => (ids.length > 2 && ids.every((k, i) => i === 0 || k === ids[i - 1] + 1)
    ? `D${ids[0]}–D${ids[ids.length - 1]}` : ids.map((k) => `D${k}`).join(', '));
  DW.parseWave = parseWave;
  DW.flown = flown;
  DW.Model = Model;
  DW.nice = nice;
  DW.formationName = formationName;
  DW.phaseName = phaseName;
  DW.eulerDeg = eulerDeg;
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
