// Demo mode: made-up data through the same handlers as live data. Nothing is sent anywhere.
//   index.html?demo=1        pre-flight; "Start swarm" then plays a whole flight (take-off, line, circle, wave, landing)
//   index.html?demo=flight   starts in the wave, with drone 3 off its path and drone 4 low on battery
//   index.html?demo=report   the report of a finished flight
//   ...&faults=1             also plays the sample faults of the screens (js/demo-faults-*.js)
(function () {
  const DW = window.DW;

  // The geofence of the made-up flight. It replaces the controller's one (limits.js) in demo mode only, because the
  // drone repository's arena may lie anywhere and the made-up drones fly round the middle of the room.
  DW.demoLimits = {
    arena: { min: [-1.3, -1.3, 0], max: [1.3, 1.3, 2.5], enabled: false },
    pyramid: { enabled: false },
    // the made-up controller holds the drones inside the picture of the simulated roof camera
    live: true, takeoffHeight: 1.0,
    cameraView: { known: true, enabled: true, poseLoaded: true, position: [0, 0, 3], R: [1, 0, 0, 0, -1, 0, 0, 0, -1],
      fx: 1360.9, fy: 1360.9, cx: 959.5, cy: 539.5, width: 1920, height: 1080, marginPx: 90, stopMargin: 0.1, fieldWidth: 0.35 },
  };

  // Sample faults, only with ?demo=...&faults=1. Each screen keeps its own in js/demo-faults-<screen>.js and registers
  // them here, so they act on the made-up data and reach the page through the same handlers as live data:
  //
  //   DW.demoFaults.add('flight', (ctx) => ({
  //     step(ctx) {},                          // before every step of the made-up world (25 per second of demo time)
  //     filter(kind, id, msg, ctx) {           // every message on its way: return it, a changed copy, or null (dropped)
  //       return msg;
  //     },
  //   }));
  //
  // kind (id = drone number, else null) and msg:
  //   'odom', 'raw'  nav_msgs/Odometry shape: msg.pose.pose.position / .orientation, msg.twist.twist.linear ('raw': pose only)
  //   'track'        { data: [t, set x, y, z, x, y, z, set vx, vy, vz, vx, vy, vz, 0, 0.03] }
  //   'fcu'          { connected, armed, low_battery, crash, signal_loss }      'battery'  { voltage, percentage }     'imu'  { angular_velocity, linear_acceleration }
  //   'log'          a controller log line (string)      'command'  a command word seen on /swarm/command (string)
  //   'camera'       { src }: null = no picture this time     'markers'  [{ id, corners }] seen by the camera
  //   'nodes'        the ROS node names (leave out the controller to take it away)
  //   'publish'      a command the page sends ({ data }): null = the controller ignores it
  //   'service'      id = service name, msg = the reply { ok, values } (Abort's disarm)
  // ctx: { mode: '1' | 'flight' | 'report', ids, model, camera, demo,
  //        round: with ?demo=report the replayed round being played (0, 1, ...); a report hook may set
  //        ctx.demo.reportRounds in its create() to have several rounds replayed,
  //        now: time of this step (page seconds; use it, not the clock: replayed flights run in the past),
  //        t: seconds into the made-up flight or null, age: seconds since the made-up drones started to connect,
  //        say(line): a controller log line (also through 'log'), app: the page (undefined while it starts),
  //        screen: 'preflight' | 'flight' | 'report' (undefined while it starts) }
  // demo.connected / demo.onStatus(up) can be used to drop the connection. The hooks of all screens run together:
  // each one has to act only where it belongs (ctx.mode, ctx.screen, ctx.t).
  DW.demoFaults = {
    list: [],
    add(screen, create) {
      this.list.push({ screen, create });
    },
  };

  DW.createDemo = function (model, camera, mode) {
    const now = () => performance.now() / 1000;
    const ids = model.config.drones;
    const n = ids.length;
    const FLOOR = 0.03;
    const WAVE_AT = 30; // seconds into the flight
    const LAND_AT = 54;
    const END = 62;

    // ---------------------------------------------------------------- where the drones are meant to be

    const index = (id) => Math.max(0, ids.indexOf(id));
    // starting places, line and circle are laid out so that no drone crosses another's way
    const grid = (id) => [index(id) < 2 ? -0.5 : 0.5, index(id) % 2 ? -0.45 : 0.45];
    const line = (id) => [(index(id) - (n - 1) / 2) * 0.45, 0];
    const angle = (id) => (n === 4 ? [Math.PI, -Math.PI / 2, Math.PI / 2, 0][index(id)] : Math.PI - (index(id) * 2 * Math.PI) / n);
    const ring = (id, turn = 0) => [0.6 * Math.cos(angle(id) - turn), 0.6 * Math.sin(angle(id) - turn)];
    const smooth = (a) => {
      const t = Math.max(0, Math.min(1, a));
      return t * t * t * (10 - 15 * t + 6 * t * t);
    };
    const mix = (a, b, f) => [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];

    // set point at t seconds into the flight (null = not flying yet)
    function setPoint(id, t) {
      if (t === null) return [...grid(id), FLOOR];
      let xy = grid(id);
      let z = FLOOR + (1 - FLOOR) * smooth((t - 2) / 5);
      if (t > 9) xy = mix(grid(id), line(id), smooth((t - 9) / 6));
      if (t > 18) xy = mix(line(id), ring(id), smooth((t - 18) / 7));
      if (t > WAVE_AT) {
        const w = Math.min(t - WAVE_AT, 22);
        xy = ring(id, 2 * Math.PI * smooth(w / 22));
        const ramp = Math.min(1, w / 2, (22 - w) / 2);
        z += 0.14 * Math.max(0, ramp) * Math.sin((2 * Math.PI * w) / 6 - index(id) * 1.2);
      }
      if (t > LAND_AT) z = FLOOR + (1 - FLOOR) * (1 - smooth((t - LAND_AT) / 6));
      return [xy[0], xy[1], z];
    }

    // where the drone really is: a little late, a little noisy, and drone 3 blown off its path for a moment
    function actual(id, t, time) {
      const wob = (k, a) => a * Math.sin(time * (1.7 + k) + id * 2.1 + k);
      if (t === null) return [...grid(id).map((v, k) => v + wob(k, 0.0015)), FLOOR + wob(2, 0.001)];
      const p = setPoint(id, Math.max(0, t - 0.11));
      const flying = t > 3 && t < LAND_AT + 5;
      const gust = (a, b) => (t > a && t < b ? Math.sin((Math.PI * (t - a)) / (b - a)) : 0);
      const push = id === (ids[2] || ids[0]) ? 0.075 * gust(40.6, 41.5) + 0.012 * gust(WAVE_AT + 2.5, LAND_AT - 8) : 0;
      return [p[0] + (flying ? wob(0, 0.008) : 0) + push, p[1] + (flying ? wob(1, 0.008) : 0), p[2] + (flying ? wob(2, 0.006) : 0)];
    }

    function quat(rollDeg, pitchDeg, yawDeg) {
      const [r, p, y] = [rollDeg, pitchDeg, yawDeg].map((a) => (a * Math.PI) / 360);
      const [cr, sr, cp, sp, cy, sy] = [Math.cos(r), Math.sin(r), Math.cos(p), Math.sin(p), Math.cos(y), Math.sin(y)];
      return { w: cr * cp * cy + sr * sp * sy, x: sr * cp * cy - cr * sp * sy, y: cr * sp * cy + sr * cp * sy, z: cr * cp * sy - sr * sp * cy };
    }

    // ---------------------------------------------------------------- what the controller would say

    const all = (state) => ids.map((id) => `drone${id} ${state}`).join(' | ');
    const swarm = (from, to, why) => [`[FSM] ${from} -> ${to} (${why})`, `        drones         : ${all(to === 'ARMED' ? 'READY_ARMED' : to === 'PREFLIGHT' ? 'READY_DISARMED' : to)}`];
    const EVENTS = [
      [0, [...swarm('PREFLIGHT', 'ARMING', 'ARM command'), ...ids.map((id) => `[FAULT] drone${id}: F2_EMERGENCY_STOP cleared by the ARM command`)]],
      [0.6, swarm('ARMING', 'ARMED', 'all drones armed')],
      [2, swarm('ARMED', 'TAKING_OFF', 'TAKEOFF command')],
      [7.5, swarm('TAKING_OFF', 'HOVER', 'every drone steady at h')],
      [9, [...swarm('HOVER', 'FORMATION_MAKING_LINEAR', 'FORMATION command'), `[STAGE] FORMATION_MAKING_LINEAR: PLANNING (${n} drones, shape line)`]],
      [16, [...swarm('FORMATION_MAKING_LINEAR', 'HOVER', 'formation complete'), `[FORMATION] existing formation: line with ${n} drones (WAVE follows it)`]],
      [18, [...swarm('HOVER', 'FORMATION_MAKING_CIRCLE', 'FORMATION command'), `[STAGE] FORMATION_MAKING_CIRCLE: PLANNING (${n} drones, shape circle)`]],
      [26, [...swarm('FORMATION_MAKING_CIRCLE', 'HOVER', 'formation complete'), `[FORMATION] existing formation: circle with ${n} drones (WAVE follows it)`]],
      [WAVE_AT, [...swarm('HOVER', 'WAVE', 'WAVE command'), `[STAGE] WAVE: CHECK (${n} drones, circular wave on the existing circle formation)`,
        '[WAVE] circular (the ring turns while the drones bob): A=0.14 m, period 6.0 s, 3 cycles, phase step 1.200 rad, 1 lap(s) in the wave time 22.0 s, radius 0.600 m, ramp 2.0 s, max speed 0.40 m/s']],
      [LAND_AT - 1.5, swarm('WAVE', 'HOVER', 'wave complete')],
      [LAND_AT, swarm('HOVER', 'LANDING', 'LAND command')],
      [END, swarm('LANDING', 'LANDED', 'every drone is down')],
      [END + 1.5, swarm('LANDED', 'PREFLIGHT', 'every drone landed and reconnected')],
    ];
    // the command typed on the controller laptop that starts an event (by its time), as seen on /swarm/command
    const COMMANDS = { 0: 'ARM', 2: 'TAKEOFF', 9: `FORMATION ${n} line`, 18: `FORMATION ${n} circle`, [WAVE_AT]: 'WAVE', [LAND_AT]: 'LAND' };

    // ---------------------------------------------------------------- one step of the made-up world

    let started = null; // page time of the flight's t = 0
    let born = now();
    let said = 0;
    let killed = new Set();
    let tick = 0;
    let groundArmed = false; // armed on the ground by the page's abort test
    let arming = null;

    // ---------------------------------------------------------------- sample faults (?faults=1)

    const withFaults = new URLSearchParams(location.search).get('faults') === '1';
    let hooks = []; // made when the demo connects: every fault file has registered by then
    const ctx = {
      mode: mode || '1', ids, model, camera, now: 0, t: null, age: 0, round: 0,
      say: (text) => say(text, ctx.now || now()),
      get app() { return ctx.demo.app; },
      get screen() { return ctx.demo.app && ctx.demo.app.screen; },
    };
    // a message through every hook: null = dropped, undefined = unchanged
    const pass = (kind, id, msg) => hooks.reduce((m, h) => {
      if (m === null || !h.filter) return m;
      const out = h.filter(kind, id, m, ctx);
      return out === undefined ? m : out;
    }, msg);
    const send = (kind, id, msg, handler) => {
      const out = pass(kind, id, msg);
      if (out !== null) handler(out);
    };

    const say = (text, at) => send('log', null, text, (line) => model.onLog(line, at));
    const armedAt = (t) => t !== null && t > 0.4 && t < END;

    function step(at, time) {
      let t = started === null ? null : at - started;
      if (t !== null && t > END + 2) t = null;
      Object.assign(ctx, { now: at, t, age: at - born });
      for (const h of hooks) if (h.step) h.step(ctx);
      if (started !== null) {
        while (said < EVENTS.length && at - started >= EVENTS[said][0]) {
          const word = COMMANDS[EVENTS[said][0]];
          if (word) send('command', null, word, (c) => model.onCommand(c, at));
          EVENTS[said][1].forEach((l) => say(l, at));
          said += 1;
        }
      }
      tick += 1;
      for (const id of ids) {
        if (started === null && at - born < (index(id) < 2 ? 0.6 : 2.2)) continue; // the drones connect one after another
        const dead = killed.has(id);
        const p = dead ? [...grid(id), FLOOR] : actual(id, t, time);
        const q = dead ? p : actual(id, t === null ? null : t + 0.05, time + 0.05);
        const v = { x: (q[0] - p[0]) / 0.05, y: (q[1] - p[1]) / 0.05, z: (q[2] - p[2]) / 0.05 };
        const flying = !dead && t !== null && t > 2 && t < LAND_AT + 6;
        const roll = flying ? 1.6 * Math.sin(time * 1.3 + id) + (id === (ids[2] || ids[0]) && t > WAVE_AT + 3 && t < LAND_AT - 9 ? 6 : 0) : 0.4 * Math.sign(2 - id);
        if (tick % 2 === 0) {
          send('odom', id, {
            pose: { pose: { position: { x: p[0], y: p[1], z: p[2] }, orientation: quat(roll, flying ? 1.2 * Math.cos(time + id) : 0.2, flying ? 2 : 0) } },
            twist: { twist: { linear: v } },
          }, (m) => model.onOdom(id, m, at));
          send('raw', id, { pose: { pose: { position: { x: p[0] + 0.012 * Math.sin(time * 9 + id), y: p[1] + 0.012 * Math.cos(time * 11 + id), z: p[2] + 0.015 * Math.sin(time * 7 + id) } } } },
            (m) => model.onRawOdom(id, m, at));
        }
        if (flying) {
          const s = setPoint(id, t);
          const s2 = setPoint(id, t + 0.05);
          const sv = s.map((x, k) => (s2[k] - x) / 0.05);
          send('track', id, { data: [t, ...s, ...p, ...sv, v.x, v.y, v.z, 0, 0.03] }, (m) => model.onTracking(id, m, at));
        }
        if (tick % 3 === 0) {
          send('fcu', id, { connected: true, armed: !dead && (armedAt(t) || (groundArmed && t === null)), low_battery: id === (ids[3] || -1) && t !== null && t > WAVE_AT && t < END, crash: false, signal_loss: false },
            (m) => model.onFcu(id, m, at));
          send('battery', id, { voltage: 3.9, percentage: 0.7 }, (m) => model.onBattery(id, m, at));
          send('imu', id, { angular_velocity: { x: 0.01, y: -0.01, z: 0.02 }, linear_acceleration: { x: 0.05, y: 0.02, z: 9.7 } }, (m) => model.onImu(id, m, at));
        }
      }
      if (tick % 5 === 0) frame(t, time, at);
    }

    const canvas = document.createElement('canvas');
    canvas.width = 640;
    canvas.height = 360;
    function frame(t, time, at) {
      const g = canvas.getContext('2d');
      g.fillStyle = '#14181a';
      g.fillRect(0, 0, 640, 360);
      g.fillStyle = '#262b2e';
      g.fillRect(140, 0, 360, 360);
      g.strokeStyle = '#c9a227';
      g.strokeRect(150, 10, 340, 340);
      const markers = [];
      for (const id of ids) {
        if (started === null && at - born < (index(id) < 2 ? 0.6 : 2.2)) continue;
        const p = killed.has(id) ? grid(id) : actual(id, t, time);
        const u = 320 + 150 * p[0];
        const v = 180 - 150 * p[1];
        g.fillStyle = '#e9edeb';
        g.fillRect(u - 9, v - 9, 18, 18);
        g.fillStyle = '#111';
        g.fillRect(u - 4, v - 4, 8, 8);
        markers.push({ id, corners: [u - 9, v - 9, u + 9, v - 9, u + 9, v + 9, u - 9, v + 9] });
      }
      const picture = pass('camera', null, { src: canvas.toDataURL('image/jpeg', 0.8) });
      if (picture === null) return;
      camera.src = picture.src;
      camera.info = { width: 640, height: 360, d: [] };
      model.onCamera(at);
      send('markers', null, markers, (list) => {
        camera.markers = { k: [450, 450, 320, 180], markers: list, t: at };
        model.onMarkers({ markers: list }, at);
      });
      camera.listeners.forEach((f) => f());
    }

    // a whole stretch of the past at once, as if it had been received live; it ended `ago` seconds ago
    function replay(fromFlight, toFlight, ago = 0) {
      const end = now() - ago;
      started = end - toFlight;
      born = started - 10;
      said = 0;
      killed = new Set();
      for (let t = fromFlight; t <= toFlight; t += 0.04) step(started + t, t);
    }

    const demo = {
      connected: false,
      lastRx: 0,
      onStatus: () => {},
      subscribe() {},
      advertise() {},
      resubscribeIfSilent() {},
      drop() {},
      connect() {
        ctx.now = now();
        hooks = withFaults ? DW.demoFaults.list.map((f) => f.create(ctx) || {}) : [];
        this.connected = true;
        this.onStatus(true);
        say('[FSM] INIT -> PREFLIGHT (every drone connected)', now() - 0.01);
        say(`        drones         : ${all('READY_DISARMED')}`, now() - 0.01);
        if (mode === 'flight') replay(-0.1, WAVE_AT + 9.5);
        if (mode === 'report') {
          const rounds = this.reportRounds || 1;
          for (let i = 0; i < rounds; i++) {
            ctx.round = i;
            replay(-0.5, END + 2, (rounds - 1 - i) * (END + 6));
          }
        }
        setInterval(() => step(now(), now()), 40);
      },
      startFlight() {
        if (started !== null && now() - started < END + 2) return;
        groundArmed = false;
        started = now() + 1.5;
        said = 0;
        killed = new Set();
      },
      publish(topic, msg) {
        const sent = pass('publish', null, msg);
        if (sent === null) return true;
        const word = String(sent.data);
        const kill = word.match(/^KILL(?: (\d+))?$/);
        const flying = started !== null && now() > started && now() - started < END;
        if (word === 'STATUS' && !flying) { // the controller answers with its state table
          say(`[STATUS] swarm ${groundArmed ? 'ARMED' : 'PREFLIGHT'}  t=0.00 s`, now());
          return true;
        }
        if (word === 'ARM' && !flying) { // the abort test: arm on the ground
          send('command', null, word, (c) => model.onCommand(c, now()));
          swarm('PREFLIGHT', 'ARMING', 'ARM command').forEach((l) => say(l, now()));
          ids.forEach((id) => say(`[FAULT] drone${id}: F2_EMERGENCY_STOP cleared by the ARM command`, now()));
          arming = setTimeout(() => {
            groundArmed = true;
            swarm('ARMING', 'ARMED', 'all drones armed').forEach((l) => say(l, now()));
          }, 500);
          return true;
        }
        if (kill && !flying) { // an abort on the ground: everything disarms and the swarm goes back to pre-flight
          clearTimeout(arming);
          const was = groundArmed || (model.swarm.state && model.swarm.state.startsWith('ARM'));
          groundArmed = false;
          if (!was) return true;
          send('command', null, word, (c) => model.onCommand(c, now()));
          ids.forEach((id) => say(`ERROR KILL: drone${id} disarmed (F2_EMERGENCY_STOP, KILL command)`, now()));
          say('[FSM] ARMED -> LANDED (every drone is down)', now());
          swarm('LANDED', 'PREFLIGHT', 'every drone landed and reconnected').forEach((l) => say(l, now()));
          return true;
        }
        if (kill) {
          send('command', null, word, (c) => model.onCommand(c, now()));
          for (const id of kill[1] ? [Number(kill[1])] : ids) {
            if (killed.has(id)) continue;
            killed.add(id);
            say(`ERROR KILL: drone${id} disarmed (F2_EMERGENCY_STOP, KILL command)`, now());
          }
          if (ids.every((id) => killed.has(id))) {
            say('[FSM] WAVE -> LANDED (every drone is down)', now());
            said = EVENTS.length;
          }
        } else if (word === 'LAND' && started !== null && now() - started < LAND_AT) {
          started = now() - LAND_AT;
          said = EVENTS.findIndex((e) => e[0] === LAND_AT);
        }
        // the page hears its own command, as it does through the command topic
        send('command', null, word, (c) => model.onCommand(c, now()));
        if (/^TAKEOFF\b/.test(word) && groundArmed) { // armed from the page: the made-up flight starts at its take-off
          groundArmed = false;
          killed = new Set();
          const at = EVENTS.findIndex((e) => e[0] === 2);
          started = now() - 2;
          said = at;
        }
        return true;
      },
      call(service) {
        const values = service === '/rosapi/nodes' ? { nodes: [`/${model.config.controllerNode}`] } : { success: true };
        if (service === '/rosapi/nodes') values.nodes = pass('nodes', null, values.nodes) || [];
        const reply = pass('service', service, { ok: true, values });
        return Promise.resolve(reply || { ok: false, values: {} });
      },
    };
    ctx.demo = demo;
    return demo;
  };
})();
