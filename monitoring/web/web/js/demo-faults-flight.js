// Sample faults of the Flight screen, played only with ?demo=...&faults=1. Made-up data, demo mode only.
// How to write them: see "Sample faults" in js/demo.js.
//
// They start in the wave, once the flight screen shows, and run on one timeline (seconds after that start). Each one
// changes only the made-up data, in the way the real system would show it, so the screen reacts through its own rules:
//   1.0  D3 lags behind its set points (off path)           3.0  most camera pictures are dropped (low frame rate)
//   5.5  D2 loses its link, the controller reports it       7.0  D4 drifts out of the geofence (the controller brakes)
//   9.0  a FORMATION command is refused                     9.5  D3 stops sending positions (ODOM_LOST), then recovers
//  11.0  D1 and D2 come too close: the controller lands both
//  15.0  the camera feed is lost, until "Retry feed" or 27.0
//  30.0  the connection to the controller drops for 4 s; the page asks STATUS again
(function () {
  const DW = window.DW;
  const START_T = 40; // seconds into the made-up flight: the wave is running
  const FEED = [15, 27];
  const OFFLINE = [30, 34];
  const clamp = (v) => Math.max(0, Math.min(1, v));
  const ramp = (e, a, b, edge) => clamp(Math.min((e - a) / edge, (b - e) / edge)); // 0 .. 1 .. 0 between a and b

  DW.demoFaults.add('flight', (ctx) => {
    if (ctx.mode === 'report') return {};
    const ids = ctx.ids;
    const [d1, d2, d3, d4] = [ids[0], ids[1], ids[2] || ids[0], ids[3] || ids[ids.length - 1]];

    let t0 = null; // page time of the timeline's 0
    let e = -1; // seconds on the timeline
    let done = new Set(); // one-time events that happened
    let retryAt = null;
    let offline = false;
    let frames = 0;
    const raw = new Map(); // drone -> [{ t, p, q, v }]: its positions as the made-up world sends them
    const landing = new Map(); // drone -> { t, p, down }: the controller lands it (too close)
    const known = { swarm: 'PREFLIGHT', flight: new Map(), killed: new Set() }; // read from the log lines passing by

    window.addEventListener('drona:retry-feed', () => {
      if (e >= FEED[0] && e < FEED[1] && retryAt === null) retryAt = e + 1.2;
    });

    const dead = (id) => known.killed.has(id);
    const feedLost = () => e >= FEED[0] && e < Math.min(FEED[1], retryAt === null ? FEED[1] : retryAt);
    const odomLost = (id) => id === d3 && e >= 9.5 && e < 12;
    const once = (name, from, fn) => {
      if (e >= from && !done.has(name)) {
        done.add(name);
        fn();
      }
    };
    const latest = (id) => {
      const list = raw.get(id);
      return list && list[list.length - 1];
    };
    // the sample of `ago` seconds before now
    const before = (id, now, ago) => {
      const list = raw.get(id) || [];
      for (let i = list.length - 1; i >= 0; i--) if (list[i].t <= now - ago) return list[i];
      return list[0];
    };

    // where the sample faults put a drone: { x, y, z } and, when it differs too, the velocity
    function moved(id, p, v, now) {
      const out = { p: { ...p }, v: { ...v } };
      if (dead(id)) return out;
      const down = landing.get(id);
      if (down) {
        const z = Math.max(0.03, down.p.z - 0.3 * (now - down.t));
        return { p: { x: down.p.x, y: down.p.y, z }, v: { x: 0, y: 0, z: z > 0.031 ? -0.3 : 0 } };
      }
      // D3 flies 0.25 s behind
      const lag = id === d3 ? 0.25 * ramp(e, 1, 5, 0.6) : 0;
      if (lag > 0) {
        const old = before(id, now, lag);
        if (old) return { p: { ...old.p }, v: { ...old.v } };
      }
      // D4 goes 12 cm past the nearest side of the geofence
      const away = id === d4 ? ramp(e, 7, 11.5, 1.2) : 0;
      if (away > 0) {
        const a = ctx.model.limits.arena;
        const axis = Math.abs(p.x) > Math.abs(p.y) ? 'x' : 'y';
        const i = axis === 'x' ? 0 : 1;
        const target = p[axis] < (a.min[i] + a.max[i]) / 2 ? a.min[i] - 0.12 : a.max[i] + 0.12;
        out.p[axis] = p[axis] + away * (target - p[axis]);
      }
      // D1 and D2 close in on each other until they are 24 cm apart
      const near = id === d1 || id === d2 ? clamp(e - 11) : 0;
      if (near > 0 && d1 !== d2) {
        const [a, b] = [latest(d1), latest(d2)];
        if (a && b) {
          const mid = {}; const u = {};
          for (const k of ['x', 'y', 'z']) {
            mid[k] = (a.p[k] + b.p[k]) / 2;
            u[k] = a.p[k] - b.p[k];
          }
          const n = Math.hypot(u.x, u.y, u.z) || 1;
          const side = id === d1 ? 0.12 : -0.12;
          for (const k of ['x', 'y', 'z']) out.p[k] = p[k] + near * (mid[k] + (side * u[k]) / n - p[k]);
        }
      }
      return out;
    }

    function airborne(id) {
      const s = latest(id);
      return Boolean(s) && s.p.z > 0.4 && !dead(id);
    }

    function tooClose() {
      if (d1 === d2 || !airborne(d1) || !airborne(d2) || known.swarm === 'LANDING') return;
      const now = ctx.now;
      for (const id of [d1, d2]) {
        const s = latest(id);
        landing.set(id, { t: now, p: moved(id, s.p, s.v, now).p, down: false });
      }
      const gap = '24.0';
      ctx.say(`ERROR [SAFETY] PROXIMITY: drone${d1} and drone${d2} are ${gap} cm apart (limit 30 cm): landing`);
      for (const [id, other] of [[d1, d2], [d2, d1]]) {
        const why = `PROXIMITY: ${gap} cm from drone${other}`;
        ctx.say(`ERROR drone${id}: LANDING due to ${why}`);
        ctx.say(`[FSM] drone${id}: ${known.flight.get(id) || 'HOVER'} -> LANDING (${why})`);
      }
    }

    function reset() {
      t0 = null;
      e = -1;
      done = new Set();
      retryAt = null;
      landing.clear();
      known.killed.clear();
    }

    function step() {
      if (ctx.t !== null && ctx.t < 20 && t0 !== null) reset(); // a new made-up flight
      if (t0 === null) {
        if (ctx.screen !== 'flight' || ctx.t === null || ctx.t < START_T || ctx.t > START_T + 6) return;
        t0 = ctx.now;
      }
      e = ctx.now - t0;
      if (ctx.t === null && landing.size) landing.clear(); // the made-up drones are all down again

      once('link', 6.5, () => {
        if (!dead(d2)) ctx.say(`WARN [SAFETY] FAULT drone${d2}: LINK_LOST (detected by the magisros state message: connected == false (the FCU link is down))`);
      });
      once('linkBack', 8.5, () => {
        if (!dead(d2)) ctx.say(`[SAFETY] drone${d2}: cause cleared (the FCU link is back)`);
      });
      once('brake', 7.8, () => {
        if (!dead(d4)) ctx.say(`[SAFETY] geofence profile ON drone${d4}: braking at the arena edge`);
      });
      once('refused', 9, () => {
        if (known.swarm === 'HOVER') return;
        ctx.model.onCommand('FORMATION LINE', ctx.now); // as if typed on the controller laptop
        ctx.say(`WARN FORMATION refused: swarm is in ${known.swarm}, FORMATION needs HOVER`);
      });
      once('odom', 10, () => {
        if (!dead(d3)) ctx.say(`WARN [SAFETY] FAULT drone${d3}: ODOM_LOST (detected by the odometry topic: last message is 0.50 s old > t_lost 0.30 s)`);
      });
      once('brakeOff', 11.5, () => ctx.say(`[SAFETY] geofence profile OFF drone${d4}: inside the rest line`));
      once('odomBack', 12, () => {
        if (!dead(d3)) ctx.say(`[SAFETY] drone${d3}: cause cleared (fresh odometry)`);
      });
      once('close', 12.2, tooClose);
      for (const [id, l] of landing) {
        if (!l.down && l.p.z - 0.3 * (ctx.now - l.t) <= 0.03) {
          l.down = true;
          ctx.say(`[FSM] drone${id}: LANDING -> LANDED (disarmed on the floor)`);
        }
      }
      if (!offline && e >= OFFLINE[0] && e < OFFLINE[1]) {
        offline = true;
        ctx.demo.connected = false;
        ctx.demo.onStatus(false);
      } else if (offline && e >= OFFLINE[1]) {
        offline = false;
        ctx.demo.connected = true;
        ctx.demo.onStatus(true);
      }
    }

    // keeps track of the states the made-up controller announces
    function read(line) {
      let m;
      if ((m = line.match(/^\[FSM\] drone(\d+): \w+ -> (\w+)/))) known.flight.set(Number(m[1]), m[2]);
      else if ((m = line.match(/^\[FSM\] \w+ -> (\w+)/))) known.swarm = m[1];
      else if ((m = line.match(/^\s+drones\s*:\s*(.*)$/))) {
        for (const d of m[1].matchAll(/drone(\d+) (\w+)/g)) known.flight.set(Number(d[1]), d[2]);
      } else if ((m = line.match(/^ERROR KILL: drone(\d+) disarmed/))) {
        known.killed.add(Number(m[1]));
        landing.delete(Number(m[1]));
      }
    }

    // the controller's answer to STATUS, as it prints it
    function status() {
      ctx.say(`[STATUS] swarm ${known.swarm}  t=0.00 s`);
      for (const id of ids) {
        const flight = dead(id) ? 'LANDED' : known.flight.get(id) || 'READY_DISARMED';
        ctx.say(`         drone${id}  ${flight}  fault=${dead(id) ? 'F2_EMERGENCY_STOP' : 'NONE'}  ctrl=ACTIVE`);
      }
    }

    function filter(kind, id, msg) {
      if (kind === 'log') {
        // the drones that the sample faults landed stay landing / landed in the swarm's state tables
        let line = msg;
        if (/^\s+drones\s*:/.test(line) && !/READY_DISARMED/.test(line)) {
          for (const [k, l] of landing) {
            line = line.replace(new RegExp(`drone${k} \\w+`), `drone${k} ${l.down ? 'LANDED' : 'LANDING'}`);
          }
        }
        read(line);
        return offline ? null : line;
      }
      if (offline) return kind === 'publish' ? msg : null;
      if (kind === 'publish') {
        // STATUS after the dropped connection: the page asks for the state it lost
        if (t0 !== null && e >= OFFLINE[1] && msg.data === 'STATUS') setTimeout(status, 100);
        return msg;
      }
      const now = ctx.now;
      if (kind === 'odom') {
        const p = msg.pose.pose.position;
        const v = msg.twist.twist.linear;
        if (!raw.has(id)) raw.set(id, []);
        const list = raw.get(id);
        list.push({ t: now, p: { ...p }, v: { ...v } });
        while (list.length > 40) list.shift();
        if (e < 0) return msg;
        if (odomLost(id) && !dead(id)) return null;
        const m = moved(id, p, v, now);
        return { pose: { pose: { ...msg.pose.pose, position: m.p } }, twist: { twist: { linear: m.v } } };
      }
      if (e < 0) return msg;
      if (kind === 'raw') {
        if (odomLost(id) && !dead(id)) return null;
        const p = msg.pose.pose.position;
        return { pose: { pose: { position: moved(id, p, { x: 0, y: 0, z: 0 }, now).p } } };
      }
      if (kind === 'track') {
        if (landing.has(id) || (odomLost(id) && !dead(id))) return null; // the topic stops
        const a = msg.data.slice();
        const s = latest(id);
        if (s) {
          const m = moved(id, s.p, s.v, now);
          const changed = ['x', 'y', 'z'].some((k) => Math.abs(m.p[k] - s.p[k]) > 1e-4);
          if (changed) {
            [a[4], a[5], a[6]] = [m.p.x, m.p.y, m.p.z];
            [a[10], a[11], a[12]] = [m.v.x, m.v.y, m.v.z];
          }
        }
        return { data: a };
      }
      if (kind === 'fcu') {
        if (id === d2 && e >= 5.5 && e < 8.5 && !dead(id)) return { ...msg, connected: false };
        const l = landing.get(id);
        return l && l.down ? { ...msg, armed: false } : msg;
      }
      if (kind === 'camera') {
        if (feedLost()) return null;
        frames += 1;
        return e >= 3 && e < 7 && frames % 4 ? null : msg;
      }
      if (kind === 'markers') {
        if (feedLost()) return null;
        return msg.filter((m) => !(odomLost(m.id) && !dead(m.id)));
      }
      return msg;
    }

    return { step, filter };
  });
})();
