// Records each flight ("round") from what the page receives, for the flight report. Recording starts at ARM, so the
// armed time and the take-off are in the round, and ends when the swarm is down. Until the swarm takes off the round is
// only `pending`: a disarm without a flight throws it away. A page that joins later starts at the first flight state it
// sees. Times are in seconds from the start of the round (from ARM, when the page saw it). The page can only report
// what it received: nothing is recorded while it is closed or disconnected. No DOM here (tested with node).
(function (root) {
  const DW = (root.DW = root.DW || {});

  const START = (s) => s === 'TAKING_OFF' || DW.flown(s);
  const ARMED = (s) => s === 'ARMING' || s === 'ARMED';
  const END = (s) => s === null || s === 'LANDED' || s === 'PREFLIGHT' || s === 'INIT';
  // states after which an armed state means that the page saw the swarm arm
  const DISARMED = ['PREFLIGHT', 'LANDED'];
  const SPACING = 0.035; // s: samples closer than this to the one before are dropped
  const MAX_SAMPLES = 40000; // per stream and drone (more than 20 minutes at 25 Hz)
  const COMMAND_KEEP = 3; // s: a command seen this long before a round begins belongs to it (ARM comes before the state)
  const COMMAND_REPEAT = 1; // s: the same command again within this time is one command (Abort sends KILL three times)

  const round3 = (v) => Math.round(v * 1000) / 1000;

  class Recorder {
    // drones: ids; wallClock: () => milliseconds since 1970, onChange(round): after take-off and the end of a round
    constructor(drones, { wallClock = () => Date.now(), onChange = () => {}, source = null } = {}) {
      this.droneIds = drones;
      this.source = source; // { useCase, simulated, position }: kept in every flight, the report says it
      this.wallClock = wallClock;
      this.onChange = onChange;
      this.rounds = []; // finished rounds, oldest first
      this.active = null; // the round of the flight that is running
      this.pending = null; // armed, not taken off yet: not a round so far
      this.last = null; // the swarm state seen last
      this.recent = []; // commands seen while nothing was recorded: [{ at, text }]
    }

    // rounds read back from storage
    load(rounds) {
      const known = new Set(this.rounds.map((r) => r.date));
      this.rounds = [...rounds.filter((r) => !known.has(r.date)), ...this.rounds].sort((a, b) => a.date - b.date);
    }

    get latest() {
      return this.active || this.rounds[this.rounds.length - 1] || null;
    }

    // the number of the round that is running, or of the next one
    get number() {
      if (this.active) return this.active.number;
      const last = this.rounds[this.rounds.length - 1];
      return last ? last.number + 1 : 1;
    }

    state(state, now) {
      const before = this.last;
      this.last = state;
      if (this.active) {
        if (END(state)) this.finish(now, state);
        else this.phase(this.active, state, now);
        return;
      }
      if (state && START(state)) {
        this.begin(state, now);
      } else if (this.pending) {
        if (END(state)) this.pending = null; // disarmed without a flight
        else this.phase(this.pending, state, now);
      } else if (ARMED(state)) {
        // zero: what t = 0 means. 'armed': the page only found the swarm armed, it did not see it arm
        this.pending = this.create(state, now, state === 'ARMING' || DISARMED.includes(before) ? 'arm' : 'armed');
      }
    }

    phase(round, state, now) {
      const t = round3(Math.max(0, now - round.t0));
      const phases = round.phases;
      if (!phases.length || phases[phases.length - 1].state !== state) phases.push({ t, state });
    }

    create(state, now, zero) {
      const drones = {};
      for (const k of this.droneIds) drones[k] = { odom: [], track: [], raw: [] };
      const round = {
        v: 2, number: this.number, date: this.wallClock(), t0: now, zero, duration: 0,
        takeoffT: 0, // when the flight began (take-off, or the first flight state the page saw)
        fromStart: true, // false: the page joined a flight that was already running
        phases: [{ t: 0, state }], events: [], commands: [], drones,
        ...(this.source ? { source: { ...this.source } } : {}),
      };
      for (const c of this.recent) {
        if (now - c.at <= COMMAND_KEEP) round.commands.push({ t: 0, text: c.text });
      }
      this.recent = [];
      return round;
    }

    // the swarm takes off: the pending round (or a new one) becomes the running one
    begin(state, now) {
      let round = this.pending;
      this.pending = null;
      if (round) {
        round.takeoffT = round3(Math.max(0, now - round.t0));
        this.phase(round, state, now);
      } else {
        round = this.create(state, now, state === 'TAKING_OFF' ? 'takeoff' : 'joined');
      }
      round.fromStart = state === 'TAKING_OFF';
      this.active = round;
      this.onChange(round);
    }

    // ended: the state that closed the round (null: the controller went away)
    finish(now, ended = null) {
      const r = this.active;
      if (!r) return;
      this.active = null;
      r.duration = round3(Math.max(r.duration, now - r.t0));
      r.ended = ended;
      // a take-off that never produced data (refused, or the page lost the connection at once) is not a flight
      if (!Object.values(r.drones).some((d) => d.odom.filter((row) => row[0] >= r.takeoffT).length > 5)) return;
      this.rounds.push(r);
      this.onChange(r);
    }

    push(list, row) {
      if (list.length >= MAX_SAMPLES) return;
      const last = list[list.length - 1];
      if (last && row[0] - last[0] < SPACING) return;
      list.push(row.map(round3));
    }

    add(kind, id, now, values) {
      const r = this.active || this.pending;
      if (!r || !r.drones[id]) return;
      const t = now - r.t0;
      r.duration = Math.max(r.duration, t);
      this.push(r.drones[id][kind], [t, ...values]);
    }

    // odom: [t, x, y, z, speed, roll, pitch, yaw, vx, vy, vz]   (rounds of older pages end at yaw)
    odom(id, o) {
      const velocity = [o.vx, o.vy, o.vz];
      this.add('odom', id, o.t, [o.x, o.y, o.z, o.speed, o.roll, o.pitch, o.yaw,
        ...(velocity.every(Number.isFinite) ? velocity : [])]);
    }

    // track: [t, controller time, set x, y, z, set speed, x, y, z, set vx, vy, vz, vx, vy, vz]   (older ones end at z)
    track(id, s) {
      const r = this.active || this.pending;
      if (!r || !r.drones[id]) return;
      const list = r.drones[id].track;
      const before = list.length;
      const velocity = [s.svx, s.svy, s.svz, s.vx, s.vy, s.vz];
      this.add('track', id, s.t, [0, s.x, s.y, s.z, s.speed, s.px, s.py, s.pz,
        ...(velocity.every(Number.isFinite) ? velocity : [])]);
      // the controller time keeps all its digits as a difference from the first sample
      if (list.length > before) {
        if (r.ct0 === undefined) r.ct0 = s.ct;
        list[list.length - 1][1] = round3(s.ct - r.ct0);
      }
    }

    // raw: [t, x, y, z]
    raw(id, p) {
      this.add('raw', id, p.t, [p.x, p.y, p.z]);
    }

    // a command seen on the command topic (the markers of the report)
    command(text, now) {
      const r = this.active || this.pending;
      if (!r) {
        const kept = this.recent.filter((c) => now - c.at <= COMMAND_KEEP);
        if (!kept.some((c) => c.text === text && now - c.at < COMMAND_REPEAT)) kept.push({ at: now, text });
        this.recent = kept;
        return;
      }
      const t = round3(Math.max(0, now - r.t0));
      if (!r.commands.some((c) => c.text === text && t - c.t < COMMAND_REPEAT)) r.commands.push({ t, text });
    }

    event(id, fault, cause) {
      const r = this.active || this.pending;
      // before: seen while armed, before the flight; the report's verdict counts the flight only
      if (r) r.events.push({ t: round3(r.duration), id, fault, cause: cause || '', ...(this.active ? {} : { before: true }) });
    }
  }

  // keeps the finished rounds in the browser (IndexedDB), so a reload does not lose them
  function roundStore(keep, indexedDb) {
    const open = () => new Promise((resolve, reject) => {
      const req = indexedDb.open('drona-console', 1);
      req.onupgradeneeded = () => req.result.createObjectStore('rounds', { keyPath: 'date' });
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => reject(req.error);
    });
    const done = (tx) => new Promise((resolve, reject) => {
      tx.oncomplete = () => resolve();
      tx.onerror = tx.onabort = () => reject(tx.error);
    });
    return {
      async all() {
        if (!indexedDb) return [];
        const db = await open();
        const req = db.transaction('rounds').objectStore('rounds').getAll();
        return new Promise((resolve, reject) => {
          req.onsuccess = () => resolve(req.result || []);
          req.onerror = () => reject(req.error);
        });
      },
      async put(round) {
        if (!indexedDb) return;
        const db = await open();
        const tx = db.transaction('rounds', 'readwrite');
        const store = tx.objectStore('rounds');
        store.put(round);
        const keys = store.getAllKeys();
        keys.onsuccess = () => keys.result.sort((a, b) => a - b).slice(0, -keep).forEach((k) => store.delete(k));
        await done(tx);
      },
    };
  }

  DW.Recorder = Recorder;
  DW.roundStore = roundStore;
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
