// The numbers of the flight report, worked out from a recorded flight (recorder.js). No DOM here (tested with node).
//
// Flight          one recording, from ARM until the swarm is down. (recorder.js and the variables here call the
//                 recording a "round": it is the whole flight.)
// Round           a part of a flight, what the operator calls a round: the take-off (until the first formation is
//                 given), one for every formation given, and the landing.
// Flight window   the time the swarm was in HOVER, a formation or a wave (take-off and landing are left out).
// Formation error distance between a drone and its set point (the controller's tracking topic), cm.
// Wave sync       during a wave: the delay that lines a drone's height up best with its set height, ms.
// Separation      distance between the centres of the closest two drones, m.
(function (root) {
  const DW = (root.DW = root.DW || {});

  const isFlight = (s) => DW.flown(s);
  const mean = (list) => list.reduce((a, v) => a + v, 0) / list.length;
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);

  // [{ from, to, state }] of a round
  function segments(round) {
    return round.phases.map((p, i) => ({
      from: p.t, state: p.state,
      to: i + 1 < round.phases.length ? round.phases[i + 1].t : round.duration,
    }));
  }

  // the parts of the round that count: [[from, to]], neighbours joined
  function intervals(round, match) {
    const out = [];
    for (const s of segments(round)) {
      if (!match(s.state) || s.to <= s.from) continue;
      const last = out[out.length - 1];
      if (last && s.from - last[1] < 0.01) last[1] = s.to;
      else out.push([s.from, s.to]);
    }
    return out;
  }

  const within = (list, spans) => list.filter((r) => spans.some(([a, b]) => r[0] >= a && r[0] <= b));

  // value of column(s) at time t by linear interpolation; null outside the data or across a gap above `gap` s
  function at(list, t, cols, gap = 0.6) {
    let lo = 0;
    let hi = list.length - 1;
    if (hi < 0 || t < list[0][0] || t > list[hi][0]) return null;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (list[mid][0] <= t) lo = mid;
      else hi = mid;
    }
    const a = list[lo];
    const b = list[hi];
    if (b[0] - a[0] > gap) return null;
    const f = b[0] === a[0] ? 0 : (t - a[0]) / (b[0] - a[0]);
    return cols.map((c) => a[c] + f * (b[c] - a[c]));
  }

  // error of one drone: [[t, cm]]
  const errorSeries = (d, spans) =>
    within(d.track, spans).map((r) => [r[0], 100 * Math.hypot(r[2] - r[6], r[3] - r[7], r[4] - r[8])]);

  // distance of every drone from its set point: the series, the root-mean-square of it (the number the verdict uses),
  // the mean and the peak. average: the mean of the drones' rms values
  function formation(round, spans, limit, rmsLimit) {
    const drones = [];
    let peak = null;
    for (const [id, d] of Object.entries(round.drones)) {
      const series = errorSeries(d, spans);
      const row = { id: Number(id), series, mean: null, rms: null, peak: null };
      if (series.length) {
        row.rms = Math.sqrt(mean(series.map((p) => p[1] ** 2)));
        row.mean = mean(series.map((p) => p[1]));
        const worst = series.reduce((a, p) => (p[1] > a[1] ? p : a));
        row.peak = worst[1];
        row.peakT = worst[0];
        if (!peak || worst[1] > peak.value) peak = { id: row.id, value: worst[1], t: worst[0] };
      }
      drones.push(row);
    }
    const measured = drones.filter((d) => d.rms !== null);
    const average = measured.length ? mean(measured.map((d) => d.rms)) : null;
    const verdict = !measured.length ? 'nodata' : measured.some((d) => d.rms > rmsLimit) ? 'fail' : 'pass';
    return { drones, peak, limit, rmsLimit, average, verdict };
  }

  // delay (s, 0 or more) between set height and height in one window, or null if the set height does not move
  function windowLag(ref, from, to) {
    const rows = ref.filter((r) => r[1] >= from && r[1] <= to);
    if (rows.length < 20) return null;
    const byCt = ref.map((r) => [r[1], r[4], r[8]]); // [controller time, set z, z]
    let best = null;
    const score = (lag) => {
      const a = [];
      const b = [];
      for (const r of rows) {
        const z = at(byCt, r[1] + lag, [2]);
        if (z) {
          a.push(r[4]);
          b.push(z[0]);
        }
      }
      if (a.length < rows.length * 0.7) return null;
      const ma = mean(a);
      const mb = mean(b);
      let ab = 0;
      let aa = 0;
      let bb = 0;
      for (let i = 0; i < a.length; i++) {
        ab += (a[i] - ma) * (b[i] - mb);
        aa += (a[i] - ma) ** 2;
        bb += (b[i] - mb) ** 2;
      }
      if (Math.sqrt(aa / a.length) < 0.02 || bb === 0) return null; // under 2 cm of set movement: no wave to compare
      return ab / Math.sqrt(aa * bb);
    };
    for (let lag = -0.2; lag <= 1.0001; lag += 0.01) {
      const c = score(lag);
      if (c !== null && (!best || c > best.c)) best = { lag, c };
    }
    if (!best || best.c < 0.5) return null;
    return Math.max(0, best.lag);
  }

  function waveSync(round, limitMs, part = null) {
    const WINDOW = 3;
    const waves = intervals(round, (s) => s === 'WAVE');
    const spans = part ? clip(waves, part.from, part.to) : waves;
    const points = new Map(); // time -> { t, ms, id }: the slowest drone of each window
    for (const [id, d] of Object.entries(round.drones)) {
      for (const [from, to] of spans) {
        const rows = within(d.track, [[from, to]]);
        if (rows.length < 20) continue;
        const ct0 = rows[0][1] - rows[0][0]; // controller time minus page time at the start of the wave
        for (let t = from + WINDOW; t <= to + 0.01; t += 0.5) {
          const lag = windowLag(rows, t - WINDOW + ct0, t + ct0);
          if (lag === null) continue;
          const key = Math.round(t * 2) / 2;
          const old = points.get(key);
          if (!old || lag * 1000 > old.ms) points.set(key, { t: key, ms: lag * 1000, id: Number(id) });
        }
      }
    }
    const series = [...points.values()].sort((a, b) => a.t - b.t);
    const peak = series.length ? series.reduce((a, p) => (p.ms > a.ms ? p : a)) : null;
    const min = series.length ? series.reduce((a, p) => (p.ms < a.ms ? p : a)) : null;
    return { series, peak, min, limit: limitMs, waved: spans.length > 0, verdict: !peak ? 'nodata' : peak.ms > limitMs ? 'fail' : 'pass' };
  }

  // a pair takes over as the closest one once it is this much closer than the pair before (position noise, m)
  const LEAD_M = 0.01;

  function separation(round, spans, limit) {
    let lead = null; // the pair the graph shows as the closest
    const ids = Object.keys(round.drones).map(Number);
    const pairs = [];
    for (let i = 0; i < ids.length; i++) {
      for (let j = i + 1; j < ids.length; j++) pairs.push({ a: ids[i], b: ids[j], series: [] });
    }
    const closest = []; // [t, m, a, b] of the closest pair
    for (const [from, to] of spans) {
      for (let t = from; t <= to; t += 0.1) {
        let low = Infinity;
        let who = null;
        for (const p of pairs) {
          const u = at(round.drones[p.a].odom, t, [1, 2, 3]);
          const v = at(round.drones[p.b].odom, t, [1, 2, 3]);
          if (!u || !v) continue;
          const m = dist(u, v);
          p.series.push([t, m]);
          if (!p.min || m < p.min.value) p.min = { value: m, t };
          if (m < low) {
            low = m;
            who = p;
          }
        }
        if (!who) continue;
        const held = lead && lead.series.length && lead.series[lead.series.length - 1][0] === t ? lead.series[lead.series.length - 1][1] : null;
        if (held === null || held > low + LEAD_M) lead = who;
        closest.push([t, low, lead.a, lead.b]);
      }
    }
    const seen = pairs.filter((p) => p.min);
    const worst = seen.length ? seen.reduce((a, p) => (p.min.value < a.min.value ? p : a)) : null;
    const max = closest.length ? Math.max(...closest.map((p) => p[1])) : null;
    return {
      pairs: seen, closest, max, limit, leaders: leaders(closest),
      min: worst && { value: worst.min.value, t: worst.min.t, a: worst.a, b: worst.b },
      verdict: !worst ? 'nodata' : worst.min.value < limit ? 'fail' : 'pass',
    };
  }

  const nice = (s) => s[0] + s.slice(1).toLowerCase();

  // "Line + Circle + Wave"
  function runName(round) {
    const words = [];
    for (const p of round.phases) {
      const m = p.state.match(/^FORMATION_MAKING_(\w+)$/);
      const word = m ? (m[1] === 'LINEAR' ? 'Line' : nice(m[1])) : p.state === 'WAVE' ? 'Wave' : null;
      if (word && !words.includes(word)) words.push(word);
    }
    return words.join(' + ') || 'Hover';
  }

  // The rounds of a flight, one after the other with no time between them. The operator's words:
  //   round 1       arm, take-off and hover, until the first command that is given in hover
  //   next rounds   one for every command given in hover (a formation, a wave, a go to): what it makes the swarm do (the
  //                 formation, a wave queued behind it, the hover that follows) until the next command given in hover
  //   last round    the landing: from the LAND command until the swarm is down
  // A command given while the swarm is busy (a wave typed during a formation) is part of the round that is running.
  // [{ number, kind: 'start' | 'command' | 'landing', name, command, from, to, hover, waves, formations }]; hover: when the
  // swarm was back in hover for the last time in this round (the first time in round 1), null if never
  const COMMAND_WORD = /^(FORMATION|WAVE|GOTO|LAND)\b/;
  const COMMAND_LAG = 0.3; // s: the page may hear the state change before it hears the command that caused it
  const stateAt = (phases, t) => {
    let state = null;
    for (const p of phases) {
      if (p.t > t + 1e-6) break;
      state = p.state;
    }
    return state;
  };
  const shapeOf = (word) => (word === 'LINEAR' || word === 'line' ? 'Line' : 'Circle');

  function flightRounds(flight) {
    const phases = flight.phases;
    const commands = (flight.commands || []).filter((c) => COMMAND_WORD.test(c.text)).sort((a, b) => a.t - b.t);
    const reached = phases.find((p) => p.state === 'HOVER'); // the first hover: after it the operator gives commands
    const bounds = [];
    const add = (b) => {
      if (!bounds.some((x) => Math.abs(x.from - b.from) < 0.3 || (b.kind === 'landing' && x.kind === 'landing'))) bounds.push(b);
    };
    if (commands.length) {
      for (const c of commands) {
        const word = c.text.split(/\s+/)[0];
        if (word === 'LAND') add({ kind: 'landing', from: c.t, command: c.text });
        else if (reached && c.t >= reached.t && stateAt(phases, c.t - COMMAND_LAG) === 'HOVER') add({ kind: 'command', from: c.t, command: c.text });
      }
    } else {
      // no commands were recorded (the page was not connected to the command topic): the states say when a command began
      phases.forEach((p, i) => {
        const before = i ? phases[i - 1].state : null;
        if (p.state === 'LANDING') add({ kind: 'landing', from: p.t, command: 'LAND' });
        else if (before === 'HOVER' && (p.state.startsWith('FORMATION') || p.state === 'WAVE')) {
          add({ kind: 'command', from: p.t, command: p.state === 'WAVE' ? 'WAVE' : `FORMATION ${p.state.endsWith('LINEAR') ? 'line' : 'circle'}` });
        }
      });
    }
    // a landing without a LAND command (a fault landed the swarm): the state says when
    if (!bounds.some((b) => b.kind === 'landing')) {
      const landing = phases.find((p) => p.state === 'LANDING');
      if (landing) add({ kind: 'landing', from: landing.t, command: 'LAND' });
    }
    bounds.sort((a, b) => a.from - b.from);
    const first = flight.zero === 'arm' || flight.zero === 'armed' ? 'Arm, take-off, hover' : flight.fromStart === false ? 'Joined in flight' : 'Take-off, hover';
    const all = [{ kind: 'start', name: first, command: '', from: 0 }, ...bounds];
    return all.map((r, i) => {
      const to = i + 1 < all.length ? all[i + 1].from : Math.max(r.from, flight.duration);
      const inside = phases.filter((p) => p.t >= r.from - 1e-6 && p.t < to);
      const waves = inside.filter((p) => p.state === 'WAVE').map((p) => p.t);
      const formations = inside.filter((p) => p.state.startsWith('FORMATION')).map((p) => shapeOf(p.state.endsWith('LINEAR') ? 'LINEAR' : 'CIRCLE'));
      const hovers = inside.filter((p) => p.state === 'HOVER' && p.t > r.from).map((p) => p.t);
      const word = r.command.split(/\s+/)[0];
      let name = r.name;
      if (r.kind === 'landing') name = 'Landing';
      else if (r.kind === 'command') {
        const shape = formations[0] || (word === 'FORMATION' ? shapeOf((r.command.split(/\s+/)[2] || '').toLowerCase()) : null);
        const parts = [word === 'GOTO' && !formations.length ? 'Go to' : null, shape ? `${shape} formation` : null,
          waves.length || word === 'WAVE' ? 'wave' : null].filter(Boolean);
        name = parts.length ? parts[0][0].toUpperCase() + parts.join(' + ').slice(1) : word[0] + word.slice(1).toLowerCase();
      }
      return { number: i + 1, ...r, name, to, hover: r.kind === 'start' ? (hovers[0] ?? (reached && reached.t < to ? reached.t : null)) : (hovers.length ? hovers[hovers.length - 1] : null), waves, formations };
    });
  }

  // "Round 2: Line formation"
  const roundLabel = (r) => `Round ${r.number}: ${r.name}`;

  // the parts of the spans that lie between from and to
  const clip = (spans, from, to) => spans.map(([a, b]) => [Math.max(a, from), Math.min(b, to)]).filter(([a, b]) => b > a);

  // which pair is the closest, as stretches of time: [{ from, to, a, b }]. closest: [[t, m, a, b]]. A change that lasts
  // less than `hold` seconds is not shown (two pairs at almost the same distance would flicker)
  function leaders(closest, hold = 0.3) {
    const joined = (x, y) => y.from - x.to < 0.35; // no gap in the data between them
    const raw = [];
    for (const [t, , a, b] of closest) {
      const last = raw[raw.length - 1];
      if (last && last.a === a && last.b === b && t - last.to < 0.35) last.to = t;
      else raw.push({ from: t, to: t, a, b });
    }
    const out = [];
    for (const s of raw) {
      const last = out[out.length - 1];
      const short = s.to - s.from < hold - 1e-6;
      if (last && joined(last, s) && (short || (last.a === s.a && last.b === s.b))) last.to = s.to;
      else out.push({ ...s });
    }
    if (out.length > 1 && out[0].to - out[0].from < hold - 1e-6 && joined(out[0], out[1])) {
      out[1].from = out[0].from;
      out.shift();
    }
    for (let i = 0; i + 1 < out.length; i++) if (joined(out[i], out[i + 1])) out[i].to = out[i + 1].from;
    return out;
  }

  // number: the round to look at alone, null for the whole flight
  function report(round, config, limits, number = null) {
    const c = config.report;
    const rounds = flightRounds(round);
    const part = rounds.find((r) => r.number === number) || null;
    const flown = intervals(round, isFlight);
    const spans = part ? clip(flown, part.from, part.to) : flown;
    const form = formation(round, spans, c.formationPeakCm, c.rmsCm);
    const parts = {
      formation: form,
      wave: waveSync(round, c.waveLagMs, part),
      separation: separation(round, spans, limits.tooClose.dStop),
    };
    const verdicts = Object.values(parts).map((p) => p.verdict);
    const failed = verdicts.filter((v) => v === 'fail').length;
    // a fault seen while armed, before the flight, is not counted
    const last = !part || part.number === rounds.length;
    const events = round.events.filter((e) => !e.before && (!part || (e.t >= part.from && (e.t < part.to || last))));
    const aborted = events.filter((e) => e.fault === 'F2_EMERGENCY_STOP').length;
    const faults = events.length - aborted;
    let verdict = 'PASSED';
    if (failed || aborted || faults) verdict = 'FAILED';
    else if (!spans.length || verdicts.every((v) => v === 'nodata')) verdict = 'NO DATA';
    const reasons = [];
    if (failed) reasons.push(`${failed} limit${failed === 1 ? '' : 's'} exceeded`);
    if (aborted) reasons.push(`${aborted} drone${aborted === 1 ? '' : 's'} aborted`);
    if (faults) reasons.push(`${faults} fault${faults === 1 ? '' : 's'}`);
    let summary = reasons.join(', ');
    if (verdict === 'PASSED') summary = 'All measured limits kept';
    if (verdict === 'PASSED' && parts.wave.waved && parts.wave.verdict === 'nodata') summary += ' (the wave lag could not be measured)';
    if (verdict === 'NO DATA') {
      summary = part && !spans.length
        ? 'Not judged: the limits count from hover until the swarm lands' : 'The page received no data from hover to landing';
    }
    // what the replay and the paths show: the round, or the flight from reaching hover to landing
    const from = part ? part.from : spans.length ? spans[0][0] : 0;
    const to = part ? part.to : spans.length ? spans[spans.length - 1][1] : round.duration;
    return {
      ...parts, spans, verdict, summary: `${summary}.`, run: runName(round), rounds, part, from, to,
      shown: part ? [[from, to]] : spans,
    };
  }

  // ---------------------------------------------------------------- flight overview: the whole recorded round

  // thresholds of the page (not limits of the controller)
  const LOG = {
    gapS: 1.0, // longer without a sample: a gap in the log
    endS: 1.5, // a drone whose data stop this long before the round ends: its log ends early
    mismatchCm: 10, // raw camera pose further than this from the estimate ...
    mismatchS: 0.5, // ... for at least this long: they disagree
  };

  // what t = 0 of a round is. Rounds recorded by older pages start at take-off.
  function timeZero(round) {
    const zero = round.zero || (round.fromStart ? 'takeoff' : 'joined');
    return { arm: 'ARM', armed: 'the page saw the swarm armed', takeoff: 'take-off', joined: 'the page joined' }[zero];
  }

  // the phases of a round for the ribbon: [{ from, to, name, state }], neighbours with the same name joined
  function phaseBands(round) {
    const out = [];
    for (const s of segments(round)) {
      const name = s.state === 'ARMING' || s.state === 'ARMED' ? 'Armed' : DW.phaseName(s.state);
      const last = out[out.length - 1];
      if (last && last.name === name) last.to = s.to;
      else if (s.to > s.from || !out.length) out.push({ from: s.from, to: s.to, name, state: s.state });
    }
    return out;
  }

  // the parts of from..to that have no sample for more than `gap` seconds
  function gaps(times, from, to, gap = LOG.gapS) {
    const out = [];
    let last = from;
    for (const t of times) {
      if (t < from || t > to) continue;
      if (t - last > gap) out.push([last, t]);
      last = t;
    }
    if (to - last > gap) out.push([last, to]);
    return out;
  }

  // the spans of `list` without the spans of `cut`
  function subtract(list, cut) {
    let out = list;
    for (const [a, b] of cut) {
      out = out.flatMap(([x, y]) => [[x, Math.min(y, a)], [Math.max(x, b), y]].filter(([p, q]) => q > p));
    }
    return out;
  }

  // the times at which the camera's single-frame pose and the estimate disagree: [{ from, to, cm: the largest }]
  function mismatches(d) {
    const out = [];
    let run = null;
    const close = () => {
      if (run && run.to - run.from >= LOG.mismatchS - 1e-6) out.push(run);
      run = null;
    };
    for (const r of d.raw) {
      const e = at(d.odom, r[0], [1, 2, 3]);
      const cm = e ? 100 * dist(e, [r[1], r[2], r[3]]) : null;
      if (cm === null || cm <= LOG.mismatchCm) {
        // one good frame between bad ones does not split the span
        if (run && r[0] - run.to > LOG.mismatchS) close();
        continue;
      }
      if (run && r[0] - run.to > LOG.mismatchS) close();
      if (!run) run = { from: r[0], to: r[0], cm };
      run.to = r[0];
      run.cm = Math.max(run.cm, cm);
    }
    close();
    return out;
  }

  // rms and largest magnitude of [[t, error]] inside from..to; null without samples
  function stats(errors, from = -Infinity, to = Infinity) {
    let n = 0;
    let sq = 0;
    let max = 0;
    for (const [t, e] of errors) {
      if (t < from || t >= to) continue;
      n += 1;
      sq += e * e;
      max = Math.max(max, Math.abs(e));
    }
    return n ? { n, rms: Math.sqrt(sq / n), max } : null;
  }

  // The round stopped being recorded before the swarm was down (controller gone, page closed). Known for rounds of
  // this version only.
  const cutShort = (round, running) => !running && round.v >= 2 && !['LANDED', 'PREFLIGHT'].includes(round.ended);

  // One drone over the whole round: set point against estimate for position and velocity, per phase and in total, and
  // what is missing in the log. running: the round is still being recorded.
  // metrics: [{ id, title, unit, recorded, est: [[t, v]], set: [[t, v]], raw, whole, phases: [stats | null], worst }]
  function overview(round, id, running = false) {
    const d = round.drones[id] || { odom: [], track: [], raw: [] };
    const bands = phaseBands(round);
    const fullOdom = d.odom.filter((r) => r.length >= 11);
    const fullTrack = d.track.filter((r) => r.length >= 15);
    // errors use the set point and the position / velocity of the same tracking message
    const metric = (axis, velocity) => {
      const odom = velocity ? fullOdom : d.odom;
      const track = velocity ? fullTrack : d.track;
      const o = velocity ? 8 : 1;
      const s = velocity ? 9 : 2;
      const a = velocity ? 12 : 6;
      const errors = track.map((r) => [r[0], r[a + axis] - r[s + axis]]);
      const phases = bands.map((b, i) => stats(errors, b.from, i === bands.length - 1 ? Infinity : b.to));
      let worst = -1;
      phases.forEach((p, i) => {
        if (p && p.n >= 5 && (worst < 0 || p.rms > phases[worst].rms)) worst = i;
      });
      const xyz = 'xyz'[axis];
      return {
        id: `${velocity ? 'v' : 'p'}${xyz}`, title: `${velocity ? 'Velocity' : 'Position'} ${xyz}`, unit: velocity ? 'm/s' : 'm',
        recorded: !velocity || fullOdom.length > 0,
        est: odom.map((r) => [r[0], r[o + axis]]),
        set: track.map((r) => [r[0], r[s + axis]]),
        raw: velocity ? [] : d.raw.map((r) => [r[0], r[1 + axis]]),
        whole: stats(errors), phases, worst,
      };
    };
    const metrics = [false, true].flatMap((velocity) => [0, 1, 2].map((axis) => metric(axis, velocity)));

    const duration = round.duration;
    const odomT = d.odom.map((r) => r[0]);
    const lastT = odomT.length ? odomT[odomT.length - 1] : null;
    const endsAt = lastT !== null && duration - lastT > LOG.endS ? lastT : null;
    let noData = gaps(odomT, 0, duration);
    if (endsAt !== null) noData = subtract(noData, [[endsAt, duration]]);
    // a set point is expected while the controller flies the swarm (hover, formations, wave)
    const trackT = d.track.map((r) => r[0]);
    const missing = intervals(round, isFlight).flatMap(([a, b]) => gaps(trackT, a, b));
    const noSet = subtract(missing, [...noData, ...(endsAt === null ? [] : [[endsAt, duration]])])
      .filter(([a, b]) => b - a > LOG.gapS);
    return {
      id: Number(id), bands, metrics, duration, noData, endsAt, noSet,
      truncated: cutShort(round, running), mismatch: mismatches(d), hasRaw: d.raw.length > 0, hasData: d.odom.length > 0,
      hasSet: d.track.length > 0,
    };
  }

  DW.metrics = { report, flightRounds, roundLabel, leaders, segments, intervals, errorSeries, at, within, runName, timeZero, phaseBands, gaps, cutShort, overview, LOG };
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
