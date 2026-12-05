// The operator commands of the flight screen: what each popup asks for, the exact line sent on /swarm/command (the
// grammar of swarm/magis_swarm_control/src/ros/subscriber.cpp) and when the controller would take it. No DOM here (tested
// with node). KILL is not here: that is the Abort button.
(function (root) {
  const DW = (root.DW = root.DW || {});

  const blank = (v) => v === undefined || v === null || String(v).trim() === '';
  const num = (v) => (blank(v) ? NaN : Number(String(v).trim().replace(',', '.').replace('−', '-')));
  const fail = (error) => ({ error });
  const line = (...words) => ({ line: words.join(' ') });

  // a value that may be left empty; when given it must pass `ok`
  function optional(v, name, ok = (x) => x > 0, rule = 'a number above 0') {
    if (blank(v)) return { value: null };
    const x = num(v);
    return Number.isFinite(x) && ok(x) ? { value: x } : fail(`${name} must be ${rule}`);
  }

  // values that are typed in order: a later one needs the ones before it
  function inOrder(values, list) {
    const out = [];
    let skipped = null;
    for (const [key, name, ok, rule] of list) {
      const r = optional(values[key], name, ok, rule);
      if (r.error) return r;
      if (r.value === null) skipped = skipped || name;
      else if (skipped) return fail(`Give ${skipped} too, or leave ${name} empty`);
      else out.push(r.value);
    }
    return { values: out };
  }

  const flyingStates = (s) => s === 'TAKING_OFF' || DW.flown(s);
  const busy = (s) => s === 'WAVE' || Boolean(s && s.startsWith('FORMATION'));
  const needs = (what, s) => `Needs ${what} (the swarm is ${s || 'unknown'})`;
  // HOVER, or a formation or wave is running: the controller queues the command and runs it in the next hover
  const hoverOrQueued = (m) => (m.swarm.state === 'HOVER' || busy(m.swarm.state) ? '' : needs('HOVER', m.swarm.state));
  const queueNote = (m) => (busy(m.swarm.state) ? 'A formation or wave is running: the controller queues this and runs it in the next hover.' : '');

  // fields(drones, values) -> [{ key, label, type: 'number' | 'select', options?, value?, hint? }] (values: what is
  // chosen so far, for fields that depend on a choice). build(values, drones) -> { line } or { error }.
  // why(model) -> '' when the controller takes it now, else the reason. popup: false = sent by the button itself.
  const COMMANDS = [
    {
      word: 'ARM', key: 'A', label: 'Arm', popup: true,
      text: 'Arms every drone. The motors spin: keep the arena clear.',
      why: (m) => (m.swarm.state === 'PREFLIGHT' ? '' : needs('PREFLIGHT', m.swarm.state)),
      fields: () => [],
      build: () => line('ARM'),
    },
    {
      word: 'TAKEOFF', key: 'T', label: 'Takeoff', popup: true,
      text: 'Every armed drone takes off.',
      why: (m) => (m.swarm.state === 'ARMED' ? '' : needs('ARMED', m.swarm.state)),
      fields: () => [{ key: 'h', label: 'Height (m)', type: 'number', hint: 'empty = the controller’s take-off height' }],
      build: (v) => {
        const h = optional(v.h, 'Height');
        if (h.error) return h;
        return h.value === null ? line('TAKEOFF') : line('TAKEOFF', h.value);
      },
    },
    {
      word: 'FORMATION', key: 'C / N', keyShapes: { C: 'circle', N: 'line' }, label: 'Formation', popup: true,
      text: 'The drones fly into the shape.',
      why: hoverOrQueued, note: queueNote,
      fields: (drones, v) => [
        { key: 'shape', label: 'Shape', type: 'select', options: [['circle', 'Circle'], ['line', 'Line']], value: 'circle' },
        {
          key: 'n', label: 'Drones in it', type: 'select', value: String(drones.length),
          options: drones.slice(1).map((_, i) => [String(i + 2), String(i + 2)]),
        },
        ...(v.shape === 'line'
          // 0.5 m along +x by default (2 Dec 2026): the controller's own axis put a slot too close to the camera view edge
          // and refused the line ("fits at 0, 15, 30, 150, 165 deg from +x, e.g. FORMATION 3 line 0.50 0")
          ? [{ key: 'gap', label: 'Gap between neighbours (m)', type: 'number', value: '0.5', hint: 'empty = the controller’s spacing' },
            { key: 'angle', label: 'Angle from +x (degrees)', type: 'number', value: '0', hint: 'counter-clockwise; empty = the controller’s axis' }]
          : [{ key: 'radius', label: 'Ring radius (m)', type: 'number', hint: 'empty = from the controller’s spacing' }]),
      ],
      build: (v, drones) => {
        const n = num(v.n);
        if (!Number.isInteger(n) || n < 2 || n > drones.length) {
          return fail(drones.length < 2 ? 'A formation needs at least 2 drones' : `Drones must be a whole number from 2 to ${drones.length}`);
        }
        if (v.shape === 'line') {
          const gap = optional(v.gap, 'Gap');
          if (gap.error) return gap;
          const angle = optional(v.angle, 'Angle', () => true, 'a number');
          if (angle.error) return angle;
          // an angle is the second value: without a gap the controller is told 0 = its own spacing
          if (angle.value !== null) return line('FORMATION', n, 'line', gap.value === null ? 0 : gap.value, angle.value);
          return gap.value === null ? line('FORMATION', n, 'line') : line('FORMATION', n, 'line', gap.value);
        }
        const r = optional(v.radius, 'Radius');
        if (r.error) return r;
        return r.value === null ? line('FORMATION', n, 'circle') : line('FORMATION', n, 'circle', r.value);
      },
    },
    {
      word: 'WAVE', key: 'W', label: 'Wave', popup: true,
      text: 'A wave of the existing formation, the ring of a circle formation turning, or one drone alone.',
      why: hoverOrQueued, note: queueNote,
      fields: (drones, v) => [
        {
          key: 'kind', label: 'Wave', type: 'select', value: 'formation',
          options: [['formation', 'Of the formation'], ['spin', 'Circle formation: turn the ring'], ['bob', 'One drone: up and down'], ['circle', 'One drone: circle']],
        },
        ...(v.kind === 'spin'
          ? [{ key: 'v', label: 'Speed factor v', type: 'number', hint: '1 = the controller’s ring speed; empty = controller default (wave.spin_default_speed)' },
            { key: 'laps', label: 'Laps', type: 'number', hint: 'empty = the controller’s laps' }]
          : v.kind === 'bob'
          ? [{ key: 'size', label: 'Height of the bob (m)', type: 'number', hint: 'empty = controller default' },
            { key: 'time', label: 'Seconds per cycle', type: 'number', hint: 'empty = controller default' },
            { key: 'count', label: 'Cycles', type: 'number', hint: 'empty = controller default' }]
          : v.kind === 'circle'
            ? [{ key: 'size', label: 'Radius (m)', type: 'number', hint: 'empty = controller default' },
              { key: 'time', label: 'Seconds per lap', type: 'number', hint: 'empty = controller default' },
              { key: 'count', label: 'Laps', type: 'number', hint: 'empty = controller default' }]
            : [{ key: 'k', label: 'Shape factor k', type: 'number', hint: 'empty = controller default' },
              { key: 'v', label: 'Speed factor v', type: 'number', hint: 'needs k; empty = controller default (circle: wave.ring_default_speed)' }]),
      ],
      build: (v) => {
        if (v.kind === 'spin') {
          const r = inOrder(v, [['v', 'the speed factor'], ['laps', 'the laps', (x) => Number.isInteger(x) && x >= 1, 'a whole number of at least 1']]);
          return r.error ? r : line('WAVE', 'spin', ...r.values);
        }
        if (v.kind === 'bob' || v.kind === 'circle') {
          const whole = (x) => Number.isInteger(x) && x >= 1;
          const r = inOrder(v, [['size', v.kind === 'bob' ? 'the height' : 'the radius'], ['time', 'the seconds'],
            ['count', v.kind === 'bob' ? 'the cycles' : 'the laps', whole, 'a whole number of at least 1']]);
          return r.error ? r : line('WAVE', v.kind, ...r.values);
        }
        const r = inOrder(v, [['k', 'k'], ['v', 'v']]);
        return r.error ? r : line('WAVE', ...r.values);
      },
    },
    {
      word: 'GOTO', key: 'G', label: 'Go to', popup: true,
      text: 'One hovering drone flies to a point, or to where another drone is.',
      why: hoverOrQueued, note: queueNote,
      fields: (drones, v) => [
        { key: 'drone', label: 'Drone', type: 'select', options: drones.map((k) => [String(k), `D${k}`]), value: String(drones[0]) },
        { key: 'to', label: 'Target', type: 'select', options: [['point', 'A point'], ['drone', 'Where another drone is']], value: 'point' },
        ...(v.to === 'drone'
          ? [{
            key: 'other', label: 'Other drone', type: 'select',
            options: drones.filter((k) => String(k) !== v.drone).map((k) => [String(k), `D${k}`]),
          }]
          : [{ key: 'x', label: 'x (m)', type: 'number' }, { key: 'y', label: 'y (m)', type: 'number' },
            { key: 'z', label: 'z (m)', type: 'number' }]),
      ],
      build: (v) => {
        if (v.to === 'drone') {
          if (blank(v.other) || v.other === v.drone) return fail('Choose another drone');
          return line('GOTO', v.drone, v.other);
        }
        const point = ['x', 'y', 'z'].map((k) => num(v[k]));
        if (!point.every(Number.isFinite)) return fail('Give x, y and z');
        return line('GOTO', v.drone, ...point);
      },
    },
    {
      word: 'STOP', key: 'S', label: 'Stop', popup: false,
      why: (m) => (busy(m.swarm.state) ? '' : needs('a running formation or wave', m.swarm.state)),
      fields: () => [],
      build: () => line('STOP'),
    },
    {
      word: 'LAND', key: 'L', label: 'Land', popup: true,
      text: 'Every flying drone lands. A running formation or wave is ended first.',
      why: (m) => {
        const flights = [...m.drones.values()].map((d) => d.flight).filter(Boolean);
        const up = flights.length ? flights.some(flyingStates) : flyingStates(m.swarm.state);
        return up ? '' : needs('a drone in the air', m.swarm.state);
      },
      fields: () => [],
      build: () => line('LAND'),
    },
  ];

  // the fields of a command with the values chosen so far filled in: { fields, values }
  function form(command, drones, typed = {}) {
    const values = { ...typed };
    let fields = command.fields(drones, values);
    // a choice decides which fields follow, so fill defaults until nothing changes
    for (let pass = 0; pass < 3; pass++) {
      for (const f of fields) {
        const choices = f.type === 'select' ? f.options.map((o) => o[0]) : null;
        if (values[f.key] === undefined || (choices && !choices.includes(values[f.key]))) {
          values[f.key] = f.value !== undefined ? f.value : choices ? choices[0] : '';
        }
      }
      fields = command.fields(drones, values);
    }
    return { fields, values };
  }

  DW.commands = COMMANDS;
  DW.commandForm = form;
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
