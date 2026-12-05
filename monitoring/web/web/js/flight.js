// The flight screen: progress, one large and two small views, drone cards and graphs of the last seconds.
// It sends nothing; Takeoff, Land and Abort are wired by app.js.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { C, tint, $, setText, setClass, setHTML, key: lg, bounds, pyramid, attitudeIcon, setAttitude, setRP } = DW.ui;

  const VIEWS = { swarm: 'Swarm state', camera: 'Live feed', scene: 'Perspective view' };
  const FEED_LOST_S = 2; // no picture for this long: the feed counts as lost
  const LOW_RATE = 0.6; // the picture rate is amber below this share of the rate the page asks for
  // how far the stages of a formation are, for the progress bar
  const FORMATION_STAGES = { SPREAD: 0.08, PLANNING: 0.15, PRECHECK: 0.35, FLY_MOVE_GROUP: 0.6, SETTLE: 0.8, HOLD: 0.95 };
  const num = (v) => Number(v.toFixed(2));
  const clamp01 = (v) => Math.max(0, Math.min(1, v));

  DW.createFlight = function (app) {
    const { model, config } = app;
    const V = DW.views;
    const drones = config.drones;
    const vision = config.kind === 'vision';
    const names = config.names;
    const clock = () => performance.now() / 1000;

    // ---------------------------------------------------------------- the three view panels, moved between the slots

    const order = ['scene', 'swarm', 'camera']; // order[0] is large: the perspective view
    const panels = {};
    for (const [id, title] of Object.entries(VIEWS)) {
      const el = document.createElement('article');
      el.className = `view view-${id}`;
      el.dataset.view = id;
      el.innerHTML = `
        <div class="ph-h"><h2>${title}</h2><span class="meta"></span>
          <button type="button" class="swap" aria-label="Swap ${title} into the large view" title="Show in the large view">
            <svg aria-hidden="true"><use href="#swap"/></svg>
          </button>
        </div>
        <div class="view-body"></div>
        ${id === 'scene' ? `<div class="lgd scene-legend">
          <span><i class="sw"></i><b id="legendDesired">Desired trajectory</b></span>
          <span><i class="sw dsh"></i><b id="legendActual">Camera trail</b></span>
          <span id="legendSet"><i class="sw dm"></i>Set point</span>
          <span id="legendView" hidden><i class="sw dsh pyr"></i>Camera view held</span>
          <span id="legendPyramid" hidden><i class="sw dsh pyr"></i>Geofence pyramid</span>
          <span class="hint">Drag to rotate<em>|</em>scroll to zoom</span></div>` : ''}`;
      el.addEventListener('click', (e) => swap(id, e.detail === 0));
      panels[id] = el;
    }
    const body = (id) => panels[id].querySelector('.view-body');
    const meta = (id) => panels[id].querySelector('.meta');
    const isSmall = (id) => order[0] !== id;

    body('swarm').innerHTML = '<svg id="topview" class="map" role="img" aria-label="Drone positions seen from above"></svg>';
    body('camera').innerHTML = '<div id="flightFeed" class="feed-square"></div>';
    body('scene').innerHTML = `
      <svg id="scene" class="r3" role="img" aria-label="Drone positions in 3D. Drag to rotate, scroll to zoom"></svg>
      <div class="segc zoom" role="group" aria-label="Perspective view zoom">
        <button type="button" data-z="rays" aria-pressed="false" title="Dotted lines from the camera to the detected region">Rays</button>
        <button type="button" data-z="out" aria-label="Zoom out">−</button><span id="zoomLevel">100%</span>
        <button type="button" data-z="in" aria-label="Zoom in">+</button><button type="button" data-z="reset" class="reset" title="Reset view">Reset</button>
      </div>`;

    function place() {
      order.forEach((id, i) => {
        $(`slot${i}`).appendChild(panels[id]);
      });
    }
    // a click on a small view (or Enter on its swap button) puts it into the large slot
    function swap(id, byKey) {
      const i = order.indexOf(id);
      if (i <= 0) return;
      [order[0], order[i]] = [order[i], order[0]];
      place();
      app.draw();
      if (byKey) panels[order[i]].querySelector('.swap').focus(); // Enter again swaps back
    }
    place();

    // ---------------------------------------------------------------- perspective: rotate and zoom

    const scrolls = () => document.documentElement.scrollHeight > root.innerHeight + 2;
    const orbit = V.createOrbit($('scene'), {
      redraw: () => drawScene(clock()),
      // over a small view in a page that scrolls, the wheel keeps scrolling the page
      wheel: () => !(isSmall('scene') && scrolls()),
    });
    let showRays = false;
    const zoomBar = panels.scene.querySelector('.zoom');
    zoomBar.addEventListener('click', (e) => {
      e.stopPropagation();
      const b = e.target.closest('button');
      if (!b) return;
      if (b.dataset.z === 'rays') {
        showRays = !showRays;
        b.setAttribute('aria-pressed', String(showRays));
        drawScene(clock());
      } else if (b.dataset.z === 'reset') orbit.reset();
      else orbit.zoom(b.dataset.z === 'in' ? 1.2 : 1 / 1.2);
    });
    function drawScene(now) {
      V.perspective($('scene'), model, now, orbit.view, { rays: showRays });
      const z = orbit.view.zoom;
      setText($('zoomLevel'), `${Math.round(z * 100)}%`);
      zoomBar.querySelector('[data-z="out"]').disabled = z <= orbit.limits[0] + 1e-3;
      zoomBar.querySelector('[data-z="in"]').disabled = z >= orbit.limits[1] - 1e-3;
    }

    // ---------------------------------------------------------------- camera: lost and slow pictures

    let retryUntil = 0;
    let liveSince = null;
    // only this page: subscribe to the picture again and redraw
    function retryFeed() {
      retryUntil = clock() + 1.5;
      if (app.ros && config.camera) {
        for (const topic of [config.camera.image, config.camera.markers]) app.ros.resubscribeIfSilent(topic, 0);
      }
      root.dispatchEvent(new CustomEvent('drona:retry-feed')); // the sample faults of the demo listen to this
      app.draw();
    }
    const feed = V.createFeed($('flightFeed'), { onRecord: () => app.record(), onRetry: retryFeed });
    meta('camera').textContent = config.camera ? config.camera.name : '';

    function drawCamera(now) {
      const cam = config.camera;
      let fault = null;
      let lowRate = false;
      const age = now - model.cameraSeen; // Infinity before the first picture
      if (cam && Number.isFinite(age) && (!model.connected || age > FEED_LOST_S)) {
        const last = `Last frame ${age.toFixed(1)} s ago`;
        fault = {
          title: 'FEED LOST', red: true, badge: 'LOST', why: model.connected ? last : `${last} · not connected`,
          retry: model.connected, retrying: now < retryUntil,
        };
        liveSince = null;
      } else if (cam && Number.isFinite(age)) {
        if (liveSince === null) liveSince = now;
        const asked = 1000 / cam.throttleMs;
        lowRate = now - liveSince > 2.5 && model.cameraFps(now) < LOW_RATE * asked;
      }
      V.drawFeed(feed, model, now, {
        recording: app.recording(), fault, lowRate, level: (d) => V.flightStatus(model, d, now).level,
      });
      feed.fps.title = lowRate ? `Low frame rate: the page asks for ${num(1000 / cam.throttleMs)} fps` : '';
    }

    // ---------------------------------------------------------------- what the views show

    const L = model.limits;
    // what is held is asked from the running controller and changes with the height: drawn again at each frame
    function drawBoundary() {
      const z = DW.boundaries.altitude(model);
      const b = DW.boundaries.describe(model.limits, z);
      const text = b.warn ? 'No boundary held' : `Held: ${b.headline}${b.unit ? ` ${b.value} ${b.unit}` : ''}`;
      if (meta('swarm').textContent !== text) meta('swarm').textContent = text;
      meta('swarm').classList.toggle('warn', b.warn);
      meta('swarm').title = b.rows.map((r) => `${r.name}: ${r.text}`).join('\n') + `\n(from ${b.source})`;
      const view = b.held.includes('view');
      $('legendView').hidden = !view;
      $('legendPyramid').hidden = !Boolean(pyramid(model.limits));
    }
    const B = bounds(L);
    meta('scene').textContent = `${num(2 * B.half)} × ${num(2 * B.half)} × ${num(B.z[1])} m`;
    $('legendDesired').textContent = vision ? 'Mocap path' : 'Desired trajectory';
    $('legendActual').textContent = vision || config.position === 'camera' ? 'Camera trail' : 'Mocap trail';
    $('legendSet').hidden = vision;

    // ---------------------------------------------------------------- drone cards and the swarm bar

    const range = DW.droneRange(drones);
    $('cards').innerHTML = drones.map((k) => `
      <button type="button" class="card" id="card${k}" aria-pressed="false">
        <span class="card-info">
          <span class="card-head"><span class="idtag">D${k}</span><span class="batt"><i></i><span class="long">Battery</span><span class="short">Batt</span><b></b></span></span>
          <b class="state"></b>
          <span class="pos"><span>x, y, z (m)</span><b class="xyz"></b><span class="set"></span></span>
        </span>
        <span class="dial">${attitudeIcon()}<span class="rp"></span></span>
      </button>`).join('') +
      `<button type="button" class="card-swarm" id="cardSwarm" aria-pressed="true" title="Show the graphs of the whole swarm"><b>Drone swarm</b><span>${range}</span></button>` +
      `<div class="segc graph-mode" id="graphMode" role="group" aria-label="Graphs">${['position', 'velocity', 'rpy'].map((m) =>
        `<button type="button" data-v="${m}">${m === 'rpy' ? 'RPY' : m[0].toUpperCase() + m.slice(1)}</button>`).join('')}</div>`;

    let source = 'swarm'; // whose graphs show: 'swarm' or a drone number
    function select(id) {
      source = id;
      app.draw();
    }
    for (const k of drones) $(`card${k}`).addEventListener('click', () => select(source === k ? 'swarm' : k));
    $('cardSwarm').addEventListener('click', () => select('swarm'));

    // which three graphs show
    let graphMode = 'position';
    $('graphMode').addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (!b) return;
      graphMode = b.dataset.v;
      app.draw();
    });

    function drawCards(now) {
      for (const d of model.drones.values()) {
        const el = $(`card${d.id}`);
        const q = (c) => el.querySelector(c);
        const st = V.flightStatus(model, d, now);
        const stale = model.odomAge(d, now) > config.noDataS || !model.connected;
        setClass(el, `card ${st.level}${stale ? ' stale' : ''}${source === d.id ? ' selected' : ''}`);
        el.setAttribute('aria-pressed', source === d.id);
        const more = model.alerts(d, now).map((x) => x.text).filter((t) => t !== st.label);
        const title = [`D${d.id}: ${st.text}`, ...more, 'Click: graphs of this drone'].join('\n');
        if (el.title !== title) el.title = title;
        const known = d.fcu && model.connected && now - d.fcu.t <= 1.5;
        const low = known && d.fcu.low_battery;
        setClass(q('.batt'), `batt ${known ? (low ? 'bad' : 'good') : ''}`);
        const volts = d.battery && d.battery.voltage > 0 ? ` - ${d.battery.voltage.toFixed(1)}V` : '';
        setText(q('.batt b'), known ? `${low ? 'LOW' : 'OK'}${volts}` : '—');
        q('.batt').title = d.battery && d.battery.voltage > 0 ? `${d.battery.voltage.toFixed(2)} V` : 'no voltage reading';
        setText(q('.state'), st.label);
        const o = d.odom;
        setText(q('.xyz'), o ? `${o.x.toFixed(2)}, ${o.y.toFixed(2)}, ${o.z.toFixed(2)}` : '—');
        // where the controller wants the drone, and how far it is from there
        const err = model.errorCm(d, now);
        const set = d.track && now - d.track.t < 0.6 ? d.track : null;
        setText(q('.set'), err === null || !set ? '' : `err ${err.toFixed(1)} cm`);
        q('.set').title = set ? `Set point ${set.x.toFixed(2)}, ${set.y.toFixed(2)}, ${set.z.toFixed(2)} m` : '';
        setClass(q('.set'), `set${err !== null && err > config.caution.offPathCm ? ' bad' : ''}`);
        setAttitude(q('.adi'), stale ? null : o, st.level);
        // the roll number is amber only when the roll itself is over the page's limit
        const rolled = o && !stale && Math.abs(o.roll) > config.caution.tiltDeg;
        setRP(q('.rp'), o, st.level === 'critical' ? 'critical' : rolled ? 'caution' : 'ok');
      }
      $('cardSwarm').setAttribute('aria-pressed', source === 'swarm');
    }

    // ---------------------------------------------------------------- header

    const progressMemory = { since: null, p: 0, from: new Map() };

    // how far the current step is: 0..1 from what the controller said or the heights, null where nothing measures it
    function progress(now) {
      const s = model.swarm;
      if (vision || !s.state) return null;
      const m = progressMemory;
      if (m.since !== s.since) Object.assign(m, { since: s.since, p: 0, from: new Map() });
      if (['ARMED', 'HOVER', 'LANDED'].includes(s.state)) return 1;
      if (s.state === 'WAVE') {
        const w = s.wave;
        if (s.stage === 'HOLD') return 1;
        return w ? clamp01((now - w.start) / (w.cycles * w.period + 2 * w.ramp)) : null;
      }
      if (s.state.startsWith('FORMATION')) {
        if (!(s.stage in FORMATION_STAGES)) return null;
        m.p = Math.max(m.p, FORMATION_STAGES[s.stage]); // several move groups repeat stages: the bar does not go back
        return m.p;
      }
      if (s.state === 'LANDING') { // the share of the height already given up
        const done = [];
        for (const d of model.drones.values()) {
          if (!d.odom || d.fault === 'F2_EMERGENCY_STOP') continue;
          const high = d.actual.reduce((v, p) => (p.t >= s.since - 0.5 ? Math.max(v, p.z) : v), m.from.get(d.id) || 0);
          m.from.set(d.id, high);
          done.push(high > 0.15 ? clamp01((high - d.odom.z) / (high - 0.05)) : 1);
        }
        if (!done.length) return null;
        m.p = Math.max(m.p, done.reduce((v, x) => v + x, 0) / done.length);
        return m.p;
      }
      return null;
    }

    function drawHeader(now) {
      const p = model.phase(now);
      const s = model.swarm;
      const rec = app.recorder;
      const killed = !vision && model.connected && [...model.drones.values()].every((d) => d.fault === 'F2_EMERGENCY_STOP');
      // Rounds are for the report: this screen shows the phase, never "round 2". A flight that was aborted is red; a lost
      // controller is red; before take-off (also after the checklist's abort test, which is no flight) it is grey.
      const flight = !vision && (rec.active || rec.pending || (s.state === 'LANDED' && rec.latest)) || null;
      const lost = !vision && s.lost && s.state && !['PREFLIGHT', 'LANDED', 'INIT'].includes(s.state);
      const red = Boolean(flight) && killed;
      const title = lost ? (s.lost.kind === 'controller' ? 'Controller lost' : 'No link to the page') : red ? 'Aborted'
        : !vision && (!s.state || ['INIT', 'PREFLIGHT', 'ARMING', 'ARMED'].includes(s.state)) ? 'Before take-off' : p.title;
      setText($('phaseRound'), title);
      $('phaseSep').hidden = $('phaseTitle').hidden = true;
      const waiting = !vision && (!s.state || ['INIT', 'PREFLIGHT', 'ARMING', 'ARMED'].includes(s.state));
      setClass($('phaseRound').parentElement, `phase-title${red || lost ? ' ab' : waiting ? ' idle' : ''}`);

      const seg = $('segments');
      if (seg.children.length !== p.names.length) seg.innerHTML = p.names.map(() => '<li><i></i><span></span></li>').join('');
      const done = progress(now);
      [...seg.children].forEach((el, i) => {
        const current = i === p.index;
        setClass(el, `${i < p.index ? 'done' : current ? `now${done === null ? ' unmeasured' : ''}` : 'next'}${current && red ? ' ab' : ''}`);
        if (current) el.setAttribute('aria-current', 'step');
        else el.removeAttribute('aria-current');
        const grow = current || p.names[i].startsWith('Formation') ? '1.8' : '1';
        if (el.style.flexGrow !== grow) el.style.flexGrow = grow;
        el.style.setProperty('--p', current && done !== null ? `${(100 * done).toFixed(1)}%` : '0%');
        el.title = current && done !== null && done < 1 ? `${p.names[i]}: ${Math.round(100 * done)}%` : '';
        setText(el.lastChild, p.names[i]);
      });

      // one line: command, how far it is, the controller's warning, what comes next
      const word = model.ongoing().replace(/^WAVE · (\w+) formation$/, 'WAVE over $1').replace(' · ', ' | ');
      const command = model.connected ? word : 'Not connected';
      let detail = p.detail || '';
      if (!model.connected || (s.state === 'HOVER' && s.shape)) detail = '';
      detail = detail.replace(/^(Circle|Line) formation · /, '');
      let note = '';
      let level = '';
      if (s.notice && now - s.notice.t < 8) ({ text: note, level } = s.notice);
      else if (s.queued.length) note = `Queued: ${s.queued.join(', ')}`;
      else if (s.command && now - s.command.t < 8) note = `Last command: ${s.command.text}`;
      const next = model.connected && p.next && !s.queued.length ? `Next up | ${p.next}` : '';
      for (const [id, t] of [['command', command], ['phaseDetail', detail], ['commandNote', note], ['phaseNext', next]]) {
        const el = id === 'command' ? $(id).parentElement : $(id);
        setText($(id), t);
        if (el.title !== t) el.title = t;
      }
      setClass($('commandNote'), `note ${level}`);
    }

    // ---------------------------------------------------------------- graphs

    // the drones' samples put into 0.2 s slots: [[t, mean, low, high]]; angle: the mean goes round the circle
    function combine(lists, key, now, angle) {
      const slots = new Map();
      for (const list of lists) {
        const own = new Map(); // one value per drone and slot
        for (const p of list) {
          if (now - p.t <= config.windowS + 0.2 && Number.isFinite(p[key])) own.set(Math.floor(p.t * 5), p[key]);
        }
        for (const [i, v] of own) {
          if (!slots.has(i)) slots.set(i, []);
          slots.get(i).push(v);
        }
      }
      // the newest slot is often filled by the drones that arrived first: its mean would be theirs alone
      const senders = lists.filter((list) => list.some((p) => now - p.t <= config.windowS + 0.2 && Number.isFinite(p[key]))).length;
      const ids = [...slots.keys()].sort((x, y) => x - y);
      while (ids.length > 1 && slots.get(ids[ids.length - 1]).length < senders) ids.pop();
      return ids.map((i) => {
        const v = slots.get(i);
        let mean = v.reduce((sum, x) => sum + x, 0) / v.length;
        if (angle) {
          const r = Math.PI / 180;
          mean = Math.atan2(v.reduce((sum, x) => sum + Math.sin(x * r), 0), v.reduce((sum, x) => sum + Math.cos(x * r), 0)) / r;
        }
        return [(i + 0.5) / 5, mean, Math.min(...v), Math.max(...v)];
      });
    }

    // the three graphs of each choice; key = the field of a sample
    const axes = (title, keys, unit, y) => keys.map((key, i) => ({ key, title: `${title} ${'xyz'[i]}`, sub: unit, axis: `(${unit})`, y }));
    const GRAPHS = {
      position: axes('Position', ['x', 'y', 'z'], 'm', { minSpan: 0.4 }),
      velocity: axes('Velocity', ['vx', 'vy', 'vz'], 'm/s', { minSpan: 0.2, include: [0] }),
      rpy: ['roll', 'pitch', 'yaw'].map((key) => ({ key, title: key[0].toUpperCase() + key.slice(1), sub: 'deg', axis: 'deg' })),
    };

    const origin = clock();
    const cursorLink = {}; // one hover cursor for the three graphs

    function drawGraphs(now) {
      const lim = config.caution.tiltDeg;
      const swarm = source === 'swarm';
      const list = swarm ? [...model.drones.values()] : [model.drones.get(source)];
      const t0 = now - config.windowS;
      const x = (t) => t - t0;
      // a round's clock starts at ARM; T+ here counts from take-off
      const round = app.recorder && app.recorder.active;
      const since = round ? now - round.t0 - (round.takeoffT || 0) : now - origin;
      const cursor = { x: config.windowS, label: `T+${since.toFixed(1)}` };
      const pts = (rows, col) => rows.map((r) => [x(r[0]), r[col]]);
      const areaOf = (rows, fill, name, more) => [{ points: rows.map((r) => [x(r[0]), r[2], r[3]]), fill, name, ...more }];
      // in low graphs the name of the time axis moves beside its numbers, to keep room for the lines
      const draw = (svg, unit, o) => {
        const low = svg.clientHeight < 150;
        DW.chart(svg, {
          x: {
            min: 0, max: config.windowS, ticks: 5, label: '(s)', inline: low,
            format: (v) => String(Math.round(v * 10) / 10), hoverFormat: (v) => `${v.toFixed(1)} s`,
          },
          gap: 0.7, endWidth: 76, // the three graphs line up
          cursor, link: cursorLink, endDots: true, yMinor: svg.clientHeight >= 100, minHeight: 44,
          ...o,
          y: { label: unit, ticks: svg.clientHeight < 150 ? 3 : 5, ...o.y },
        });
      };

      const short = names.desired === 'Desired' ? 'Des' : names.desired;
      const mean = swarm ? 'Mean' : names.actual === 'Actual' ? 'Act' : names.actual;
      const first = swarm
        ? lg(C.green, 'Mean') + lg(tint('accent', 0.22), `${range} range`, 'block')
        : lg(C.green, names.actual);
      const rows = (key) => (list.map((d) => d[key]));
      GRAPHS[graphMode].forEach((g, i) => {
        const n = i + 1;
        const svg = $(`g${n}Chart`);
        setText($(`g${n}Title`), g.title);
        setText($(`g${n}Unit`), g.sub);
        const label = `${g.title} ${g.sub} over the last seconds`;
        if (svg.getAttribute('aria-label') !== label) svg.setAttribute('aria-label', label);
        const angle = graphMode === 'rpy';
        const actual = combine(rows('actual'), g.key, now, angle);
        const desired = angle ? [] : combine(rows('desired'), g.key, now);
        const more = angle ? { digits: 0, unit: '°' } : {};
        const series = [];
        if (desired.length) series.push({ points: pts(desired, 1), color: C.muted, dash: '5 4', width: 1.6, name: short, end: true });
        series.push({ points: pts(actual, 1), color: C.green, name: mean, end: true, ...more });
        const limited = angle && g.key !== 'yaw';
        draw(svg, g.axis, {
          y: angle ? { minSpan: 2 * lim, include: limited ? [-lim, lim] : [0], signed: true } : g.y,
          bands: limited ? [{ y0: -lim, y1: lim, fill: tint('accent', 0.07) }] : [],
          series,
          areas: swarm ? areaOf(actual, tint('accent', 0.16), 'Range', more) : [],
        });
        setHTML($(`g${n}Legend`), first + (angle ? (limited ? `<span>Limit ±${lim}°</span>` : '') : lg(C.muted, names.desired, 'dsh')));
      });
      for (const b of $('graphMode').children) {
        setClass(b, b.dataset.v === graphMode ? 'on' : '');
        b.setAttribute('aria-pressed', b.dataset.v === graphMode);
      }
      for (const el of document.querySelectorAll('#flight .who')) setText(el, swarm ? '' : ` · D${source}`);
    }

    // ---------------------------------------------------------------- the list of events (a notice in the header is gone after a few seconds)

    const eventsDialog = $('eventsDialog');
    const hms = (ms) => new Date(ms).toTimeString().slice(0, 8);
    function drawEvents() {
      const list = model.events;
      const bad = list.filter((e) => e.level === 'critical').length;
      setText($('eventCount'), list.length ? String(list.length) : '');
      setClass($('seeEvents'), `btn sm${bad ? ' alarm' : ''}`);
      if (!eventsDialog.open) return;
      setHTML($('eventsList'), list.length ? list.slice().reverse().map((e) =>
        `<li class="${e.level}"><time>${hms(e.at)}</time><span>${DW.ui.esc(e.text)}</span></li>`).join('') : '<li class="none">Nothing has happened since this page opened</li>');
    }
    $('seeEvents').addEventListener('click', () => {
      if (eventsDialog.open) eventsDialog.close();
      else {
        eventsDialog.show();
        DW.ui.place(eventsDialog, $('seeEvents'), $('seeEvents').closest('.phase'));
        drawEvents();
      }
    });
    $('eventsClose').addEventListener('click', () => eventsDialog.close());
    document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && eventsDialog.open) eventsDialog.close(); });
    document.addEventListener('pointerdown', (e) => {
      if (eventsDialog.open && !eventsDialog.contains(e.target) && !$('seeEvents').contains(e.target)) eventsDialog.close();
    });

    function draw(now) {
      drawEvents();
      drawBoundary();
      drawHeader(now);
      V.topView($('topview'), model, now, { compact: isSmall('swarm') });
      drawScene(now);
      drawCamera(now);
      drawCards(now);
      drawGraphs(now);
    }

    return { draw };
  };
})(window);
