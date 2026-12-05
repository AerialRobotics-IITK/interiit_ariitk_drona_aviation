// The flight report screen, built from a recorded flight (recorder.js, metrics.js). A flight is looked at as a whole or
// one round at a time (take-off, one per formation, landing: metrics.flightRounds).
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { C, tint, esc, $, setText, setClass, setHTML, signed, clock, key: lg, setTag, brand,
    bounds, roomBox, projector, room, fence, dropLine, idTag, drag } = DW.ui;
  const M = () => DW.metrics;

  const VERDICT = { pass: 'Pass', fail: 'Fail', nodata: 'No data' };
  // the drone from above, as in the Formation error tiles
  const QUAD = '<svg viewBox="0 0 64 64" aria-hidden="true"><use href="#quad"/></svg>';
  const PLAY = '<path d="M2 1l9 5-9 5z"/>';
  const PAUSE = '<path d="M2 1h3v10H2zM7 1h3v10H7z"/>';
  const REPLAY_S = 10; // the replay of a longer stretch is played in about this many seconds
  const TRAIL_S = 12;
  const BREAK_S = 0.6; // a longer gap in the samples breaks a line in the 3D pictures

  // one colour per drone and per pair of drones, for each theme (a validated categorical set; every use is also labelled)
  const HUES = {
    light: ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#6a4ce2'],
    dark: ['#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b', '#9887ef'],
  };
  const PAIR_ORDER = ['1-2', '1-3', '1-4', '2-3', '2-4', '3-4']; // a pair keeps its colour in every round
  const DRONE_HUE = { 1: 0, 2: 1, 3: 2, 4: 5 };
  const hues = () => HUES[DW.ui.theme.name] || HUES.dark;
  const droneColor = (k) => hues()[DRONE_HUE[k] === undefined ? 4 : DRONE_HUE[k]];
  const pairColor = (a, b) => hues()[Math.max(0, PAIR_ORDER.indexOf(`${Math.min(a, b)}-${Math.max(a, b)}`))];
  const wash = (hex, alpha) => `rgba(${[1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16)).join(', ')}, ${alpha})`;

  // views of the drone flight cube (degrees): time to the right, height up, speed into the picture
  const VIEWS = [
    { name: '3D', yaw: -35, pitch: 25 },
    { name: 'Time × Height', yaw: 0, pitch: 0 },
    { name: 'Time × Speed', yaw: 0, pitch: 90 },
    { name: 'Height × Speed', yaw: -90, pitch: 0 },
  ];
  const HOME = { az: -Math.PI / 4, el: 0.48 };

  const cm = (v) => (v === null || v === undefined ? '—' : `${v.toFixed(1)} cm`);
  const date = (ms) => new Date(ms).toLocaleDateString('en-GB', { day: 'numeric', month: 'short', year: 'numeric' });
  const time = (ms) => new Date(ms).toLocaleTimeString('en-GB', { hour: '2-digit', minute: '2-digit' });
  const head = (title, id) => `<div class="ph-h"><h2>${title}</h2><span class="grow"></span><span class="tag" id="${id}"></span></div>`;
  const facts = (id, names) => `<div class="three">${names.map((n, i) => `<div><span class="lbl">${n}</span><b id="${id}${i}"></b></div>`).join('')}</div>`;
  const seg = (id, items, label) => `<div class="segc" id="${id}" role="group" aria-label="${label}">${
    items.map(([v, t]) => `<button type="button" data-v="${v}">${t}</button>`).join('')}</div>`;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const f1 = (v) => v.toFixed(1);
  // a number of the overview graphs: 4 decimals below 0.1, else 3
  const small = (v) => (Math.abs(v) < 0.1 ? v.toFixed(4) : v.toFixed(3));
  // the next round number at or above v (and at least `least`), for the end of an axis
  function niceMax(v, least) {
    const x = Math.max(v, least);
    const p = Math.pow(10, Math.floor(Math.log10(x)));
    return [1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10].map((k) => k * p).find((n) => n >= x - 1e-9);
  }
  // samples [t, ...] split where more than `gap` seconds are missing
  function runs(rows, gap = BREAK_S) {
    const out = [];
    let last = -Infinity;
    for (const r of rows) {
      if (r[0] - last > gap) out.push([]);
      out[out.length - 1].push(r);
      last = r[0];
    }
    return out;
  }
  // the sample closest in time, or null if none is within `gap` seconds (the list is in time order)
  function nearest(list, t, gap) {
    let lo = 0;
    let hi = list.length - 1;
    if (hi < 0) return null;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (list[mid][0] <= t) lo = mid;
      else hi = mid;
    }
    const p = Math.abs(list[lo][0] - t) <= Math.abs(list[hi][0] - t) ? list[lo] : list[hi];
    return Math.abs(p[0] - t) <= gap ? p : null;
  }
  const svgText = (x, y, t, cls, anchor = 'start', extra = '') =>
    `<text class="${cls}" x="${f1(x)}" y="${f1(y)}" text-anchor="${anchor}" ${extra}>${esc(t)}</text>`;
  // a box with lines of text beside the position x, kept inside left..right: rows [[text, class]]
  function readout(x, y, rows, left, right) {
    const w = Math.max(...rows.map((r) => r[0].length)) * 6.5 + 16;
    const bx = clamp(x + w + 10 > right ? x - w - 9 : x + 9, left, Math.max(left, right - w));
    return `<rect class="hvb" x="${f1(bx)}" y="${f1(y)}" width="${f1(w)}" height="${rows.length * 14 + 8}" rx="4"/>` +
      rows.map((r, i) => svgText(bx + 8, y + 15 + i * 14, r[0], `hvt ${r[1] || ''}`)).join('');
  }

  DW.createReport = function (app) {
    const { model, config } = app;
    const host = $('report');
    const drones = config.drones;
    const L = model.limits;
    const mocap = config.position === 'mocap';
    const source = mocap ? 'mocap' : 'camera filter';
    const trailName = mocap ? 'Mocap trail' : 'Camera trail';
    const droneItems = drones.map((k) => [k, `D${k}`]);
    const box = bounds(L);
    const size = (v) => String(Math.round(v * 10) / 10);

    host.innerHTML = `<main class="wrap">
      <header class="top">
        ${brand()}
        <div class="panel r-title">
          <div><span class="lbl">Report</span><p><b id="rTitle"></b><small id="rWhen"></small></p></div>
          <span class="grow"></span><div id="rRounds"></div>
          <select id="rFlight" class="r-pick" aria-label="Recorded flight" hidden></select>
        </div>
        <div class="r-buttons"><button type="button" class="btn" id="rBack">← Back to flight</button>
          <button type="button" class="btn" id="rExport">Export PDF</button><button type="button" class="btn" id="rData">Save data</button></div>
        <div class="panel kill">
          <div class="sel js-targets" role="group" aria-label="Which drones Abort stops"></div>
          <button type="button" class="abort js-abort">Abort</button>
        </div>
      </header>
      <section class="panel r-verdict" id="rVerdict">
        <b class="word" id="rWord"></b><h2 id="rSummary"></h2>
        <dl><dt>Date</dt><dd id="rDate"></dd><dt>Operator</dt><dd id="rOperator"></dd><dt>Source</dt><dd id="rSource"></dd><dt>Run</dt><dd id="rRun"></dd></dl>
      </section>
      <p id="rEmpty" class="panel r-empty" hidden></p>
      <div id="rBody">
        <div class="r-pair">
          <section class="panel r-replay">
            <div class="ph-h tall"><div><h2>Spatial replay</h2><p class="sub2">${size(box.x[1] - box.x[0])} × ${size(box.y[1] - box.y[0])} × ${size(box.z[1])} m <i class="sep">|</i> drag to rotate</p></div>
              <span class="grow"></span><button type="button" class="btn sm" id="pReset">Reset view</button></div>
            <div class="r-stage"><svg id="replay" class="r3 draggable" role="img" aria-label="3D replay of the drone paths, drag to rotate, double-click to reset"></svg></div>
            <div class="r-controls"><span class="r-note" id="pShown"></span></div>
            <div class="r-player"><button type="button" class="btn pri" id="pPlay"><svg id="pIcon" viewBox="0 0 12 12">${PLAY}</svg><span id="pPlayText">Replay</span></button>
              <input type="range" id="pSlider" min="0" step="0.05" aria-label="Replay time"><b id="pTime"></b></div>
            <div class="lgd">${lg(C.muted, 'Desired path', 'dsh')}${lg('var(--tx-view)', trailName)}<span><i class="sep">|</i>last ${TRAIL_S} s</span>${lg('var(--amber)', 'Over error limit')}</div>
          </section>
          <section class="panel r-flight">
            <div class="ph-h tall"><div><h2>Drone flight view</h2><p class="sub2" id="vWho"></p></div><span class="grow"></span>${seg('vDrone', droneItems, 'Drone')}</div>
            <div class="r-canvas" id="vBox">
              <canvas id="vCanvas" role="img" aria-label="Time, height and speed of one drone from reaching hover to landing, drag to rotate"></canvas>
              <div class="over left">${seg('vView', VIEWS.map((v, i) => [i, v.name]), 'View')}</div>
              <div class="over right segc" role="group" aria-label="Zoom"><button type="button" id="vOut" aria-label="Zoom out">−</button><span id="vZoom"></span><button type="button" id="vIn" aria-label="Zoom in">+</button></div>
              <div class="r-read" id="vRead" hidden></div>
            </div>
            <div class="lgd">${lg('var(--g)', 'Flight trace')}${lg('var(--red)', 'Error window')}${lg('var(--g-line)', 'Volume under trace', 'block')}<span>Drag to rotate<i class="sep">|</i>snaps to the nearest view</span></div>
          </section>
        </div>

        <div class="r-metrics">
          <section class="panel wide">${head('Average RMS error', 'fVerdict')}
            <p class="sub2">Root-mean-square distance from the set point, hover to landing. A drone above <span id="fLimit"></span> fails</p>
            <p class="big" id="fBig"></p><div id="fTiles" class="tiles"></div></section>
          <section class="panel">${head('Wave sync', 'wVerdict')}
            <p class="sub2">Lag of the slowest drone behind the wave timing</p>
            <p class="big" id="wBig"></p><div class="mini"><svg id="wChart" role="img" aria-label="Wave sync lag over the flight"></svg></div>
            ${facts('wFact', ['Min', 'Max', 'Limit'])}<p class="note" id="wNote"></p></section>
          <section class="panel sep-wide">${head('Separation bounds', 'sVerdict')}
            <p class="sub2">Distance between the closest pair of drones. Background and line take the colour of the pair that is closest</p>
            <p class="big" id="sBig"></p><div class="lgd" id="sLegend"></div><div class="mini sep"><svg id="sChart" role="img" aria-label="Distance of the closest pair over the flight, coloured by pair"></svg></div>
            ${facts('sFact', ['Min', 'Max', 'Limit'])}<p class="note" id="sNote"></p></section>
        </div>

        <section class="r-over">
          <svg width="0" height="0" style="position:absolute" aria-hidden="true"><defs><pattern id="ovHatch" width="6" height="6" patternUnits="userSpaceOnUse" patternTransform="rotate(45)"><rect width="6" height="6" class="ov-hbg"/><line x1="0" y1="0" x2="0" y2="6" class="ov-hln"/></pattern></defs></svg>
          <div class="panel r-title ov-title">
            <div><span class="lbl">Flight overview<i class="sep">|</i>set point vs the controller's estimate<i class="sep">|</i>${source}</span>
              <p><b id="oRound"></b><small id="oSub"></small></p></div>
            <span class="grow"></span>${seg('oDrone', droneItems, 'Drone in the overview')}
          </div>
          <div class="panel ov-panel" id="oPanel">
            <div class="ph-h"><h2>Flight phases</h2><span class="grow"></span><div class="lgd" id="oLegend"></div></div>
            <svg id="oRib" class="ov-plot" role="img" aria-label="Flight phases and the commands sent"></svg>
            <div id="oCharts"></div>
            <svg id="oGuides" class="ov-guides" aria-hidden="true"></svg>
          </div>
          <p class="sub2" id="oNote"></p>
        </section>

        <section class="panel r-error">
          <div class="ph-h"><h2>Formation error over time</h2><span class="grow"></span><span class="tag warn"><i></i>Peak error</span><span class="sub2" id="ePeak"></span></div>
          <div class="lgd" id="eLegend"></div>
          <p class="sub2" id="eNote"></p><div id="eBlocks"></div>
        </section>

      </div></main>`;

    // ---------------------------------------------------------------- state of the screen

    const st = {
      number: null, // the flight shown
      scope: null, // the round of that flight shown, null: the whole flight
      key: '', round: null, data: null,
      cursor: 0, playing: null, az: HOME.az, el: HOME.el,
      drone: drones[0], view: 0, zoom: 1, fade: 1, fadeTo: 1, yaw: VIEWS[0].yaw, pitch: VIEWS[0].pitch, toYaw: VIEWS[0].yaw, toPitch: VIEWS[0].pitch,
      trace: null, odrone: drones[0], hover: null, over: null,
    };

    const rounds = () => [...app.recorder.rounds, ...(app.recorder.active ? [app.recorder.active] : [])];
    const running = () => st.round !== null && st.round === app.recorder.active;
    const printing = () => document.documentElement.classList.contains('printing');

    function pick(number) {
      st.number = number;
      st.scope = null;
      st.key = '';
      draw();
    }

    function pickRound(number) {
      st.scope = number;
      st.key = '';
      draw();
    }

    // the numbers are worked out again when something else is shown, or the running flight has grown by 2 s
    function load() {
      const all = rounds();
      const round = all.find((r) => r.number === st.number) || all[all.length - 1] || null;
      if (round && st.round && st.round.date !== round.date) st.scope = null;
      const key = round ? `${round.date}:${round.number}:${st.scope}:${round === app.recorder.active ? Math.floor(round.duration / 2) : 'done'}` : 'none';
      if (key === st.key) return false;
      const fresh = !st.round || !round || st.round.date !== round.date || st.round.number !== round.number ||
        (st.data && (st.data.part ? st.data.part.number : null) !== st.scope);
      const atEnd = !fresh && st.data && st.cursor >= span()[1] - span()[0] - 0.05;
      st.key = key;
      st.round = round;
      st.number = round ? round.number : null;
      st.data = round ? M().report(round, config, L, st.scope) : null;
      st.trace = null;
      st.over = null;
      if (!round) return true;
      if (fresh) {
        stop();
        st.hover = null;
        const peak = st.data.formation.peak;
        st.drone = peak ? peak.id : drones.find((k) => round.drones[k]) || drones[0];
        st.odrone = drones.find((k) => round.drones[k] && round.drones[k].odom.length) || drones[0];
      }
      if (fresh || atEnd) st.cursor = span()[1] - span()[0];
      return true;
    }

    // the time the replay shows: [from, to]
    const span = () => [st.data.from, st.data.to];

    // a take-off or landing round shown alone: the limits count from hover until the swarm lands
    const notJudged = () => Boolean(st.data.part) && !st.data.spans.length;

    // a drone further from its set point than the limit at some time of the flight
    const flagged = (k) => st.data.formation.drones.some((x) => x.id === k && x.peak !== null && x.peak > st.data.formation.limit);

    function droneButtons(id, selected, warn) {
      for (const b of $(id).children) {
        const k = Number(b.dataset.v);
        b.disabled = !st.round.drones[k];
        setClass(b, `${k === selected ? 'on' : ''} ${warn(k) ? 'w' : ''}`.trim());
        b.setAttribute('aria-pressed', k === selected);
      }
    }

    // ---------------------------------------------------------------- top

    function drawTop() {
      const r = st.round;
      const d = st.data;
      const part = d && d.part;
      setText($('rTitle'), !r ? 'Nothing recorded yet' : part ? M().roundLabel(part) : 'All rounds');
      setText($('rWhen'), r ? `${date(r.date)}  |  ${time(r.date)}` : '');
      // the rounds of the flight shown: all of them together, or one
      setHTML($('rRounds'), seg('rRoundSeg', r ? [['all', 'All rounds'], ...d.rounds.map((x) => [x.number, `${x.number} · ${x.name}`])] : [], 'Round'));
      for (const b of $('rRoundSeg').children) {
        const on = b.dataset.v === String(part ? part.number : 'all');
        setClass(b, on ? 'on' : '');
        b.setAttribute('aria-pressed', on);
      }
      // several recorded flights: one is picked here, by when it was and what it was flown with (SIM, HW, DEMO, ? = older page)
      const tag = (x) => (!x.source ? '?' : x.source.demo ? 'DEMO' : x.source.simulated ? 'SIM' : 'HW');
      const flights = rounds().slice(-8);
      $('rFlight').hidden = flights.length < 2;
      const options = flights.map((x) => `<option value="${x.number}">${esc(`${date(x.date)} ${time(x.date)} · ${tag(x)}`)}</option>`).join('');
      if ($('rFlight').dataset.options !== options) {
        $('rFlight').dataset.options = options;
        setHTML($('rFlight'), options);
      }
      if (r) $('rFlight').value = String(r.number);
      const word = !r ? 'NO DATA' : running() ? 'FLYING' : d.verdict;
      setText($('rWord'), word);
      setClass($('rVerdict'), `panel r-verdict ${word === 'PASSED' ? 'pass' : word === 'FAILED' ? 'fail' : 'open'}`);
      const partial = r && !r.fromStart ? ' The page joined after take-off.' : '';
      const cut = r && M().cutShort(r, running()) ? ' The log ends before the swarm was down.' : '';
      setText($('rSummary'), !r ? 'Nothing recorded.' : running() ? `The flight is still running. So far: ${d.summary.toLowerCase()}`
        : `${d.summary}${partial}${cut}`);
      setText($('rDate'), r ? `${date(r.date)}  |  ${time(r.date)}` : '—');
      setText($('rOperator'), config.operator);
      // simulated and physical flights must never be mistaken for each other (the guidelines ask for this in every report)
      const src = r && r.source;
      const kind = !src ? 'UNKNOWN' : src.demo ? 'DEMO DATA' : src.simulated ? 'SIMULATION' : 'PHYSICAL DRONES';
      setText($('rSource'), r ? `${kind}${src && src.useCase && !src.demo ? `  |  ${src.useCase}` : ''}` : '—');
      setClass($('rSource'), `src ${kind === 'PHYSICAL DRONES' ? 'hw' : kind === 'UNKNOWN' ? '' : 'sim'}`);
      setText($('rRun'), r ? (part ? M().roundLabel(part) : d.run) : '—');
      $('rEmpty').hidden = Boolean(r);
      $('rBody').hidden = !r;
      setText($('rEmpty'), 'The report is made from what this page receives during a flight. Keep the page open from before ARM ' +
        'until every drone has landed; the flight then appears here.');
    }

    // ---------------------------------------------------------------- spatial replay

    // the drone from above in a ring, drawn at 0, 0
    const glyph = (color) => `<circle class="dr" r="11" fill="${C.bg}" stroke="${color}"/>` +
      `<g fill="none" stroke="${color}" stroke-width="1.1"><path d="M-4 -4 4 4M-4 4 4 -4"/><circle cx="-4.6" cy="-4.6" r="2.3"/>` +
      '<circle cx="4.6" cy="-4.6" r="2.3"/><circle cx="-4.6" cy="4.6" r="2.3"/><circle cx="4.6" cy="4.6" r="2.3"/></g>' +
      `<rect x="-1.8" y="-1.8" width="3.6" height="3.6" fill="${color}"/>`;

    function drawReplay() {
      const d = st.data;
      const [from, to] = span();
      const cursor = from + clamp(st.cursor, 0, to - from);
      const svg = $('replay');
      const W = svg.clientWidth || 640;
      const H = svg.clientHeight || 480;
      svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
      const P = projector({ az: st.az, el: st.el, zk: 0.88, box: roomBox(L), w: W, h: H, pad: clamp(W * 0.06, 24, 34) });
      let s = room(P, L, { size: 11, walls: true, edges: false, step: 0.5 }) + fence(P, L);
      const marks = [];
      const over = (r) => 100 * Math.hypot(r[2] - r[6], r[3] - r[7], r[4] - r[8]) > d.formation.limit;
      for (const [key, drone] of Object.entries(st.round.drones)) {
        const since = Math.max(from, cursor - TRAIL_S);
        for (const part of runs(M().within(drone.track, [[from, to]]))) {
          s += P.line(part.map((r) => [r[2], r[3], r[4]]), C.muted, 'stroke-dasharray="3 4" opacity="0.8"');
        }
        for (const part of runs(M().within(drone.odom, [[since, cursor]]))) {
          s += P.line(part.map((r) => [r[1], r[2], r[3]]), C.view, 'stroke-width="2" stroke-linecap="round"');
        }
        // the parts of the trail further than the limit from the set point
        for (const part of runs(M().within(drone.track, [[since, cursor]]))) {
          let wide = [];
          for (const r of [...part, null]) {
            if (r && over(r)) wide.push([r[6], r[7], r[8]]);
            else {
              s += P.line(wide, C.amber, 'stroke-width="2.8" stroke-linecap="round"');
              wide = [];
            }
          }
        }
        const now = M().at(drone.odom, cursor, [1, 2, 3], 1.5);
        if (now) {
          const set = M().at(drone.track, cursor, [2, 3, 4]);
          const bad = set && 100 * Math.hypot(set[0] - now[0], set[1] - now[1], set[2] - now[2]) > d.formation.limit;
          marks.push({ id: Number(key), p: now, color: bad ? C.amber : C.view });
        }
      }
      marks.sort((a, b) => P.depth(b.p[0], b.p[1]) - P.depth(a.p[0], a.p[1]));
      for (const m of marks) s += dropLine(P, m.p, { color: m.color === C.view ? C.muted : m.color, z0: box.z[0], r: 0.03 });
      for (const m of marks) {
        const [x, y] = P(...m.p);
        s += `<g transform="translate(${f1(x)} ${f1(y)})">${glyph(m.color)}</g>${idTag(x + 22, y - 13, `D${m.id}`, { color: m.color, size: 10 })}`;
      }
      if (!marks.length) s += svgText(W / 2, 18, 'No position recorded at this time', 'r-svgnote', 'middle');
      setHTML(svg, s);

      const slider = $('pSlider');
      slider.max = (to - from).toFixed(2);
      if (document.activeElement !== slider || st.playing) slider.value = cursor - from;
      setText($('pTime'), `${clock(cursor - from)} / ${clock(to - from)}`);
      if (!st.playing) setText($('pPlayText'), cursor >= to - 0.05 ? 'Replay' : 'Play replay');
      setText($('pShown'), d.part ? `${M().roundLabel(d.part)}  |  ${clock(from)} – ${clock(to)} after ARM`
        : 'Whole flight: reaching hover to landing');
      drawErrorCursor();
    }

    function stop() {
      clearInterval(st.playing);
      st.playing = null;
      setHTML($('pIcon'), PLAY);
      setText($('pPlayText'), 'Replay');
      cancelAnimationFrame(raf);
      raf = 0;
      Object.assign(st, { yaw: st.toYaw, pitch: st.toPitch });
    }

    function play() {
      if (st.playing) {
        stop();
        drawReplay();
        return;
      }
      const [from, to] = span();
      const length = to - from;
      if (st.cursor >= length - 0.05) st.cursor = 0;
      const rate = Math.max(1, length / REPLAY_S);
      let last = performance.now();
      st.playing = setInterval(() => {
        const t = performance.now();
        st.cursor = Math.min(length, st.cursor + (rate * (t - last)) / 1000);
        last = t;
        if (st.cursor >= length) stop();
        drawReplay();
      }, 70);
      setHTML($('pIcon'), PAUSE);
      setText($('pPlayText'), 'Pause');
    }

    // ---------------------------------------------------------------- drone flight view: a time × height × speed cube

    let raf = 0;
    let pointer = null; // the mouse over the cube, CSS pixels
    let dragFrom = null;

    // the selected drone from reaching hover to landing: samples, error windows and the axis ranges
    function trace() {
      if (st.trace && st.trace.id === st.drone) return st.trace;
      const d = st.data;
      const drone = st.round.drones[st.drone] || { odom: [], track: [] };
      const inFlight = (t) => d.spans.some(([a, b]) => t >= a && t <= b);
      const error = (t) => {
        const a = M().at(drone.track, t, [2, 3, 4, 6, 7, 8]);
        return a ? 100 * Math.hypot(a[0] - a[3], a[1] - a[4], a[2] - a[5]) : 0;
      };
      let last = -Infinity;
      const all = M().within(drone.odom, [[d.from, d.to]]).map((r) => {
        const e = inFlight(r[0]) ? error(r[0]) : 0;
        const p = { t: r[0] - d.from, h: r[3], v: r[4], e, bad: e > d.formation.limit, gap: r[0] - last > BREAK_S };
        last = r[0];
        return p;
      });
      // the longest stretches over the limit; the one with the largest error is named in the picture
      let worst = null;
      let stretch = null;
      for (const p of all) {
        if (!p.bad || p.gap) stretch = null;
        if (!p.bad) continue;
        if (!stretch) stretch = { first: p, e: p.e };
        stretch.e = Math.max(stretch.e, p.e);
        if (!worst || stretch.e > worst.e) worst = stretch;
      }
      // fewer points to draw: one of every `step`, keeping every change of state and gap
      const step = Math.max(1, Math.ceil(all.length / 400));
      const points = all.filter((p, i) => i % step === 0 || p.gap || p === (worst && worst.first) ||
        (i > 0 && all[i - 1].bad !== p.bad) || (i + 1 < all.length && (all[i + 1].gap || all[i + 1].bad !== p.bad)));
      const max = (key) => all.reduce((a, p) => Math.max(a, p[key]), 0);
      st.trace = {
        id: st.drone, points, worst: worst && worst.first,
        max: [Math.max(1, d.to - d.from), niceMax(max('h') * 1.1, 0.5), niceMax(max('v') * 1.1, 0.05)],
      };
      return st.trace;
    }

    const AXES = [
      { name: 'Time (s)', short: 'Time', unit: ' s', color: 'x', digits: 0, read: 1 },
      { name: 'Height (m)', short: 'Height', unit: ' m', color: 'z', digits: 1, read: 2 },
      { name: 'Speed (m/s)', short: 'Speed', unit: ' m/s', color: 'y', digits: 2, read: 3 },
    ];

    function drawCube() {
      const holder = $('vBox');
      const canvas = $('vCanvas');
      const W = holder.clientWidth;
      const H = holder.clientHeight;
      if (!W || !H || !st.round) return;
      const dpr = Math.max(root.devicePixelRatio || 1, printing() ? 2 : 1);
      if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {
        canvas.width = Math.round(W * dpr);
        canvas.height = Math.round(H * dpr);
      }
      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, W, H);
      // painted, not left transparent: a printed page shows a transparent canvas as white
      ctx.fillStyle = window.getComputedStyle(document.documentElement).getPropertyValue('--view-bg').trim() || C.bg;
      ctx.fillRect(0, 0, W, H);
      const font = getComputedStyle(holder).fontFamily;
      const data = trace();
      const S = Math.min(W * 0.3, (H - 90) * 0.32) * st.zoom;
      const [yaw, pitch] = [(st.yaw * Math.PI) / 180, (st.pitch * Math.PI) / 180];
      const [cy, sy, cp, sp] = [Math.cos(yaw), Math.sin(yaw), Math.cos(pitch), Math.sin(pitch)];
      // a point of the cube (-1..1 on each axis: time, height, speed) on the picture
      const proj = ([x, y, z]) => {
        const x1 = x * cy - z * sy;
        const d1 = x * sy + z * cy;
        return { x: W / 2 + x1 * S, y: H / 2 + 18 - (y * cp + d1 * sp) * S, z: d1 * cp - y * sp };
      };
      const norm = (p) => [p.t, p.h, p.v].map((v, i) => clamp(v / data.max[i], 0, 1) * 2 - 1);
      const along = (axis, t, u, v) => {
        const p = [u, v];
        p.splice(axis, 0, t);
        return p;
      };
      const line = (points, color, width = 1) => {
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        ctx.beginPath();
        points.forEach((p, i) => {
          const q = proj(p);
          if (i) ctx.lineTo(q.x, q.y);
          else ctx.moveTo(q.x, q.y);
        });
        ctx.stroke();
      };

      // grid on the three far faces
      for (let a = 0; a < 3; a++) {
        const unit = [0, 0, 0];
        unit[a] = 1;
        const side = proj(unit).z >= proj([0, 0, 0]).z ? 1 : -1;
        for (let t = -1; t <= 1.001; t += 0.5) {
          const [p, q] = [[along(a, side, t, -1), along(a, side, t, 1)], [along(a, side, -1, t), along(a, side, 1, t)]];
          line(p, C.line);
          line(q, C.line);
        }
      }
      // the volume under the trace, drawn from the back
      const pieces = [];
      const runsOf = [];
      for (const p of data.points) {
        if (p.gap || !runsOf.length) runsOf.push([]);
        runsOf[runsOf.length - 1].push(p);
      }
      for (const run of runsOf) {
        for (let i = 1; i < run.length; i++) {
          const a = norm(run[i - 1]);
          const b = norm(run[i]);
          const faces = (p) => [[p[0], -1, -1], [p[0], p[1], -1], [p[0], p[1], p[2]], [p[0], -1, p[2]]];
          const [A, B] = [faces(a), faces(b)];
          for (let k = 0; k < 4; k++) {
            const j = (k + 1) % 4;
            const corners = [A[k], A[j], B[j], B[k]].map(proj);
            pieces.push({ corners, k, z: corners.reduce((s, c) => s + c.z, 0) });
          }
        }
      }
      pieces.sort((p, q) => q.z - p.z);
      const grey = 'rgba(141, 150, 146, 0.08)';
      const fills = [grey, tint('accent', 0.08), tint('accent', 0.13), grey];
      ctx.globalAlpha = st.fade; // the volume is hidden only in the Height × Speed view
      for (const piece of pieces) {
        if (st.fade <= 0.005) break;
        ctx.fillStyle = fills[piece.k];
        ctx.beginPath();
        piece.corners.forEach((c, i) => (i ? ctx.lineTo(c.x, c.y) : ctx.moveTo(c.x, c.y)));
        ctx.closePath();
        ctx.fill();
      }
      ctx.globalAlpha = 1;
      for (let a = 0; a < 3; a++) {
        for (const u of [-1, 1]) for (const v of [-1, 1]) line([along(a, -1, u, v), along(a, 1, u, v)], C.line2);
      }
      // the trace, red where the drone was over the error limit
      ctx.lineJoin = 'round';
      for (const run of runsOf) {
        line(run.map(norm), C.green, 2.2);
        let wide = [];
        for (const p of [...run, null]) {
          if (p && p.bad) wide.push(norm(p));
          else {
            if (wide.length > 1) line(wide, C.red, 4.2);
            wide = [];
          }
        }
      }

      // axes from one corner of the cube, with ticks and names
      const o = proj([-1, -1, -1]);
      const axes = [];
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (let a = 0; a < 3; a++) {
        const q = proj(along(a, 1, -1, -1));
        const length = Math.hypot(q.x - o.x, q.y - o.y);
        if (length < 40) continue;
        const mid = [(o.x + q.x) / 2, (o.y + q.y) / 2];
        let [nx, ny] = [-(q.y - o.y) / length, (q.x - o.x) / length];
        if (nx * (mid[0] - W / 2) + ny * (mid[1] - H / 2 - 18) < 0) [nx, ny] = [-nx, -ny];
        axes[a] = { p: o, q, length };
        const color = C[AXES[a].color];
        line([[-1, -1, -1], along(a, 1, -1, -1)], color, 1.8);
        const ticks = DW.ticks(0, data.max[a], length < 180 ? 2 : 4);
        const tick = (v, len) => {
          const f = v / data.max[a];
          const [x, y] = [o.x + (q.x - o.x) * f, o.y + (q.y - o.y) * f];
          ctx.beginPath();
          ctx.moveTo(x, y);
          ctx.lineTo(x + nx * len, y + ny * len);
          ctx.stroke();
          return [x, y];
        };
        ctx.lineWidth = 1;
        for (let v = 0; v <= data.max[a] * 1.0001; v += ticks.step / 5) tick(v, 3);
        ctx.font = `10px ${font}`;
        ctx.fillStyle = C.muted;
        for (const v of ticks.values) {
          const [x, y] = tick(v, 6);
          if (a && v === 0) continue; // one 0 at the shared corner
          ctx.fillText(v.toFixed(ticks.digits), x + nx * 17, y + ny * 17);
        }
        ctx.save();
        ctx.translate(mid[0] + nx * 36, mid[1] + ny * 36);
        let angle = Math.atan2(q.y - o.y, q.x - o.x);
        if (angle > Math.PI / 2 + 0.01) angle -= Math.PI;
        if (angle < -Math.PI / 2 + 0.01) angle += Math.PI;
        ctx.rotate(angle);
        ctx.font = `600 11px ${font}`;
        // the axis colours of the dark theme are faint: the name stays readable
        ctx.fillStyle = C.muted;
        ctx.fillText(AXES[a].name, 0, 0);
        ctx.fillStyle = color;
        ctx.fillRect(-ctx.measureText(AXES[a].name).width / 2, 7, ctx.measureText(AXES[a].name).width, 2);
        ctx.restore();
      }

      const dot = (q, fill, r) => {
        ctx.fillStyle = fill;
        ctx.strokeStyle = C.ink;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(q.x, q.y, r, 0, 2 * Math.PI);
        ctx.fill();
        ctx.stroke();
      };
      // the label of the worst error window
      if (data.worst) {
        const q = proj(norm(data.worst));
        const text = `Error @ ${clock(data.worst.t)}`;
        // below the view buttons (two rows on a narrow screen)
        const y = Math.max(holder.querySelector('.over.left').offsetHeight + 22, q.y - 32);
        ctx.strokeStyle = C.red;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(q.x, q.y - 7);
        ctx.lineTo(q.x, y + 9);
        ctx.stroke();
        dot(q, C.red, 5.5);
        ctx.font = `700 11px ${font}`;
        const w = ctx.measureText(text).width + 16;
        const x = clamp(q.x, w / 2 + 4, W - w / 2 - 4);
        ctx.fillStyle = C.red;
        ctx.fillRect(x - w / 2, y - 10, w, 20);
        ctx.fillStyle = '#ffffff';
        ctx.fillText(text, x, y);
      }
      if (!data.points.length) {
        ctx.font = `12px ${font}`;
        ctx.fillStyle = C.muted;
        ctx.fillText(`No position of D${st.drone} from reaching hover to landing`, W / 2, H - 18);
      }
      cubeHover(ctx, { data, proj, norm, axes, W, H, font });
    }

    // under the pointer: the value of an axis, or the sample of the trace
    function cubeHover(ctx, { data, proj, norm, axes, W, H, font }) {
      const out = $('vRead');
      const hide = () => { out.hidden = true; };
      if (!pointer || dragFrom || printing()) return hide();
      for (let a = 0; a < 3; a++) {
        const axis = axes[a];
        if (!axis) continue;
        const [dx, dy] = [axis.q.x - axis.p.x, axis.q.y - axis.p.y];
        const f = clamp(((pointer.x - axis.p.x) * dx + (pointer.y - axis.p.y) * dy) / axis.length ** 2, 0, 1);
        const [x, y] = [axis.p.x + dx * f, axis.p.y + dy * f];
        if (Math.hypot(pointer.x - x, pointer.y - y) > 9) continue;
        ctx.fillStyle = C[AXES[a].color];
        ctx.beginPath();
        ctx.arc(x, y, 4.5, 0, 2 * Math.PI);
        ctx.fill();
        const text = `${AXES[a].short} ${(data.max[a] * f).toFixed(AXES[a].read)}${AXES[a].unit}`;
        ctx.font = `600 11px ${font}`;
        const w = ctx.measureText(text).width + 16;
        const bx = x + w + 14 > W ? x - 14 - w : x + 14;
        const by = clamp(y - 30, 4, H - 26);
        ctx.fillStyle = C.bg;
        ctx.fillRect(bx, by, w, 22);
        ctx.strokeStyle = C.line2;
        ctx.lineWidth = 1;
        ctx.strokeRect(bx + 0.5, by + 0.5, w - 1, 21);
        ctx.fillStyle = C.ink;
        ctx.textAlign = 'left';
        ctx.fillText(text, bx + 8, by + 11);
        return hide();
      }
      let best = null;
      let closest = 26;
      for (const p of data.points) {
        const q = proj(norm(p));
        const m = Math.hypot(pointer.x - q.x, pointer.y - q.y);
        if (m < closest) [closest, best] = [m, { p, q }];
      }
      if (!best) return hide();
      ctx.fillStyle = best.p.bad ? C.red : C.green;
      ctx.strokeStyle = C.ink;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(best.q.x, best.q.y, 5, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
      out.hidden = false;
      setClass(out, best.p.bad ? 'r-read err' : 'r-read');
      return setHTML(out, `<div><span class="x">Time</span><b>${clock(best.p.t)}</b></div><div><span class="z">Height</span><b>${best.p.h.toFixed(2)} m</b></div>` +
        `<div><span class="y">Speed</span><b>${best.p.v.toFixed(3)} m/s</b></div>`);
    }

    function drawFlightView() {
      setText($('vWho'), `D${st.drone}  |  ${st.data.part ? M().roundLabel(st.data.part) : 'reaching hover to landing'}`);
      droneButtons('vDrone', st.drone, flagged);
      cubeButtons();
      drawCube();
    }

    function cubeButtons() {
      for (const b of $('vView').children) {
        const on = Number(b.dataset.v) === st.view;
        setClass(b, on ? 'on' : '');
        b.setAttribute('aria-pressed', on);
      }
      setText($('vZoom'), `${Math.round(100 * st.zoom)}%`);
      $('vOut').disabled = st.zoom <= 1;
      $('vIn').disabled = st.zoom >= 1.6;
    }

    function nearestView() {
      const turn = (d) => ((((d + 180) % 360) + 360) % 360) - 180;
      const far = (v) => Math.hypot(turn(st.toYaw - v.yaw), st.toPitch - v.pitch);
      return VIEWS.reduce((a, v, i) => (far(v) < far(VIEWS[a]) ? i : a), 0);
    }

    function turnTo() {
      if (raf) return;
      const step = () => {
        const [dy, dp] = [st.toYaw - st.yaw, st.toPitch - st.pitch];
        const done = Math.abs(dy) < 0.3 && Math.abs(dp) < 0.3;
        st.yaw = done ? st.toYaw : st.yaw + dy * 0.22;
        st.pitch = done ? st.toPitch : st.pitch + dp * 0.22;
        raf = done ? 0 : requestAnimationFrame(step);
        drawCube();
      };
      raf = requestAnimationFrame(step);
    }

    // the volume under the trace: shown in Time × Height and Time × Speed, gone (quick fade) in Height × Speed, back (quick fade) when turned by hand
    const FADE_S = 0.15;
    let fadeRaf = 0;
    let fadeAt = 0;
    function fadeVolume(to) {
      st.fadeTo = to;
      if (fadeRaf || st.fade === to) return;
      fadeAt = performance.now();
      const step = (t) => {
        const dt = (t - fadeAt) / 1000;
        fadeAt = t;
        st.fade = st.fadeTo > st.fade ? Math.min(st.fadeTo, st.fade + dt / FADE_S) : Math.max(st.fadeTo, st.fade - dt / FADE_S);
        drawCube();
        fadeRaf = st.fade === st.fadeTo ? 0 : requestAnimationFrame(step);
      };
      fadeRaf = requestAnimationFrame(step);
    }

    function goView(i) {
      fadeVolume(VIEWS[i].name === 'Height × Speed' ? 0 : 1); // end-on in Height × Speed the volume would cover the whole plane
      st.view = i;
      st.toYaw = VIEWS[i].yaw + 360 * Math.round((st.toYaw - VIEWS[i].yaw) / 360);
      st.toPitch = VIEWS[i].pitch;
      cubeButtons();
      turnTo();
    }

    function zoomCube(step) {
      st.zoom = clamp(Math.round((st.zoom + step) * 100) / 100, 1, 1.6);
      cubeButtons();
      drawCube();
    }

    // ---------------------------------------------------------------- the four cards

    const TAG = { pass: 'ok', fail: 'bad', nodata: '' };
    const verdict = (id, v) => setTag($(id), VERDICT[v], TAG[v]);
    const fact = (id, values, bad) => values.forEach((v, i) => {
      setText($(`${id}${i}`), v);
      setClass($(`${id}${i}`), i === bad ? 'bad' : '');
    });
    const big = (id, value, unit, v) => setHTML($(id), `<b class="${v}">${esc(value)}</b><small>${esc(unit)}</small>`);

    // A card's small graph over the flight: the allowed range shaded, the limit, a line (red outside the limit) or one
    // stem per event, the marked point, and the values under the pointer.
    // o: { dur, top, limit, ok: [lo, hi], line: [[t, v]], events: [{ t, v, who }], bad(v), mark: { t, v, text, below },
    //      name, value(v), badText, label(v), gap }
    function mini(svg, o) {
      svg._o = o;
      if (!svg._hooked) {
        svg._hooked = true;
        const move = (e) => {
          const r = svg.getBoundingClientRect();
          svg._x = ((e.clientX - r.left) / r.width) * svg.clientWidth;
          mini(svg, svg._o);
        };
        svg.addEventListener('pointermove', move);
        svg.addEventListener('pointerdown', move);
        svg.addEventListener('pointerleave', () => {
          svg._x = null;
          mini(svg, svg._o);
        });
      }
      const W = svg.clientWidth || 280;
      const H = svg.clientHeight || 130;
      const [l, r, t, b] = [34, 12, 8, 20];
      const X = (v) => l + (clamp(v, 0, o.dur) / o.dur) * (W - l - r);
      const Y = (v) => t + ((o.top - clamp(v, 0, o.top)) / o.top) * (H - t - b);
      let s = `<rect class="m-ok" x="${l}" y="${f1(Y(o.ok[1]))}" width="${W - l - r}" height="${f1(Math.max(0, Y(o.ok[0]) - Y(o.ok[1])))}"/>`;
      s += `<path class="m-lim" d="M${l} ${f1(Y(o.limit))}H${W - r}"/>`;
      s += `<path class="m-ax x" d="M${l} ${H - b}H${W - r}"/><path class="m-ax y" d="M${l} ${t}V${H - b}"/>`;
      for (let i = 0; i <= 12; i++) s += `<path class="m-ax x" d="M${f1(X((o.dur * i) / 12))} ${H - b}v${i % 6 ? 2 : 4}"/>`;
      [0, o.dur / 2, o.dur].forEach((v, i) => {
        s += svgText(X(v), H - 5, `${Math.round(v)}${i === 2 ? ' s' : ''}`, 'm-tk', i === 2 ? 'end' : 'middle');
      });
      const near = (a, b2) => Math.abs(Y(a) - Y(b2)) < 11;
      for (const v of [o.limit, 0, o.top]) {
        if (v !== o.limit && near(v, o.limit)) continue;
        s += `<path class="m-ax y" d="M${l - 4} ${f1(Y(v))}h4"/>` + svgText(l - 7, Y(v) + 3.5, o.label(v), v === o.limit ? 'm-tk lim' : 'm-tk', 'end');
      }
      if (o.line) {
        for (const part of runs(o.line, o.gap || 1.5)) {
          const path = (rows) => `M${rows.map((p) => `${f1(X(p[0]))} ${f1(Y(p[1]))}`).join('L')}`;
          s += `<path class="m-line" d="${path(part)}"/>`;
          let wide = [];
          for (const p of [...part, null]) {
            if (p && o.bad(p[1])) wide.push(p);
            else {
              if (wide.length) s += `<path class="m-line bad" d="${path(wide.length > 1 ? wide : [wide[0], wide[0]])}"/>`;
              wide = [];
            }
          }
        }
      }
      for (const e of o.events || []) {
        const cls = o.bad(e.v) ? ' bad' : '';
        s += `<path class="m-stem${cls}" d="M${f1(X(e.t))} ${f1(Y(0))}V${f1(Y(e.v))}"/><rect class="m-dot${cls}" x="${f1(X(e.t) - 3)}" y="${f1(Y(e.v) - 3)}" width="6" height="6"/>`;
      }
      if (o.mark) {
        const cls = o.bad(o.mark.v) ? 'm-mark bad' : 'm-mark';
        const x = X(o.mark.t);
        const flip = x > W * 0.62;
        const y = clamp(Y(o.mark.v) + (o.mark.below ? 15 : -6), t + 8, H - b - 4);
        s += `<circle class="${cls}" cx="${f1(x)}" cy="${f1(Y(o.mark.v))}" r="5"/>` + svgText(flip ? x - 8 : x + 8, y, o.mark.text, `${cls} txt`, flip ? 'end' : 'start');
      }
      if (!(o.line && o.line.length) && !(o.events && o.events.length) && o.empty) {
        s += svgText((l + W - r) / 2, (t + H - b) / 2 - 12, o.empty, 'm-tk', 'middle');
      }
      const hx = svg._x;
      if (hx !== null && hx !== undefined && hx >= l - 4 && hx <= W - r + 4 && !printing()) {
        const at = clamp(((hx - l) / (W - l - r)) * o.dur, 0, o.dur);
        let found = null;
        if (o.events) {
          const e = o.events.reduce((a, c) => (!a || Math.abs(c.t - at) < Math.abs(a.t - at) ? c : a), null);
          if (e && Math.abs(e.t - at) < o.dur * 0.1) found = { t: e.t, v: e.v, who: `  D${e.who}` };
        } else {
          const p = nearest(o.line || [], at, o.gap || 1.5);
          if (p) found = { t: p[0], v: p[1], who: p[2] ? `  ${p[2]}` : '' };
        }
        if (found) {
          const bad = o.bad(found.v);
          s += `<path class="m-cur" d="M${f1(X(found.t))} ${t}V${H - b}"/><circle class="m-dot${bad ? ' bad' : ''}" cx="${f1(X(found.t))}" cy="${f1(Y(found.v))}" r="3.5"/>`;
          s += readout(X(found.t), t, [[`T ${clock(found.t)}${found.who}`, 'mute'], [`${o.name} ${o.value(found.v)}`, ''],
            [bad ? o.badText : 'Within limit', bad ? 'bad' : 'good']], 0, W);
        }
      }
      setHTML(svg, s);
    }

    function drawCards() {
      const d = st.data;
      const f = d.formation;
      verdict('fVerdict', f.verdict);
      setText($('fLimit'), `${f.rmsLimit} cm`);
      big('fBig', f.average === null ? '—' : f.average.toFixed(1), f.average === null ? '' : 'cm average of the drones', f.verdict);
      setHTML($('fTiles'), f.drones.map((x) => {
        const bad = x.rms !== null && x.rms > f.rmsLimit;
        return `<div class="tile${bad ? ' bad' : x.rms === null ? ' none' : ''}">${QUAD}<b>${cm(x.rms)}</b><span>D${x.id}</span><small>${x.peak === null ? 'no set point' : `peak ${cm(x.peak)}`}</small></div>`;
      }).join(''));
      const dur = Math.max(1, d.to - d.from);
      const shift = (t) => t - d.from;

      const w = d.wave;
      verdict('wVerdict', w.verdict);
      big('wBig', w.peak ? Math.round(w.peak.ms) : '—', w.peak ? 'ms peak lag' : '', w.verdict);
      mini($('wChart'), {
        dur, top: Math.max(w.limit * 2, w.peak ? w.peak.ms * 1.2 : 0), limit: w.limit, ok: [0, w.limit], gap: 1.1,
        line: w.series.map((p) => [shift(p.t), p.ms, `D${p.id}`]), bad: (v) => v > w.limit,
        name: 'Lag', value: (v) => `${Math.round(v)} ms`, badText: `Over limit (> ${w.limit} ms)`, label: (v) => String(Math.round(v)),
        mark: w.peak && { t: shift(w.peak.t), v: w.peak.ms, text: `D${w.peak.id} ${Math.round(w.peak.ms)} ms` },
        empty: w.waved ? 'No lag measured' : `No wave in this ${d.part ? 'round' : 'flight'}`,
      });
      fact('wFact', [w.min ? `${Math.round(w.min.ms)} ms` : '—', w.peak ? `${Math.round(w.peak.ms)} ms @ ${clock(shift(w.peak.t))}` : '—', `${w.limit} ms`], w.verdict === 'fail' ? 1 : -1);
      setHTML($('wNote'), w.peak ? `<b>&gt; ${w.limit} ms</b> fails` : w.waved ? 'The set height did not move enough to measure a lag' : `No wave in this ${d.part ? 'round' : 'flight'}`);

      const s = d.separation;
      const min = s.limit.toFixed(2);
      verdict('sVerdict', s.verdict);
      big('sBig', s.min ? s.min.value.toFixed(2) : '—', s.min ? 'm closest' : '', s.verdict);
      drawSeparation(s, shift, dur);
      fact('sFact', [s.min ? `${s.min.value.toFixed(2)} m @ ${clock(shift(s.min.t))}` : '—', s.max ? `${s.max.toFixed(2)} m` : '—', `≥ ${min} m`], s.verdict === 'fail' ? 0 : -1);
      setHTML($('sNote'), s.min ? `Closer than <b>${min} m</b> fails (the controller's limit). A pair takes over once it is 1 cm closer for at least 0.3 s` : 'Needs two drones flying');
    }

    // the closest distance over the flight: one coloured stretch per pair that was the closest
    function drawSeparation(s, shift, dur) {
      const top = Math.max(s.limit * 2, s.max ? s.max * 1.2 : 1);
      const shown = [...new Set(s.leaders.map((l) => `${l.a}-${l.b}`))];
      setHTML($('sLegend'), s.pairs.map((p) => {
        const name = `D${p.a}–D${p.b}`;
        const led = shown.includes(`${p.a}-${p.b}`);
        return `<span class="${led ? '' : 'idle'}" title="${led ? `${name} was the closest pair at some time` : `${name} was never the closest pair`}">` +
          `<i class="sw block" style="--c:${pairColor(p.a, p.b)}"></i>${name}</span>`;
      }).join('') + lg(C.red, `Min ${s.limit.toFixed(2)} m`, 'dsh'));
      const stretches = s.leaders.map((l, n) => {
        const next = s.leaders[n + 1];
        const to = next && next.from - l.to < 0.05 ? next.from : l.to;
        const rows = s.closest.filter((r) => r[0] >= l.from - 1e-6 && r[0] <= to + 1e-6);
        return { ...l, to, rows };
      });
      DW.chart($('sChart'), {
        x: { min: 0, max: dur, label: 'Time (s)', ticks: 8 }, y: { min: 0, max: top, label: 'Distance (m)' }, gap: 0.5,
        limits: [{ y: s.limit, label: `min ${s.limit.toFixed(2)} m` }],
        areas: stretches.map((l) => ({
          points: [[shift(l.from), 0, top], ...l.rows.map((r) => [shift(r[0]), 0, top]), [shift(l.to), 0, top]], fill: wash(pairColor(l.a, l.b), 0.2),
        })),
        series: stretches.map((l) => ({
          points: l.rows.map((r) => [shift(r[0]), r[1]]), color: pairColor(l.a, l.b), width: 2.4, name: `D${l.a}–D${l.b}`, digits: 2, unit: ' m',
        })),
        // the pair's name on its stretch, where there is room for it
        glyphs: stretches.filter((l) => (l.to - l.from) / dur > 0.07).map((l) => ({
          x: shift((l.from + l.to) / 2), y: top * 0.9, color: C.ink, text: `${l.a}–${l.b}`,
        })),
      });
      $('sChart').dataset.stretches = stretches.map((l) => `${l.a}-${l.b}`).join(' ');
    }

    // ---------------------------------------------------------------- flight overview: set point against estimate

    const overviewOf = (k) => {
      st.over = st.over || new Map();
      if (!st.over.has(k)) st.over.set(k, M().overview(st.round, k, running()));
      return st.over.get(k);
    };
    // something the overview of a drone should draw attention to
    const logProblem = (k) => {
      const o = overviewOf(k);
      return o.noData.length > 0 || o.endsAt !== null || o.noSet.length > 0 || o.mismatch.length > 0;
    };
    let view = null; // what the pointer handling needs: { ov, T0, T1, X(W, t), charts: [{ svg, m, W, Y }] }

    // "FORMATION 4 LINE" -> "FORMATION", "KILL 2" -> "KILL D2"
    function commandName(text) {
      const words = text.split(/\s+/);
      return words[0] === 'KILL' && words[1] ? `KILL D${words[1]}` : words[0];
    }

    const LEFT = 60;
    const RIGHT = 14;
    const SHORT = { 'Formation: Line': 'LINE', 'Formation: Circle': 'CIRCLE', 'Take-off': 'T/O', Landing: 'LAND', Hover: 'HOV', Armed: 'ARM', Wave: 'WAVE' };

    function drawRibbon() {
      const { ov, X } = view;
      const svg = $('oRib');
      const W = svg.clientWidth || 1200;
      const commands = st.round.commands || [];
      let s = '';
      for (const p of ov.bands) {
        const a = X(W, p.from) + 1;
        const b = X(W, p.to) - 1;
        if (b - a < 1) continue;
        const full = p.name.toUpperCase();
        const fits = (t) => t && b - a > t.length * 7.4 + 6;
        const label = fits(full) ? full : fits(SHORT[p.name]) ? SHORT[p.name] : '';
        s += `<g class="ov-rb"><title>${esc(`${p.name}: ${p.from.toFixed(1)} to ${p.to.toFixed(1)} s`)}</title><rect x="${f1(a)}" y="1.5" width="${f1(b - a)}" height="24" rx="4"/>${
          label ? svgText((a + b) / 2, 17.5, label, '', 'middle') : ''}</g>`;
      }
      // command names under the ribbon, on as many lines as it takes not to overlap
      const lines = [];
      for (const c of commands) {
        const x = X(W, c.t) + 4;
        const name = commandName(c.text);
        const width = name.length * 6.6 + 10;
        const at = Math.min(x, W - width);
        let row = lines.findIndex((end) => end <= at);
        if (row < 0) row = lines.length;
        lines[row] = at + width;
        s += `<g><title>${esc(`${c.text} at ${c.t.toFixed(1)} s`)}</title>${svgText(at, 42 + row * 12, name, 'ov-evt')}</g>`;
      }
      const H = commands.length ? 48 + 12 * (lines.length - 1) : 30;
      s += '<path class="ov-cur" id="oRibCur" d="M0 0" />';
      svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
      svg.style.height = `${H}px`;
      setHTML(svg, s);
    }

    function drawGraph(m, el, last) {
      const { ov, X, T1 } = view;
      const svg = el.querySelector('svg');
      const none = el.querySelector('.ov-none');
      const why = !ov.hasData ? `No data of D${ov.id} was recorded in this flight.`
        : !m.recorded ? `Velocity components were not recorded in this flight${st.round.v >= 2 ? '' : ' (it was saved by an earlier version of this page)'}.` : '';
      svg.style.display = why ? 'none' : '';
      none.hidden = !why;
      setText(none, why);
      setHTML(el.querySelector('.ov-meta'), why ? '' : m.whole
        ? `Whole flight<i class="sep">|</i>rms <b>${small(m.whole.rms)}</b><i class="sep">|</i>max <b>${small(m.whole.max)}</b>`
        : 'No set point recorded');
      if (why) return;
      const W = svg.clientWidth || 1200;
      const H = last ? 196 : 164;
      const [TP, B] = [20, H - (last ? 40 : 14)];
      const raw = m.raw.filter((p) => ov.mismatch.some((x) => p[0] >= x.from - 1 && p[0] <= x.to + 1));
      let lo = Infinity;
      let hi = -Infinity;
      for (const list of [m.est, m.set, raw]) {
        for (const p of list) {
          lo = Math.min(lo, p[1]);
          hi = Math.max(hi, p[1]);
        }
      }
      if (!Number.isFinite(lo)) [lo, hi] = [0, 1];
      const half = Math.max(hi - lo, 0.1) * 0.58;
      [lo, hi] = [(lo + hi) / 2 - half, (lo + hi) / 2 + half];
      const ticks = DW.ticks(lo, hi, 4);
      const Y = (v) => TP + ((hi - v) / (hi - lo)) * (B - TP);
      const x = (t) => X(W, t);
      let s = '';
      ov.bands.forEach((p, i) => {
        if (i % 2) s += `<rect class="ov-pb" x="${f1(x(p.from))}" y="${TP}" width="${f1(Math.max(0, x(p.to) - x(p.from)))}" height="${B - TP}"/>`;
        if (i) s += `<path class="ov-psep" d="M${f1(x(p.from))} ${TP}V${B}"/>`;
      });
      for (const v of ticks.values) {
        s += `<path class="ov-gl" d="M${LEFT} ${f1(Y(v))}H${W - RIGHT}"/>` + svgText(LEFT - 8, Y(v) + 3.5, v.toFixed(ticks.digits), 'ov-tk', 'end');
      }
      s += `<path class="ov-ax x" d="M${LEFT} ${B}H${W - RIGHT}"/><path class="ov-ax y" d="M${LEFT} ${TP}V${B}"/>`;
      const tx = DW.ticks(0, T1, W < 600 ? 5 : 10);
      for (const t of tx.values) {
        s += `<path class="ov-ax x" d="M${f1(x(t))} ${B}v4"/>`;
        if (last) s += svgText(x(t), B + 16, t.toFixed(tx.digits), 'ov-tk', 'middle');
      }
      if (last) s += svgText((LEFT + W - RIGHT) / 2, B + 32, `time since ${M().timeZero(st.round)} (s)`, 'ov-axn x', 'middle');
      s += `<text class="ov-axn y" transform="translate(13 ${(TP + B) / 2}) rotate(-90)" text-anchor="middle">(${m.unit})</text>`;

      // rms of each phase that had a set point; the worst one is placed first, the others where there is room
      const taken = [];
      const order = m.phases.map((p, i) => i).filter((i) => m.phases[i] && m.phases[i].n >= 5)
        .sort((a, b) => (b === m.worst) - (a === m.worst) || m.phases[b].n - m.phases[a].n);
      for (const i of order) {
        const full = `rms ${small(m.phases[i].rms)}`;
        const band = ov.bands[i];
        const room2 = x(band.to) - x(band.from);
        const w = full.length * 6.2 + 6;
        const c = clamp((x(band.from) + x(band.to)) / 2, LEFT + w / 2, W - RIGHT - w / 2);
        // the worst phase is always named; another one only where its text fits above its own phase
        if (i !== m.worst && (w > room2 + 6 || taken.some(([a, b]) => c + w / 2 > a && c - w / 2 < b))) continue;
        taken.push([c - w / 2, c + w / 2]);
        s += svgText(c, TP - 7, full, `ov-rms${i === m.worst ? ' w' : ''}`, 'middle');
      }

      // what is missing, and where the raw camera pose disagrees
      // texts: the longest that fits inside the band is written; `over` may stick out of the band, not out of the graph
      let labels = '';
      const band = (a, b, texts, { cls = '', over = false } = {}) => {
        const [x0, x1] = [x(a), Math.max(x(b), x(a) + 2)];
        const room3 = over ? W - LEFT - RIGHT : x1 - x0;
        const text = texts.find((t) => room3 > t.length * 6.4 + 8) || '';
        s += `<g><title>${esc(texts[0])}</title><rect class="ov-ann${cls}" x="${f1(x0)}" y="${TP}" width="${f1(x1 - x0)}" height="${B - TP}" fill="url(#ovHatch)"/></g>`;
        const half = text.length * 3.2;
        if (text) labels += svgText(clamp((x0 + x1) / 2, LEFT + half, W - RIGHT - half), over ? B - 8 : (TP + B) / 2 + 4, text, `ov-annt${cls}`, 'middle');
      };
      for (const [a, b] of ov.noData) band(a, b, ['No data logged', 'No data']);
      for (const [a, b] of ov.noSet) band(a, b, ['No set point logged', 'No set point']);
      const end = ov.endsAt !== null ? ov.endsAt : ov.truncated ? ov.duration : null;
      if (end !== null) {
        const at = `${end.toFixed(1)} s`;
        band(end, T1, [`Log ends at ${at} · incomplete`, `Log ends at ${at}`, 'Log ends', 'End']);
      }
      for (const miss of ov.mismatch) {
        const max = `max ${miss.cm.toFixed(1)} cm`;
        band(miss.from, miss.to, [`Camera vs estimate | ${max}`, `Mismatch | ${max}`], { cls: ' mis', over: true });
      }
      // the lines break where samples are missing
      const path = (list, cls) => {
        const d = runs(list, M().LOG.gapS).map((r) => `M${r.map((p) => `${f1(x(p[0]))} ${f1(Y(p[1]))}`).join('L')}`).join('');
        return d ? `<path class="${cls}" d="${d}"/>` : '';
      };
      s += path(m.est, 'ov-est') + path(m.set, 'ov-set') + path(raw, 'ov-raw') + labels;
      s += `<rect class="hit" x="${LEFT}" y="0" width="${W - LEFT - RIGHT}" height="${B}"/><g class="ov-hv"></g>`;
      svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
      svg.style.height = `${H}px`;
      setHTML(svg, s);
      view.charts.push({ svg, m, raw, W, Y, TP, B });
    }

    // one dotted line per command, from the phase ribbon down through all graphs
    function drawGuides() {
      const panel = $('oPanel');
      const rib = $('oRib');
      const guides = $('oGuides');
      const last = view.charts[view.charts.length - 1];
      const commands = st.round.commands || [];
      if (!last || !rib.clientWidth || !commands.length) {
        setHTML(guides, '');
        return;
      }
      const p = panel.getBoundingClientRect();
      const r = rib.getBoundingClientRect();
      const end = last.svg.getBoundingClientRect().top - p.top - panel.clientTop + last.B;
      const y0 = r.top - p.top - panel.clientTop + 27;
      const x0 = r.left - p.left - panel.clientLeft;
      guides.setAttribute('width', panel.clientWidth);
      guides.setAttribute('height', panel.clientHeight);
      setHTML(guides, commands.map((c) => `<path class="ov-evl" d="M${f1(x0 + view.X(rib.clientWidth, c.t))} ${f1(y0)}V${f1(end)}"/>`).join(''));
    }

    // one cursor over the ribbon and all six graphs
    function drawHover() {
      if (!view) return;
      const t = printing() ? null : st.hover;
      const cursor = $('oRibCur');
      if (cursor) cursor.setAttribute('d', t === null ? 'M0 0' : `M${f1(view.X($('oRib').clientWidth, t))} 0V28`);
      const phase = t === null ? null : view.ov.bands.find((p) => t >= p.from && t <= p.to);
      for (const c of view.charts) {
        const g = c.svg.querySelector('.ov-hv');
        if (t === null) {
          g.innerHTML = '';
          continue;
        }
        const x = view.X(c.W, t);
        const gap = M().LOG.gapS / 2;
        const e = nearest(c.m.est, t, gap);
        const set = nearest(c.m.set, t, gap);
        const miss = view.ov.mismatch.some((m) => t >= m.from - 1 && t <= m.to + 1) ? nearest(c.raw, t, gap) : null;
        const dot = (p, cls) => (p ? `<circle class="${cls}" cx="${f1(view.X(c.W, p[0]))}" cy="${f1(c.Y(p[1]))}" r="3.2"/>` : '');
        const rows = [[`T+${t.toFixed(1)} s${phase ? `  ·  ${phase.name}` : ''}`, 'mute'],
          e ? [`Estimate ${e[1].toFixed(3)}`, 'good'] : ['No data logged', 'mute'],
          set ? [`Set ${set[1].toFixed(3)}${e ? `   Δ ${e[1] - set[1] >= 0 ? '+' : '−'}${Math.abs(e[1] - set[1]).toFixed(3)}` : ''}`, ''] : ['No set point', 'mute']];
        if (miss) rows.push([`Camera ${miss[1].toFixed(3)}`, 'warn']);
        g.innerHTML = `<path class="ov-cur" d="M${f1(x)} ${c.TP}V${c.B}"/>${dot(e, 'ov-de')}${dot(set, 'ov-ds')}${readout(x, c.TP + 2, rows, LEFT, c.W - 2)}`;
      }
    }

    function drawOverview() {
      const r = st.round;
      if (!r.drones[st.odrone]) st.odrone = drones.find((k) => r.drones[k]) || drones[0];
      const ov = overviewOf(st.odrone);
      droneButtons('oDrone', st.odrone, (k) => Boolean(r.drones[k]) && (logProblem(k) || flagged(k)));
      setText($('oRound'), 'All rounds');
      setHTML($('oSub'), `D${st.odrone}<i class="sep">|</i>whole flight<i class="sep">|</i>${Math.round(ov.duration)} s`);
      const commands = r.commands || [];
      setHTML($('oLegend'), lg(C.muted, 'Set point (controller)', 'dsh') + lg('var(--g)', `Estimate (${source})`) +
        (ov.mismatch.length ? lg('var(--amber)', 'Raw camera where it disagrees', 'dot') : '') +
        (commands.length ? '<span><i class="ov-key"></i>Command sent</span>' : '') +
        '<span><b class="wk">rms</b>Worst phase for that graph</span>');
      const dur = Math.max(1, ov.duration);
      const T0 = -Math.min(1.5, dur * 0.012);
      const T1 = ov.truncated ? dur * 1.08 : dur;
      view = { ov, T0, T1, charts: [], X: (W, t) => LEFT + ((t - T0) / (T1 - T0)) * (W - LEFT - RIGHT) };
      const holder = $('oCharts');
      if (!holder.children.length) {
        holder.innerHTML = ov.metrics.map((m) => `<div class="ov-graph"><div class="ph-h"><h2>${m.title}<small>${m.unit}</small></h2><span class="grow"></span><span class="ov-meta"></span></div>` +
          `<svg id="ov-${m.id}" class="ov-plot" role="img" aria-label="${m.title}: set point against the estimate over the whole flight"></svg><p class="ov-none" hidden></p></div>`).join('');
        for (const svg of [$('oRib'), ...holder.querySelectorAll('svg')]) {
          const move = (e) => {
            if (!view) return;
            const rect = svg.getBoundingClientRect();
            const px = e.clientX - rect.left;
            const t = view.T0 + ((px - LEFT) / (rect.width - LEFT - RIGHT)) * (view.T1 - view.T0);
            st.hover = px < LEFT - 6 || px > rect.width - RIGHT + 4 ? null : clamp(t, 0, view.T1);
            drawHover();
          };
          svg.addEventListener('pointermove', move);
          svg.addEventListener('pointerdown', move);
          svg.addEventListener('pointerleave', () => {
            st.hover = null;
            drawHover();
          });
        }
      }
      drawRibbon();
      ov.metrics.forEach((m, i) => drawGraph(m, holder.children[i], i === ov.metrics.length - 1));
      drawGuides();
      drawHover();
      const notes = [`rms and max compare the set point with the estimate of the same controller tracking message; the line "estimate" is /droneK/odom. The set point exists only while the controller flies a drone.`];
      if (mocap) notes.push('This use case has no raw camera path to compare with.');
      else if (!ov.hasRaw) notes.push('No raw camera pose was recorded, so camera and estimate cannot be compared.');
      else notes.push(`Red band: the raw camera pose was more than ${M().LOG.mismatchCm} cm from the estimate for ${M().LOG.mismatchS} s or longer (a threshold of this page, not of the controller).`);
      if (!(r.v >= 2)) notes.push('This flight was saved by an earlier version of the page: the armed time, command markers and velocity components are not in it.');
      else if (!commands.length) notes.push('No command was seen on /swarm/command in this flight, so there are no command markers.');
      setText($('oNote'), notes.join(' '));
    }

    // ---------------------------------------------------------------- the graphs below

    // what the error section shows: one block per round, or the round that is shown alone
    const blocks = () => (st.data.part ? [st.data.part] : st.data.rounds);

    // the x range of a graph on screen, from the clip rectangle the chart draws: { left, width }
    function plotArea(svg) {
      const rect = svg && svg.querySelector('clipPath rect');
      return rect ? { left: Number(rect.getAttribute('x')), width: Number(rect.getAttribute('width')) } : null;
    }

    // the replay time as a line in the error graph of the stretch it is in
    function drawErrorCursor() {
      const [from, to] = span();
      const t = from + clamp(st.cursor, 0, to - from);
      let placed = false;
      blocks().forEach((w, i) => {
        const el = $(`eCur${i}`);
        const area = plotArea($(`eErr${i}`));
        if (!el) return;
        const inside = !placed && area && t >= w.from - 0.01 && t <= w.to + 0.01;
        el.hidden = !inside;
        if (inside) {
          placed = true;
          el.style.left = `${area.left + ((t - w.from) / Math.max(0.1, w.to - w.from)) * area.width}px`;
        }
      });
    }

    // a click in an error graph moves the replay there
    function seek(e) {
      const svg = e.target.closest('svg[data-block]');
      const area = plotArea(svg);
      if (!area || !st.data) return;
      const w = blocks()[Number(svg.dataset.block)];
      const x = e.clientX - svg.getBoundingClientRect().left;
      if (x < area.left || x > area.left + area.width) return;
      const t = w.from + ((x - area.left) / area.width) * (w.to - w.from);
      const [from, to] = span();
      stop();
      st.cursor = clamp(t, from, to) - from;
      drawReplay();
    }

    const ANGLES = [['Roll', 5], ['Pitch', 6], ['Yaw', 7]]; // column of a recorded odometry sample

    function drawError() {
      const d = st.data;
      const f = d.formation;
      const list = blocks();
      const lim = config.caution.tiltDeg;
      setText($('ePeak'), f.peak ? `D${f.peak.id} reached ${cm(f.peak.value)} at ${clock(f.peak.t)}` : notJudged() ? 'not judged in this round' : 'no tracking data');
      setHTML($('eLegend'), f.drones.map((x) => lg(droneColor(x.id), `D${x.id}`)).join('') + lg(C.red, `Peak limit ${f.limit} cm`, 'dsh') +
        lg(C.ink, 'Hover reached / wave begins', 'dot'));
      setText($('eNote'), 'One block per round: arm, take-off and hover until the first command given in hover; then one round for every ' +
        'command given in hover (formation, wave, go to) until the next one; the landing last. Times count from ARM.');
      setHTML($('eBlocks'), list.map((w, i) => {
        const title = M().roundLabel(w);
        const back = w.hover !== null ? ` · ${w.kind === 'start' ? 'in hover' : 'back in hover'} at ${clock(w.hover)}`
          : w.kind === 'command' ? ' · did not return to hover' : '';
        const graph = (id, name, extra = '') => `<figure><figcaption>${name}</figcaption><div class="plot"><svg id="${id}" ${extra} role="img" aria-label="${title}: ${name} against time"></svg>${extra ? `<span id="eCur${i}" class="r-cursor" hidden></span>` : ''}</div></figure>`;
        return `<article class="eblock"><div class="eb-head"><h3>${title}</h3><span class="sub2">${clock(w.from)} – ${clock(w.to)}${back}</span></div>` +
          `<div class="eb-error">${graph(`eErr${i}`, 'Distance from the set point (cm)', `data-block="${i}"`)}</div>` +
          `<div class="eb-angles">${ANGLES.map(([name]) => graph(`e${name}${i}`, `${name} (°)`)).join('')}</div></article>`;
      }).join(''));
      list.forEach((w, i) => {
        const length = Math.max(0.1, w.to - w.from);
        const x = { min: 0, max: length, label: 'Time since the round began (s)', ticks: 8 };
        const vlines = [...(w.hover === null ? [] : [{ x: w.hover - w.from, color: C.ink, label: 'Hover' }]),
          ...w.waves.map((t) => ({ x: t - w.from, color: C.ink, label: 'Wave' }))];
        const link = {}; // one cross-hair for the four graphs of a block
        const drone = (k) => st.round.drones[k] || { odom: [], track: [] };
        const errors = f.drones.map((row) => ({ id: row.id, points: M().errorSeries(drone(row.id), [[w.from, w.to]]).map((p) => [p[0] - w.from, p[1]]) }));
        const most = Math.max(0, ...errors.map((e) => Math.max(0, ...e.points.map((p) => p[1]))));
        const series = (points, id, more) => ({ points, color: droneColor(id), width: 1.6, name: `D${id}`, end: true, ...more });
        DW.chart($(`eErr${i}`), {
          x, link, vlines, y: { min: 0, max: Math.max(f.limit * 1.6, most * 1.15), label: 'Error (cm)' },
          limits: [{ y: f.limit, label: `limit ${f.limit} cm` }],
          series: errors.map((e) => series(e.points, e.id, { digits: 1, unit: ' cm' })),
        });
        for (const [name, column] of ANGLES) {
          const limited = name !== 'Yaw';
          DW.chart($(`e${name}${i}`), {
            x: { ...x, ticks: 4, label: '(s)' }, link, vlines,
            y: { label: `${name} (°)`, signed: true, include: limited ? [-lim, lim] : [0], minSpan: 2 * lim },
            bands: limited ? [{ y0: -lim, y1: lim, fill: tint('accent', 0.07) }] : [],
            series: f.drones.map((row) => series(M().within(drone(row.id).odom, [[w.from, w.to]]).map((r) => [r[0] - w.from, r[column]]), row.id, { digits: 0, unit: '°' })),
          });
        }
      });
      drawErrorCursor();
    }

    // ---------------------------------------------------------------- drawing and controls

    function drawAll() {
      drawTop();
      if (!st.round) return;
      drawCards();
      drawError(); // before the replay: its time cursor lies on this graph
      drawReplay();
      drawFlightView();
      drawOverview();
    }

    function draw() {
      if (load()) drawAll();
    }

    const click = (id, fn) => $(id).addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (b && !b.disabled) fn(b.dataset.v, b);
    });
    $('rBack').addEventListener('click', () => {
      stop();
      app.show('flight');
    });
    $('rExport').addEventListener('click', () => window.print());
    // the recording as it is, for anything the page does not draw
    $('rData').addEventListener('click', () => {
      if (!st.round) return;
      const name = `drona-flight-${st.round.number}-${new Date(st.round.date).toISOString().slice(0, 19).replace(/[:T]/g, '-')}.json`;
      const link = document.createElement('a');
      link.href = URL.createObjectURL(new Blob([JSON.stringify(st.round)], { type: 'application/json' }));
      link.download = name;
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 4000);
    });
    click('rRounds', (v) => v && pickRound(v === 'all' ? null : Number(v)));
    $('rFlight').addEventListener('change', (e) => pick(Number(e.target.value)));
    const resetReplay = () => {
      Object.assign(st, HOME);
      drawReplay();
    };
    $('pReset').addEventListener('click', resetReplay);
    $('replay').addEventListener('dblclick', resetReplay);
    $('pPlay').addEventListener('click', play);
    $('pSlider').addEventListener('input', (e) => {
      stop();
      st.cursor = Number(e.target.value);
      drawReplay();
    });
    $('eBlocks').addEventListener('click', seek);
    click('vDrone', (v) => {
      st.drone = Number(v);
      drawFlightView();
    });
    click('oDrone', (v) => {
      st.odrone = Number(v);
      drawOverview();
    });
    click('vView', (v) => goView(Number(v)));
    $('vOut').addEventListener('click', () => zoomCube(-0.15));
    $('vIn').addEventListener('click', () => zoomCube(0.15));

    // dragging turns a 3D picture
    drag($('replay'), (dx, dy) => {
      st.az += dx;
      st.el = clamp(st.el + dy, 0.02, 1.5);
      drawReplay();
    });
    const canvas = $('vCanvas');
    const where = (e) => {
      const r = canvas.getBoundingClientRect();
      return { x: e.clientX - r.left, y: e.clientY - r.top };
    };
    canvas.addEventListener('pointerdown', (e) => {
      dragFrom = [e.clientX, e.clientY];
      pointer = where(e);
      canvas.setPointerCapture(e.pointerId);
      cancelAnimationFrame(raf);
      raf = 0;
      Object.assign(st, { toYaw: st.yaw, toPitch: st.pitch });
      drawCube();
    });
    canvas.addEventListener('pointermove', (e) => {
      pointer = where(e);
      if (dragFrom) {
        fadeVolume(1);
        st.yaw = st.toYaw += (e.clientX - dragFrom[0]) * 0.5;
        st.pitch = st.toPitch = clamp(st.toPitch + (e.clientY - dragFrom[1]) * 0.5, -90, 90);
        dragFrom = [e.clientX, e.clientY];
        st.view = nearestView();
        cubeButtons();
      }
      drawCube();
    });
    const release = () => {
      if (!dragFrom) return;
      dragFrom = null;
      goView(nearestView());
    };
    canvas.addEventListener('pointerup', release);
    canvas.addEventListener('pointercancel', release);
    canvas.addEventListener('pointerleave', () => {
      pointer = null;
      drawCube();
    });
    canvas.addEventListener('wheel', (e) => {
      if (!e.ctrlKey) return;
      e.preventDefault();
      zoomCube(e.deltaY < 0 ? 0.05 : -0.05);
    }, { passive: false });

    return { draw, redraw: () => { st.key = ''; draw(); }, pick, stop };
  };
})(window);
