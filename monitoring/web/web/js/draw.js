// Drawing helpers shared by the screens: theme colours, small DOM helpers, shared components (legend entry, status tag,
// brand tile, attitude indicator) and the 3D pictures. Text that comes from ROS is escaped before it goes into the page.
(function (root) {
  const DW = (root.DW = root.DW || {});

  // colours of the two themes (css/style.css has the same two sets); C is changed in place when the theme is switched
  const PALETTES = {
    light: {
      bg: '#F9FAFB', panel: '#FFFFFF', panel2: '#F9FAFB', panel3: '#F3F4F6', line: '#E5E7EB', line2: '#D1D5DB',
      ink: '#111827', view: '#111827', text: '#111827', muted: '#6B7280', dim: '#9CA3AF', green: '#3B82F6',
      greenDark: '#2563EB', amber: '#D97706', red: '#DC2626', x: '#D9705A', y: '#8FBF7A', z: '#6F9FD8',
      onAccent: '#FFFFFF', plot: '#FFFFFF', card: '#FFFFFF', cautionBg: '#FFFBEB', criticalBg: '#FEF2F2',
      link: '#9CA3AF', droneBox: '#FFFFFF', accentRGB: '59, 130, 246', amberRGB: '217, 119, 6', redRGB: '220, 38, 38',
    },
    dark: {
      bg: '#08090A', panel: '#101213', panel2: '#16191B', panel3: '#1E2225', line: '#262B2E', line2: '#353B3F',
      ink: '#E9EDEB', view: 'rgba(233, 237, 235, 0.8)', text: '#A9B0AD', muted: '#8F9693', dim: '#7A817E', green: '#1E7B3A',
      greenDark: '#14602D', amber: '#CE8E1A', red: '#E64141',
      x: 'rgba(217, 112, 90, 0.4)', y: 'rgba(86, 114, 74, 0.4)', z: 'rgba(111, 159, 216, 0.4)',
      onAccent: '#DFE6E1', plot: '#0C0E0D', card: '#16191B', cautionBg: '#2A1F08', criticalBg: '#2A0F0F',
      link: '#3A4A40', droneBox: '#101213', accentRGB: '30, 123, 58', amberRGB: '206, 142, 26', redRGB: '230, 65, 65',
    },
  };
  const C = { ...PALETTES.dark };
  const LEVEL = {};
  const setLevels = () => Object.assign(LEVEL, { ok: C.ink, caution: C.amber, critical: C.red, idle: C.dim });
  setLevels();
  // translucent accent / amber / red for chart areas, as the theme has them
  const tint = (name, a) => `rgba(${C[name + 'RGB']}, ${a})`;

  // the theme: saved per browser, ?theme=dark|light overrides, dark is the default
  const THEMES = ['light', 'dark'];
  const theme = {
    name: 'dark',
    listeners: [],
    set(name, save = true) {
      if (!THEMES.includes(name)) return;
      theme.name = name;
      document.documentElement.setAttribute('data-theme', name);
      Object.assign(C, PALETTES[name]);
      setLevels();
      if (save) try { localStorage.setItem('drona-theme', name); } catch (e) { /* storage blocked: not remembered */ }
      theme.listeners.forEach((f) => f(name));
    },
    initial() {
      let name = new URLSearchParams(location.search).get('theme');
      if (!THEMES.includes(name)) try { name = localStorage.getItem('drona-theme'); } catch (e) { name = null; }
      return THEMES.includes(name) ? name : 'dark';
    },
  };
  theme.set(theme.initial(), false);

  const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const $ = (id) => document.getElementById(id);
  // change the page only when something changed: buttons keep their clicks and the browser does less work
  const setText = (el, t) => { if (el.textContent !== t) el.textContent = t; };
  const setClass = (el, c) => { if (el.getAttribute('class') !== c) el.setAttribute('class', c); };
  const setHTML = (el, html) => { if (el._html !== html) { el._html = html; el.innerHTML = html; } };

  const signed = (v) => `${Math.round(v) < 0 ? '−' : Math.round(v) > 0 ? '+' : ''}${Math.abs(Math.round(v))}°`;
  const clock = (s) => `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
  const nice = (s) => (s ? s[0].toUpperCase() + s.slice(1).toLowerCase() : '');

  // ---------------------------------------------------------------- shared components (styles in css/style.css)

  // one legend entry inside <div class="lgd">; kind: '' (line) | 'dsh' | 'dot' | 'block' | 'dm'. text is not escaped.
  const key = (color, text, kind = '') =>
    `<span><i class="sw${kind ? ` ${kind}` : ''}"${color ? ` style="--c:${color}"` : ''}></i>${text}</span>`;

  // a status tag <span class="tag">: kind '' | 'ok' | 'warn' | 'bad' | 'run'; an empty text hides it
  function setTag(el, text, kind = '') {
    el.classList.add('tag'); // other classes of the element stay
    for (const k of ['ok', 'warn', 'bad', 'run']) el.classList.toggle(k, k === kind);
    setHTML(el, text ? `<i></i>${esc(text)}` : '');
  }

  // the brand tile (home): app.js handles a click on any .js-home
  const brand = () => '<div class="panel brand js-home" role="link" tabindex="0" title="Pre-flight / flight">' +
    '<h1><img class="logo" src="assets/drona-logo.png" alt="Drona Aviation"></h1></div>';

  let ids = 0;
  // the attitude indicator: a round artificial horizon that rolls and pitches behind a fixed aircraft symbol
  function attitudeIcon() {
    const id = `adi${++ids}`;
    return `<svg class="adi off" viewBox="-50 -50 100 100" aria-hidden="true">
      <defs><clipPath id="${id}"><circle r="45"/></clipPath></defs><circle r="48.5" class="adi-rim"/>
      <g clip-path="url(#${id})"><g class="adi-hz">
        <rect x="-130" y="-130" width="260" height="130" class="adi-sky"/><rect x="-130" y="0" width="260" height="130" class="adi-gnd"/>
        <line x1="-130" x2="130" y1="0" y2="0" class="adi-hl"/>
        <path class="adi-lad" d="M-15 -36H15M-8 -18H8M-8 18H8M-15 36H15"/><path class="adi-ptr" d="M0 -44 -3.5 -38H3.5Z"/></g></g>
      <path class="adi-idx" d="M0 -49V-45M-24.5 -42.4 -22.5 -39M24.5 -42.4 22.5 -39M-42.4 -24.5 -39 -22.5M42.4 -24.5 39 -22.5"/>
      <g class="adi-ac"><path d="M-34 0H-14L0 -10 14 0H34"/><circle r="3.4"/></g></svg>`;
  }

  const ADI_CLASS = { caution: 'adi warn', critical: 'adi bad', idle: 'adi off' };
  // svg from attitudeIcon(); o = { roll, pitch } in degrees or null; level colours the aircraft symbol
  function setAttitude(svg, o, level) {
    setClass(svg, o ? ADI_CLASS[level] || 'adi' : 'adi off');
    // positive pitch is nose down (ROS), so the horizon moves up
    const p = o ? Math.max(-25, Math.min(25, o.pitch)) : 0;
    svg.querySelector('.adi-hz').setAttribute('transform', `rotate(${(o ? -o.roll : 0).toFixed(1)}) translate(0 ${(-1.8 * p).toFixed(1)})`);
  }

  // the numbers under an attitude indicator, in <span class="rp">
  function setRP(el, o, level) {
    setClass(el, `rp${level === 'caution' ? ' warn' : level === 'critical' ? ' bad' : ''}`);
    setHTML(el, `R <b class="r">${o ? signed(o.roll) : '—'}</b><em>|</em>P <b>${o ? signed(o.pitch) : '—'}</b><em>|</em>Y <b class="y">${o ? signed(o.yaw) : '—'}</b>`);
  }

  // ---------------------------------------------------------------- 3D pictures: draw into <svg class="r3">

  // What the swarm views show, from the limits: the 3 × 3 × 3 m room (origin: floor centre). A geofence that lies
  // elsewhere (or sticks out of the room and is small) is shown instead, centred on it, at least as wide as the room.
  function bounds(L) {
    const h = L.room.half;
    let [cx, cy, half] = [0, 0, h];
    const a = L.arena;
    if (a && a.enabled) {
      const inside = [0, 1].every((i) => a.min[i] >= -h - 1e-6 && a.max[i] <= h + 1e-6);
      const mid = [(a.min[0] + a.max[0]) / 2, (a.min[1] + a.max[1]) / 2];
      const wide = Math.max(a.max[0] - a.min[0], a.max[1] - a.min[1]) / 2;
      const away = Math.abs(mid[0]) > h || Math.abs(mid[1]) > h;
      if (!inside && (away || wide <= 2 * h)) [cx, cy, half] = [mid[0], mid[1], Math.max(h, wide)];
    }
    return { cx, cy, half, x: [cx - half, cx + half], y: [cy - half, cy + half], z: [0, L.room.height] };
  }
  // [[x0, x1], [y0, y1], [z0, z1]] of the same, for projector() and frame3d()
  const roomBox = (L) => { const b = bounds(L); return [b.x, b.y, b.z]; };

  // the geofence pyramid as { base: four corners [x, y, z], vertex: [x, y, z] }, or null when it is off
  function pyramid(L) {
    const p = L.pyramid;
    if (!p || !p.enabled || !p.vertex || !p.baseCornerA || !p.baseCornerB) return null;
    const [ax, ay, z] = p.baseCornerA;
    const [bx, by] = p.baseCornerB;
    const [x0, x1] = [Math.min(ax, bx), Math.max(ax, bx)];
    const [y0, y1] = [Math.min(ay, by), Math.max(ay, by)];
    return { base: [[x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z]], vertex: p.vertex };
  }

  // Orthographic view of a box turned by az (about z) and tilted by el, fitted into w × h.
  // box = [[xmin, xmax], [ymin, ymax], [zmin, zmax]]; zk squeezes the height. Returns P(x, y, z) -> [u, v] with
  // P.depth(x, y), P.path(points), P.line(points, stroke, attributes), P.k (pixels per unit), P.el
  function projector({ az = -Math.PI / 4, el = 0.48, zk = 0.8, box, w, h, pad = 24, zoom = 1 }) {
    const [ca, sa, ce, se] = [Math.cos(az), Math.sin(az), Math.cos(el), Math.sin(el)];
    const raw = (x, y, z) => {
      const X = x * ca - y * sa;
      const Y = x * sa + y * ca;
      return [X, -(z * zk * ce + Y * se)];
    };
    let [x0, x1, y0, y1] = [Infinity, -Infinity, Infinity, -Infinity];
    for (const x of box[0]) {
      for (const y of box[1]) {
        for (const z of box[2]) {
          const [u, v] = raw(x, y, z);
          x0 = Math.min(x0, u); x1 = Math.max(x1, u); y0 = Math.min(y0, v); y1 = Math.max(y1, v);
        }
      }
    }
    const k = zoom * Math.min((w - 2 * pad) / Math.max(1e-6, x1 - x0), (h - 2 * pad) / Math.max(1e-6, y1 - y0));
    const ox = w / 2 - (k * (x0 + x1)) / 2;
    const oy = h / 2 - (k * (y0 + y1)) / 2;
    const P = (x, y, z) => {
      const [u, v] = raw(x, y, z);
      return [ox + k * u, oy + k * v];
    };
    P.k = k;
    P.el = el;
    P.depth = (x, y) => x * sa + y * ca; // larger is farther from the viewer
    P.path = (points) => points.map((p) => P(p[0], p[1], p[2]).map((c) => c.toFixed(1)).join(' '));
    P.line = (points, stroke, extra = '') =>
      (points.length > 1 ? `<path d="M${P.path(points).join('L')}" fill="none" stroke="${stroke}" ${extra}/>` : '');
    return P;
  }

  // the values lo + step, lo + 2 step, ... below hi
  const between = (lo, hi, step) => {
    const out = [];
    for (let v = lo + step; step > 0 && v < hi - 1e-6; v += step) out.push(v);
    return out;
  };

  // the axes of a box in metres: a label at every whole metre (not 0 on the height axis), a small tick every 0.5 m
  function metricAxes(box) {
    return box.map(([lo, hi], i) => {
      const ticks = [];
      const minor = [];
      for (let v = Math.ceil(lo * 2 - 1e-6) / 2; v <= hi + 1e-6; v += 0.5) {
        if (i === 2 && v <= lo + 1e-6) continue;
        if (Math.abs(v - Math.round(v)) < 1e-6) ticks.push([v, String(Math.round(v))]);
        else minor.push(v);
      }
      return { name: ['X (m)', 'Y (m)', 'Z (m)'][i], ticks, minor };
    });
  }

  // The frame of a 3D picture: floor, floor grid, grid on the two far walls, box edges and the axes (X red, Y green,
  // Z blue) on the near floor edges and the left corner. Works for any box, also with other units (give the axes).
  // o: { size: font size in viewBox units, floor: true, step: grid spacing from the lower edges, number or [x, y, z]
  //      (0: none), walls: false, edges: true, axes: [x, y, z] | false (default: metres) }
  //      axis: { name, ticks: [[value, label]], minor: [value] }
  function frame3d(P, box, o = {}) {
    const [[x0, x1], [y0, y1], [z0, z1]] = box;
    const size = o.size || 10;
    const steps = Array.isArray(o.step) ? o.step : [0, 1, 2].map(() => (o.step === undefined ? 1 : o.step));
    const [gx, gy, gz] = [between(x0, x1, steps[0]), between(y0, y1, steps[1]), between(z0, z1, steps[2])];
    const [mx, my] = [(x0 + x1) / 2, (y0 + y1) / 2];
    const xf = P.depth(x1, my) > P.depth(x0, my) + 1e-9 ? x1 : x0; // the far walls
    const yf = P.depth(mx, y1) > P.depth(mx, y0) + 1e-9 ? y1 : y0;
    const [xn, yn] = [x0 + x1 - xf, y0 + y1 - yf];
    const d = (a, b) => `M${P.path([a, b]).join('L')}`;
    const path = (cls, str) => (str ? `<path class="${cls}" d="${str}"/>` : '');
    const corners = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
    let s = '';
    if (o.floor !== false) s += path('fl', `M${P.path(corners.map((c) => [c[0], c[1], z0])).join('L')}Z`);
    let grid = gx.map((x) => d([x, y0, z0], [x, y1, z0])).join('') + gy.map((y) => d([x0, y, z0], [x1, y, z0])).join('');
    if (o.walls) {
      for (const y of [y0, ...gy, y1]) grid += d([xf, y, z0], [xf, y, z1]);
      for (const x of [x0, ...gx, x1]) grid += d([x, yf, z0], [x, yf, z1]);
      for (const z of [...gz, z1]) grid += d([xf, y0, z], [xf, y1, z]) + d([x0, yf, z], [x1, yf, z]);
    }
    s += path('gl', grid);
    if (o.edges !== false) {
      s += path('box', corners.map((c) => d([c[0], c[1], z0], [c[0], c[1], z1])).join('') +
        `M${P.path(corners.map((c) => [c[0], c[1], z1])).join('L')}Z`);
    }
    if (o.axes === false) return s;
    const axes = o.axes || metricAxes(box);
    const left = corners.reduce((a, c) => (P(c[0], c[1], z0)[0] < P(a[0], a[1], z0)[0] - 1e-6 ? c : a));
    // for each axis: a point at value v, and a point further inside the box (ticks and labels point away from it)
    const where = [
      { at: (v) => [v, yn, z0], inner: (v) => [v, my, z0], lo: x0, hi: x1, cls: 'x' },
      { at: (v) => [xn, v, z0], inner: (v) => [mx, v, z0], lo: y0, hi: y1, cls: 'y' },
      { at: (v) => [left[0], left[1], v], inner: null, lo: z0, hi: z1, cls: 'z' },
    ];
    const f = (v) => v.toFixed(1);
    const text = (x, y, t, cls, anchor = 'middle') =>
      `<text class="${cls}" x="${f(x)}" y="${f(y)}" text-anchor="${anchor}" style="font-size:${size}px">${esc(t)}</text>`;
    where.forEach((w, i) => {
      const axis = axes[i];
      if (!axis) return;
      const out = (v) => {
        if (!w.inner) return [-1, 0];
        const [px, py] = P(...w.at(v));
        const [qx, qy] = P(...w.inner(v));
        const n = Math.hypot(px - qx, py - qy) || 1;
        return [(px - qx) / n, (py - qy) / n];
      };
      let marks = d(w.at(w.lo), w.at(w.hi));
      let labels = '';
      const tick = (v, len) => {
        const [px, py] = P(...w.at(v));
        const [ox, oy] = out(v);
        marks += `M${f(px)} ${f(py)}l${f(ox * len)} ${f(oy * len)}`;
      };
      for (const v of axis.minor || []) tick(v, size * 0.25);
      for (const [v, label] of axis.ticks || []) {
        tick(v, size * 0.45);
        const [px, py] = P(...w.at(v));
        const [ox, oy] = out(v);
        labels += text(px + ox * size * 1.1, py + oy * size * 1.1 + size * 0.35, label, 'tk', w.inner ? 'middle' : 'end');
      }
      s += path(`axl ${w.cls}`, marks) + labels;
      if (!axis.name) return;
      if (w.inner) {
        const v = (w.lo + w.hi) / 2;
        const [px, py] = P(...w.at(v));
        const [ox, oy] = out(v);
        s += text(px + ox * size * 3.1, py + oy * size * 3.1 + size * 0.35, axis.name, `axn ${w.cls}`);
      } else {
        const [px, py] = P(...w.at(w.hi));
        s += text(px, py - size * 1.2, axis.name, `axn ${w.cls}`);
      }
    });
    return s;
  }

  // the frame of the room as the limits give it (see bounds); o as for frame3d
  const room = (P, L, o = {}) => frame3d(P, roomBox(L), o);

  // the controller's limits inside the room: the camera view the drones are held inside, at height z (it narrows with
  // height) and down to the floor, the geofence rectangle on the floor and the geofence pyramid, when on
  function fence(P, L, z = L.takeoffHeight || 1) {
    let s = '';
    let view = DW.boundaries && DW.boundaries.viewCorners(L.cameraView, z);
    if (view) { // the box stays inside the room
      const [[x0, x1], [y0, y1]] = roomBox(L);
      view = view.map((c) => [Math.max(x0, Math.min(x1, c[0])), Math.max(y0, Math.min(y1, c[1]))]);
    }
    if (view) {
      const at = (h) => view.map((c) => [c[0], c[1], h]);
      s += `<path class="cview lo" d="M${P.path(at(0)).join('L')}Z${view.map((c) => `M${P.path([[c[0], c[1], 0], [c[0], c[1], z]]).join('L')}`).join('')}"/>` +
        `<path class="cview" d="M${P.path(at(z)).join('L')}Z"/>`;
    }
    const a = L.arena;
    if (a && a.enabled) {
      const r = [[a.min[0], a.min[1], 0], [a.max[0], a.min[1], 0], [a.max[0], a.max[1], 0], [a.min[0], a.max[1], 0]];
      s += `<path class="fence" d="M${P.path(r).join('L')}Z"/>`;
    }
    const y = pyramid(L);
    if (y) {
      s += `<path class="pyr" d="M${P.path(y.base).join('L')}Z${y.base.map((c) => `M${P.path([c, y.vertex]).join('L')}`).join('')}"/>`;
    }
    return s;
  }

  // a dashed line from the point p = [x, y, z] down to the floor, with a ring there. o: { color, z0: floor height,
  // r: ring radius in world units }
  function dropLine(P, p, o = {}) {
    const [x, y] = P(p[0], p[1], p[2]);
    const [fx, fy] = P(p[0], p[1], o.z0 || 0);
    const rx = Math.max(3, P.k * (o.r || 0.06));
    return `<g class="hz" style="--c:${o.color || C.view}"><path d="M${x.toFixed(1)} ${y.toFixed(1)}L${fx.toFixed(1)} ${fy.toFixed(1)}"/>` +
      `<ellipse cx="${fx.toFixed(1)}" cy="${fy.toFixed(1)}" rx="${rx.toFixed(1)}" ry="${Math.max(1.5, rx * Math.sin(P.el)).toFixed(1)}"/></g>`;
  }

  // an ID tag centred at the screen point x, y: a box with the text. o: { color, size: font size }
  function idTag(x, y, text, o = {}) {
    const size = o.size || 12;
    const w = String(text).length * size * 0.65 + size * 0.9;
    const h = size * 1.55;
    return `<g class="idt" style="--c:${o.color || C.view}" transform="translate(${x.toFixed(1)} ${y.toFixed(1)})">` +
      `<rect x="${(-w / 2).toFixed(1)}" y="${(-h / 2).toFixed(1)}" width="${w.toFixed(1)}" height="${h.toFixed(1)}"/>` +
      `<text y="${(size * 0.36).toFixed(1)}" style="font-size:${size}px">${esc(text)}</text></g>`;
  }

  // a small value box beside the screen point x, y (a height). o: { color, size, anchor: 'start' (right of x) | 'end' }
  function valueTag(x, y, text, o = {}) {
    const size = o.size || 11;
    const w = String(text).length * size * 0.6 + size * 0.9;
    const h = size * 1.5;
    const left = o.anchor === 'end' ? x - w : x;
    return `<g class="htag" style="--c:${o.color || C.view}"><rect x="${left.toFixed(1)}" y="${(y - h / 2).toFixed(1)}" width="${w.toFixed(1)}" height="${h.toFixed(1)}"/>` +
      `<text x="${(left + w / 2).toFixed(1)}" y="${(y + size * 0.36).toFixed(1)}" text-anchor="middle" style="font-size:${size}px">${esc(text)}</text></g>`;
  }

  // dragging on a picture: move(dx, dy) in radians-like steps while the pointer moves, release() at the end
  function drag(el, move, release = () => {}) {
    let from = null;
    el.addEventListener('pointerdown', (e) => {
      from = [e.clientX, e.clientY];
      el.setPointerCapture(e.pointerId);
    });
    el.addEventListener('pointermove', (e) => {
      if (!from) return;
      move((e.clientX - from[0]) * 0.008, (e.clientY - from[1]) * 0.006);
      from = [e.clientX, e.clientY];
    });
    const done = () => {
      if (from) release();
      from = null;
    };
    el.addEventListener('pointerup', done);
    el.addEventListener('pointercancel', done);
  }

  // A popup right at the button that opened it, so the pointer hardly moves: under it, or above when there is more room
  // there (then its class is "up" and its buttons are at the bottom). clear: a block it must not cover.
  function place(el, anchor, clear) {
    const a = anchor.getBoundingClientRect();
    const c = (clear || anchor).getBoundingClientRect();
    el.classList.remove('up');
    el.style.maxHeight = 'none';
    const below = root.innerHeight - c.bottom - 14;
    const above = c.top - 14;
    const up = el.scrollHeight > below && above > below;
    el.classList.toggle('up', up);
    el.style.maxHeight = `${Math.max(120, up ? above : below)}px`;
    const left = a.left + a.width / 2 - el.offsetWidth / 2;
    el.style.left = `${Math.max(8, Math.min(root.innerWidth - el.offsetWidth - 8, left))}px`;
    el.style.top = up ? 'auto' : `${Math.max(8, c.bottom + 6)}px`;
    el.style.bottom = up ? `${root.innerHeight - c.top + 6}px` : 'auto';
  }

  DW.ui = {
    C, LEVEL, theme, tint, esc, $, setText, setClass, setHTML, signed, clock, nice,
    place, key, setTag, brand, attitudeIcon, setAttitude, setRP,
    bounds, roomBox, pyramid, projector, metricAxes, frame3d, room, fence, dropLine, idTag, valueTag, drag,
  };
})(window);
