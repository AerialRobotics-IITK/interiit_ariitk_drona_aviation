// Two views of the swarm (flight screen): seen from above and in perspective (drag to rotate, zoom). Also what the
// flight screen says about each drone (flightStatus). The camera picture is in feed.js; styles are in css/flight.css.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { esc, setHTML, bounds, roomBox, pyramid, frame3d, fence, dropLine, idTag, valueTag } = DW.ui;

  const COLOR = { ok: 'var(--tx-view)', caution: 'var(--amber)', critical: 'var(--red)', idle: 'var(--dim)' };
  const isStale = (model, d, now) => !model.connected || model.odomAge(d, now) > model.config.noDataS;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const f1 = (v) => v.toFixed(1);

  // ---------------------------------------------------------------- what the flight screen says about one drone

  // metres the drone is outside the controller's geofence rectangle (x, y) or above its top; 0 inside or fence off
  function outsideBy(limits, o) {
    const a = limits.arena;
    if (!a || !a.enabled || !o) return 0;
    const off = (v, i) => Math.max(a.min[i] - v, 0, v - a.max[i]);
    return Math.hypot(off(o.x, 0), off(o.y, 1), Math.max(0, o.z - a.max[2]));
  }

  // model.status() with what a card of this screen should name first: the geofence, how close two drones came, and a
  // landing the controller decided on. { level, label, text, phase } like model.status.
  // Red stays the controller's own decision; "Outside fence" that only the page sees (the position against the
  // controller's limits) is amber.
  function flightStatus(model, d, now) {
    return model.settle(d, rawFlightStatus(model, d, now), now, 'flight');
  }
  function rawFlightStatus(model, d, now) {
    const st = model.status(d, now);
    if (model.config.kind === 'vision' || !model.connected) return st;
    const make = (level, label) => ({
      ...st, level, label, text: st.phase ? `${st.phase} · ${label[0].toLowerCase()}${label.slice(1)}` : label,
    });
    if (st.label === 'Killed' || st.label === 'Link lost' || st.label.startsWith('No data')) return st;
    if (d.fault === 'F1_FALLBACK' && d.cause === 'LINK_LOST') return make('critical', 'Link lost');
    const out = isStale(model, d, now) ? 0 : outsideBy(model.limits, d.odom);
    const code = (d.fault === 'F1_FALLBACK' && d.cause) || (d.landing && d.landing.code) || '';
    if (code === 'GEOFENCE_PYRAMID') return make('critical', 'Outside pyramid');
    if (code === 'GEOFENCE') return make('critical', out > 0.005 ? `Outside fence ${out.toFixed(2)} m` : 'Geofence fault');
    if (d.proximity) return make('critical', `Too close ${(d.proximity.cm / 100).toFixed(2)} m · D${d.proximity.other}`);
    if (st.level === 'critical') return st;
    if (d.landing) return make('critical', `${d.flight === 'LANDED' ? 'Landed' : 'Landing'}: ${d.landing.code || d.landing.reason}`);
    if (out > 0.01) return make('caution', `Outside fence ${out.toFixed(2)} m`);
    return st;
  }

  // the status without its numbers, for the small chips of the map
  const shortLabel = (label) =>
    (label.match(/^(Off path|Off mocap|Data age|No data|Outside fence|Outside pyramid|Too close|Landing|Landed)/) || [label])[0];

  // ---------------------------------------------------------------- seen from above

  // neighbours of the ring (by angle around the centre); drones on a line are chained end to end
  function links(list) {
    if (list.length < 2) return [];
    const cx = list.reduce((a, d) => a + d.odom.x, 0) / list.length;
    const cy = list.reduce((a, d) => a + d.odom.y, 0) / list.length;
    let xx = 0; let yy = 0; let xy = 0;
    for (const d of list) {
      const x = d.odom.x - cx;
      const y = d.odom.y - cy;
      xx += x * x; yy += y * y; xy += x * y;
    }
    const diff = Math.hypot(xx - yy, 2 * xy);
    const minor = (xx + yy - diff) / 2;
    const major = (xx + yy + diff) / 2;
    const line = list.length === 2 || minor < 0.04 * major;
    let order;
    if (line) {
      const a = 0.5 * Math.atan2(2 * xy, xx - yy);
      const at = (d) => d.odom.x * Math.cos(a) + d.odom.y * Math.sin(a);
      order = [...list].sort((p, q) => at(p) - at(q));
    } else {
      order = [...list].sort((p, q) => Math.atan2(q.odom.y - cy, q.odom.x - cx) - Math.atan2(p.odom.y - cy, p.odom.x - cx));
    }
    const out = order.slice(1).map((d, i) => [order[i], d]);
    if (!line) out.push([order[order.length - 1], order[0]]);
    return out;
  }

  const textW = (t, size) => t.length * size * 0.58;

  // the first of the places [x, y] where a w × h box covers nothing placed before (else the one covering least)
  function place(taken, places, w, h, W, H) {
    const box = ([x, y]) => {
      const cx = clamp(x, w / 2 + 2, W - w / 2 - 2);
      const cy = clamp(y, h / 2 + 2, H - h / 2 - 2);
      return [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2];
    };
    const covered = (b) => taken.reduce((a, t) => a + Math.max(0, Math.min(b[2], t[2]) - Math.max(b[0], t[0])) *
      Math.max(0, Math.min(b[3], t[3]) - Math.max(b[1], t[1])), 0);
    let best = null;
    for (const p of places) {
      const b = box(p);
      const c = covered(b);
      if (!best || c < best.c) best = { b, c };
      if (c === 0) break;
    }
    taken.push(best.b);
    return [(best.b[0] + best.b[2]) / 2, (best.b[1] + best.b[3]) / 2];
  }

  // What the map covers, [[x0, x1], [y0, y1]]: the geofence (the room when it is off), widened to keep a drone that
  // left it in the picture (up to half as much again on each side; further out it is drawn at the edge).
  function extent(limits, list, z = 1) {
    const a = limits.arena;
    const B = bounds(limits);
    let base = a && a.enabled ? [[a.min[0], a.max[0]], [a.min[1], a.max[1]]] : [B.x, B.y];
    const view = DW.boundaries.viewCorners(limits.cameraView, z); // the held camera view, if wider than that
    if (view) base = base.map(([lo, hi], i) => [Math.min(lo, ...view.map((c) => c[i])), Math.max(hi, ...view.map((c) => c[i]))]);
    return base.map(([lo, hi], i) => {
      const reach = (hi - lo) / 2;
      const at = list.map((d) => (i ? d.odom.y : d.odom.x));
      const min = Math.min(lo, ...at.filter((v) => v < lo).map((v) => Math.max(v - 0.2, lo - reach)));
      const max = Math.max(hi, ...at.filter((v) => v > hi).map((v) => Math.min(v + 0.2, hi + reach)));
      return [min, max];
    });
  }

  // o: { compact: the view is one of the small ones }
  function topView(svg, model, now, o = {}) {
    const W = svg.clientWidth;
    const H = svg.clientHeight;
    if (W < 60 || H < 60) return;
    svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
    const L = model.limits;
    const all = [...model.drones.values()].filter((d) => d.odom);
    const live = all.filter((d) => !isStale(model, d, now));
    const compact = Boolean(o.compact);
    const u = clamp(Math.min(W, H) / 640, 0.4, 1.3);
    const size = clamp(13 * u, 8.5, 14); // distance labels
    const R = clamp(23 * u, 9, 28); // the drone's disc
    const ring = R * 1.47;
    const pad = clamp(14 * u, 6, 18);
    const z = DW.boundaries.altitude(model);
    const [ex, ey] = extent(L, live, z);
    const k = Math.max(1, Math.min((W - 2 * pad) / (ex[1] - ex[0]), (H - 2 * pad) / (ey[1] - ey[0])));
    const X = (x) => W / 2 + (x - (ex[0] + ex[1]) / 2) * k;
    const Y = (y) => H / 2 - (y - (ey[0] + ey[1]) / 2) * k; // +y up
    const text = (x, y, t, s, cls = '', anchor = 'middle') =>
      `<text x="${f1(x)}" y="${f1(y)}" text-anchor="${anchor}" class="${cls}" style="font-size:${f1(s)}px">${esc(t)}</text>`;

    // the geofence (dashed green) with its metre grid; the plain room when the fence is off
    const a = L.arena;
    const on = Boolean(a && a.enabled);
    const B = bounds(L);
    const [fx, fy] = on ? [[a.min[0], a.max[0]], [a.min[1], a.max[1]]] : [B.x, B.y];
    let s = `<rect class="${on ? 'fence' : 'area'}" x="${f1(X(fx[0]))}" y="${f1(Y(fy[1]))}" width="${f1((fx[1] - fx[0]) * k)}" height="${f1((fy[1] - fy[0]) * k)}"/>`;
    const span = Math.max(fx[1] - fx[0], fy[1] - fy[0]);
    const step = span > 6 ? 2 : span >= 2 ? 1 : 0.5;
    const lines = ([lo, hi]) => {
      const out = [];
      for (let v = Math.ceil((lo + 0.12) / step) * step; v <= hi - 0.12; v += step) out.push(v);
      return out;
    };
    const grid = lines(fx).map((x) => `M${f1(X(x))} ${f1(Y(fy[0]))}V${f1(Y(fy[1]))}`).join('') +
      lines(fy).map((y) => `M${f1(X(fx[0]))} ${f1(Y(y))}H${f1(X(fx[1]))}`).join('');
    if (grid) s += `<path class="grd" d="${grid}"/>`;
    const view = DW.boundaries.viewCorners(L.cameraView, z); // where the controller holds the drones, at their height
    if (view) s += `<path class="cview" d="M${view.map((c) => `${f1(X(c[0]))} ${f1(Y(c[1]))}`).join('L')}Z"/>`;
    const pyr = pyramid(L); // seen from above: the base and the edges up to the vertex
    if (pyr) {
      const pt = (c) => `${f1(X(c[0]))} ${f1(Y(c[1]))}`;
      s += `<path class="pyramid" d="M${pyr.base.map(pt).join('L')}Z${pyr.base.map((c) => `M${pt(c)}L${pt(pyr.vertex)}`).join('')}"/>`;
    }
    const at = (d) => [clamp(X(d.odom.x), R, W - R), clamp(Y(d.odom.y), R, H - R)]; // where the drone is drawn
    const taken = all.map((d) => {
      const [x, y] = at(d);
      return [x - ring, y - ring, x + ring, y + ring];
    });
    if (!compact) {
      const [cx, cy] = [X(fx[1]) - 10, Y(fy[1]) + 17];
      s += text(cx, cy, '+y ↑  +x →', 10.5, 'axis', 'end');
      taken.push([cx - 70, cy - 12, cx, cy + 4]);
    }
    // the roof camera over the middle of the room: only for camera positioning, and when that point is in the picture
    const camera = model.config.position === 'camera' && model.config.kind === 'flight' &&
      ex[0] < 0 && ex[1] > 0 && ey[0] < 0 && ey[1] > 0;
    const [camX, camY] = [X(0), Y(0)];
    const c = clamp(1.2 * u, 0.6, 1.4);
    if (camera) taken.push([camX - 14 * c, camY - 11 * c, camX + 14 * c, camY + 28 * c]);

    let distances = '';
    for (const [p, q] of links(live)) {
      const flat = Math.hypot(p.odom.x - q.odom.x, p.odom.y - q.odom.y);
      const dist = Math.hypot(flat, p.odom.z - q.odom.z);
      const near = flat < L.tooClose.dStop && Math.abs(p.odom.z - q.odom.z) < L.tooClose.dzLayer;
      s += `<path class="lk${near ? ' bad' : ''}" d="M${f1(X(p.odom.x))} ${f1(Y(p.odom.y))}L${f1(X(q.odom.x))} ${f1(Y(q.odom.y))}"/>`;
      const t = `${dist.toFixed(2)} m`;
      const [w, h] = [textW(t, size) + size * 1.4, size * 1.9];
      const mid = (f, dy) => [X(p.odom.x + f * (q.odom.x - p.odom.x)), Y(p.odom.y + f * (q.odom.y - p.odom.y)) + dy];
      const [lx, ly] = place(taken, [mid(0.5, 0), mid(0.35, 0), mid(0.65, 0), mid(0.5, h * 1.4), mid(0.5, -h * 1.4), mid(0.5, h * 2.6)], w, h, W, H);
      distances += `<g class="dist${near ? ' bad' : ''}"><rect x="${f1(lx - w / 2)}" y="${f1(ly - h / 2)}" width="${f1(w)}" height="${f1(h)}"/>` +
        `${text(lx, ly + size * 0.36, t, size)}</g>`;
    }
    s += distances;
    if (camera) {
      s += `<g class="campos"><rect x="${f1(camX - 9 * c)}" y="${f1(camY - 9 * c)}" width="${f1(18 * c)}" height="${f1(18 * c)}"/>` +
        `<circle cx="${f1(camX)}" cy="${f1(camY)}" r="${f1(3.6 * c)}"/>${text(camX, camY + 24 * c, 'CAM', clamp(10.5 * c, 8, 12.5))}</g>`;
    }

    const middle = live.length ? [0, 1].map((i) => live.reduce((v, d) => v + (i ? d.odom.y : d.odom.x), 0) / live.length) : [0, 0];
    const idSize = clamp(12.5 * u, 8, 14);
    let chips = '';
    for (const d of all) {
      const st = flightStatus(model, d, now);
      const stale = isStale(model, d, now);
      const color = stale ? COLOR.idle : COLOR[st.level] || COLOR.ok;
      const [x, y] = at(d);
      s += `<g class="nd${stale ? ' stale' : ''}" style="--c:${color}" transform="translate(${f1(x)} ${f1(y)})">` +
        `<circle class="ring" r="${f1(ring)}"/><circle class="disc" r="${f1(R)}"/>${text(0, idSize * 0.36, `D${d.id}`, idSize)}</g>`;
      if (compact) continue;
      const label = shortLabel(st.label);
      const cs = clamp(11.5 * u, 9.5, 12.5);
      const [w, h] = [textW(label, cs) + cs * 2.4, cs * 1.85];
      // outwards from the middle of the swarm; beside or further out when that place is taken
      const up = d.odom.y >= middle[1] - 0.02 ? -1 : 1;
      const side = d.odom.x >= middle[0] ? 1 : -1;
      const near = ring + h / 2 + 4;
      const [tx, ty] = place(taken, [[x, y + near * up], [x + (ring + w / 2 + 4) * side, y], [x, y - near * up],
        [x - (ring + w / 2 + 4) * side, y], [x, y + (near + h) * up], [x, y - (near + h) * up]], w, h, W, H);
      chips += `<g class="chip ${stale ? 'idle' : st.level}"><rect x="${f1(tx - w / 2)}" y="${f1(ty - h / 2)}" width="${f1(w)}" height="${f1(h)}"/>` +
        `<circle cx="${f1(tx - w / 2 + cs * 0.75)}" cy="${f1(ty)}" r="${f1(cs * 0.24)}"/>${text(tx - w / 2 + cs * 1.45, ty + cs * 0.36, label, cs, '', 'start')}</g>`;
    }
    setHTML(svg, s + chips);
  }

  // ---------------------------------------------------------------- perspective

  // the view the Reset button returns to: turned (az) and tilted (el) in degrees, zoom 1 = 100 %
  const HOME = Object.freeze({ az: -35, el: 21, zoom: 1 });
  const ZOOM = Object.freeze([0.7, 2.5]);
  const rad = (v) => (v * Math.PI) / 180;

  // An orthographic projector with the interface of draw.js projector(), for a view that is turned by hand: the scale
  // depends on the box and the zoom only, so the picture does not pulse while it rotates.
  function orbitProjector(view, box, w, h, pad) {
    const [[x0, x1], [y0, y1], [z0, z1]] = box;
    const diag = Math.hypot(x1 - x0, y1 - y0);
    const tall = z1 - z0;
    const el = rad(view.el);
    const [ca, sa, ce, se] = [Math.cos(rad(view.az)), Math.sin(rad(view.az)), Math.cos(el), Math.sin(el)];
    const k = view.zoom * Math.max(1, Math.min((w - 2 * pad) / diag,
      (h - 2 * pad) / (tall * Math.cos(rad(HOME.el)) + diag * Math.sin(rad(HOME.el)))));
    const [cx, cy, cz] = [(x0 + x1) / 2, (y0 + y1) / 2, z0 + 0.4 * tall];
    const [ox, oy] = [w / 2, h / 2 + k * 0.1 * tall * ce];
    const P = (x, y, z) => {
      const X = (x - cx) * ca - (y - cy) * sa;
      const Y = (x - cx) * sa + (y - cy) * ca;
      return [ox + k * X, oy - k * ((z - cz) * ce + Y * se)];
    };
    P.k = k;
    P.el = el;
    P.depth = (x, y) => x * sa + y * ca; // larger is farther from the viewer
    P.depth3 = (x, y, z) => P.depth(x, y) * ce - z * se;
    P.path = (points) => points.map((p) => P(p[0], p[1], p[2]).map(f1).join(' '));
    P.line = (points, stroke, extra = '') =>
      (points.length > 1 ? `<path d="M${P.path(points).join('L')}" fill="none" stroke="${stroke}" ${extra}/>` : '');
    return P;
  }

  // view: { az, el, zoom } (createOrbit().view)
  function perspective(svg, model, now, view = HOME, opts = {}) {
    const W = svg.clientWidth;
    const H = svg.clientHeight;
    if (W < 60 || H < 60) return;
    svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
    const L = model.limits;
    const box = roomBox(L); // the room, or the same size round a geofence that lies elsewhere
    const size = clamp(Math.min(W, H) / 50, 8.5, 12.5);
    const P = orbitProjector(view, box, W, H, size * 2.4);
    let s = frame3d(P, box, { size }) + fence(P, L, DW.boundaries.altitude(model));
    // the roof camera where the controller's pose puts it, with a drop line to the floor; nothing without a loaded pose
    const cv = L.cameraView;
    if (model.config.position === 'camera' && cv && cv.poseLoaded && cv.position) {
      const [px, py, pz] = cv.position;
      const [x, y] = P(px, py, pz);
      const [fx, fy] = P(px, py, 0);
      const k = size * 0.85;
      s += `<g class="cam3d"><path class="drop" d="M${f1(x)} ${f1(y)}L${f1(fx)} ${f1(fy)}"/>` +
        `<rect x="${f1(x - k)}" y="${f1(y - k)}" width="${f1(2 * k)}" height="${f1(2 * k)}"/><circle cx="${f1(x)}" cy="${f1(y)}" r="${f1(k * 0.45)}"/>` +
        `<text x="${f1(x + k + 5)}" y="${f1(y + size * 0.36)}" font-size="${f1(size)}">CAM ${pz.toFixed(2)} m</text></g>`;
    }
    // dotted rays from the camera to the four corners of the detected region on the floor (colour of the view box)
    if (opts.rays && model.config.position === 'camera' && cv) {
      const base = DW.boundaries.viewCorners(cv, 0);
      if (base && cv.position) {
        // a ray stops where it meets a wall of the room (box = x, y, z ranges), then runs down the wall to the floor
        const [[x0, x1], [y0, y1]] = box;
        const cam = cv.position;
        let rays = '';
        let floor = [];
        for (const c of base) {
          let t = 1; // 0 = camera, 1 = the point on the floor
          for (const [i, lo, hi] of [[0, x0, x1], [1, y0, y1]]) {
            const d = c[i] - cam[i];
            if (c[i] < lo) t = Math.min(t, (lo - cam[i]) / d);
            else if (c[i] > hi) t = Math.min(t, (hi - cam[i]) / d);
          }
          const hit = [cam[0] + t * (c[0] - cam[0]), cam[1] + t * (c[1] - cam[1]), cam[2] * (1 - t)];
          const end = [clamp(c[0], x0, x1), clamp(c[1], y0, y1), 0];
          rays += `M${P.path([cam, hit]).join('L')}`;
          if (t < 1) rays += `M${P.path([hit, [hit[0], hit[1], 0]]).join('L')}`; // down the wall
          floor.push(end);
        }
        s += `<path class="cview ray" d="${rays}"/><path class="cview floor" d="M${P.path(floor).join('L')}Z"/>`; // the box at z = 0
      }
    }
    const drones = [...model.drones.values()].filter((d) => d.odom);
    const trail = (list, cls) => {
      let d = '';
      let last = null;
      for (const p of list) {
        if (now - p.t > model.config.windowS) continue;
        d += `${last !== null && p.t - last < 0.6 ? 'L' : 'M'}${P(p.x, p.y, Math.max(0, p.z)).map(f1).join(' ')}`; // odometry noise or a body origin below the floor must not draw under it
        last = p.t;
      }
      return d ? `<path class="${cls}" d="${d}"/>` : '';
    };
    // the controller's set points (the mocap in the accuracy test), then where the drones were
    // the set point's path is drawn LAST, over the drop lines and the trails: in a climb all of them are the same vertical line
    let desired = '';
    for (const d of drones) desired += trail(d.desired, 'tj');
    for (const d of drones) s += trail(d.actual, 'tr');
    const far = (d) => P.depth3(d.odom.x, d.odom.y, d.odom.z);
    drones.sort((p, q) => far(q) - far(p)); // far drones first
    const [idSize, tagSize] = [size * 1.05, size * 0.95];
    const taken = drones.map((d) => { // the ID tags: the height tags keep clear of them and of each other
      const [x, y] = P(d.odom.x, d.odom.y, d.odom.z);
      return [x - idSize * 1.3, y - size * 1.5 - idSize * 0.8, x + idSize * 1.3, y + 4];
    });
    const covered = (b) => taken.reduce((a, t) => a + Math.max(0, Math.min(b[2], t[2]) - Math.max(b[0], t[0])) *
      Math.max(0, Math.min(b[3], t[3]) - Math.max(b[1], t[1])), 0);
    // a height tag sits beside its drop line, where it covers the least
    function heightTag(x, top, floor, text, color) {
      const w = text.length * tagSize * 0.6 + tagSize * 0.9;
      const h = tagSize * 1.5;
      let best = null;
      for (const f of [0.5, 0.72, 0.3, 0.9]) {
        for (const right of x < W - w - 8 ? [true, false] : [false]) {
          const y = top + f * (floor - top);
          const left = right ? x + 6 : x - 6 - w;
          const box = [left, y - h / 2, left + w, y + h / 2];
          const c = covered(box);
          if (!best || c < best.c - 1) best = { c, y, right, box };
        }
      }
      taken.push(best.box);
      return valueTag(best.right ? x + 6 : x - 6, best.y, text, { color, size: tagSize, anchor: best.right ? 'start' : 'end' });
    }
    for (const d of drones) {
      const o = d.odom;
      const st = flightStatus(model, d, now);
      const stale = isStale(model, d, now);
      const color = stale ? COLOR.idle : COLOR[st.level] || COLOR.ok;
      const [x, y] = P(o.x, o.y, o.z);
      const [, floor] = P(o.x, o.y, 0);
      let g = dropLine(P, [o.x, o.y, o.z], { color });
      const set = d.desired[d.desired.length - 1];
      if (model.config.kind !== 'vision' && !stale && set && now - set.t < 0.6) {
        const [sx, sy] = P(set.x, set.y, set.z);
        const r = size * 0.55;
        // the controller's set point is a fixed hold point during take-off (the recorded trail is one point, which has no
        // line): show the line from the drone to where it is told to go
        if (Math.hypot(set.x - o.x, set.y - o.y, set.z - o.z) > 0.05) desired += `<path class="tj" d="M${P(o.x, o.y, o.z).map(f1).join(' ')}L${f1(sx)} ${f1(sy)}"/>`;
        g += `<path class="setpoint" d="M${f1(sx - r)} ${f1(sy)}L${f1(sx)} ${f1(sy - r)}L${f1(sx + r)} ${f1(sy)}L${f1(sx)} ${f1(sy + r)}Z"/>`;
      }
      g += heightTag(x, y, floor, `${o.z.toFixed(2)} m`, color) +
        `<circle cx="${f1(x)}" cy="${f1(y)}" r="3" style="fill:${color}"/>` +
        idTag(x, y - size * 1.5, `D${d.id}`, { color, size: idSize });
      s += `<g class="drone" data-id="${esc(d.id)}" opacity="${stale ? 0.55 : 1}">${g}</g>`;
    }
    setHTML(svg, s + desired);
  }

  // Drag to rotate (snaps to 15° on release), wheel and buttons to zoom (70 to 250 %), reset.
  // o: { redraw(), wheel() -> may the wheel zoom now? }. Returns { view, zoom(factor), reset(), limits }.
  // A drag never reaches the page as a click, so dragging a small view does not swap it.
  function createOrbit(svg, o) {
    const view = { ...HOME };
    let from = null;
    let moved = false;
    let frame = 0;
    const set = (patch) => {
      Object.assign(view, patch);
      o.redraw();
    };
    const stop = () => root.cancelAnimationFrame(frame);
    function glide(to) {
      stop();
      if (root.matchMedia && root.matchMedia('(prefers-reduced-motion: reduce)').matches) {
        set(to);
        return;
      }
      const start = { ...view };
      const t0 = performance.now();
      const next = (t) => {
        const k = clamp((t - t0) / 180, 0, 1);
        const e = 1 - (1 - k) ** 3;
        const patch = {};
        for (const key of Object.keys(to)) patch[key] = start[key] + (to[key] - start[key]) * e;
        set(patch);
        if (k < 1) frame = root.requestAnimationFrame(next);
      };
      frame = root.requestAnimationFrame(next);
    }
    svg.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      stop();
      from = { x: e.clientX, y: e.clientY, az: view.az, el: view.el };
      moved = false;
      svg.setPointerCapture(e.pointerId);
    });
    svg.addEventListener('pointermove', (e) => {
      if (!from) return;
      const dx = e.clientX - from.x;
      const dy = e.clientY - from.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) moved = true;
      if (moved) set({ az: from.az - dx * 0.5, el: clamp(from.el + dy * 0.4, 8, 85) });
    });
    const snap = (v) => Math.round(v / 15) * 15;
    const done = () => {
      if (from && moved) glide({ az: snap(view.az), el: clamp(snap(view.el), 15, 75) });
      from = null;
    };
    svg.addEventListener('pointerup', done);
    svg.addEventListener('pointercancel', done);
    svg.addEventListener('click', (e) => {
      if (moved) e.stopPropagation();
      moved = false;
    });
    const zoom = (factor) => {
      stop();
      set({ zoom: clamp(view.zoom * factor, ...ZOOM) });
    };
    svg.addEventListener('wheel', (e) => {
      if (!e.deltaY || (o.wheel && !o.wheel())) return;
      e.preventDefault();
      zoom(e.deltaY < 0 ? 1.1 : 1 / 1.1);
    }, { passive: false });
    return { view, zoom, reset: () => glide({ ...HOME }), limits: ZOOM };
  }

  DW.views = Object.assign(DW.views || {}, { flightStatus, outsideBy, topView, perspective, createOrbit, links });
})(window);
