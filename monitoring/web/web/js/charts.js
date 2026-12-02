// Line graphs drawn as SVG, in the style of the design: red x axis with small ticks between the labels, green y axis,
// names at the right end of the lines, and a cross-hair with the values under the pointer. Shared by the screens.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { C, esc, setHTML } = DW.ui;

  // about `count` round tick values covering lo..hi
  function ticks(lo, hi, count) {
    const raw = (hi - lo) / count;
    const p = Math.pow(10, Math.floor(Math.log10(raw)));
    const step = [1, 2, 2.5, 5, 10].map((k) => k * p).find((s) => s >= raw - 1e-12);
    const values = [];
    for (let v = Math.ceil(lo / step - 1e-9) * step; v <= hi + step * 1e-6; v += step) {
      values.push(Math.abs(v) < step / 1e3 ? 0 : v);
    }
    const digits = Math.max(0, Math.ceil(-Math.log10(step) - 1e-9) + (String(+(step / Math.pow(10, Math.floor(Math.log10(step)))).toFixed(2)).includes('.5') ? 1 : 0));
    return { step, values, digits };
  }

  // the point of a line closest in x to `x` (the points are sorted by x), or null across a gap
  function nearest(points, x, gap) {
    let best = null;
    for (const p of points) {
      if (!best || Math.abs(p[0] - x) < Math.abs(best[0] - x)) best = p;
    }
    return best && Math.abs(best[0] - x) <= gap ? best : null;
  }

  // the pointer is at the pixel `px` of a graph (null: it left): draw its cross-hair, also on the linked graphs
  function point(svg, px) {
    const o = svg._options;
    if (!o) return;
    if (!o.link) {
      svg._hover = px;
      chart(svg, o);
      return;
    }
    const g = svg._plot;
    const inside = px !== null && g && px >= g.left - 4 && px <= g.right + 4;
    o.link.x = inside ? g.min + (Math.max(0, Math.min(1, (px - g.left) / (g.right - g.left || 1)))) * (g.max - g.min) : null;
    for (const other of o.link.graphs) if (other._options) chart(other, other._options);
  }

  // o: {
  //   x: { min, max, ticks (count), label, format }, y: { min, max, include: [], minSpan, label, ticks, signed },
  //   series: [{ points: [[x, y]], color, dash, width, name, end (label at the right end), digits, unit }],
  //   areas: [{ points: [[x, low, high]], fill }], bands: [{ y0, y1, fill }], limits: [{ y, color, label }],
  //   marks: [{ x, y, color, label }], glyphs: [{ x, y, color, text }], cursor: { x, label }, size (font px),
  //   vlines: [{ x, color, label }] (events: a full-height line with its name at the top),
  //   gap (x distance that breaks a line), path: true for a path (x not in order): no gap breaks and no cross-hair
  //   Optional extras: link: {} (one object shared by several graphs: one hover cursor for all of them, at the same x),
  //   areas[].name (the range under the pointer is listed), yMinor: true (small ticks on the y axis),
  //   endDots: true (round marks at the line ends), minHeight (px below which nothing is drawn, default 60),
  //   x.inline: true (the x axis name stands at the right end of the tick labels, which saves a line),
  //   x.hoverFormat(x) (the first line of the values under the pointer)
  // }
  function chart(svg, o) {
    const W = svg.clientWidth;
    const H = svg.clientHeight;
    if (o.link) {
      if (!o.link.graphs) o.link.graphs = new Set();
      o.link.graphs.add(svg);
    }
    if (W < 80 || H < (o.minHeight || 60)) return;
    if (!svg._hooked) {
      svg._hooked = true;
      const move = (e) => {
        const r = svg.getBoundingClientRect();
        point(svg, ((e.clientX - r.left) / r.width) * svg.clientWidth);
      };
      svg.addEventListener('pointermove', move);
      svg.addEventListener('pointerdown', (e) => {
        if (svg._options.link) move(e); // a tap shows the values on a touch screen
      });
      svg.addEventListener('pointerleave', () => point(svg, null));
    }
    svg._options = o;

    const size = o.size || 11;
    const hasEnds = o.series.some((s) => s.end);
    const left = o.y.label ? 52 : 38;
    // room for the longest name and its value
    const longest = Math.max(0, ...o.series.filter((s) => s.end).map((s) => s.name.length + (s.digits === 0 ? 5 : 6) + (s.unit || '').length));
    const right = W - (hasEnds ? Math.max(o.endWidth || 0, longest * size * 0.6 + 14) : 14);
    const top = 14;
    const bottom = H - (o.x.label && !o.x.inline ? 34 : 18);
    const gap = o.gap || (o.x.max - o.x.min) / 15;

    let lo = o.y.min;
    let hi = o.y.max;
    if (lo === undefined || hi === undefined) {
      let a = Infinity;
      let b = -Infinity;
      const see = (v) => {
        a = Math.min(a, v);
        b = Math.max(b, v);
      };
      for (const s of o.series) for (const p of s.points) if (p[0] >= o.x.min && p[0] <= o.x.max) see(p[1]);
      for (const ar of o.areas || []) for (const p of ar.points) if (p[0] >= o.x.min && p[0] <= o.x.max) { see(p[1]); see(p[2]); }
      (o.y.include || []).forEach(see);
      if (!Number.isFinite(a)) {
        a = 0;
        b = o.y.minSpan || 1;
      }
      const span = Math.max(b - a, o.y.minSpan || 1e-3);
      const mid = (a + b) / 2;
      if (lo === undefined) lo = mid - span * 0.62;
      if (hi === undefined) hi = mid + span * 0.62;
    }
    svg._plot = { left, right, min: o.x.min, max: o.x.max };
    const X = (x) => left + ((x - o.x.min) / (o.x.max - o.x.min || 1)) * (right - left);
    const Y = (v) => bottom - ((v - lo) / (hi - lo || 1)) * (bottom - top);
    const clampY = (v) => Math.max(top, Math.min(bottom, Y(v)));
    const text = (x, y, t, fill = C.muted, anchor = 'start', extra = '') =>
      `<text x="${x.toFixed(1)}" y="${y.toFixed(1)}" fill="${fill}" text-anchor="${anchor}" style="font-size:${size}px" ${extra}>${esc(t)}</text>`;

    let s = '';
    for (const b of o.bands || []) {
      const y1 = clampY(b.y1);
      s += `<rect x="${left}" y="${y1}" width="${right - left}" height="${Math.max(0, clampY(b.y0) - y1)}" fill="${b.fill}"/>`;
    }
    const ty = ticks(lo, hi, o.y.ticks || (bottom - top > 150 ? 5 : 3));
    for (const v of ty.values) {
      s += `<path d="M${left} ${Y(v)}H${right}" stroke="${C.line}"/>`;
      s += text(left - 8, Y(v) + size / 3, `${o.y.signed && v > 0 ? '+' : ''}${v.toFixed(ty.digits)}`, C.muted, 'end');
    }
    if (o.yMinor) {
      const step = ty.step / 4;
      let marks = '';
      for (let v = Math.ceil(lo / step - 1e-9) * step; step > 0 && v <= hi + step * 1e-6; v += step) {
        const major = ty.values.some((t) => Math.abs(t - v) < step / 10);
        marks += `M${left} ${Y(v).toFixed(1)}h${major ? -5 : -2.5}`;
      }
      s += `<path d="${marks}" fill="none" stroke="${C.y}"/>`;
    }
    const tx = ticks(o.x.min, o.x.max, o.x.ticks || 5);
    const minor = tx.step / 4;
    for (let v = Math.ceil(o.x.min / minor - 1e-9) * minor; minor > 0 && v <= o.x.max + minor * 1e-6; v += minor) {
      s += `<path d="M${X(v).toFixed(1)} ${bottom}v2.5" stroke="${C.x}"/>`;
    }
    for (const v of tx.values) {
      s += `<path d="M${X(v)} ${bottom}v5" stroke="${C.x}"/>`;
      s += text(X(v), bottom + size + 6, o.x.format ? o.x.format(v) : v.toFixed(tx.digits), C.muted, 'middle');
    }
    s += `<path d="M${left} ${bottom}H${right}" stroke="${C.x}" stroke-width="1.2"/>`;
    s += `<path d="M${left} ${top}V${bottom}" stroke="${C.y}" stroke-width="1.2"/>`;
    if (o.x.label) {
      s += o.x.inline ? text(right + 14, bottom + size + 6, o.x.label, C.x) : text((left + right) / 2, H - 3, o.x.label, C.x, 'middle');
    }
    if (o.y.label) s += text(0, 0, o.y.label, C.y, 'middle', `transform="translate(${size} ${(top + bottom) / 2}) rotate(-90)"`);

    const clip = `clip${svg.id}`;
    s += `<clipPath id="${clip}"><rect x="${left}" y="${top - 4}" width="${right - left}" height="${bottom - top + 8}"/></clipPath><g clip-path="url(#${clip})">`;
    const runs = (points) => {
      const out = [];
      let last = null;
      if (o.path) return points.length ? [points] : [];
      for (const p of points) {
        if (p[0] < o.x.min - 1e-9 || p[0] > o.x.max + 1e-9) continue;
        if (last === null || p[0] - last > gap) out.push([]);
        out[out.length - 1].push(p);
        last = p[0];
      }
      return out;
    };
    for (const ar of o.areas || []) {
      for (const r of runs(ar.points)) {
        const up = r.map((p) => `${X(p[0]).toFixed(1)} ${Y(p[2]).toFixed(1)}`);
        const down = r.slice().reverse().map((p) => `${X(p[0]).toFixed(1)} ${Y(p[1]).toFixed(1)}`);
        s += `<path d="M${up.concat(down).join('L')}Z" fill="${ar.fill}"/>`;
      }
    }
    for (const l of o.limits || []) {
      if (l.y < lo || l.y > hi) continue;
      s += `<path d="M${left} ${Y(l.y)}H${right}" stroke="${l.color || C.red}" stroke-dasharray="5 4" stroke-opacity="0.75"/>`;
      if (l.label) s += text(right - 4, Y(l.y) - 5, l.label, l.color || C.red, 'end');
    }
    for (const se of o.series) {
      const d = runs(se.points).map((r) => `M${r.map((p) => `${X(p[0]).toFixed(1)} ${Y(p[1]).toFixed(1)}`).join('L')}`).join('');
      if (d) {
        s += `<path d="${d}" fill="none" stroke="${se.color}" stroke-width="${se.width || 2}" stroke-linejoin="round" ${se.dash ? `stroke-dasharray="${se.dash}"` : ''}/>`;
      }
    }
    for (const m of o.marks || []) {
      s += `<circle cx="${X(m.x)}" cy="${Y(m.y)}" r="4" fill="none" stroke="${m.color}" stroke-width="1.5"/>`;
      if (m.label) {
        const flip = X(m.x) > (left + right) * 0.75;
        s += text(X(m.x) + (flip ? -9 : 9), Math.max(top + size, Y(m.y) - 5), m.label, m.color, flip ? 'end' : 'start', 'font-weight="700"');
      }
    }
    s += '</g>';
    for (const g of o.glyphs || []) s += text(X(g.x), Y(g.y) + size * 0.45, g.text, g.color, 'middle', 'font-weight="700"');

    for (const v of o.vlines || []) {
      if (v.x < o.x.min || v.x > o.x.max) continue;
      s += `<path class="vline" d="M${X(v.x)} ${top}V${bottom}" stroke="${v.color || C.ink}" stroke-width="1.4" stroke-dasharray="2 3"/>`;
      if (v.label) {
        const flip = X(v.x) > right - 46;
        s += text(X(v.x) + (flip ? -4 : 4), top + size, v.label, v.color || C.ink, flip ? 'end' : 'start', 'font-weight="600"');
      }
    }

    if (o.cursor && o.cursor.x >= o.x.min && o.cursor.x <= o.x.max) {
      s += `<path d="M${X(o.cursor.x)} ${top}V${bottom}" stroke="${C.line2}" stroke-dasharray="4 4"/>`;
      if (o.cursor.label) s += text(X(o.cursor.x), top - 3, o.cursor.label, C.ink, 'middle');
    }

    // names and values at the right end of the lines, pushed apart so they never overlap
    const ends = [];
    for (const se of o.series) {
      if (!se.end) continue;
      const last = se.points[se.points.length - 1];
      if (!last || last[0] < o.x.min || o.x.max - last[0] > gap * 1.5) continue;
      ends.push({ y: clampY(last[1]), x: X(Math.min(last[0], o.x.max)), v: last[1], se });
    }
    ends.sort((a, b) => a.y - b.y);
    let y = -Infinity;
    for (const e of ends) {
      e.ly = Math.max(e.y, y + size + 3, top + 4);
      y = e.ly;
    }
    const over = y - bottom;
    if (over > 0) for (const e of ends) e.ly -= over;
    for (const e of ends) {
      const value = e.v.toFixed(e.se.digits === undefined ? 2 : e.se.digits).replace(/^-(?=0(\.0+)?$)/, '');
      const sign = o.y.signed && Number(value) > 0 ? '+' : '';
      s += o.endDots
        ? `<circle cx="${e.x}" cy="${e.y}" r="3" fill="${e.se.color}"/>`
        : `<rect x="${e.x - 3}" y="${e.y - 3}" width="6" height="6" fill="${e.se.color}"/>`;
      s += text(right + 8, e.ly + size / 3, `${e.se.name} ${sign}${value}${e.se.unit || ''}`, e.se.color);
    }

    // the values under the pointer (with `link`, at the x the pointer is at on any of the linked graphs)
    const hx = o.link
      ? (o.link.x === null || o.link.x === undefined || o.link.x < o.x.min || o.link.x > o.x.max ? null : X(o.link.x))
      : svg._hover;
    if (!o.path && hx !== null && hx !== undefined && hx >= left && hx <= right) {
      const x = o.x.min + ((hx - left) / (right - left)) * (o.x.max - o.x.min);
      const rows = [];
      const value = (v, se) => v.toFixed(se.digits === undefined ? 2 : se.digits);
      for (const se of o.series) {
        if (se.hover === false) continue;
        const p = nearest(se.points, x, gap);
        if (p) rows.push({ color: se.color, text: `${se.name} ${value(p[1], se)}${se.unit || ''}`, p });
      }
      for (const ar of o.areas || []) {
        const p = ar.name ? nearest(ar.points, x, gap) : null;
        if (p) rows.push({ color: C.muted, text: `${ar.name} ${value(p[1], ar)} – ${value(p[2], ar)}${ar.unit || ''}` });
      }
      s += `<path d="M${hx} ${top}V${bottom}" stroke="${C.ink}" stroke-opacity="0.55" stroke-dasharray="4 4"/>`;
      if (rows.length) {
        const head = o.x.hoverFormat ? o.x.hoverFormat(x) : o.x.format ? o.x.format(x) : x.toFixed(1);
        const line = Math.min(size + 4, Math.max(size + 1, (H - 10) / (rows.length + 1))); // low graphs: closer lines
        const w = Math.max(head.length, ...rows.map((r) => r.text.length)) * size * 0.62 + 16;
        const h = (rows.length + 1) * line + 8;
        const bx = Math.max(0, hx + w + 10 > W ? hx - w - 8 : hx + 8);
        const by = Math.max(0, Math.min(top, H - h - 1));
        s += `<rect x="${bx}" y="${by}" width="${w}" height="${h}" rx="4" fill="${C.bg}" fill-opacity="0.94" stroke="${C.line2}"/>`;
        s += text(bx + 8, by + size + 5, head, C.ink);
        rows.forEach((r, i) => {
          s += text(bx + 8, by + size + 5 + (i + 1) * line, r.text, r.color);
          if (r.p) s += `<circle cx="${X(r.p[0])}" cy="${clampY(r.p[1])}" r="3" fill="${r.color}"/>`;
        });
      }
    }
    setHTML(svg, s);
  }

  DW.chart = chart;
  DW.ticks = ticks;
})(window);
