// The camera picture: the received frames, marker boxes, the LIVE / fps / REC bar and the recording. Shared by the
// pre-flight and flight screens (styles: css/style.css, ".cam"). The picture stays dark in both themes.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { setText, setClass, setHTML, clock } = DW.ui;

  const camera = { src: '', markers: null, info: null, since: null, listeners: [] };
  // box colours on the dark picture
  const COLOR = { ok: '#e9edeb', caution: '#ce8e1a', critical: '#e64141', idle: '#7a817e' };

  // detector corners are on the undistorted image: move them back onto the raw picture with the camera calibration
  function toRaw(u, v, m, info) {
    if (!info || !info.d || !info.d.length) return [u, v];
    const [fx, fy, cx, cy] = m.k;
    const x = (u - cx) / fx;
    const y = (v - cy) / fy;
    const [k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0] = info.d;
    const r2 = x * x + y * y;
    const radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
    const xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
    const yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
    return [info.k[0] * xd + info.k[2], info.k[4] * yd + info.k[5]];
  }

  // the boxes around the markers: [{ id, cx, cy, side, level, color }] in picture pixels, for a picture w pixels wide.
  // levelOf(d): another level than the model's for the box colour
  function boxes(model, now, w, levelOf) {
    const m = camera.markers;
    if (!m || now - m.t >= 1) return [];
    const scale = camera.info && camera.info.width ? w / camera.info.width : 1;
    const out = [];
    for (const marker of m.markers) {
      const d = model.drones.get(marker.id);
      if (!d) continue; // floor reference markers
      const pts = [0, 2, 4, 6].map((i) => toRaw(marker.corners[i], marker.corners[i + 1], m, camera.info).map((c) => c * scale));
      const xs = pts.map((p) => p[0]);
      const ys = pts.map((p) => p[1]);
      const side = Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys), w / 30) * 1.7;
      const level = levelOf ? levelOf(d) : model.status(d, now).level;
      out.push({
        id: d.id, side, level, cx: (Math.min(...xs) + Math.max(...xs)) / 2, cy: (Math.min(...ys) + Math.max(...ys)) / 2,
        color: COLOR[level] || COLOR.ok,
      });
    }
    return out;
  }

  // a camera panel inside `host` (the host gives the size, usually a square). onRetry (optional): what the button of a
  // fault with `retry` does; it must only concern this page (it sends no command)
  function createFeed(host, { onRecord, onRetry }) {
    host.innerHTML = `
      <div class="cam">
        <div class="xh"></div>
        <img alt="Camera picture" hidden>
        <svg class="overlay"></svg>
        <div class="noscreen"><div><b></b><span class="why"></span><button type="button" class="btn sm retry" hidden>Retry feed</button></div></div>
        <div class="hud">
          <span class="live"><i></i><b>OFFLINE</b></span>
          <span class="fps">— fps</span>
          <button type="button" class="rec" disabled><svg width="13" height="13" aria-hidden="true"><use href="#cam"/></svg><span>REC</span></button>
        </div>
      </div>`;
    const q = (c) => host.querySelector(c);
    const feed = {
      box: q('.cam'), img: q('img'), overlay: q('.overlay'), none: q('.noscreen'), noneTitle: q('.noscreen b'),
      noneText: q('.noscreen .why'), live: q('.live'), liveText: q('.live b'), fps: q('.fps'), rec: q('.rec'),
      recText: q('.rec span'), retry: q('.retry'),
    };
    feed.retry.addEventListener('click', (e) => {
      e.stopPropagation();
      if (onRetry) onRetry();
    });
    feed.rec.addEventListener('click', (e) => {
      e.stopPropagation();
      onRecord();
    });
    return feed;
  }

  // o: { hidden: why the picture is not shown yet (else ''), recording: seconds or null,
  //      fault: { title, why, red (title in red) } shown instead of the picture, lowRate: true makes the fps amber,
  //      also in fault: badge (the word at the top left instead of OFFLINE), retry (show the Retry feed button),
  //      retrying (the button waits); level: (d) => level, for the colours of the marker boxes }
  function drawFeed(feed, model, now, o = {}) {
    const cam = model.config.camera;
    const fps = model.cameraFps(now);
    const live = Boolean(cam) && model.connected && fps > 0 && Boolean(camera.src) && !o.hidden && !o.fault;
    const fault = o.fault || null;
    feed.img.hidden = !live;
    feed.none.hidden = live;
    setClass(feed.box, fault ? 'cam lost' : 'cam');
    setClass(feed.none, fault ? `noscreen err${fault.red ? ' fl' : ''}` : 'noscreen');
    setText(feed.noneTitle, (fault && fault.title) || 'NO VIDEO SIGNAL');
    setText(feed.noneText, fault ? fault.why || '' : !cam ? 'No camera in this use case' : o.hidden || 'Waiting for the camera');
    feed.retry.hidden = !(fault && fault.retry);
    feed.retry.disabled = Boolean(fault && fault.retrying);
    setText(feed.retry, fault && fault.retrying ? 'Retrying…' : 'Retry feed');
    setText(feed.liveText, live ? 'LIVE' : (fault && fault.badge) || 'OFFLINE');
    setClass(feed.live, `live${live ? ' on' : fault ? ' lost' : ''}`);
    setText(feed.fps, live ? `${Math.round(fps)} fps` : '— fps');
    setClass(feed.fps, o.lowRate ? 'fps w' : 'fps');
    const recording = o.recording !== null && o.recording !== undefined;
    feed.rec.disabled = !live && !recording;
    setText(feed.recText, recording ? `REC ${clock(o.recording)}` : 'REC');
    setClass(feed.rec, `rec${recording ? ' on' : ''}`);
    if (!live) {
      setHTML(feed.overlay, '');
      return;
    }
    if (feed.img.getAttribute('src') !== camera.src) feed.img.src = camera.src;
    const w = feed.img.naturalWidth;
    const h = feed.img.naturalHeight;
    if (!w) return;
    feed.overlay.setAttribute('viewBox', `0 0 ${w} ${h}`);
    const u = w / 560; // one pixel of the large view
    let s = '';
    for (const b of boxes(model, now, w, o.level)) {
      const x = b.cx - b.side / 2;
      const y = b.cy - b.side / 2;
      s += `<rect x="${x}" y="${y}" width="${b.side}" height="${b.side}" rx="${4 * u}" fill="none" stroke="${b.color}" stroke-width="${1.5 * u}"/>` +
        `<rect x="${x}" y="${y - 16 * u}" width="${24 * u}" height="${16 * u}" rx="${3 * u}" fill="${b.color}"/>` +
        `<text x="${x + 12 * u}" y="${y - 4 * u}" text-anchor="middle" fill="${b.level === 'ok' ? '#101213' : '#ffffff'}" style="font-size:${11.5 * u}px;font-weight:700">D${b.id}</text>` +
        `<rect x="${b.cx - 5 * u}" y="${b.cy - 5 * u}" width="${10 * u}" height="${10 * u}" fill="#a9b0ad"/>`;
    }
    setHTML(feed.overlay, s);
  }

  // REC: the pictures the page receives, with the marker boxes, saved as a video file by the browser
  function createCameraRecorder(model, clockNow) {
    let rec = null;
    const canvas = document.createElement('canvas');
    const draw = () => {
      const img = new Image();
      img.onload = () => {
        if (!rec) return;
        if (canvas.width !== img.naturalWidth) {
          canvas.width = img.naturalWidth;
          canvas.height = img.naturalHeight;
        }
        const g = canvas.getContext('2d');
        g.drawImage(img, 0, 0);
        const u = canvas.width / 560;
        for (const b of boxes(model, clockNow(), canvas.width)) {
          g.strokeStyle = b.color;
          g.lineWidth = 1.6 * u;
          g.strokeRect(b.cx - b.side / 2, b.cy - b.side / 2, b.side, b.side);
          g.fillStyle = b.color;
          g.font = `600 ${13 * u}px monospace`;
          g.fillText(`D${b.id}`, b.cx - b.side / 2, b.cy - b.side / 2 - 4 * u);
        }
      };
      img.src = camera.src;
    };
    camera.listeners.push(() => rec && draw());
    return {
      get seconds() {
        return rec ? clockNow() - rec.start : null;
      },
      toggle() {
        if (rec) {
          rec.media.stop();
          rec = null;
          return null;
        }
        if (!window.MediaRecorder || !canvas.captureStream) return 'This browser cannot record video';
        if (!camera.src) return 'There is no camera picture to record';
        canvas.width = 960;
        canvas.height = 540;
        const media = new MediaRecorder(canvas.captureStream(10), MediaRecorder.isTypeSupported('video/webm') ? { mimeType: 'video/webm' } : {});
        const parts = [];
        media.ondataavailable = (e) => parts.push(e.data);
        media.onstop = () => {
          const a = document.createElement('a');
          a.href = URL.createObjectURL(new Blob(parts, { type: media.mimeType }));
          a.download = `drona-camera-${new Date().toISOString().slice(0, 19).replace(/:/g, '-')}.webm`;
          a.click();
          setTimeout(() => URL.revokeObjectURL(a.href), 10000);
        };
        rec = { media, start: clockNow() };
        media.start(1000);
        draw();
        return null;
      },
    };
  }

  DW.views = Object.assign(DW.views || {}, { camera, toRaw, createFeed, drawFeed, createCameraRecorder });
})(window);
