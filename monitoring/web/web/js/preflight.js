// The pre-flight screen: the checklist with its ask panel, the drone link cards, the stat tiles and link metrics, and
// the camera. Only the abort test of the checklist sends anything (app.js does the sending; so does Abort in the header).
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { esc, $, setText, setClass, setTag, attitudeIcon, setAttitude, setRP } = DW.ui;

  // the tag of a step by its status; pending and passed steps have none (a passed step has its tick)
  const TAG = { waiting: ['Checking', 'run'], confirm: ['Confirm', 'warn'], held: ['Stopped', 'bad'], fail: ['Failed', 'bad'] };
  const ASK_GUARD_MS = 400; // a new question in the ask panel ignores clicks for this long
  const two = (n) => String(n).padStart(2, '0');
  const num = (v) => String(Number(v.toFixed(2))).replace('-', '−');

  // the Device and Band tiles from the answer of /api/link (null: nothing answered)
  DW.linkText = (link, config) => {
    const domain = config.domain === undefined ? '' : ` · ROS domain ${config.domain}`;
    if (!link) {
      return { device: '—', band: '—', deviceTip: `No answer about the network link (served by ./run.sh)${domain}`, bandTip: 'Unknown' };
    }
    if (link.type === 'simulation') {
      return { device: 'Simulation', band: 'No radio', deviceTip: `The drones are simulated on this laptop${domain}`, bandTip: 'No radio in the simulation' };
    }
    if (link.type === 'wifi') {
      const signal = link.signal === null || link.signal === undefined ? '' : ` · signal ${link.signal}%`;
      return {
        device: link.device, band: link.band || '—', deviceTip: `Wi-Fi adapter of the laptop that reaches the drones${domain}`,
        bandTip: link.freqMHz ? `${link.freqMHz} MHz${signal}` : 'The adapter reports no frequency',
      };
    }
    if (link.type === 'wired') {
      return { device: link.device, band: 'Wired', deviceTip: `Cable adapter of the laptop that reaches the drones${domain}`, bandTip: 'The radio band is the router’s: this laptop cannot see it' };
    }
    if (link.type === 'demo') return { device: 'Demo data', band: '—', deviceTip: `Made-up drones${domain}`, bandTip: 'No radio in the demo' };
    return { device: '—', band: '—', deviceTip: `${link.why || 'The link is unknown'}${domain}`, bandTip: 'Unknown' };
  };

  DW.createPreflight = function (app) {
    const { model, checklist, config } = app;
    const drones = config.drones;
    const steps = checklist.steps;
    const index = (id) => steps.findIndex((s) => s.id === id);
    const everPaired = new Set(); // drones that have had a link since the page opened or Reset

    // ---------------------------------------------------------------- built once: buttons keep their clicks
    $('checkList').innerHTML = steps.map((s) => `
      <li data-id="${s.id}">
        <span class="node" aria-hidden="true"></span>
        <p class="step-title">${esc(s.title)}${s.manual || s.test ? ' <em>Manual</em>' : ''}</p>
        <span class="tag status"></span>
      </li>`).join('');
    const rows = [...$('checkList').children];

    $('linkCards').dataset.count = drones.length;
    $('linkCards').innerHTML = drones.map((k) => `
      <article class="dk off" id="link${k}">
        <header><span class="idtag">PLUTO D${k}</span><span class="tag link-tag"></span></header>
        <div class="att">${attitudeIcon()}<span class="rp"></span></div>
        <div class="cell"><span class="lbl">Battery</span><b class="bat"></b></div>
      </article>`).join('');

    $('runChecks').addEventListener('click', () => {
      checklist.run();
      app.draw();
    });
    $('resetChecks').addEventListener('click', () => {
      checklist.reset();
      everPaired.clear();
      $('checkList').scrollTop = 0;
      app.draw();
    });
    $('startSwarm').addEventListener('click', () => app.startSwarm());

    // Confirm, Hold and Rerun act on the step the ask panel shows. The next question appears in the same place, so a
    // double click or a held Enter key must not answer it unread.
    let asked = { key: '', id: null, at: 0 };
    const answer = (button, action) => $(button).addEventListener('click', (e) => {
      if (e.detail > 1 || performance.now() - asked.at < ASK_GUARD_MS) return;
      if (checklist[action](asked.id)) app.draw();
    });
    answer('askConfirm', 'confirm');
    answer('askHold', 'hold');
    answer('askRerun', 'rerun');
    answer('askForce', 'force');

    const feed = DW.views.createFeed($('preFeed'), { onRecord: () => app.record() });


    // the list scrolls by itself (never the page) to keep the step it is at in sight
    function reveal(li) {
      const list = $('checkList');
      const a = li.getBoundingClientRect();
      const b = list.getBoundingClientRect();
      if (a.top < b.top) list.scrollTop -= b.top - a.top + 8;
      else if (a.bottom > b.bottom) list.scrollTop += a.bottom - b.bottom + 8;
    }
    let shownAt = '';

    function drawChecklist(results) {
      const at = checklist.next - 1; // the first step that has not passed, -1 when all have
      const status = at < 0 ? null : results[at].status;
      const blocked = status === 'fail' || status === 'held';
      rows.forEach((li, i) => {
        const r = results[i];
        setClass(li, `${r.status}${i === at && r.status !== 'pending' ? ' current' : ''}`);
        setTag(li.querySelector('.status'), ...(TAG[r.status] || ['']));
        const title = `Step ${two(i + 1)}${r.status === 'pass' ? ' passed' : ''}: ${r.detail || steps[i].sub}`;
        if (li.title !== title) li.title = title;
      });

      const done = checklist.complete;
      const busy = checklist.running && !blocked;
      $('runChecks').hidden = done;
      $('startSwarm').hidden = !done;
      $('runChecks').disabled = busy;
      setText($('runText'), busy ? 'Running…' : checklist.started ? 'Resume checklist' : 'Run checklist');

      // manual confirmations and failed checks are asked at the top of the checklist, not in the step row
      const testing = checklist.testing;
      const ask = blocked || status === 'confirm' || testing;
      $('ask').hidden = !ask;
      if (ask) {
        const step = steps[at];
        const r = results[at];
        const key = `${step.id}:${status}`;
        if (asked.key !== key) asked = { key, id: step.id, at: performance.now() };
        const motors = step.test && status === 'confirm'; // the abort test is about to arm the drones
        const accept = status === 'confirm' && !step.test && !step.manual; // a check over its limit: accept the error?
        setClass($('ask'), blocked ? 'ask err' : motors || testing ? 'ask motors' : 'ask');
        setText($('askKind'), status === 'fail' ? 'Check failed' : status === 'held' ? 'On hold'
          : testing ? 'Arm, sensor and abort test running' : motors ? 'Motors will spin' : accept ? 'Over the limit' : 'Manual check');
        setText($('askStep'), `step ${two(at + 1)}`);
        setText($('askTitle'), step.title);
        setText($('askDetail'), motors
          ? `The page arms the drones, reads every sensor for ${config.checklist.sensors.senseS} s, aborts and checks that every drone disarms. Keep the arena clear.`
          : r.detail || step.sub);
        setText($('askConfirm'), step.test ? 'Arm and test' : accept ? 'Accept and continue' : 'Confirm');
        $('askConfirm').hidden = blocked || testing;
        $('askHold').hidden = blocked || testing;
        $('askRerun').hidden = !blocked;
        $('askForce').hidden = !(status === 'fail' && r.force);
        // a drone that had a link and lost it is linked again, not paired for the first time
        const lost = step.id === 'drones' && r.bad && r.bad.length > 0 && r.bad.every((k) => everPaired.has(k));
        setText($('askRerun'), status !== 'fail' ? 'Rerun step' : lost ? 'Relink' : step.action || 'Rerun step');
      } else asked = { key: '', id: null, at: 0 };

      const here = `${at}:${status}`;
      if (here !== shownAt && at >= 0 && status !== 'pending') {
        shownAt = here;
        reveal(rows[at]);
      }
    }

    function drawCards(results, now) {
      // true when the step `id` has failed because of drone k
      const failed = (id, k) => {
        const r = results[index(id)];
        return r.status === 'fail' && Boolean(r.bad) && r.bad.includes(k);
      };
      const timeout = Math.max(model.limits.linkTimeoutS, 1.5);
      const linked = [];
      for (const d of model.drones.values()) {
        const card = $(`link${d.id}`);
        const q = (c) => card.querySelector(c);
        const heard = model.connected && d.fcu && now - d.fcu.t <= timeout; // state messages arrive
        const fcu = heard && d.fcu.connected ? d.fcu : null;
        if (fcu) {
          everPaired.add(d.id);
          linked.push(d);
        }
        const pairFailed = !fcu && failed('drones', d.id);
        // state messages arrive and say not connected, and the drone has had no link yet
        const pairing = !fcu && !pairFailed && Boolean(heard) && !everPaired.has(d.id);
        const unsteady = Boolean(fcu) && failed('lock', d.id);
        const status = model.settle(d, model.status(d, now), now, 'preflight');
        // after the abort test (or any abort on the ground) the controller keeps the kill until the next ARM: that
        // drone is simply disarmed here
        const grounded = Boolean(fcu) && !fcu.armed && d.fault === 'F2_EMERGENCY_STOP' && [null, 'PREFLIGHT', 'LANDED'].includes(model.swarm.state);
        const critical = Boolean(fcu) && status.level === 'critical' && !grounded;
        const odom = fcu && d.odom && model.odomAge(d, now) <= config.noDataS ? d.odom : null;
        const tone = !fcu ? 'idle' : critical ? 'critical' : model.tiltWarning(d) ? 'caution' : 'ok';
        const look = pairing ? 'pairing' : !fcu ? `off${pairFailed ? ' pfail' : ''}` : critical ? 'off' : unsteady ? 'lock' : 'paired';
        setClass(card, `dk ${look}`);
        setTag(q('.link-tag'), pairing ? 'Pairing' : fcu ? 'Paired' : 'No link', pairing ? 'run' : fcu ? 'ok' : 'bad');
        const title = !fcu ? `D${d.id}: ${pairing ? 'not connected yet' : 'no connected state message'}`
          : `D${d.id}: ${fcu.armed ? 'armed' : 'disarmed'}${grounded ? '' : ` · ${status.label}`}${unsteady ? ' · position not steady' : ''}`;
        if (card.title !== title) card.title = title;
        setAttitude(q('.adi'), odom, tone);
        setRP(q('.rp'), odom, tone);
        const reading = d.battery && d.battery.voltage > 0 ? ` - ${d.battery.voltage.toFixed(1)}V` : '';
        setText(q('.bat'), fcu ? `${fcu.low_battery ? 'LOW' : 'OK'}${reading}` : '—');
        setClass(q('.bat'), `bat${fcu ? (fcu.low_battery ? ' lo' : '') : ' dim'}`);
        const volts = d.battery && d.battery.voltage > 0 ? `${d.battery.voltage.toFixed(1)} V` : 'no voltage reading';
        if (q('.bat').title !== volts) q('.bat').title = volts;
      }
      return linked;
    }

    // what the controller holds the drones inside (asked from the running controller, see boundaries.js)
    function drawBoundary() {
      const b = DW.boundaries.describe(model.limits, DW.boundaries.altitude(model));
      setText($('statArena'), b.value);
      setText($('statArenaUnit'), b.unit);
      setText($('arenaNote'), b.warn ? `${b.headline}: ${(b.rows.find((r) => r.warn) || { text: 'the controller holds no area' }).text}`
        : `Held: ${b.headline}. Source: ${b.source}`);
      setClass($('arenaNote'), b.warn ? 'arena off' : 'arena');
      setClass($('statArenaBox'), b.warn ? 'warn' : '');
      const tip = `${b.rows.map((r) => `${r.name}: ${r.text}`).join('\n')}\n(from ${b.source})`;
      if ($('statArenaBox').title !== tip) $('statArenaBox').title = tip;
    }

    function drawStats(linked, now) {
      drawBoundary();
      const of = model.drones.size;
      setText($('statLinked'), model.connected ? String(linked.length) : '—');
      setText($('statLinkedOf'), `/ ${of}`);
      // unknown (not "0") while no drone reports its state
      setText($('statArmed'), linked.length ? String(linked.filter((d) => d.fcu.armed).length) : '—');
      setText($('statArmedOf'), `/ ${of}`);

      const list = [...model.drones.values()];
      const heard = model.connected && list.some((d) => model.linkQuality(d, now) !== null);
      // a drone that has sent nothing counts as 0 %
      const quality = heard ? Math.round(list.reduce((a, d) => a + (model.linkQuality(d, now) || 0), 0) / list.length) : 0;
      const lit = quality >= 90 ? 4 : quality >= 65 ? 3 : quality >= 35 ? 2 : quality > 0 ? 1 : 0;
      // device and band: what the laptop that serves the page uses to reach the drones (tools/serve.py, /api/link)
      const link = DW.linkText(app.link, config);
      setText($('factDevice'), link.device);
      setText($('factBand'), link.band);
      for (const [id, tip] of [['factDevice', link.deviceTip], ['factBand', link.bandTip]]) {
        const box = $(id).parentElement;
        if (box.title !== tip) box.title = tip;
      }
      setText($('factQuality'), !model.connected ? 'Offline' : !heard ? 'No data' : `${quality}%`);
      setClass($('qualityBox'), lit === 0 ? 'off' : lit < 3 ? 'weak' : '');
      [...$('qualityBox').querySelectorAll('rect')].forEach((r, i) => setClass(r, i < lit ? '' : 'off'));
    }

    // the picture appears when the checklist reaches the camera step
    function drawCamera(results, now) {
      const at = index('camera');
      const r = results[at];
      const reached = r.status !== 'pending' || checklist.seen.has('camera');
      const hidden = config.camera && !reached ? `Feed starts at checklist step ${two(at + 1)}` : '';
      const fault = config.camera && r.status === 'fail' && !(model.cameraFps(now) > 0)
        ? { title: 'CAMERA NOT RESPONDING', why: model.connected ? 'Check failed' : 'The page is not connected' } : null;
      DW.views.drawFeed(feed, model, now, { hidden, fault, recording: app.recording() });
    }

    function draw(now) {
      const results = checklist.update(model, now, { controllerUp: app.controllerUp, cameraInfo: DW.views.camera.info });
      const linked = drawCards(results, now);
      drawChecklist(results);
      drawStats(linked, now);
      drawCamera(results, now);
    }

    return { draw };
  };
})(window);
