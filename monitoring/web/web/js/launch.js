// The start screen: which use case and which drones; Start, Connect and Stop; and the progress. The laptop does the
// work (tools/launcher.py, in the console pane of ./run.sh); this file only asks. No launcher (demo, or a console
// started for a swarm that is run by hand) means no such screen. The pure part is tested with node.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const MAX_DRONES = 4;
  const USE_CASES = [
    { id: 'gazebo_camera', label: 'Gazebo simulation', note: 'Simulated drones, room and camera on the laptop', simulated: true },
    { id: 'real_camera', label: 'Real drones: camera', note: 'The camera and the filter give the position' },
    { id: 'real_mocap', label: 'Real drones: mocap', note: 'The lab mocap gives the position. Start its sender on the lab PC first' },
    { id: 'real_mocap_camera', label: 'Real drones: camera, mocap watches', note: 'The camera flies them, the mocap is only recorded' },
    { id: 'vision_test', label: 'Vision test (no flight)', note: 'Camera estimate against the mocap. Nothing flies' },
  ];
  const profileOf = (id) => (id === 'vision_test' ? 'real-vision-test' : id.replace(/_/g, '-'));
  const idOfProfile = (profile) => (USE_CASES.find((u) => profileOf(u.id) === profile) || {}).id;
  const firstN = (n) => Array.from({ length: n }, (_, i) => i + 1);

  // a saved or half filled choice -> a complete one: { useCase, ids (any of the drones 1 to 4: 1,4 or 1,3,4), gui }
  function cleanChoice(saved) {
    const s = saved || {};
    const clean = (list) => [...new Set(list.filter((k) => Number.isInteger(k) && k >= 1 && k <= MAX_DRONES))].sort();
    // a choice saved by an earlier page said "how many" for the simulation: the first n drones
    const ids = Array.isArray(s.ids) && !('count' in s && !s.listed) ? clean(s.ids)
      : Number.isInteger(s.count) && s.count >= 1 && s.count <= MAX_DRONES ? firstN(s.count) : [1, 2];
    return {
      useCase: USE_CASES.some((u) => u.id === s.useCase) ? s.useCase : 'gazebo_camera',
      ids: ids.length || (Array.isArray(s.ids) && s.listed) ? ids : [1, 2], listed: true, gui: s.gui !== false,
    };
  }

  // what is chosen -> what is asked from the laptop, and the command it will run
  function plan(choice) {
    const use = USE_CASES.find((u) => u.id === choice.useCase);
    const drones = [...choice.ids].sort();
    const window = use.simulated ? ` GUI=${choice.gui}` : '';
    return {
      use,
      request: { action: 'start', useCase: use.id, drones, gui: choice.gui },
      command: drones.length ? `./docker/scripts/swarm_up.sh ${use.id} ${drones.join(',')}${window}` : '—',
      error: drones.length ? '' : 'Choose at least one drone',
    };
  }

  // true when the page was loaded for another experiment than the laptop is connected to now (then it reloads)
  function stale(mine, theirs) {
    return Boolean(theirs) && (mine.useCase !== theirs.useCase || mine.domain !== theirs.domain ||
      String(mine.drones) !== String(theirs.drones));
  }

  // Which drones the page should show: a list (the choice on the start screen, or what the laptop is starting), null
  // for those the laptop set the page up for (setup.js), undefined to leave things as they are. s: the laptop's status
  function shownDrones(s, choice) {
    if (!s) return undefined;
    if (s.found || s.linked || s.phase === 'running') return null;
    if (s.phase === 'starting' || s.phase === 'stopping') return s.drones.length ? s.drones : undefined;
    if (!(s.control !== undefined ? s.control : s.local)) return null; // this browser cannot start anything: nothing is chosen here
    const ids = plan(choice).request.drones;
    return ids.length ? ids : undefined;
  }

  // which buttons can be pressed. s: the laptop's status, armed: some drone reports armed
  function buttons(s, armed) {
    if (!s) return { form: true, start: false, connect: false, stop: false, open: false }; // not asked yet: looks as it will
    const free = s.phase === 'idle' || s.phase === 'failed';
    const may = s.control !== undefined ? s.control : s.local; // this computer, or another one with the access code
    return {
      form: may && free && !s.found,
      start: may && free && !s.found,
      connect: may && free && Boolean(s.found),
      // armed: the swarm may not be stopped now (a drone is armed, or nothing says that they are not). A start that has not
      // reached the drones yet can always be cancelled
      stop: may && (!armed || (!s.linked && s.phase !== 'running' && !s.found)) &&
        (s.phase === 'starting' || s.phase === 'running' || s.phase === 'failed' || Boolean(s.found)),
      open: s.phase === 'running' || s.linked,
    };
  }

  // the state in the header: [text, kind of the tag]
  function chipOf(s) {
    if (!s) return ['Asking the laptop', 'run'];
    if (s.found) return ['A swarm is running', 'warn'];
    if (s.phase === 'running' && root.DW.app && root.DW.app.controllerUp === false) return ['Controller lost', 'bad'];
    if (s.phase === 'starting') return [`Starting ${s.steps.filter((x) => x.state === 'done').length + 1} of ${s.steps.length}`, 'warn'];
    return {
      idle: ['Not running', ''], stopping: ['Stopping', 'warn'], failed: ['Failed', 'bad'], running: ['Running', 'ok'],
    }[s.phase] || [s.phase, ''];
  }

  // The topic checklist of ./docker/scripts/swarm_up.sh as the laptop sends it (tools/topic_board.py): rows to draw, or null before the
  // first line. old: no line for 5 s (the helper stopped, or the laptop is overloaded)
  function boardRows(board) {
    if (!board || !Array.isArray(board.groups)) return null;
    return {
      old: board.age > 5, age: board.age, missing: board.missing || [],
      rows: board.groups.map((g) => ({
        title: g.title, count: g.count, of: g.of, ok: g.ok, note: g.note,
        members: g.members.map((m) => ({ name: m.name, state: m.ok ? 'on' : m.optional ? 'opt' : 'off' })),
        ids: g.ids ? Object.entries(g.ids).map(([id, share]) => `id ${id}: ${share}%`) : null,
      })),
    };
  }

  DW.launch = { boardRows, USE_CASES, MAX_DRONES, cleanChoice, plan, stale, shownDrones, buttons, idOfProfile, chipOf };

  // app: { config, show, screen, mainScreen, armed }; ask: the confirm dialog of app.js
  DW.createLauncher = function (app, { ask }) {
    const { esc, $, setText, setHTML, setClass, setTag } = DW.ui;
    const STORE = 'drona-launch';
    let saved = null;
    try { saved = JSON.parse(root.localStorage.getItem(STORE)); } catch (e) { /* storage blocked */ }
    let choice = cleanChoice(saved);
    let status = null; // the laptop's last answer
    let silent = false; // it stopped answering
    let problem = ''; // why the last request was refused
    let sending = false;
    let timer = null;
    let failures = 0;
    // another PC starts and stops with the access code the laptop shows in its console pane (this computer needs none)
    const codeStore = () => { try { return root.localStorage.getItem('drona-code') || ''; } catch (e) { return ''; } };
    const headers = (more = {}) => ({ ...more, ...(codeStore() ? { 'X-Drona-Token': codeStore() } : {}) });

    const remember = () => {
      try { root.localStorage.setItem(STORE, JSON.stringify(choice)); } catch (e) { /* storage blocked */ }
    };

    // The screens are built for a set of drones when the page loads. When another set should show, it is kept for this
    // tab (read by config.js) and the page loads again, back on this screen. true: it is loading again
    function follow(s, back = 'launch') {
      const want = shownDrones(s, choice);
      if (want === undefined) return false;
      try {
        const store = root.sessionStorage;
        if (want === null) store.removeItem('drona-drones');
        else store.setItem('drona-drones', JSON.stringify(want));
        // without storage the drones could not be handed over: loading again would never end
        if (want !== null && store.getItem('drona-drones') !== JSON.stringify(want)) return false;
        const next = want || (DW.setup && DW.setup.drones) || app.config.drones;
        if (String(next) === String(app.config.drones)) return false;
        store.setItem('drona-show', back); // the page comes back on the screen it left
      } catch (e) {
        return false;
      }
      root.location.reload();
      return true;
    }

    function receive(s) {
      const before = status && status.phase;
      status = s;
      silent = false;
      $('openLaunch').hidden = false;
      // the first answer decides which screen opens (until then none is shown: nothing is drawn twice)
      if (app.screen === 'none') app.show(s.phase === 'running' ? app.mainScreen() : 'launch');
      // On the start screen the drones are only CHOSEN: the other screens are built for them when it is left. While the
      // laptop starts or runs a swarm it decides which drones there are.
      const laptopDecides = s.phase !== 'idle' && s.phase !== 'failed';
      if ((laptopDecides || app.screen !== 'launch') && follow(s, app.screen)) return;
      if (stale(app.config, s.setup)) {
        try { root.sessionStorage.setItem('drona-show', app.screen); } catch (e) { /* storage blocked */ }
        root.location.reload(); // new drones or use case: the page reads them when it loads
        return;
      }
      if (before === 'running' && s.phase !== 'running') app.show('launch');
      else if (before && before !== 'running' && s.phase === 'running' && app.screen === 'launch') app.show(app.mainScreen());
      if (app.screen === 'launch') draw();
    }

    async function poll() {
      clearTimeout(timer);
      try {
        const r = await root.fetch('api/launch', { cache: 'no-store', headers: headers() });
        if (r.status === 404) { // this server does not start the swarm
          if (app.screen === 'none') app.show(app.mainScreen());
          return;
        }
        if (!r.ok) throw new Error(String(r.status));
        failures = 0;
        receive(await r.json());
      } catch (e) {
        silent = Boolean(status);
        failures += 1;
        if (failures >= 3 && app.screen === 'none') app.show(app.mainScreen());
        if (app.screen === 'launch') draw();
      }
      timer = setTimeout(poll, 1000);
    }

    async function post(body) {
      if (sending) return;
      sending = true;
      problem = '';
      draw();
      try {
        const r = await root.fetch('api/launch', {
          method: 'POST', headers: headers({ 'Content-Type': 'application/json', 'X-Drona-Console': '1' }), body: JSON.stringify(body),
        });
        if (!r.ok) problem = (await r.json().catch(() => ({}))).error || `The laptop refused (${r.status})`;
        if (r.status === 403 && /access code/.test(problem)) { try { root.localStorage.removeItem('drona-code'); } catch (e) { /* storage blocked */ } }
      } catch (e) {
        problem = 'The laptop did not answer';
      }
      sending = false;
      await poll();
    }

    async function start() {
      const p = plan(choice);
      if (p.error) return;
      if (!p.use.simulated) {
        const yes = await ask({
          anchor: $('launchStart'), again: false, title: 'Connect to real drones?', ok: 'Start',
          text: `${p.command}\nThe laptop connects to drone ${p.request.drones.join(', ')} and starts the controller. Nothing is armed. Keep the arena clear.`,
        });
        if (!yes) return;
      }
      post(p.request);
    }

    async function stop() {
      const sim = Boolean(app.config.simulated);
      const yes = await ask({
        anchor: $('launchStop'), again: sim, title: 'Stop the swarm?', ok: 'Stop the swarm', danger: true,
        text: 'Runs ./docker/scripts/swarm_up.sh stop: the controller and every program of the use case end. With real drones linked, ' +
          'the laptop asks once more in the swarm_up pane.',
      });
      // landed: what the page knows (every drone disarmed, fresh); the laptop wants it for real drones
      if (yes && !app.stopBlocked()) post({ action: 'stop', landed: true });
      else if (yes && status && !status.linked) post({ action: 'stop' }); // a start that did not reach the drones
    }

    const pick = (id, key, value) => `<button type="button" data-key="${key}" data-value="${value}" id="${id}"`;

    function draw() {
      const s = status;
      const why = app.stopBlocked(); // '' when the swarm may be stopped
      const can = buttons(s, Boolean(why));
      // while something runs, the form shows what runs
      const found = s && s.found;
      const running = s && (s.phase === 'running' || s.phase === 'starting' || s.phase === 'stopping') && s.useCase;
      const shown = running ? { ...choice, useCase: s.useCase, gui: s.gui, ids: s.drones.length ? s.drones : choice.ids } : choice;
      const p = plan(shown);
      const off = can.form ? '' : ' disabled';

      setHTML($('launchCases'), USE_CASES.map((u) =>
        `${pick(`case_${u.id}`, 'useCase', u.id)} aria-pressed="${u.id === shown.useCase}"${off}><b>${esc(u.label)}</b><small>${esc(u.note)}</small></button>`).join(''));
      const numbers = firstN(MAX_DRONES);
      setText($('launchDronesLabel'), 'Drones (any: 1,4 or 1,3,4)');
      setHTML($('launchDrones'), numbers.map((k) =>
        `${pick(`drone_${k}`, 'drone', k)} aria-pressed="${shown.ids.includes(k)}"${off}>D${k}</button>`).join(''));
      $('launchWindowRow').hidden = !p.use.simulated;
      setHTML($('launchWindow'), [['on', true, 'Show'], ['off', false, 'Hide (less load)']].map(([id, v, text]) =>
        `${pick(`window_${id}`, 'gui', v)} aria-pressed="${v === shown.gui}"${off}>${text}</button>`).join(''));
      setText($('launchPreview'), found ? 'a swarm is already running' : p.command);

      $('launchStart').disabled = !can.start || Boolean(p.error) || sending;
      $('launchConnect').hidden = !found;
      $('launchCodeRow').hidden = !s || s.local || s.control !== false; // another PC without the code
      $('launchConnect').disabled = !can.connect || sending;
      $('launchStop').disabled = !can.stop || sending;
      $('launchOpen').disabled = !can.open;
      app.setLaunchTargets(s && s.drones.length && s.phase !== 'idle' ? s.drones : plan(choice).request.drones);
      setText($('launchOpen'), app.mainScreen() === 'flight' ? 'Open flight view' : 'Open pre-flight');
      setClass($('launchOpen'), s && s.phase === 'running' ? 'btn pri' : 'btn');
      // Abort only where there can be something to stop
      $('launchKill').hidden = Boolean(s) && !silent && s.phase === 'idle' && !s.found && !app.armed();
      const [chip, kind] = chipOf(s);
      setTag($('launchChip'), silent ? 'No answer' : chip, silent ? 'bad' : kind);

      let note = '';
      if (!s) note = 'Asking the laptop…';
      else if (silent) note = 'The console on the laptop is not answering (is ./run.sh running?)';
      else if (s.control === false && !s.local) note = 'Another PC: enter the access code that the laptop shows in its console pane to start and stop the swarm';
      else if (why && !can.stop && s.phase !== 'idle') note = `Stop is locked: ${why[0].toLowerCase()}${why.slice(1)}`;
      else if (app.controllerUp === false && s.phase === 'running') note = 'The page cannot see the swarm controller: it may have stopped. Abort still works';
      else if (found) {
        const use = USE_CASES.find((u) => u.id === found.useCase);
        note = `A swarm is already running${use ? ` (${use.label})` : ''}. Connect to it, or stop it before starting another`;
      } else if (can.start) note = p.error;
      setText($('launchNote'), note);
      setText($('launchError'), problem || (s ? s.message : ''));
      setClass($('launchError'), s && (s.phase === 'failed' || problem) ? 'msg bad' : 'msg');

      const board = boardRows(s && s.board);
      setText($('boardMeta'), board ? (board.old ? `no update for ${Math.round(board.age)} s` : 'live, as in the swarm_up pane')
        : s && s.phase === 'starting' ? 'waiting for the first answer' : '');
      setHTML($('launchBoard'), board ? board.rows.map((g) =>
        `<div class="brow ${g.ok ? 'ok' : 'bad'}${board.old ? ' old' : ''}"><b>${esc(g.title)}</b><span class="n">${g.count}/${g.of}</span>` +
        `<span class="m">${g.members.map((m) => `<i class="${m.state}">${esc(m.name)}</i>`).join('')}</span>` +
        `<small>${g.ids ? `ArUco ids in view: ${g.ids.length ? esc(g.ids.join(',  ')) : 'none'}` : esc(g.note)}</small></div>`).join('') +
        (board.missing.length ? `<p class="bad">missing: ${esc(board.missing.slice(0, 8).join(', '))}</p>` : '<p class="ok">all required topics flowing</p>')
        : '<p class="none">It appears while the swarm starts: which camera, drone and position topics flow.</p>');
      setHTML($('launchSteps'), (s ? s.steps : []).map((x) =>
        `<li data-state="${esc(x.state)}"><i></i><b>${esc(x.label)}</b><small>${esc(x.detail || (x.state === 'pending' ? 'waiting' : x.state))}</small></li>`).join(''));
    }

    for (const id of ['launchCases', 'launchDrones', 'launchWindow']) {
      $(id).addEventListener('click', (e) => {
        const b = e.target.closest('button');
        if (!b || b.disabled) return;
        const { key, value } = b.dataset;
        if (key === 'useCase') choice.useCase = value;
        else if (key === 'gui') choice.gui = value === 'true';
        else {
          const k = Number(value);
          choice.ids = choice.ids.includes(k) ? choice.ids.filter((x) => x !== k) : [...choice.ids, k].sort();
        }
        problem = '';
        remember();
        draw(); // nothing else changes on this screen: the page is built for these drones when the screen is left
      });
    }
    $('launchStart').addEventListener('click', (e) => { if (e.detail <= 2) start(); });
    $('launchCodeUse').addEventListener('click', () => {
      const code = $('launchCode').value.trim();
      if (!code) return;
      try { root.localStorage.setItem('drona-code', code); } catch (e) { /* storage blocked */ }
      $('launchCode').value = '';
      problem = '';
      poll();
    });
    $('launchCode').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('launchCodeUse').click(); });
    $('launchConnect').addEventListener('click', () => post({ action: 'connect' }));
    $('launchStop').addEventListener('click', (e) => { if (e.detail <= 2) stop(); });
    $('launchOpen').addEventListener('click', () => app.show(app.mainScreen()));
    $('openLaunch').addEventListener('click', () => app.show('launch'));

    // leaving the start screen: the other screens are built for the drones that are chosen (true: the page loads again)
    app.leaveLaunch = (next) => (status ? follow(status, next) : false);
    draw(); // at once, with what is known: the screen is complete before the laptop has answered
    poll();
    return { draw };
  };
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
