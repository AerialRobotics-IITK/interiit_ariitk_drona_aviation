// Wires the page: connection, subscriptions, the screens, the buttons and the drawing loop.
// To the drones the page sends: the commands of the flight screen, KILL (Abort), one STATUS request by itself (to learn the
// current state), the disarm service on Abort and the abort test of the checklist. Start swarm sends nothing. The start
// screen (launch.js) asks the laptop to start or stop the programs of the swarm.
(function () {
  const DW = window.DW;
  const cfg = DW.config;
  const V = DW.views;
  const { $, setText, setClass } = DW.ui;
  const now = () => performance.now() / 1000;
  const query = new URLSearchParams(location.search);
  const demo = query.has('demo');
  const demoMode = query.get('demo');

  const vision = cfg.kind === 'vision';
  // demo mode has its own geofence (demo.js): the made-up drones fly round the middle of the room
  const base = demo ? { ...DW.limits, ...DW.demoLimits } : DW.limits;
  // the controller's flight limits mean nothing in the accuracy test (nothing flies)
  const limits = vision
    ? { ...base, arena: { ...base.arena, enabled: false }, pyramid: { ...base.pyramid, enabled: false } }
    : base;
  const model = new DW.Model(cfg, limits);
  const url = query.get('ros') || cfg.rosbridgeUrl || `ws://${location.hostname || 'localhost'}:${cfg.rosbridgePort}`;
  const ros = demo ? DW.createDemo(model, V.camera, demoMode) : new DW.RosBridge(url);
  const drones = cfg.drones;

  // ---------------------------------------------------------------- recording of rounds

  let store = null;
  try {
    store = !demo && !vision && window.indexedDB ? DW.roundStore(cfg.report.keepRounds, window.indexedDB) : null;
  } catch (e) { /* storage blocked: rounds stay until the page is closed */ }
  const save = (round) => store && store.put(round).catch(() => {});
  const recorder = new DW.Recorder(drones, {
    source: demo ? { useCase: 'demo', simulated: true, demo: true } : { useCase: cfg.useCase, simulated: Boolean(cfg.simulated), position: cfg.position },
    onChange: (round) => {
      if (round !== recorder.active) save(round);
    },
  });
  if (!vision) model.sink = recorder;
  if (store) {
    store.all().then((rounds) => {
      recorder.load(rounds.filter((r) => r.drones && r.phases));
      const last = recorder.rounds[recorder.rounds.length - 1];
      const current = recorder.active || recorder.pending; // pending: armed, not taken off yet
      if (current && last && current.number <= last.number) current.number = last.number + 1;
    }).catch(() => {});
    setInterval(() => recorder.active && save(recorder.active), 5000);
    window.addEventListener('pagehide', () => recorder.active && save(recorder.active));
  }

  // ---------------------------------------------------------------- what the screens share

  const app = {
    config: cfg, model, recorder, controllerUp: null,
    checklist: new DW.Checklist(cfg, {
      // the abort test of the pre-flight checklist (the functions are defined further down)
      arm: () => ros.publish(cfg.topics.command, { data: 'ARM' }),
      abort: () => sendAbort('all'),
    }),
    screen: null,
  };

  // ---------------------------------------------------------------- subscriptions

  // streams that are subscribed again while silent: rosbridge picks the QoS when it subscribes, so a page opened before
  // a best-effort publisher (camera, detector) would otherwise never receive it
  const streams = [];
  function stream(topic, type, cb, opts) {
    streams.push(topic);
    ros.subscribe(topic, type, cb, opts);
  }

  function subscribe() {
    const T = cfg.topics;
    if (!vision) {
      ros.subscribe(T.rosout, 'rcl_interfaces/msg/Log', (m) => {
        if (m.name === cfg.controllerNode) model.onLog(m.msg, now());
      });
      ros.subscribe(T.command, 'std_msgs/msg/String', (m) => model.onCommand(m.data, now()));
    }
    const rate = { throttle: cfg.odomThrottleMs, queue: 1 };
    for (const k of drones) {
      stream(T.odom(k), 'nav_msgs/msg/Odometry', (m) => model.onOdom(k, m, now()), rate);
      if (vision) {
        stream(T.mocapPose(k), 'geometry_msgs/msg/PoseStamped', (m) => model.onMocapPose(k, m, now()), rate);
        stream(T.mocapVelocity(k), 'geometry_msgs/msg/TwistStamped', (m) => model.onMocapVelocity(k, m, now()), rate);
        ros.subscribe(T.evalError(k), 'geometry_msgs/msg/Vector3Stamped', (m) => model.onEvalError(k, m, now()), rate);
      } else {
        ros.subscribe(T.tracking(k), 'std_msgs/msg/Float64MultiArray', (m) => model.onTracking(k, m, now()), { queue: 5 });
        if (T.rawOdom) stream(T.rawOdom(k), 'nav_msgs/msg/Odometry', (m) => model.onRawOdom(k, m, now()), rate);
      }
      ros.subscribe(T.fcu(k), 'magisros_msgs/msg/State', (m) => model.onFcu(k, m, now()), { throttle: 100, queue: 1 });
      ros.subscribe(T.battery(k), 'sensor_msgs/msg/BatteryState', (m) => model.onBattery(k, m, now()), { throttle: 500, queue: 1 });
      ros.subscribe(T.imu(k), 'sensor_msgs/msg/Imu', (m) => model.onImu(k, m, now()), { throttle: 100, queue: 1 });
    }
    const C = cfg.camera;
    if (!C) return;
    stream(C.image, 'sensor_msgs/msg/CompressedImage', (m) => {
      V.camera.src = `data:image/jpeg;base64,${m.data}`;
      model.onCamera(now());
      V.camera.listeners.forEach((f) => f());
    }, { throttle: C.throttleMs, queue: 1 });
    stream(C.markers, 'aruco_detection_msgs/msg/MarkerDetections', (m) => {
      V.camera.markers = { ...m, t: now() };
      model.onMarkers(m, now());
    }, { throttle: C.throttleMs, queue: 1 });
    stream(C.info, 'sensor_msgs/msg/CameraInfo', (m) => { V.camera.info = m; }, { throttle: 2000, queue: 1 });
  }

  // ---------------------------------------------------------------- connection and controller watch

  // The boundaries are what the RUNNING controller holds the drones inside (not what the YAML files said when the page
  // was built): its parameters are asked once it is there, and again after it restarted.
  let limitsTries = 0;
  let limitsAsked = false;
  async function askLimits() {
    limitsAsked = true;
    limitsTries += 1;
    const r = await ros.call(`/${cfg.controllerNode}/get_parameters`, { names: DW.boundaries.NAMES }, 4000);
    limitsAsked = false;
    const values = r.ok && r.values && r.values.values;
    if (!values) return; // asked again at the next check, up to 5 times
    DW.boundaries.apply(model.limits, DW.boundaries.patch(DW.boundaries.parameters(values)));
    limitsTries = -1; // done until the controller restarts
    draw();
  }

  let statusAsked = -Infinity;
  let busy = false;
  let unshown = []; // drones that run but are not on the page

  async function watch() {
    if (!ros.connected || busy) return;
    busy = true;
    const r = await ros.call('/rosapi/nodes', {}, 4000);
    busy = false;
    if (!ros.connected) return;
    if (!r.ok) {
      // a socket that stopped answering (Wi-Fi gone) does not always report that it closed. A socket that has just opened
      // is left alone: a rosbridge started moments ago needs seconds to find the topics, and dropping it then makes it
      // throw its subscriptions away (unregister_timeout 0) and start again, so the page could keep reconnecting
      const t = performance.now();
      if (t - ros.lastRx > 4000 && t - ros.openedAt > 15000) ros.drop();
      return;
    }
    const nodes = r.values.nodes || [];
    const running = nodes.map((n) => n.match(/^\/drone(\d+)\//)).filter(Boolean).map((m) => Number(m[1]));
    unshown = [...new Set(running)].filter((k) => !drones.includes(k)).sort((a, b) => a - b);
    if (vision) return;
    const up = nodes.includes(`/${cfg.controllerNode}`);
    // a controller that went away leaves the last states on the screen, marked as lost; one never seen leaves nothing
    if (!up) {
      if (model.swarm.state) model.lose('controller', now());
      else model.resetController();
    }
    app.controllerUp = up;
    if (!up) limitsTries = 0;
    else if (limitsTries >= 0 && limitsTries < 5 && !limitsAsked) askLimits();
    // the page may have opened mid-flight: ask the controller once for its state (it only prints a table)
    if (up && (!model.swarm.state || model.needsStatus) && now() - statusAsked > 5) {
      statusAsked = now();
      ros.publish(cfg.topics.command, { data: 'STATUS' });
    }
  }

  ros.onStatus = (up) => {
    model.connected = up;
    app.controllerUp = null;
    statusAsked = now() - 3.5; // first STATUS request 1.5 s after connecting, once the subscriptions are in place
    // a lost connection does not end the flight being recorded, and the states stay on the screen, marked as lost
    if (!up) model.lose('connection', now());
    else model.needsStatus = true; // ask the controller where it is now
  };

  // ---------------------------------------------------------------- dialog and banner

  const dialog = $('dialog');
  let answer = null;
  let asked = null; // { title, anchor } of the open question

  // the question stays clear of the whole Abort tile, so the choice of drones can still be pressed
  const placeQuestion = () => DW.ui.place(dialog, asked.anchor, asked.anchor.closest('.kill') || asked.anchor);

  // anchor: the button that asks. The question then opens right at it, and pressing that button again (a double click)
  // answers yes. Without an anchor it is a message in the middle of the page.
  function ask({ title, text, ok, no = 'Cancel', danger, cancel = true, anchor, again = true }) {
    if (answer && anchor && asked.anchor && asked.again && asked.title === title) {
      answer(true);
      return Promise.resolve(false); // the first asker has the answer
    }
    if (answer) answer(false); // a newer question replaces an open one
    if (dialog.open) dialog.close();
    asked = { title, anchor, again };
    $('dialogTitle').textContent = title;
    $('dialogText').textContent = text;
    $('dialogOk').textContent = ok;
    $('dialogOk').className = `btn ${danger ? 'danger' : 'pri'}`;
    $('dialogCancel').textContent = no;
    $('dialogCancel').hidden = !cancel;
    dialog.classList.toggle('anchored', Boolean(anchor));
    if (anchor) {
      dialog.show();
      placeQuestion();
      $('dialogOk').focus(); // Enter: yes
    } else {
      dialog.removeAttribute('style');
      dialog.showModal();
      (cancel ? $('dialogCancel') : $('dialogOk')).focus();
    }
    return new Promise((resolve) => {
      answer = (v) => {
        answer = null;
        if (dialog.open) dialog.close();
        resolve(v);
      };
    });
  }
  $('dialogOk').addEventListener('click', () => answer && answer(true));
  $('dialogCancel').addEventListener('click', () => answer && answer(false));
  dialog.addEventListener('cancel', (e) => {
    e.preventDefault();
    if (answer) answer(false);
  });
  dialog.addEventListener('keydown', (e) => { if (e.key === 'Enter' && e.repeat) e.preventDefault(); });
  // the question at a button: Escape or a click somewhere else is "no"
  document.addEventListener('keydown', (e) => {
    if (e.key !== 'Escape' || !answer || !asked.anchor) return;
    e.preventDefault();
    answer(false);
  });
  document.addEventListener('pointerdown', (e) => {
    if (!answer || !asked.anchor || dialog.contains(e.target)) return;
    // not the asking button, nor (for Abort) the Abort button of another screen: pressing it again means yes
    if (!asked.anchor.contains(e.target) && !(asked.anchor.matches('.js-abort') && e.target.closest('.js-abort'))) answer(false);
  });
  window.addEventListener('resize', () => {
    if (answer && asked.anchor && asked.anchor.getClientRects().length) placeQuestion();
  });

  let flash = null; // { text, kind, until }
  function banner() {
    const el = $('banner');
    let text = '';
    let kind = '';
    // a refusal or a fault of the controller is red and stays long enough to be read; it replaces a "sent" notice
    const n = model.swarm.notice;
    const alarm = n && n.level === 'critical' && now() - n.t < (n.hold || 8) && (!flash || n.t >= flash.from);
    const air = flying() && !['ARMING', 'ARMED'].includes(model.swarm.state);
    const lostText = `CONTROLLER LOST while the swarm was ${model.swarm.state}: nobody controls the drones. Abort, or take over by hand`;
    if (app.controllerUp === false && air && app.screen !== 'launch') {
      text = lostText; // the worst thing there is, above any other message
    } else if (alarm && app.screen !== 'launch') text = n.text;
    else if (flash && now() < flash.until) ({ text, kind } = flash);
    else if (app.screen === 'launch') text = ''; // nothing runs yet, or the screen says so itself
    else if (!ros.connected && !ros.settled) text = `Connecting to rosbridge at ${url} …`; // just loaded (entering pre-flight reloads it)
    else if (!ros.connected) text = `Not connected to rosbridge at ${url} — this page shows nothing live and cannot send Abort`;
    else if (unshown.length) {
      text = `Not shown on this page: ${unshown.map((k) => `drone ${k}`).join(', ')}. Run ./run.sh again`;
    } else if (vision) text = '';
    else if (app.controllerUp === false) text = 'The swarm controller is not running. Abort still disarms the drones directly';
    else if (model.controllerSilent(now())) {
      text = 'No signal from the swarm controller: states may be out of date. Abort still disarms the drones directly';
    }
    el.hidden = !text;
    setText(el, text);
    setClass(el, kind);
  }
  const say = (text, seconds, kind = 'info') => { flash = { text, kind, until: now() + seconds, from: now() }; banner(); };

  // ---------------------------------------------------------------- buttons that send

  const NOT_SENT = {
    title: 'Not connected', ok: 'Close', cancel: false,
    text: 'The page has no connection, so nothing was sent.\nOn the controller laptop press Enter in the KILL pane of ./docker/scripts/swarm_commands.sh (bottom left of the ./run.sh terminal; ROS domain ' + cfg.domain + ').',
  };

  // The Abort control sits in the header of the pre-flight and of the flight screen: one choice of drones for both.
  let target = 'all'; // which drones Abort stops
  let targetGroups = []; // every screen has its own Abort control (wireAbort, once the screens are built)
  let abortButtons = [];
  function showTarget() {
    for (const group of targetGroups) {
      for (const b of group.children) {
        const on = b.dataset.id === String(target);
        setClass(b, on ? 'sb on' : 'sb');
        b.setAttribute('aria-pressed', on);
      }
    }
    for (const b of abortButtons) setText(b, target === 'all' ? 'Abort' : `Abort D${target}`);
  }
  // the Abort of the start screen is for the drones that are chosen there, before the page is built for them
  app.setLaunchTargets = (ids) => {
    const group = document.querySelector('#launch .js-targets');
    if (!group || group.dataset.ids === ids.join()) return;
    group.dataset.ids = ids.join();
    group.innerHTML = ids.map((k) => `<button type="button" class="sb" data-id="${k}">D${k}</button>`).join('') +
      '<button type="button" class="sb" data-id="all">All</button>';
    if (typeof target === 'number' && !ids.includes(target)) target = 'all';
    showTarget();
  };

  function wireAbort() {
    targetGroups = [...document.querySelectorAll('.js-targets')];
    abortButtons = [...document.querySelectorAll('.js-abort')];
    for (const group of targetGroups) {
      group.dataset.ids = drones.join();
      group.innerHTML = drones.map((k) => `<button type="button" class="sb" data-id="${k}">D${k}</button>`).join('') +
        '<button type="button" class="sb" data-id="all">All</button>';
      group.addEventListener('click', (e) => {
        const b = e.target.closest('button');
        if (!b) return;
        target = b.dataset.id === 'all' ? 'all' : Number(b.dataset.id);
        showTarget();
      });
    }
    for (const b of abortButtons) {
      b.dataset.key = 'K';
      b.addEventListener('click', abort);
    }
  }
  let aborting = 0; // aborts waiting for the drones' replies: the buttons blink but stay usable
  const showAborting = (step) => {
    aborting += step;
    for (const b of abortButtons) b.classList.toggle('ing', aborting > 0);
  };

  async function abort(e) {
    if (e.detail > 2) return null; // the third click of a quick series: the double click has answered already
    const anchor = e.currentTarget;
    bar.close();
    scriptBar.close();
    if (!ros.connected) return ask(NOT_SENT);
    const who = target; // the selection when Abort was pressed
    const every = who === 'all';
    const yes = await ask({
      anchor,
      title: !every ? `Abort drone ${who}?` : drones.length + unshown.length > 1 ? 'Abort all drones?' : 'Abort the drone?',
      ok: every ? 'Abort' : `Abort D${who}`, danger: true,
      text: every ? 'Every motor is cut immediately. Drones in the air will fall.'
        : `The motors of drone ${who} are cut immediately. If it is in the air it will fall. The others keep flying.`,
    });
    if (!yes) return null;
    return sendAbort(who);
  }

  async function sendAbort(who) {
    const every = who === 'all';
    target = 'all'; // a choice of one drone is for one abort: the next Abort stops everybody again
    showTarget();
    // 1. the controller, 2. the drones directly, in case the controller is not running
    const word = every ? 'KILL' : `KILL ${who}`;
    const send = () => ros.publish(cfg.topics.command, { data: word });
    if (!send()) return ask(NOT_SENT);
    setTimeout(send, 200);
    setTimeout(send, 500);
    say(`${word} sent`, 6);
    const list = every ? [...drones, ...unshown] : [who]; // also a drone that runs without being on the page
    showAborting(1);
    const replies = await Promise.all(list.map((k) => ros.call(cfg.topics.disarmService(k), { data: false })));
    showAborting(-1);
    const ok = list.filter((k, i) => replies[i].ok && replies[i].values && replies[i].values.success);
    const missing = list.filter((k) => !ok.includes(k));
    if (missing.length) {
      say(`${word} sent. No disarm confirmation from ${missing.map((k) => `D${k}`).join(', ')} — check the drones`, 20, '');
    } else {
      say(`${word} sent. ${every ? 'All drones' : `D${who}`} confirmed disarm`, 10);
    }
    return null;
  }

  // why the page cannot send a command now ('' = it can)
  function blocked(command) {
    if (!ros.connected) return 'The page is not connected';
    // Land and Stop are what an operator needs when things are wrong: they go out even if the controller cannot be heard
    if (!['LAND', 'STOP'].includes(command.word)) {
      if (app.controllerUp === false) return 'The swarm controller is not running';
      if (model.controllerSilent(now())) return 'No signal from the swarm controller';
    }
    if (app.checklist.testing) return 'The abort test is running';
    if (command.word === 'ARM' && !app.checklist.complete && !vision) return 'Run the pre-flight checklist first: all steps must pass';
    return '';
  }

  const bar = DW.createCommandBar({
    model, drones, blocked,
    send(line) {
      if (!ros.publish(cfg.topics.command, { data: line })) return ask(NOT_SENT);
      // the controller's answer (also a refusal) appears in the command line of the flight screen
      say(`${line} sent`, 4);
      return true;
    },
  });

  const scriptBar = DW.createScriptBar({
    model, drones, blocked, say,
    send: (line) => ros.publish(cfg.topics.command, { data: line }) && (say(`${line} sent`, 4) || true),
  });

  // ---------------------------------------------------------------- screens

  const flying = () => {
    const s = model.swarm.state;
    return Boolean(s) && (['ARMING', 'ARMED', 'TAKING_OFF', 'LANDING'].includes(s) || DW.flown(s));
  };
  let left = false; // the operator went back to pre-flight during this flight: do not switch on our own again

  const recorderCamera = V.createCameraRecorder(model, now);
  app.recording = () => recorderCamera.seconds;
  app.record = () => {
    const problem = recorderCamera.toggle();
    if (problem) say(problem, 5);
  };

  app.draw = () => draw();
  app.show = (name) => {
    if (vision && name !== 'flight' && name !== 'launch') return;
    // leaving the start screen: the screens may have to be built again for the drones that were chosen there
    if (app.screen === 'launch' && name !== 'launch' && app.leaveLaunch && app.leaveLaunch(name)) return;
    if (app.screen === 'report' && name !== 'report') screens.report.stop();
    if (name !== 'flight') bar.close();
    app.screen = name;
    const report = name === 'report';
    for (const id of ['launch', 'preflight', 'flight', 'report']) $(id).hidden = id !== name; // 'none': a plain page until the laptop has answered
    document.documentElement.setAttribute('data-screen', name);
    document.documentElement.classList.toggle('report', report);
    window.scrollTo(0, 0);
    if (report) screens.report.redraw();
    draw();
  };
  // Start swarm sends nothing: it opens the flight view
  app.startSwarm = () => {
    left = false;
    app.show('flight');
    if (ros.startFlight) ros.startFlight(); // demo mode only: plays the controller
  };

  // where "Open console" of the start screen leads
  app.mainScreen = () => (vision || flying() ? 'flight' : 'preflight');
  // some drone reports armed
  app.armed = () => ros.connected && drones.some((k) => {
    const f = model.drones.get(k).fcu;
    return Boolean(f && f.connected && f.armed && now() - f.t < 3);
  });
  // Why the swarm must not be stopped now ('' = it may). Real drones: only when every drone reports, fresh, that it is
  // disarmed; a page that hears nothing cannot tell, and stopping the controller of a flying drone drops it.
  app.stopBlocked = () => {
    if (app.armed()) return 'Drones are armed: Land or Abort before stopping';
    if (cfg.simulated) return '';
    if (!ros.connected) return 'The page hears nothing, so it cannot tell whether the drones are disarmed';
    const unknown = drones.filter((k) => {
      const f = model.drones.get(k).fcu;
      return !(f && f.connected && now() - f.t < 3);
    });
    return unknown.length ? `No fresh state of ${unknown.map((k) => `D${k}`).join(', ')}: cannot tell whether they are disarmed` : '';
  };

  // the brand tile (.js-home, on every screen) is "home": from the flight screen it asks first
  async function home(anchor) {
    if (app.screen === 'launch') {
      app.show(app.mainScreen());
      return;
    }
    if (vision) return;
    if (app.screen === 'preflight') {
      if (flying() || recorder.latest) app.show('flight');
      return;
    }
    if (app.screen === 'flight') {
      const yes = await ask({
        anchor,
        title: 'Leave flight view and return to pre-flight?', ok: 'Go to pre-flight', no: 'Stay',
        text: 'The swarm keeps flying. Abort stays on the next screen; Takeoff and Land are on the flight screen only.',
      });
      if (!yes) return;
    }
    left = flying();
    app.show('preflight');
  }
  document.addEventListener('click', (e) => {
    const brand = e.target.closest('.js-home');
    if (brand && e.detail <= 2) home(brand);
  });
  document.addEventListener('keydown', (e) => {
    if ((e.key === 'Enter' || e.key === ' ') && e.target.matches('.js-home')) {
      e.preventDefault();
      if (!e.repeat) home(e.target);
    }
  });
  $('seeReport').addEventListener('click', () => {
    app.show('report');
    if (recorder.latest) screens.report.pick(recorder.latest.number);
  });

  // ---------------------------------------------------------------- drawing

  const screens = {};

  let hadFlight = false; // the swarm flew since the checklist was done
  let wasFlying = false;
  let wasTesting = false; // the abort test of the checklist (it arms the drones for a moment)
  let quietUntil = 0;
  let autoShown = false; // the flight screen opened by itself
  function draw() {
    const t = now();
    if (!vision) {
      const s = model.swarm.state;
      if (!s || s === 'INIT' || s === 'PREFLIGHT') left = false;
      // one checklist for one flight: after a landing (or an abort in the air) it has to be done again
      if (s === 'TAKING_OFF' || DW.flown(s) || s === 'LANDING') hadFlight = true;
      else if (hadFlight && (s === 'LANDED' || s === 'PREFLIGHT')) {
        hadFlight = false;
        app.checklist.reset();
      }
      // another page (or the laptop) armed the swarm while the report or this screen was open: show the flight
      if (flying() && !wasFlying && app.screen === 'report') {
        wasFlying = true;
        app.show('flight');
        return;
      }
      wasFlying = flying();
      // the abort test arms the drones for a moment: that is no flight, and the page stays on pre-flight, also for a few
      // seconds after the test while the controller disarms them
      const testing = app.checklist.testing;
      if (wasTesting && !testing) quietUntil = t + 10;
      wasTesting = testing;
      model.quiet = testing || t < quietUntil;
      // the swarm is armed or flying from the controller laptop: show the flight view
      if (app.screen === 'preflight' && flying() && !left && !testing && t > quietUntil) {
        autoShown = true;
        app.show('flight');
        return;
      }
      // armed and disarmed again without a flight (the swarm is back in pre-flight): back to pre-flight
      if (app.screen === 'flight' && autoShown && !flying() && !hadFlight && !recorder.active) {
        autoShown = false;
        app.show('preflight');
        return;
      }
      if (app.screen !== 'flight') autoShown = false;
    }
    if (app.screen === 'report') screens.report.draw();
    else if (screens[app.screen]) screens[app.screen].draw(t);
    bar.draw();
    scriptBar.draw(now());
    $('seeReport').disabled = !recorder.latest;
    banner();
  }

  if (vision) {
    document.documentElement.classList.add('vision');
    $('actions').hidden = true; // nothing is commanded in the accuracy test
    $('seeReport').hidden = true;
  }
  screens.flight = DW.createFlight(app);
  screens.preflight = vision ? null : DW.createPreflight(app);
  screens.report = vision ? { draw() {}, redraw() {}, stop() {} } : DW.createReport(app);
  for (const el of document.querySelectorAll('.cam-name')) el.textContent = cfg.camera ? cfg.camera.name : '';
  wireAbort();
  showTarget();
  const redrawReport = () => { if (app.screen === 'report') screens.report.redraw(); };
  let resized = null;
  window.addEventListener('resize', () => {
    clearTimeout(resized);
    resized = setTimeout(() => { redrawReport(); draw(); }, 150);
  });
  // printing (Export PDF): lay the report out at the width of the print page and draw the graphs for it
  window.addEventListener('beforeprint', () => {
    document.documentElement.classList.add('printing');
    redrawReport();
  });
  window.addEventListener('afterprint', () => {
    document.documentElement.classList.remove('printing');
    redrawReport();
  });
  if (demo) ros.app = app; // for the sample faults (demo.js)
  subscribe();
  ros.advertise(cfg.topics.command, 'std_msgs/msg/String'); // ready before Abort is ever pressed
  app.show(vision || demoMode === 'flight' ? 'flight' : 'preflight');
  ros.connect();
  if (demoMode === 'report') {
    app.show('report');
    screens.report.redraw();
  }
  // the start screen, if the server that gave this page can start the swarm (./run.sh)
  if (!demo && /^http/.test(window.location.protocol)) {
    screens.launch = DW.createLauncher(app, { ask });
    // The first screen is shown once the laptop has said whether a swarm runs (launch.js): drawing the pre-flight screen
    // first and the start screen a moment later is what made the page flicker. A page that loaded again on purpose (other
    // drones) goes back to the screen it left.
    let back = null;
    try {
      back = window.sessionStorage.getItem('drona-show');
      window.sessionStorage.removeItem('drona-show');
    } catch (e) { /* storage blocked */ }
    app.show(['launch', 'preflight', 'flight', 'report'].includes(back) ? back : 'none');
  }
  setInterval(draw, cfg.redrawMs);
  // the abort test goes on whatever screen shows, and never leaves drones armed when the page is closed
  setInterval(() => {
    if (!app.checklist.testing) return;
    model.quiet = true; // from the first tick of the test: its kills are no aborts
    app.checklist.tick(model, now(), { controllerUp: app.controllerUp });
    draw();
  }, 100);
  window.addEventListener('pagehide', () => app.checklist.cancel());
  // the network link to the drones, as the computer that serves the page sees it (Device and Band tiles)
  if (demo) app.link = { type: 'demo' };
  else if (/^http/.test(window.location.protocol)) {
    const askLink = () => window.fetch('api/link', { cache: 'no-store' })
      .then((r) => (r.ok ? r.json() : null))
      .then((l) => { app.link = l; }, () => { app.link = null; });
    askLink();
    setInterval(askLink, 3000);
  }
  setInterval(watch, 2000);
  setInterval(() => streams.forEach((topic) => ros.resubscribeIfSilent(topic, 6000)), 6000);
  document.fonts.ready.then(() => {
    redrawReport();
    draw();
  });
  window.DW.app = Object.assign(app, { ros, screens }); // for debugging in the browser console

  // ---------------------------------------------------------------- theme switch (light / dark)

  const themeButtons = [...document.querySelectorAll('#themeSwitch button')];
  const showTheme = (name) => {
    themeButtons.forEach((b) => b.setAttribute('aria-pressed', b.dataset.theme === name));
    redrawReport(); // the other screens redraw by themselves; the report is drawn on demand
  };
  themeButtons.forEach((b) => b.addEventListener('click', () => DW.ui.theme.set(b.dataset.theme)));
  DW.ui.theme.listeners.push(showTheme);
  showTheme(DW.ui.theme.name);
})();
