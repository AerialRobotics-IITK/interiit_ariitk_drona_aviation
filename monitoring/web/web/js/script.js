// The Script button of the flight screen: pick a whole flight (Script line, Script circle, Combined script) in a popup
// and run it. The flights are in config/swarm/scripts.yaml (js/scripts.js is generated from it; the terminal runs the
// same ones with ./docker/scripts/swarm_script.sh). Each step sends one line on /swarm/command and waits until the
// swarm is in the state that step ends in; a refusal or a timeout stops the script. The drones keep what they do then:
// Land and Abort stay in the operator's hands. No DOM in `plan` and `createScriptRunner` (tested with node).
(function (root) {
  const DW = (root.DW = root.DW || {});

  const START_S = 10; // the controller must take a command (leave its state) within this long

  // the lines of one script for n drones: [{ line, done, timeout }]
  function plan(script, n) {
    return script.steps.map((s) => ({ line: s.send.replace('{n}', String(n)), done: s.done, timeout: s.timeout || 120 }));
  }

  // send(line) -> false if it could not be sent. tick(now) is called on every redraw. status() -> what to show.
  function createScriptRunner({ model, send, say = () => {} }) {
    let run = null; // { name, steps, i, sentAt, before, error }
    const stop = (error) => {
      if (run) run.error = error || null;
      const was = run;
      run = null;
      return was;
    };
    return {
      get running() { return Boolean(run); },
      start(name, script, n, now) {
        if (run) return false;
        run = { name, title: script.title, steps: plan(script, n), i: -1, sentAt: 0, before: null, moved: false, started: now };
        this.tick(now);
        return true;
      },
      cancel() { stop(); },
      tick(now) {
        if (!run) return;
        const state = model.swarm.state;
        const step = run.steps[run.i];
        if (step) {
          if (state !== run.before) run.moved = true;
          const waited = now - run.sentAt;
          if (!run.moved && waited > START_S) {
            if (state === step.done) run.moved = true; // it was quicker than a redraw
            else {
              say(`Script stopped: the controller did not take ${step.line}`, 10);
              stop('not taken');
              return;
            }
          }
          if (run.moved && state !== step.done && waited > step.timeout) {
            say(`Script stopped: ${step.line} did not reach ${step.done} in ${step.timeout} s`, 10);
            stop('timeout');
            return;
          }
          if (!(run.moved && state === step.done)) return;
        }
        if (run.i + 1 >= run.steps.length) {
          say(`${run.title} done`, 8);
          stop();
          return;
        }
        run.i += 1;
        const next = run.steps[run.i];
        run.before = state;
        run.moved = false;
        run.sentAt = now;
        if (!send(next.line)) stop('not sent');
      },
      status() {
        return run ? { title: run.title, step: run.i + 1, of: run.steps.length, line: run.steps[Math.max(0, run.i)].line } : null;
      },
    };
  }

  // blocked(command) -> why the page cannot send now; the same rules as the command buttons
  DW.createScriptBar = function ({ model, drones, blocked, send, say }) {
    const { esc, $, setText, place } = DW.ui;
    const data = DW.scripts;
    const button = $('scriptBtn');
    const dialog = $('scriptDialog');
    if (!button || !data) return { draw() {}, close() {}, runner: null };
    const runner = createScriptRunner({ model, send, say });
    let chosen = data.default;
    let open = false;

    const names = Object.keys(data.scripts);
    const why = () => {
      if (runner.running) return '';
      const stop = blocked({ word: 'ARM' });
      if (stop) return stop;
      if (model.swarm.state !== 'PREFLIGHT') return `Needs PREFLIGHT (the swarm is ${model.swarm.state || 'unknown'})`;
      const formation = data.scripts[chosen].steps.some((s) => s.send.includes('{n}'));
      return formation && drones.length < 2 ? 'The formations need at least 2 drones' : '';
    };

    function close() {
      open = false;
      button.classList.remove('asking');
      if (dialog.open) dialog.close();
    }
    function drawChoices() {
      $('scriptPicks').innerHTML = names.map((k) => {
        const s = data.scripts[k];
        const on = k === chosen;
        return `<button type="button" role="radio" data-script="${esc(k)}" aria-checked="${on}" tabindex="${on ? 0 : -1}"><b>${esc(s.title)}${k === data.default ? ' <em>default</em>' : ''}</b><small>${esc(s.text)}</small></button>`;
      }).join('');
      const list = plan(data.scripts[chosen], drones.length).map((s) => s.line).join('  ›  ');
      setText($('scriptSteps'), list);
      $('scriptRun').disabled = Boolean(why());
      setText($('scriptError'), why());
    }
    function show() {
      open = true;
      button.classList.add('asking');
      drawChoices();
      dialog.show();
      place(dialog, button, button);
      $('scriptRun').focus();
    }

    button.addEventListener('click', () => {
      if (runner.running) {
        runner.cancel();
        say('Script stopped by you: the drones keep what they do (Land or Abort)', 8);
      } else if (open) close();
      else show();
    });
    $('scriptPicks').addEventListener('click', (e) => {
      const b = e.target.closest('[data-script]');
      if (!b) return;
      chosen = b.dataset.script;
      drawChoices();
    });
    $('scriptCancel').addEventListener('click', close);
    $('scriptForm').addEventListener('submit', (e) => {
      e.preventDefault();
      if (why()) return;
      const name = chosen;
      close();
      runner.start(name, data.scripts[name], drones.length, performance.now() / 1000);
    });
    document.addEventListener('keydown', (e) => {
      if (e.key === 'Escape' && open) {
        e.preventDefault();
        close();
      }
    });
    document.addEventListener('pointerdown', (e) => {
      if (open && !dialog.contains(e.target) && !button.contains(e.target)) close();
    });

    return {
      runner,
      close,
      draw(now) {
        runner.tick(now);
        const st = runner.status();
        button.textContent = st ? `Stop script ${st.step}/${st.of}` : 'Script';
        button.title = st ? `${st.title}: ${st.line}\nClick: stop the script (the drones keep what they do)` : 'Run a whole flight: line, circle or combined';
        button.classList.toggle('alarm', Boolean(st));
        if (open) {
          $('scriptRun').disabled = Boolean(why());
          setText($('scriptError'), why());
        }
      },
    };
  };
  DW.scriptPlan = plan;
  DW.createScriptRunner = createScriptRunner;
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
