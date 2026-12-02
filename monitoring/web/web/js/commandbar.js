// The command buttons of the flight screen (where version 3 had Takeoff and Land) and their popup. The popup opens
// right under the buttons, with Send next to the pointer, and shows the exact line it will send. A double click on a
// command button sends it with the values the popup starts with. It is not modal: Abort stays usable while it is open.
(function (root) {
  const DW = (root.DW = root.DW || {});
  const { esc, $, setText, setClass, place } = DW.ui;

  // blocked(command) -> '' or why the page cannot send now; send(line) -> false if it could not
  DW.createCommandBar = function ({ model, drones, blocked, send }) {
    const dialog = $('cmdDialog');
    const body = $('cmdFields');
    let open = null; // { command, values, button }

    $('actions').innerHTML = DW.commands.map((c) =>
      `<button type="button" class="btn" data-cmd="${c.word}" data-key="${c.key || ''}" disabled>${c.label}</button>`).join('');
    const buttons = [...$('actions').children];

    const reason = (command) => blocked(command) || command.why(model);

    function close() {
      if (open) open.button.classList.remove('asking');
      open = null;
      if (dialog.open) dialog.close();
    }

    // the preview line, or what is wrong, and whether Send can be pressed
    function check() {
      if (!open) return null;
      const { command, values } = open;
      const built = command.build(values, drones);
      const why = reason(command);
      setText($('cmdPreview'), built.line || '—');
      setText($('cmdError'), why || built.error);
      setText($('cmdNote'), !why && command.note ? command.note(model) : '');
      $('cmdSend').disabled = Boolean(built.error || why);
      return built.error || why ? null : built.line;
    }

    // sends what the popup shows; false when it cannot be sent (the popup stays, saying why)
    function sendNow() {
      const line = check(); // the state may have changed while the popup was open
      if (!line) return false;
      close();
      send(line);
      return true;
    }

    // choices are rows of buttons (one click, no drop-down); values that are typed are fields
    function drawFields() {
      const { fields, values } = DW.commandForm(open.command, drones, open.values);
      open.values = values;
      body.innerHTML = fields.map((f) => {
        const id = `cmdField_${f.key}`;
        const hint = f.hint ? `<small>${esc(f.hint)}</small>` : '';
        if (f.type !== 'select') {
          return `<label for="${id}"><span>${esc(f.label)}</span><input id="${id}" data-key="${f.key}" type="text" inputmode="decimal" autocomplete="off" value="${esc(values[f.key])}">${hint}</label>`;
        }
        const choices = f.options.map(([v, t]) => {
          const on = v === values[f.key];
          return `<button type="button" role="radio" data-key="${f.key}" data-value="${esc(v)}" aria-checked="${on}" tabindex="${on ? 0 : -1}">${esc(t)}</button>`;
        }).join('');
        return `<div class="choice"><span id="${id}_label">${esc(f.label)}</span><div id="${id}" class="picks" role="radiogroup" aria-labelledby="${id}_label">${choices}</div>${hint}</div>`;
      }).join('');
    }

    const position = () => open && place(dialog, open.button, $('actions'));

    function pick(key, value) {
      open.values[key] = value;
      drawFields(); // the fields that follow depend on it
      check();
      position();
      const chosen = body.querySelector(`[data-key="${key}"][aria-checked="true"]`);
      if (chosen) chosen.focus();
    }

    function show(command, button) {
      close();
      open = { command, values: {}, button };
      button.classList.add('asking');
      setText($('cmdTitle'), command.label);
      setText($('cmdText'), command.text);
      drawFields();
      setClass($('cmdSend'), command.word === 'ARM' ? 'btn danger' : 'btn pri');
      dialog.show();
      const ready = check();
      position();
      // Enter sends the defaults; when they are not enough (Go to a point), type the missing value
      ((ready ? $('cmdSend') : body.querySelector('input')) || $('cmdCancel')).focus();
    }

    $('actions').addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (!b || b.disabled) return;
      const command = DW.commands.find((c) => c.word === b.dataset.cmd);
      if (!command.popup) {
        close();
        if (!reason(command)) send(command.build({}, drones).line);
      } else if (e.detail >= 2) { // the second click of a double click (a third one does nothing)
        if (e.detail === 2 && command.quick !== false && open && open.command === command && !sendNow()) {
          const field = body.querySelector('input'); // the second click took the focus from it
          if (field) field.focus();
        }
      } else if (!open || open.command !== command) show(command, b);
    });
    // the browser's own double click, in case a pointer or a touch screen does not count the clicks as the click event does
    $('actions').addEventListener('dblclick', (e) => {
      const b = e.target.closest('button');
      if (!b || b.disabled) return;
      const command = DW.commands.find((c) => c.word === b.dataset.cmd);
      if (command.popup && command.quick !== false && open && open.command === command) sendNow();
    });
    body.addEventListener('click', (e) => {
      const b = e.target.closest('[role="radio"]');
      if (open && b) pick(b.dataset.key, b.dataset.value);
    });
    body.addEventListener('input', (e) => {
      const key = e.target.dataset.key;
      if (!open || !key) return;
      open.values[key] = e.target.value;
      check();
    });
    $('cmdForm').addEventListener('submit', (e) => {
      e.preventDefault();
      sendNow();
    });
    $('cmdCancel').addEventListener('click', close);
    dialog.addEventListener('keydown', (e) => {
      const radio = e.target.getAttribute('role') === 'radio' ? e.target : null;
      const step = { ArrowLeft: -1, ArrowUp: -1, ArrowRight: 1, ArrowDown: 1 }[e.key];
      if (e.key === 'Enter' && e.repeat) e.preventDefault(); // a held key must not send what it just opened
      else if (radio && e.key === 'Enter') {
        e.preventDefault();
        sendNow();
      } else if (radio && step) {
        e.preventDefault();
        const all = [...radio.parentElement.children];
        const next = all[(all.indexOf(radio) + step + all.length) % all.length];
        pick(next.dataset.key, next.dataset.value);
      }
    });
    document.addEventListener('keydown', (e) => {
      if (e.key !== 'Escape' || !open) return;
      e.preventDefault();
      close();
    });
    // a click anywhere else closes it
    document.addEventListener('pointerdown', (e) => {
      if (open && !dialog.contains(e.target) && !$('actions').contains(e.target)) close();
    });
    root.addEventListener('resize', position);

    return {
      close,
      draw() {
        for (const b of buttons) {
          const command = DW.commands.find((c) => c.word === b.dataset.cmd);
          const why = reason(command);
          b.disabled = Boolean(why);
          const hint = command.key ? `\nKey ${command.key}${command.popup && command.quick !== false ? ' (again: send with the defaults)' : ''}` : '';
          const title = why || ((command.popup && command.quick !== false ? `${command.text}\nDouble-click: send with the defaults` : command.text || '') + hint);
          if (b.title !== title) b.title = title;
        }
        check();
      },
    };
  };
})(window);
