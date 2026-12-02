// Keyboard shortcuts of the controller page. A letter does what a click on its button does; the same letter again does
// what a double click does (sends with the values the popup shows):
//   flight screen:  A Arm  T Takeoff  C Formation circle  N Formation line  W Wave  G Go to  S Stop  L Land  I Status
//   every screen:   K Abort (asks; K again confirms)   1-4 Abort only that drone   0 Abort all drones again
//   Escape closes the popup or the question (commandbar.js, app.js). Keys are ignored while a field has the focus,
//   with Ctrl / Alt / Meta held, and while a key is held down (no auto-repeat), so a held key can never send.
(function (root) {
  const DW = (root.DW = root.DW || {});

  // what a key means: { cmd: word } | { abort: true } | { target: 'all' | n } | null
  function resolve(key, commands, screen, drones) {
    const k = String(key).length === 1 ? String(key).toUpperCase() : '';
    if (!k) return null;
    if (k === 'K') return { abort: true };
    if (k === '0') return { target: 'all' };
    if (/^[1-9]$/.test(k) && (drones || []).includes(Number(k))) return { target: Number(k) };
    if (screen === 'flight') {
      const c = commands.find((x) => x.key === k || (x.keyShapes && x.keyShapes[k]));
      if (c) return c.keyShapes && c.keyShapes[k] ? { cmd: c.word, shape: c.keyShapes[k] } : { cmd: c.word };
    }
    return null;
  }

  const typing = (el) => Boolean(el) && (el.isContentEditable || /^(INPUT|TEXTAREA|SELECT)$/.test(el.tagName));

  function install(doc, commands, getDrones) {
    doc.addEventListener('keydown', (e) => {
      if (e.ctrlKey || e.altKey || e.metaKey || e.isComposing || e.repeat || typing(e.target)) return;
      const screen = doc.documentElement.getAttribute('data-screen');
      const what = resolve(e.key, commands, screen, getDrones());
      if (!what) return;
      const click = (el, detail) => el.dispatchEvent(new MouseEvent('click', { bubbles: true, cancelable: true, detail }));
      if (what.cmd) {
        const b = doc.querySelector(`#actions [data-cmd="${what.cmd}"]`);
        if (!b || b.disabled) return;
        e.preventDefault();
        // a click opens the popup; the second press is the second click of a double click
        const asking = b.classList.contains('asking');
        if (what.shape) {
          // C = circle, N = line: open the popup on that shape; the same key again sends, the other key switches the shape
          const seg = () => doc.querySelector(`#cmdDialog [data-key="shape"][data-value="${what.shape}"]`);
          if (asking && seg() && seg().getAttribute('aria-checked') === 'true') click(b, 2);
          else {
            if (!asking) click(b, 1);
            if (seg()) seg().click();
          }
        } else click(b, asking ? 2 : 1);
      } else if (what.abort) {
        e.preventDefault();
        const ask = doc.getElementById('dialog');
        if (ask && ask.open && /^Abort/.test(doc.getElementById('dialogOk').textContent)) {
          doc.getElementById('dialogOk').click(); // K again = yes
          return;
        }
        const b = [...doc.querySelectorAll('.js-abort')].find((x) => x.getClientRects().length);
        if (b) click(b, 1);
      } else if (what.target !== undefined) {
        const group = [...doc.querySelectorAll('.js-targets')].find((g) => g.getClientRects().length);
        const b = group && group.querySelector(`[data-id="${what.target}"]`);
        if (b) {
          e.preventDefault();
          b.click();
        }
      }
    });
  }

  DW.keys = { resolve, install };
  if (typeof module !== 'undefined') module.exports = DW.keys;
  // the drones are the ones the visible Abort control offers
  const offered = (doc) => {
    const group = [...doc.querySelectorAll('.js-targets')].find((g) => g.getClientRects().length);
    return group ? [...group.querySelectorAll('[data-id]')].map((b) => Number(b.dataset.id)).filter(Number.isInteger) : [];
  };
  if (root.document) install(root.document, DW.commands, () => offered(root.document));
})(typeof window !== 'undefined' ? window : globalThis);
