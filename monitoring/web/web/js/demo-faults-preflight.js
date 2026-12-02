// Sample faults of the Pre-flight screen, played only with ?demo=1&faults=1. Made-up data, demo mode only.
// Each pre-flight attempt has its own faults. A fault clears a moment after the operator runs the failed step again
// (Reconnect, Retry pairing, Retry camera, Relink, Rerun step).
//   attempt 1: no answer from the swarm controller (step 03), D3 does not pair (04), the camera does not respond (06)
//   attempt 2: D4 reports a low battery (05), D2's position is not steady (07), D1 loses its link when the list
//              reaches the fail safe test (08; the page shows it at 04, the first step it makes fail)
//   attempt 3 and later: no faults
// Start swarm after a full checklist moves on to the next attempt, which begins with Reset. Reset alone replays one.
// How to write sample faults: see "Sample faults" in js/demo.js.
(function () {
  const RECOVERY_S = 0.9;

  window.DW.demoFaults.add('preflight', (first) => {
    if (first.mode !== '1') return {};
    const drone = (i) => first.ids[Math.min(i, first.ids.length - 1)];
    // step: the checklist step whose rerun clears the fault; from: it starts when the list reaches this step
    const ATTEMPTS = [
      [{ kind: 'controller', step: 'controller' }, { kind: 'pair', step: 'drones', id: drone(2) }, { kind: 'camera', step: 'camera' }],
      [{ kind: 'battery', step: 'battery', id: drone(3) }, { kind: 'lost', step: 'drones', id: drone(0), from: 'failsafe' },
        { kind: 'lock', step: 'lock', id: drone(1) }],
    ];
    let attempt = 0;
    let following = 0; // the attempt the next Reset starts
    let resets = 0;
    let faults = [];
    const plant = () => {
      faults = (ATTEMPTS[attempt] || []).map((f) => ({ ...f, on: !f.from, over: false, tries: 0, clearAt: null }));
    };
    plant();

    // the fault of this kind (and drone) that acts now, on the pre-flight screen before the made-up flight
    const active = (ctx, kind, id) => (!ctx.screen || ctx.screen === 'preflight') && ctx.t === null &&
      faults.find((f) => f.kind === kind && f.on && !f.over && (id === undefined || f.id === id));

    return {
      step(ctx) {
        const app = ctx.app;
        if (!app) return;
        const list = app.checklist;
        if (list.resets !== resets) {
          resets = list.resets;
          attempt = following;
          plant();
        }
        if (ctx.screen === 'flight' && list.complete) following = attempt + 1;
        const at = list.next ? list.steps[list.next - 1].id : null;
        for (const f of faults) {
          const tries = list.tries[f.step] || 0;
          if (!f.on && !f.over && list.running && at === f.from) {
            f.on = true;
            f.tries = tries;
          }
          if (f.on && !f.over && f.clearAt === null && tries > f.tries) f.clearAt = ctx.now + RECOVERY_S;
          if (f.clearAt !== null && ctx.now >= f.clearAt) f.over = true;
        }
      },

      filter(kind, id, msg, ctx) {
        if (kind === 'nodes' && active(ctx, 'controller')) {
          return msg.filter((n) => n !== `/${ctx.model.config.controllerNode}`);
        }
        if (kind === 'camera' && active(ctx, 'camera')) return null;
        if (kind === 'fcu') {
          if (active(ctx, 'pair', id) || active(ctx, 'lost', id)) return { ...msg, connected: false };
          if (active(ctx, 'battery', id)) return { ...msg, low_battery: true };
        }
        if (kind === 'odom') {
          // a drone that is not paired sends no IMU data, so there is no position of it
          if (active(ctx, 'pair', id)) return null;
          if (active(ctx, 'lock', id)) { // about 2.4 cm of movement
            const p = msg.pose.pose.position;
            const position = { ...p, x: p.x + 0.034 * Math.sin(ctx.now * 17) };
            return { ...msg, pose: { ...msg.pose, pose: { ...msg.pose.pose, position } } };
          }
        }
        return msg;
      },
    };
  });
})();
