// Sample faults of the Flight report screen, played only with ?demo=...&faults=1. Made-up data, demo mode only.
// How to write them: see "Sample faults" in js/demo.js.
//
// ?demo=report&faults=1 replays three rounds, each with one problem of the recorded log:
//   round 1  the log ends early: nothing of the drones arrives after 46 s (the landing is still reported)
//   round 2  set-point gap: no tracking message of the controller from 20 to 24 s
//   round 3  camera against estimate: the raw camera pose of drone 3 jumps away from the estimate around 38 s
// Times are seconds into the made-up flight, which is the time since ARM. The other demo modes are not touched.
(function () {
  const LOG_ENDS = 46;
  const NO_SET = [20, 24];
  const MISMATCH = { at: 38, half: 1.2, x: 0.22, y: -0.1 }; // the largest offset of the raw camera pose, m

  window.DW.demoFaults.add('report', (ctx) => {
    if (ctx.mode !== 'report') return {};
    ctx.demo.reportRounds = 3;
    return {
      filter(kind, id, msg, ctx) {
        const t = ctx.t;
        if (t === null) return msg;
        if (ctx.round === 0 && t > LOG_ENDS && (kind === 'odom' || kind === 'raw' || kind === 'track')) return null;
        if (ctx.round === 1 && kind === 'track' && t > NO_SET[0] && t < NO_SET[1]) return null;
        if (ctx.round === 2 && kind === 'raw' && id === (ctx.ids[2] || ctx.ids[0])) {
          const off = (t - MISMATCH.at) / MISMATCH.half;
          if (Math.abs(off) > 2.5) return msg;
          const g = Math.exp(-off * off);
          const p = msg.pose.pose.position;
          return { pose: { pose: { position: { x: p.x + MISMATCH.x * g, y: p.y + MISMATCH.y * g, z: p.z } } } };
        }
        return msg;
      },
    };
  });
})();
