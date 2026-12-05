// The boundaries the swarm really flies inside. They are not read from the YAML files when the page was built: the page
// asks the RUNNING controller for its parameters (service /swarm_control_node/get_parameters) and works out where the
// camera view lies at the height the drones fly at. limits.js (from the YAML files) is only what is shown until the
// controller has answered. No DOM here (tested with node).
//
//   arena         arms only (no fault) in the controller of today: the drones must stand inside it to arm
//   camera view   the picture of the roof camera shrunk by margin_px, seen from the camera: a pyramid. The controller holds
//                 the drones inside it, but ONLY if it loaded the camera pose (pose_loaded) at its start
//   geofence, pyramid   older controllers
(function (root) {
  const DW = (root.DW = root.DW || {});

  const NAMES = [
    'swarm.arena_min', 'swarm.arena_max', 'mission.takeoff_height',
    'safety.geofence.enabled', 'safety.geofence_pyramid.enabled', 'safety.geofence_pyramid.vertex',
    'safety.geofence_pyramid.base_corner_a', 'safety.geofence_pyramid.base_corner_b', 'safety.geofence_pyramid.stop_margin',
    'safety.camera_view.enabled', 'safety.camera_view.pose_loaded', 'safety.camera_view.position', 'safety.camera_view.R_wc',
    'safety.camera_view.fx', 'safety.camera_view.fy', 'safety.camera_view.cx', 'safety.camera_view.cy',
    'safety.camera_view.width', 'safety.camera_view.height', 'safety.camera_view.margin_px', 'safety.camera_view.stop_margin',
    'safety.camera_view.field_width',
    'safety.proximity_land.enabled', 'safety.proximity_land.distance', 'safety.freeze.too_close.d_stop',
    'safety.odometry_lost.timeout', 'safety.link_lost.timeout',
  ];

  // rcl_interfaces/msg/ParameterValue -> a JavaScript value, undefined when the controller has no such parameter
  function decode(v) {
    if (!v) return undefined;
    switch (v.type) {
      case 1: return Boolean(v.bool_value);
      case 2: return Number(v.integer_value);
      case 3: return Number(v.double_value);
      case 4: return v.string_value;
      case 6: return [...v.bool_array_value];
      case 7: return [...v.integer_array_value].map(Number);
      case 8: return [...v.double_array_value].map(Number);
      default: return undefined; // 0 = not set: the controller has no such parameter
    }
  }

  // the answer of get_parameters (values, in the order of `names`) -> { name: value }
  function parameters(values, names = NAMES) {
    const out = {};
    names.forEach((n, i) => {
      const v = decode((values || [])[i]);
      if (v !== undefined) out[n] = v;
    });
    return out;
  }

  // a change of the page's limits (see limits.js) from the controller's parameters
  function patch(p) {
    const out = { live: true };
    if (p['swarm.arena_min'] && p['swarm.arena_max']) out.arena = { min: p['swarm.arena_min'], max: p['swarm.arena_max'] };
    // controllers that have the geofence fault: the arena is a fence. The controller of today has none: only arming.
    out.arena = { ...(out.arena || {}), enabled: Boolean(p['safety.geofence.enabled']) };
    if ('safety.geofence_pyramid.enabled' in p) {
      out.pyramid = p['safety.geofence_pyramid.enabled']
        ? { enabled: true, vertex: p['safety.geofence_pyramid.vertex'], baseCornerA: p['safety.geofence_pyramid.base_corner_a'],
          baseCornerB: p['safety.geofence_pyramid.base_corner_b'], stopMargin: p['safety.geofence_pyramid.stop_margin'] }
        : { enabled: false };
    } else out.pyramid = { enabled: false };
    if ('safety.camera_view.enabled' in p) {
      out.cameraView = {
        known: true, enabled: Boolean(p['safety.camera_view.enabled']), poseLoaded: Boolean(p['safety.camera_view.pose_loaded']),
        position: p['safety.camera_view.position'], R: p['safety.camera_view.R_wc'], fx: p['safety.camera_view.fx'],
        fy: p['safety.camera_view.fy'], cx: p['safety.camera_view.cx'], cy: p['safety.camera_view.cy'],
        width: p['safety.camera_view.width'], height: p['safety.camera_view.height'], marginPx: p['safety.camera_view.margin_px'],
        stopMargin: p['safety.camera_view.stop_margin'], fieldWidth: p['safety.camera_view.field_width'],
      };
    }
    if ('mission.takeoff_height' in p) out.takeoffHeight = p['mission.takeoff_height'];
    if ('safety.proximity_land.enabled' in p) {
      out.proximityLand = { enabled: Boolean(p['safety.proximity_land.enabled']), distance: p['safety.proximity_land.distance'] };
    }
    if ('safety.freeze.too_close.d_stop' in p) out.tooClose = { dStop: p['safety.freeze.too_close.d_stop'] };
    if ('safety.odometry_lost.timeout' in p) out.odomTimeoutS = p['safety.odometry_lost.timeout'];
    if ('safety.link_lost.timeout' in p) out.linkTimeoutS = p['safety.link_lost.timeout'];
    return out;
  }

  // changes `limits` in place: every screen holds the same object
  function apply(limits, change) {
    for (const [key, value] of Object.entries(change)) {
      const now = limits[key];
      if (value && typeof value === 'object' && !Array.isArray(value) && now && typeof now === 'object' && !Array.isArray(now)) {
        limits[key] = { ...now, ...value };
      } else limits[key] = value;
    }
    return limits;
  }

  // The four corners [x, y] of the usable camera picture on the plane at height z, the way the controller makes them
  // (camera_view.cpp): rays through the picture shrunk by margin_px, from the camera centre. null: no valid pose.
  function viewCorners(cv, z) {
    if (!cv || !cv.known || !cv.enabled || !cv.poseLoaded || !cv.R || cv.R.length !== 9 || !(cv.fx > 0) || !(cv.fy > 0) || !cv.position) return null;
    const m = Math.max(0, cv.marginPx || 0);
    const [u0, u1, v0, v1] = [m, cv.width - m, m, cv.height - m];
    if (u1 <= u0 || v1 <= v0) return null;
    const R = cv.R;
    const ray = (u, v) => {
      const a = [(u - cv.cx) / cv.fx, (v - cv.cy) / cv.fy, 1];
      const w = [0, 1, 2].map((r) => R[3 * r] * a[0] + R[3 * r + 1] * a[1] + R[3 * r + 2] * a[2]);
      const n = Math.hypot(...w);
      return w.map((x) => x / n);
    };
    const out = [];
    for (const [u, v] of [[u0, v0], [u1, v0], [u1, v1], [u0, v1]]) {
      const r = ray(u, v);
      if (r[2] >= -1e-9) return null; // the camera does not look down
      const k = (z - cv.position[2]) / r[2];
      out.push([cv.position[0] + r[0] * k, cv.position[1] + r[1] * k]);
    }
    return out;
  }

  const range = (corners, i) => [Math.min(...corners.map((c) => c[i])), Math.max(...corners.map((c) => c[i]))];

  // the height the swarm is at now: the mean height of the drones that fly, else of every drone with a position (also
  // disarmed on the floor), else the take-off height
  function altitude(model) {
    const up = [...model.drones.values()].filter((d) => d.odom && d.flight && !['READY_DISARMED', 'READY_ARMED', 'NOT_READY', 'LANDED', 'DISCONNECTED'].includes(d.flight));
    if (up.length) return up.reduce((a, d) => a + d.odom.z, 0) / up.length;
    const placed = [...model.drones.values()].filter((d) => d.odom);
    if (placed.length) return placed.reduce((a, d) => a + d.odom.z, 0) / placed.length;
    return model.limits.takeoffHeight || 1.0;
  }

  const m1 = (v) => (Math.round(v * 10) / 10).toString();
  const m2 = (v) => (Math.round(v * 100) / 100).toString();

  // What the controller holds the drones inside, in words and numbers, at height z.
  // { rows: [{ id, name, held, text }], held: [ids], headline, value, unit, warn, source }
  function describe(L, z) {
    const rows = [];
    const cv = L.cameraView || {};
    const live = Boolean(L.live);
    if (!live) { // the controller has not answered yet (or is not running): nothing is claimed
      return { rows, held: [], warn: false, source: 'the files of the drone repository', headline: 'Asking the controller', value: '—', unit: '' };
    }
    const corners = viewCorners(cv, z);
    if (cv.known) {
      if (corners) {
        const [x, y] = [range(corners, 0), range(corners, 1)];
        rows.push({
          id: 'view', name: 'Camera view', held: true, size: [x[1] - x[0], y[1] - y[0]],
          text: `x ${m2(x[0])} … ${m2(x[1])} · y ${m2(y[0])} … ${m2(y[1])} m at ${m1(z)} m, drones held ${m2(cv.stopMargin || 0)} m inside`,
        });
      } else if (cv.enabled) {
        rows.push({ id: 'view', name: 'Camera view', held: false, warn: true,
          text: 'NOT held: the controller has no camera pose, so nothing keeps the drones inside the picture' });
      } else rows.push({ id: 'view', name: 'Camera view', held: false, text: 'switched off in the controller' });
    } else if (cv.enabled) {
      rows.push({ id: 'view', name: 'Camera view', held: false, text: 'on in the files; the controller has not been asked yet' });
    }
    const a = L.arena;
    if (a && a.enabled) {
      rows.push({ id: 'fence', name: 'Arena geofence', held: true, size: [a.max[0] - a.min[0], a.max[1] - a.min[1]],
        text: `x ${m1(a.min[0])} … ${m1(a.max[0])} · y ${m1(a.min[1])} … ${m1(a.max[1])} m, z up to ${m1(a.max[2])} m` });
    }
    if (L.pyramid && L.pyramid.enabled) rows.push({ id: 'pyramid', name: 'Geofence pyramid', held: true, text: 'on' });
    if (a && a.min) {
      rows.push({ id: 'arm', name: 'Arming area', held: false, info: true,
        text: `the drones must stand inside x ${m1(a.min[0])} … ${m1(a.max[0])} · y ${m1(a.min[1])} … ${m1(a.max[1])} m to arm (no fence in flight)` });
    }
    const held = rows.filter((r) => r.held);
    const first = held[0];
    const warn = held.length === 0;
    return {
      rows, held: held.map((r) => r.id), warn, source: live ? 'the running controller' : 'the files of the drone repository',
      headline: warn ? 'No boundary is held in flight' : held.map((r) => r.name).join(' + '),
      value: first && first.size ? `${m1(first.size[0])}×${m1(first.size[1])}` : warn ? 'none' : 'on',
      unit: first && first.id === 'view' ? `m at ${m1(z)} m` : first && first.size ? 'm' : '',
    };
  }

  DW.boundaries = { NAMES, decode, parameters, patch, apply, viewCorners, altitude, describe };
  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
