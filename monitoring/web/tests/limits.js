// The limits the tests work with: a geofence and a geofence pyramid that are on. (web/js/limits.js is written by
// ./run.sh from whatever the drone repository has at that moment.)
(function (root) {
  const DW = (root.DW = root.DW || {});
  DW.limits = {
    room: { half: 1.5, height: 3 },
    arena: { min: [-1.3, -1.3, 0.3], max: [1.3, 1.3, 2.5], enabled: true },
    pyramid: { enabled: true, vertex: [0, 0, 3], baseCornerA: [-4, -4, 0], baseCornerB: [4, 4, 0], stopMargin: 0.15 },
    odomTimeoutS: 0.3, linkTimeoutS: 1, tooClose: { dStop: 0.28, dzLayer: 0.3 }, proximityLand: { enabled: true, distance: 0.3 },
    droneCount: 4, trackingPublished: true,
  };
})(globalThis);
