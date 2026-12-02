// Settings of the web console. Controller limits are NOT here: they are in limits.js,
// which `./run.sh` regenerates from the controller's own YAML files.
(function (root) {
  const DW = (root.DW = root.DW || {});

  // The use case and its drones come from setup.js (written by ./run.sh). Demo mode and the tests use this one.
  const DEMO_SETUP = {
    useCase: 'gazebo-camera', kind: 'flight', simulated: true, position: 'camera', drones: [1, 2, 3, 4], domain: 21,
    camera: { image: '/web/camera/compressed', markers: '/gazebo/camera/markers', info: '/gazebo/camera/camera_info', name: 'SIM CAM' },
    rawOdom: '/raw_aruco_detection/drone{k}/odom',
  };
  const demo = Boolean(root.location) && new URLSearchParams(root.location.search).has('demo');
  const setup = (!demo && DW.setup) || DEMO_SETUP;
  const mocap = setup.mocap; // the accuracy test only
  // before a swarm runs, the page shows the drones chosen on the start screen (js/launch.js keeps them for this tab)
  function chosenDrones() {
    try {
      const ids = JSON.parse(root.sessionStorage.getItem('drona-drones'));
      return Array.isArray(ids) && ids.length && ids.every((k) => Number.isInteger(k) && k >= 1 && k <= 4) ? ids : null;
    } catch (e) {
      return null; // storage blocked, or not a browser
    }
  }
  const drones = (!demo && root.location && chosenDrones()) || setup.drones;
  const topic = (pattern) => (k) => pattern.replace('{k}', k);

  DW.config = {
    // null = ws://<host the page was loaded from>:9090. Can also be set with ?ros=ws://192.168.1.17:9090
    rosbridgeUrl: null,
    rosbridgePort: 9090,

    useCase: setup.useCase,
    kind: setup.kind, // 'flight' | 'vision' (accuracy test: no controller, the camera is compared with the mocap)
    simulated: setup.simulated,
    position: setup.position, // what makes /droneK/odom: 'camera' | 'mocap'
    domain: setup.domain,
    drones,
    bodyOffset: mocap ? mocap.offset : [0, 0, 0], // accuracy test: base_link in the axes of the drone's mocap body, m
    // the two paths of the perspective view and the graphs
    names: setup.kind === 'vision' ? { desired: 'Mocap', actual: 'Camera' } : { desired: 'Desired', actual: 'Actual' },

    operator: 'GCS-01', // shown in the flight report

    controllerNode: 'swarm_control_node',
    topics: {
      command: '/swarm/command',
      rosout: '/rosout',
      odom: mocap ? topic(mocap.estimate) : (k) => `/drone${k}/odom`,
      tracking: (k) => `/drone${k}/controller/tracking`,
      fcu: (k) => `/drone${k}/magisros/state`,
      battery: (k) => `/drone${k}/magisros/battery`,
      disarmService: (k) => `/drone${k}/arm`,
      // the single-frame camera pose without the filter, for the report; null where there is no camera filter
      rawOdom: setup.rawOdom && setup.position === 'camera' && !mocap ? topic(setup.rawOdom) : null,
      // vision accuracy test: the drone's own mocap body, and the time-aligned error while `make eval` runs
      mocapPose: mocap && topic(mocap.pose),
      mocapVelocity: mocap && topic(mocap.velocity),
      evalError: mocap && topic(mocap.error),
    },
    // 10 Hz of position and path data, drawn 5 times a second: a page open on the laptop that runs the swarm
    // takes processor time from it (above all from the Gazebo simulation).
    odomThrottleMs: 100,
    redrawMs: 200,

    // null: the use case has no camera (real-mocap). Else image (sensor_msgs/CompressedImage), markers
    // (aruco_detection_msgs/MarkerDetections, marker id k = drone k), info (camera_info) and the name on the picture.
    // One frame every 200 ms = 5 fps. Video shares the Wi-Fi with the drone links: raise with care.
    camera: setup.camera ? { ...setup.camera, throttleMs: 200 } : null,

    // Display-only warnings (amber). Faults (red) are always the controller's own decisions.
    caution: { offPathCm: 5, dataAgeS: 0.2, tiltDeg: 10, yawDeg: 20 },
    noDataS: 1.0, // odometry older than this in the browser is shown as "No data"

    // pre-flight checklist: a drone has a position lock when its position moves less than this
    checklist: { jitterCm: 1.0, jitterWindowS: 3, headingDeg: 20 }, // headingDeg: the nose must point along +x, within this

    // pass / fail limits of the flight report (the separation limit is the controller's own, from limits.js)
    report: {
      rmsCm: 3, // average RMS error: fail if a drone's rms distance from its set point is above this
      formationPeakCm: 5, // peak limit of the error graphs (a drone further away than this is shown as off)
      waveLagMs: 150, // wave sync: fail if a drone ever lags its set height by more than this
      keepRounds: 8, // rounds stored in this browser
    },

    windowS: 10, // time span of the live graphs and trails
  };

  if (typeof module !== 'undefined') module.exports = DW;
})(typeof window !== 'undefined' ? window : globalThis);
