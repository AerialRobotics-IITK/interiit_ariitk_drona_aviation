// Shared data structures of magis_swarm_control (no ROS) and all parameter structs.
// Parameter structs deliberately have NO default values: every tunable value lives in config/*.yaml
// and is filled by ros/params.
#pragma once

#include <Eigen/Dense>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace magis_swarm_control {

// ---------------------------------------------------------------- core types

using Vec3 = Eigen::Vector3d;   // m, world ENU frame unless named *_body
using DroneId = int;            // 0 .. num_drones-1, index into every vector
using Path = std::vector<Vec3>; // polyline of straight segments, world frame

struct ArenaBounds {  // mission.yaml: the flight arena box
  Vec3 min;           // m
  Vec3 max;           // m
  bool enabled = true;   // swarm.arena_enabled: false = the box is not used (params.cpp opens it to +-1e6 m)
};

struct FcuStatus {  // copy of magisros_msgs/State
  bool connected = false;  // false -> LINK_LOST (F1)
  bool armed = false;
  bool ok_to_arm = false;
  bool calibrating = false;
  bool mag_calibration_required = false;
  bool low_battery = false;
  bool crash = false;
  bool signal_loss = false;
  std::string mode;                      // "ALTHOLD"|"ANGLE"|"ACRO" (+"+DEV"), "UNKNOWN"
  std::vector<std::string> active_boxes; // firmware boxes: ARM, ANGLE, BARO, ...
  double stamp = -1.0;                   // s, -1 = never received
};

struct DroneState {  // measured state of ONE drone
  DroneId id = 0;
  std::string name;                       // "drone1" (from params)
  double stamp = -1.0;                    // s, odom time
  Vec3 position = Vec3::Zero();           // m
  Vec3 velocity = Vec3::Zero();           // m/s, world frame
  double roll = 0.0, pitch = 0.0, yaw = 0.0;  // rad
  FcuStatus fcu;
  bool odom_fresh = false;       // now - stamp <= SafetyParams::t_lost
  bool takeoff_handoff = false;  // magisros sent its lift-off cmd_pos (event)
};

struct SwarmSnapshot {  // one consistent copy of every drone per tick
  double now = 0.0;                // s, node clock (sim time in Gazebo)
  std::vector<DroneState> drones;  // size num_drones, index = DroneId
};

struct ReferencePoint {  // where a drone should be at time t
  Vec3 position = Vec3::Zero();      // m
  Vec3 velocity = Vec3::Zero();      // m/s, feed-forward
  Vec3 acceleration = Vec3::Zero();  // m/s^2, feed-forward (GOTO and the circle waves)
  double yaw = 0.0;                  // rad
  double yaw_rate = 0.0;             // rad/s (project sends 0)
  double max_vel_xy = 0.0;           // m/s, extra horizontal speed cap while this reference is flown (0 = only low_level.max_vel_xy)
  double max_vel_z = 0.0;            // m/s, extra vertical speed cap (0 = only low_level.max_vel_z); set by the take-off climb
  double max_tilt_deg = 0.0;         // deg, extra tilt limit (0 = only low_level.max_tilt_deg); the gentle return after a fault
};

enum class ZModeSetting { ALTHOLD, DIRECT };  // low_level_controller.yaml z_mode

enum class FaultCode {  // WHAT was detected (the response is FaultState)
  NONE,
  ODOM_LOST,                           // -> F1 FALLBACK
  LOW_BATTERY, CRASH, SIGNAL_LOSS,    // -> F1 FALLBACK
  FCU_DISARMED,                       // -> F1 FALLBACK (disarmed in the air)
  KILL_SWITCH,                        // -> F2 EMERGENCY_STOP
  LINK_LOST,                          // -> F1 (connected false / status too old)
  ABOVE_CEILING,                      // -> F1, controlled landing at once (above the camera view's ceiling, still tracked)
  OUT_OF_VIEW,                         // -> controlled landing at once; F2 (kill) when no controlled landing is possible
  TOO_CLOSE, OFF_PATH, LAGGING        // freeze reasons only, never a fault state
};

struct DesiredState {  // high level -> low level, one per drone
  ReferencePoint ref;      // position + velocity + acceleration feed-forward, yaw
  double stamp = 0.0;      // s
  bool valid = false;      // false -> low level holds (setpoint lost)
  bool on_floor = false;   // take-off, drone not off the floor yet: the low level replaces its x/y loops by the exponential pull back to the start point
  bool yaw_hold = false;   // take-off, drone less than low_level.yaw_lock_start_height above its start: no yaw control yet (stick centred)
};

struct AttitudeThrustCommand {  // low level -> /droneK/rpty
  int roll_us = 1500;      // stick, microseconds
  int pitch_us = 1500;
  int throttle_us = 1500;
  int yaw_us = 1500;
  bool release = false;    // true -> all 0 once, magisros takes the sticks
};

// what the low level held at its maximum this tick (bits of ControllerDebug::limits)
enum LimitBit : unsigned {
  LIMIT_VEL_XY = 1u << 0,    // horizontal speed at max_vel_xy
  LIMIT_VEL_Z = 1u << 1,     // climb speed at max_vel_z
  LIMIT_ACCEL = 1u << 2,     // horizontal acceleration at max_accel_xy / the tilt it needs
  LIMIT_JERK = 1u << 3,      // acceleration change cut by max_accel_slew
  LIMIT_TILT = 1u << 4,      // roll or pitch at max_tilt_deg
  LIMIT_YAW_RATE = 1u << 5,  // turn rate at max_yaw_rate
  LIMIT_THROTTLE = 1u << 6   // throttle stick at its end
};

struct ControllerDebug {  // per drone per tick, for the publisher only
  unsigned limits = 0;           // LimitBit flags
  Vec3 vel_sp = Vec3::Zero();    // m/s
  Vec3 accel_sp = Vec3::Zero();  // m/s^2
  double roll_deg = 0.0, pitch_deg = 0.0, tilt_deg = 0.0;
  double yaw_deg = 0.0;          // desired yaw the cascade steers to
  double yaw_rate_deg_s = 0.0;   // commanded turn rate
  double view_depth = std::numeric_limits<double>::quiet_NaN();   // m inside the usable camera view (NaN: no camera view), for the monitor
};

// ---------------------------------------------------------------- parameters

struct SwarmParams {  // mission.yaml
  int num_drones;
  std::vector<int> swarm_ids;  // hardware ids
  int id_offset;               // name id = swarm_id + id_offset
  std::string namespace_format;
  ArenaBounds arena;
};

// mission.yaml land_mode: who flies the LAND descent
//   CONTROLLED: this controller holds x/y where LAND started and descends at land_speed, disarms at land_disarm_height
//   FIRMWARE  : the old way: the firmware LAND command (throttle only, no x/y hold: it drifts)
enum class LandMode { CONTROLLED, FIRMWARE };

struct MissionParams {  // mission.yaml
  double control_rate;      // Hz
  double takeoff_height;    // m, h
  double takeoff_min_height;   // m, TAKEOFF below it is always refused
  bool takeoff_together;
  double takeoff_timeout;   // s
  int takeoff_retry_max = 3;          // a take_off refused only for a stale odometry is asked again this often
  double takeoff_retry_period = 0.5;  // s, ... this long after the refusal
  double arm_timeout;       // s, ARM error -> logged -> back to PREFLIGHT
  double initial_settle_pos_tol;     // m, take-off: |z - h|
  double initial_settle_drift_tol;   // m, take-off: xy drift from the start point
  double hover_hold_time;            // s, a take-off or a move group counts as settled after this long in tolerance
  double settle_tol;        // m, formation in tolerance
  double settle_peak_tol;   // m, SETTLE / HOLD: no drone farther than this from its target during the hold window
  double settle_timeout;    // s, SETTLE of one move group: not settled by then -> the formation ends with an issue, drones hold where they are
  double takeoff_max_view_pull;   // m, TAKEOFF refused when a drone's hold point would be pulled into the clear camera view by more
  double command_hold;      // s, hold after a command, then HOVER
  int max_replans;          // more -> plan rejected -> HOVER
  double precheck_retry;    // s
  double land_timeout;      // s, per landing phase: controlled descent -> firmware LAND fallback; firmware LAND -> treated as LANDED
  LandMode land_mode;       // controlled | firmware
  double land_speed;        // m/s, controlled descent rate (velocity feed-forward and the slope of the z reference)
  double land_disarm_height;  // m above the take-off floor z (start_position.z): at or below it the drone is disarmed
  double land_max_lead;     // m, the z reference is never further than this below the measured z (no wind-up when it stalls)
  // controlled landing, the drone stands on something above the disarm height (floor reading differs from spot to spot)
  double land_stall_time = 1.5;     // s, no further descent for this long -> DISARM; 0 = off
  double land_stall_drop = 0.03;    // m, "further" = this much below the lowest z so far
  double land_stall_height = 0.25;  // m above the take-off floor z, only at or below this
  bool script_enabled;                // run `script` after start
  double script_arm_wait;             // s, a scripted ARM is not sent before this long after the node started (drones need time to become ready)
  std::vector<std::string> script;    // "<seconds> <COMMAND...>", e.g. "40 FORMATION 4 circle"
};

struct FormationParams {  // high_level_controller.yaml
  std::string shape;  // circle | line
  std::string line_axis;   // x_axis | y_axis: the direction a line formation is made along (before theta); not plain x/y, see yaml note
  Vec3 centre;        // m, z = formation height
  double theta;       // rad, rotation about z
  double spacing;     // m, neighbour distance
  double yaw;         // rad, every drone's yaw
};

struct PlannerParams {  // high_level_controller.yaml
  double drone_diameter, min_gap;          // m
  double e_z;                              // m
  double dz_safe;                          // m
  double z_min, z_max;                     // m, layer limits
  int K_max;                               // Murty candidates
  double alpha;                            // allowed extra assignment cost
  int W_max;                               // max movers per move group (also the most that fly at the same time)
  bool overlap_enabled;                    // a move group may start while the one before it is still flying, once it has passed the collision points
  double release_margin;                   // m, beyond the planner clearance the passing drone must be clear of the later group's paths
  double ds;                               // m, clearance sampling
  std::vector<double> park_spots;          // x0, y0, x1, y1, ...: the assigned parking spots (xy, m)
  double park_layer_dz;                    // m, parking layer height relative to the formation height (negative = below)
  // start spread (stage SPREAD before PLANNING): drones hovering too close for the planner are pushed apart first
  bool spread_enabled;
  double spread_slack;                     // m, beyond d_safe + ds: the push target (half of it is the acceptance)
  double spread_max_move;                // m, a longer horizontal push uses the vertical fallback instead
  double spread_settle_time;             // s, the starts must stay clear this long before planning
  double spread_timeout;                   // s, then plan anyway (the planner refuses if still too close)
};

struct TransitionParams {  // high_level_controller.yaml
  double speed;        // m/s peak
  double accel;        // m/s^2 peak
  double freeze_ramp;  // s
};

struct GoToParams {    // high_level_controller.yaml: go_to (the GOTO command flies a minimum-jerk move)
  double speed;        // m/s peak
  double accel;        // m/s^2 peak
};

struct TakeoffParams {  // high_level_controller.yaml: takeoff (the climb the controller flies after magisros' hand-off)
  double speed_z;      // m/s, peak and cap of the climb speed
  double speed_xy;     // m/s, cap of the horizontal speed during the climb (the drone holds x/y)
  double accel_z;      // m/s^2, peak vertical acceleration of the minimum-jerk climb
  double accel_xy;     // m/s^2, peak horizontal acceleration (pull back to the start point)
  double floor_height; // m, the drone counts as off the floor when z is this far above where it started; until then x/y is held at the start point
};

struct HighLevelParams {  // high_level_controller.yaml
  FormationParams formation;
  PlannerParams planner;
  TransitionParams transition;
  GoToParams go_to;
  TakeoffParams takeoff;
};

// Not a parameter: the wave type follows the existing formation (line -> LINEAR, circle -> CIRCULAR).
enum class WaveKind { LINEAR, CIRCULAR };

// wave_parameters.yaml circle_mode: how the ring of a circular wave turns
//   ROTATE_ONCE: `laps` laps in the whole wave time, one min-jerk speed-up / slow-down (the original circular wave)
//   CONTINUOUS:  the ring trajectory equations (circular_wave.hpp): constant speed ring_omega for ring_laps laps
//                (min-jerk ramps of ramp_time), drones 2 pi / N apart, bobbing at (N/2) ring_omega, z_phase_step apart
enum class CircleMode { ROTATE_ONCE, CONTINUOUS };

struct WaveParams {  // wave_parameters.yaml
  // linear: vertical sine travelling along the line
  double amplitude;   // m, A
  double period;      // s, one up-down cycle
  double phase_step;  // rad between neighbours; <= 0 = automatic 2 pi / n (n = drones in the wave)
  int cycles;         // full cycles at full amplitude
  double ramp_time;   // s, amplitude 0 -> A and A -> 0
  double line_tol;    // m, max distance from the fitted line
  // circular: the ring turns while the drones bob (the vertical sine is the linear one; needs the xy circle)
  int laps;           // whole laps, so the drones end on their start points
  double lap_time;    // s, NOT a yaml key: = 2 ramp_time + cycles period, the duration of the whole wave; the ring turns `laps` laps in it (min-jerk)
  double circle_tol;  // m, max radius deviation
  CircleMode circle_mode;   // ROTATE_ONCE (laps, lap_time) or CONTINUOUS (ring_omega, ring_laps, z_omega_ratio)
  double ring_omega;        // rad/s, CONTINUOUS: omega, constant turning speed of the ring (pi/6 = 30 deg/s)
  int ring_laps;            // CONTINUOUS: whole laps (the drones end on their start points)
  double ring_default_k = 1.0;       // CONTINUOUS: k of a plain WAVE (no k given) on a circle formation
  double ring_default_speed = 1.0;   // CONTINUOUS: v of a WAVE on a circle formation that gives no v
  double spin_default_speed = 1.0;   // v of a WAVE spin that gives no v
  int spin_default_laps = 0;         // laps of a WAVE spin that gives none (0 = ring_laps)
  double ring_amplitude;    // m, CONTINUOUS: A, vertical amplitude (the linear wave has its own `amplitude`)
  double z_phase_step;      // rad, CONTINUOUS: phz, z phase between neighbours round the ring (pi = alternate up / down)
  double ring_max_radius;   // m, CONTINUOUS: a ring with a larger R is refused (1.5)
  double ring_max_amplitude;// m, CONTINUOUS: a larger A is refused (1.0)
  double max_speed_xy;      // m/s, CONTINUOUS: refused when R omega is above
  double max_speed_z;       // m/s, CONTINUOUS: refused when A k (N/2) omega is above
  double z_omega_k = 1.0;   // NOT a yaml key: k of the command WAVE [k], CONTINUOUS: omega_z = k (N/2) omega (default 1)
  double z_track_speed = 0.2;  // m/s, CONTINUOUS: the fastest climb the drones FOLLOW (althold: ~0.3 up / 0.22 down); the ring speed
                               // is chosen so A k (N/2) omega stays at this: omega = v min(ring_omega, z_track_speed / (A k N/2))
  double ring_speed_factor = 1.0;  // NOT a yaml key: v of the command WAVE k v (default 1); > 1 faster than the drones can follow
  // CONTINUOUS: the bobbing frequency of N drones, omega_z = k (N/2) ring_omega
  double ringOmegaZ(int n) const { return z_omega_k * 0.5 * static_cast<double>(n) * ring_omega; }
  // all waves
  double max_speed;   // m/s, refuse if the wave would exceed it
  // the phase step used for n drones: phase_step, or 2 pi / n when phase_step <= 0
  double phaseStepFor(int n) const { return phase_step > 0.0 || n < 1 ? phase_step : 6.283185307179586 / n; }
  // one drone alone (WAVE circle; WAVE bob uses amplitude, period, cycles)
  double solo_radius;      // m
  double solo_lap_time;    // s per lap at the constant speed
  int solo_laps;
  double solo_min_radius;  // m, smaller circles are refused
  double solo_min_period;  // s, shorter bob cycles / circle laps are refused
};

enum class FaultResponse { LAND_DRONE, SWARM_HOVER };  // safety.yaml: fault_response

struct CollisionFilterParams {  // safety.yaml: collision_filter (drone-to-drone brake of ONE drone per pair)
  bool enabled;          // false: the filter is not run
  double target_gap;     // m, the closing speed along the joining line is zero at the latest at this surface-to-surface gap
  double stop_margin;    // m, extra gap planned for odometry error: the stop is planned at target_gap + stop_margin (horizontal channel)
  double z_stop_margin;  // m, the same for the vertical channel (z hover error is larger)
  double z_tau;          // s, response time constant of the vertical velocity loop
  double z_t_delay;      // s, dead time of the vertical velocity loop
  double a_brake;        // m/s^2, largest braking deceleration used (the drone must reach it)
  double max_jerk;       // m/s^3, largest change of the braking acceleration (smoothness of the brake)
  double tau;            // s, velocity response time constant of the drone
  double t_delay;        // s, sensing + command latency
  double approach_fraction; // 0..1, after a stop the drone may creep on at the speed whose stop uses this part of the room left (1 = up to the planned gap, smaller = stays further away)
  double neighbour_accel;   // m/s^2, how fast the neighbour (which is not braked) may speed up toward this drone while it stops
  double stale_speed;    // m/s, a neighbour with stale odometry is assumed to fly straight at the other drone at this speed
  int passes;            // projection sweeps over the neighbour limits (3 or more drones close together)
  bool retreat_enabled;     // HOVER: a drone held by the filter for retreat_after s gets a new hold point retreat_distance from its neighbour
  double retreat_after;     // s
  double retreat_distance;  // m, centre to centre
  double block_min_change;  // m/s, a setpoint change smaller than this does not count as braking (does not freeze a move group)
  // active push: two drones at about the same height closer than push_gap (surface to surface) are BOTH pushed apart along the
  // horizontal line joining them, push_speed at contact (gap <= 0), zero at push_gap. push_gap is below every planned clearance, so
  // formations, waves and take-off never trigger it; it acts when something (a hand, a gust, a drift) brings a drone in.
  bool push_enabled;
  double push_gap;          // m, surface gap where the push starts
  double push_speed;        // m/s, push at contact
  double push_dz;           // m, only pairs whose centres are closer than this vertically (same layer) are pushed
};

struct CameraViewParams {  // safety.yaml: camera_view (the drone must stay in the field of view of the camera the EKF flies with)
  bool enabled;            // false: nothing happens
  bool pose_loaded;        // set by the launch file when it could read the camera pose below from the cameras file (false: the measure is off)
  Vec3 position;           // m, camera centre in the world (the EKF's frame)
  std::vector<double> R_wc;   // 9 numbers, row-major: optical -> world rotation of the camera
  double fx, fy, cx, cy;   // px, intrinsics
  double width, height;    // px, picture size
  double margin_px;        // px, the usable view is the picture shrunk by this on every side (the whole marker must be in it)
  double field_width;      // m, the backward force field starts this far inside an edge
  double push_speed;       // m/s, its strength at the edge (and outside)
  double stop_margin;      // m, the hard wall: the drone is stopped this far inside an edge
  double a_brake;          // m/s^2, deceleration the stop is planned with
  double lag;              // s, delay of the velocity loop before the deceleration starts
  double outside_return_after;  // s, outside the usable view this long: return to the origin
  std::vector<double> origin;   // m, x y the drone returns to (its own height is kept)
  double return_speed;     // m/s, the horizontal speed of the return
  double return_tolerance; // m, the return ends this close to the origin (and inside the force field zone)
  // the TOP of the view (the ceiling): the same force field (downward) and hard wall (upward speed cut) as the four sides
  bool ceiling_enabled = false;           // false: no ceiling (the old behaviour: height not limited by the view)
  double ceiling_z = 1.6;                 // m, world z of the ceiling ...
  double ceiling_min_below_camera = 1.0;  // m, ... but never closer than this below the camera (the view there is too small to fly in)
  // the allowed area: four vertical walls at |x| = box_half_x, |y| = box_half_y around the world origin, treated like view edges
  bool box_enabled = false;
  double box_half_x = 1.30;               // m
  double box_half_y = 1.30;               // m
  double box_taper = 0.0;                 // m of half width lost per m of height (the half widths are at z = 0)
};

// safety.yaml takeoff_stagger: drones standing closer than min_gap_xy never take off in the same wave (safety/takeoff_stagger.hpp)
struct TakeoffStaggerParams {
  bool enabled;               // false: every drone takes off together, straight up
  double min_gap_xy;          // m, XY centre distance: closer pairs never take off in the same wave; also the gap every chosen point keeps
  int exact_max_drones;       // up to this many drones the fewest-waves split is exact, above it DSATUR
  bool outer_first;           // in a close pair the drone farther from the point under the camera flies first (its shadow falls away)
  double release_height = 0.0;   // m above its own spot: the next wave lifts off once every drone of this wave is this high (it keeps
                                 // climbing to h); 0 = the next wave waits until this one is steady in hover at h
  double release_retry_period = 0.5;   // s, no path yet at release_height: tried again this often until the wave before hovers
  bool shift_early = true;          // mode shift_early (true) or shift_late (false), see safety.yaml takeoff_stagger.mode
  double release_xy_tol = 0.10;     // m, shift_early: a launched drone this close to its planned point counts as there
  double plan_time_budget = 2.0;    // s, shift_early: the search over other wave orders stops after this
  double side_height;         // m above the floor: height of the sideways move of a later-wave drone
  double side_height_min;     // m above the floor: the side height is never lower than this (ground effect)
  double vertical_clearance;  // m, the side height stays at least this below the take-off height
  double downwash_radius;     // m, XY distance the sideways move keeps from every airborne drone (never flies under one)
  double downwash_slack = 0.05;   // m, a drone that starts inside a downwash disc may come this much closer than it started
  bool occlusion_check;       // the camera must see the drone on its whole path (needs the camera pose)
  double occlusion_radius;    // m, drone radius + marker half size: what one drone covers of the camera's sight
  double occlusion_margin;    // m, extra clearance around every shadow (wobble, EKF error)
  double ray_step_deg;        // deg, angle step of the ray casting
  double search_step;         // m, step along a ray
  double search_max_radius;   // m, farthest a later-wave drone may be placed from its spot
  bool two_leg_enabled;       // a path with one bend when no straight one exists
  bool make_room_enabled;     // the hovering drones move to make room when no path exists at all
  double make_room_max_move;  // m, farthest a hovering drone is moved to make room
};

struct SafetyParams {  // safety.yaml: every measure has its own section with `enabled`
  // faults (F1): each one can be switched off on its own
  bool odom_lost_enabled;     // ODOM_LOST
  double t_lost;              // s, odom age -> ODOM_LOST
  bool link_lost_enabled;     // LINK_LOST
  double fcu_timeout;         // s, magisros status age -> LINK_LOST
  bool crash_enabled;         // CRASH
  bool fcu_disarmed_enabled;  // FCU_DISARMED (disarmed in the air)
  bool low_battery_enabled;   // LOW_BATTERY (fcu.low_battery)
  bool signal_loss_enabled;   // SIGNAL_LOSS
  bool above_ceiling_enabled = false;   // ABOVE_CEILING: above the camera view's ceiling for above_ceiling_persist s -> lands at once
  double above_ceiling_persist = 1.0;   // s
  bool out_of_view_enabled = false;     // OUT_OF_VIEW: more than out_of_view_distance past the camera view's edge for out_of_view_persist s
  double out_of_view_distance = 0.10;   // m, horizontal
  double out_of_view_persist = 0.3;     // s
  bool proximity_land_enabled;   // two airborne drones closer than proximity_land_distance both land
  double proximity_land_distance;   // m, centre to centre (3-D)
  double proximity_land_persist_time;   // s, the pair must stay closer than that this long before both land
  // close_abort: in a formation move or a wave, a participant closer than close_abort_gap (surface) to any tracked drone at about its
  // height for close_abort_persist s aborts the formation / wave; the swarm hovers, and once it is stable the same command runs again
  bool close_abort_enabled = false;
  double close_abort_gap = 0.10;           // m, surface gap
  double close_abort_dz = 0.20;            // m, only pairs closer than this in z (centre to centre)
  double close_abort_persist = 1.5;        // s, closer than gap this long in total ...
  double close_abort_window = 3.0;         // s, ... within the last window seconds (passes add up); = persist: in a row
  bool wave_off_path_enabled = false;      // a wave drone this far from its wave reference for this long aborts the wave (held, blocked)
  double wave_off_path_distance = 0.30;    // m, 3-D
  double wave_off_path_time = 1.0;         // s
  bool wave_end_reform_enabled = false;    // at the end of a formation wave a drone this far from its start point: everyone holds in
  double wave_end_reform_offset = 0.15;    // place, and once stable the formation is flown again (planner) instead of straight back, m
  bool close_abort_restart = true;         // false: abort only, the operator gives the next command
  bool close_abort_restart_after_fault = true;   // a formation move aborted by a drone's fault is flown again once stable too
  int close_abort_max_restarts = 2;        // restarts of one command before it is given up
  double close_abort_stable_time = 2.0;    // s, every flying drone slow and every pair clear this long before the restart
  double close_abort_stable_speed = 0.10;  // m/s, slow = below this (horizontal and vertical together)
  double close_abort_clear_gap = 0.12;     // m, surface gap every pair must have before the restart
  double close_abort_restart_timeout = 20.0;   // s, not stable by then: the restart is given up
  double close_abort_hold_follow = 0.25;   // m, waiting for a restart: farther than this from its hold point -> hold where it is now (0 = off)
  bool close_abort_clear_integrator = true;   // abort / hold point follows: clear the drone's horizontal velocity integrator
  // freeze of a move group
  bool too_close_enabled;     // TOO_CLOSE (live pair distance)
  double d_stop;              // m, live pair gap -> freeze
  double dz_layer;            // m
  bool off_path_enabled;      // OFF_PATH
  double tol_path;            // m, off path -> freeze
  bool lagging_enabled;       // LAGGING
  double max_lead;            // m, behind reference -> freeze
  double t_freeze_max;        // s, frozen longer -> replan
  double fault_persist_time;  // s, F1 still present -> LANDING
  double fault_return_max_xy = 0.30;  // m, F1 cleared: x/y go back to the pre-fault reference within this (z always)
  // F1 cleared: that way back is a gentle minimum-jerk move from where the drone is now, with its speed and tilt limited
  double recover_speed = 0.20;        // m/s
  double recover_accel = 0.30;        // m/s^2
  double recover_min_time = 2.0;      // s, the limits last at least this long; 0 = off (the old step to the point)
  double recover_max_vel_xy = 0.25;   // m/s, cap of the horizontal velocity set point meanwhile
  double recover_max_tilt_deg = 8.0;  // deg, tilt limit meanwhile (not while the collision filter or camera view acts)
  FaultResponse fault_response;
  CollisionFilterParams collision;
  CameraViewParams view;
  TakeoffStaggerParams stagger;
};

struct LowLevelParams {  // low_level_controller.yaml
  // position + velocity
  double pos_kp_xy, pos_kp_z, pos_kd_z, max_vel_xy, max_vel_z;
  double vel_kp_xy, vel_ki_xy, vel_kd_xy;
  double vel_d_lpf_hz, vel_i_max;
  double max_accel_xy, max_accel_slew, drag_ff_xy;
  double accel_ff_gain = 1.0;   // x the reference acceleration (circle waves, GOTO) added as feed-forward
  double z_lead_time = 0.0;     // s, the height target is taken this far ahead (z + lead * vz of the reference)
  double pos_ki_z = 0.0;        // m/s per (m s): slow height integral added to the z velocity request; 0 = off
  double pos_i_max_z = 0.10;    // m/s, its clamp
  double pos_i_window_z = 0.15; // m, it only integrates while the height error is smaller (not during a climb)
  // take-off, drone still on the floor: the pull back to the start point grows exponentially with the distance from it
  double floor_a0, floor_r0, floor_damping;
  // attitude
  double max_tilt_deg, stick_per_deg;
  std::vector<double> tilt_map_deg;
  std::vector<double> tilt_map_us;
  bool yaw_lock = true;   // true: hold yaw_lock_heading_deg (world); false: no yaw control, yaw stick centred
  double yaw_lock_heading_deg = 0.0;   // deg, world heading every drone holds when yaw_lock is true (0 = nose along +x)
  double yaw_lock_start_height = 0.5;  // m above the take-off start: the turn to yaw_lock_heading_deg starts only there
  double yaw_kp, max_yaw_rate, stick_per_rad_s;
  // thrust: althold
  double stick_per_mps_z, throttle_deadband;
  double z_hold_deadband, z_pulse_period;
  // thrust: direct
  ZModeSetting z_mode;
  double hover_stick, stick_zero_thrust, stick_per_mps2_z;
  double vel_kp_z, vel_ki_z, vel_i_max_z, max_accel_z;
  double z_stick_min, z_stick_max, z_stick_slew;
  // node level
  double setpoint_timeout, odom_timeout;                          // s
  double z_direct_min_alt, z_direct_delay, z_direct_retry;        // m, s, s
  double accel_lpf_hz;                                            // Hz
};

struct DebugParams {  // ros/publisher
  bool publish_tracking;
  double tracking_publish_rate;  // Hz, decimated from 50
  double tracking_log_period;    // s, RMS summary in the terminal
  bool flight_log_enabled;       // write one CSV per drone
  std::string flight_log_dir;    // relative to the working directory, or absolute
};

struct SwarmControlParams {  // everything, handed out by the node
  SwarmParams swarm;
  MissionParams mission;
  HighLevelParams high_level;
  WaveParams wave;
  SafetyParams safety;
  LowLevelParams low_level;
  DebugParams debug;
};

// ---------------------------------------------------------------- plans and checks

struct FormationRequest {
  std::string shape = "circle";
  std::string line_axis;   // "x_axis" | "y_axis", copied from FormationParams::line_axis by the mission
  int num_drones = 0;                  // how many take part
  std::vector<DroneId> participants;   // healthy airborne drones
  std::vector<Vec3> other_positions;   // drones that do not take part: standing obstacles for the parking spot and move
  Vec3 centre = Vec3::Zero();          // m, z = formation height
  double theta = 0.0;                  // rad
  double spacing = 0.0;                // m
  // which planner.park_spots may be used (index = spot number; 1 = usable). Empty = all. The mission clears the spots that lie
  // outside the clear camera view at the parking height: a drone parked there is held off by the view's force field and the
  // SETTLE stage never ends (1 Dec 2026: L3 parked drone1 at y = 1.0 m, the view ended at y = 0.7 m).
  std::vector<char> park_spot_usable;
};

struct FormationSlots {
  std::vector<Vec3> positions;  // world frame, size num_drones
  std::string shape;
};

struct Assignment {
  std::vector<int> drone_to_slot;  // index = position in participants
  double total_cost = 0.0;         // sum of squared 3D distances, m^2
  int rank = 0;                    // 0 = best, k = k-th Murty candidate
};

enum class PlanLevel { L1_STRAIGHT, L2_LAYERS, L3_PARKING, L4_REFUSED };

enum class PhaseKind { DIRECT, PARK, CLIMB, CROSS, SETTLE };

// the group may start once `drone` (a mover of the earlier group `group` of the same phase) has travelled `arc` metres of its path;
// from there the rest of that path is clear of every path of this group by release_margin. arc = infinity: only after it has arrived and settled
struct GroupRelease {
  int group = 0;
  DroneId drone = 0;
  double arc = 0.0;
};

struct MoveGroup {  // drones that move together
  std::vector<DroneId> movers;
  std::vector<Path> paths;  // one polyline per mover, same order
  std::vector<GroupRelease> releases;   // filled by the planner when overlap_enabled; empty = starts after the groups before it
};

struct PlanPhase {
  PhaseKind kind = PhaseKind::DIRECT;
  std::vector<MoveGroup> groups;  // flown one after another, each <= W_max
  int tier = 0;                   // L1: 1 any order, 2 precedence
  double clearance = 0.0;         // m, smallest planned margin
};

struct FormationPlan {
  bool ok = false;
  PlanLevel level = PlanLevel::L4_REFUSED;
  PlanLevel inner_level = PlanLevel::L1_STRAIGHT;  // after parking
  std::string reason;                              // why refused / which level used
  FormationSlots slots;
  Assignment assignment;
  std::vector<PlanPhase> phases;
  int layers = 0;                  // L2: number of altitude layers
  DroneId parked = -1;             // L3: drone moved aside first
  std::vector<double> layer_z;     // L2: transit height per drone, m
  int candidates = 0;              // Murty candidates tried
  double min_clearance = 0.0;      // m
  double planning_time = 0.0;      // s
};

struct TransitionProgress {  // was Progress
  double T = 1.0;      // s, = SynchronisedTransition::T()
  double ramp = 0.0;   // s, TransitionParams::freeze_ramp (set by the creator)
  double tau = 0.0;    // 0..1, shared by every mover
  double scale = 1.0;  // 1 moving, 0 stopped
};

struct FormationCheck {  // desired vs actual, every tick
  bool in_tolerance = false;       // every drone within settle_tol of its target
  double max_error = 0.0;          // m, largest |target - position|
  DroneId worst = -1;              // drone with max_error
  double in_tolerance_since = -1.0;  // s, for hover_hold_time / command_hold
  bool settled = false;            // checkWindow: every drone's MEAN error over the window <= settle_tol and its peak <= settle_peak_tol
  double worst_mean = 0.0;         // m, checkWindow: the largest mean error over the window
};

// ---------------------------------------------------------------- waves

enum class WavePhase { IDLE, RUNNING, STOPPING, DONE };  // shared by both waves

// ---------------------------------------------------------------- safety results

struct FaultEvent {
  DroneId drone = 0;
  FaultCode code = FaultCode::NONE;
  bool emergency_stop = false;  // false = F1_FALLBACK, true = F2_EMERGENCY_STOP
                                // (FaultState lives in mission_types.hpp, which includes this header)
  bool cleared = false;         // true: the cause went away (F1 can end)
  std::string detail;           // e.g. "z = 2.81 m > 2.70 m"
  double stamp = 0.0;           // s
};

struct FreezeDecision {
  bool freeze = false;
  FaultCode reason = FaultCode::NONE;  // TOO_CLOSE | OFF_PATH | LAGGING
  DroneId a = -1, b = -1;              // the pair (TOO_CLOSE) or the mover
  double value = 0.0;                  // m, measured gap / offset / lag
};

struct PrecheckResult {
  bool clear = true;
  std::vector<std::pair<DroneId, DroneId>> blocking;  // (mover, blocker)
  double min_margin = 0.0;                            // m
};

// ---------------------------------------------------------------- validate() / toString()
// validate() returns human-readable problems; an empty vector means the parameters are usable.

std::vector<std::string> validate(const SwarmParams& p);
std::vector<std::string> validate(const MissionParams& p);
std::vector<std::string> validate(const HighLevelParams& p);
std::vector<std::string> validate(const WaveParams& p);
std::vector<std::string> validate(const SafetyParams& p);
std::vector<std::string> validate(const LowLevelParams& p);
std::vector<std::string> validate(const DebugParams& p);
std::vector<std::string> validate(const SwarmControlParams& p);  // all of the above, prefixed

const char* toString(WaveKind v);
const char* toString(FaultResponse v);
const char* toString(LandMode v);
const char* toString(ZModeSetting v);
const char* toString(FaultCode v);
const char* toString(PlanLevel v);
const char* toString(PhaseKind v);
const char* toString(WavePhase v);

}  // namespace magis_swarm_control
