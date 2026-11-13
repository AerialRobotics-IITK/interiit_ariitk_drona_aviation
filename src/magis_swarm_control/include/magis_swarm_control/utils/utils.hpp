// Shared data structures of magis_swarm_control (no ROS) and all parameter structs.
// Parameter structs deliberately have NO default values: every tunable value lives in config/*.yaml
// and is filled by ros/params.
#pragma once

#include <Eigen/Dense>
#include <string>
#include <utility>
#include <vector>

namespace magis_swarm_control {

// ---------------------------------------------------------------- core types

using Vec3 = Eigen::Vector3d;   // m, world ENU frame unless named *_body
using DroneId = int;            // 0 .. num_drones-1, index into every vector
using Path = std::vector<Vec3>; // polyline of straight segments, world frame

struct ArenaBounds {  // mission.yaml: geofence
  Vec3 min;           // m
  Vec3 max;           // m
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
  Vec3 acceleration = Vec3::Zero();  // m/s^2, feed-forward (project sends 0)
  double yaw = 0.0;                  // rad
  double yaw_rate = 0.0;             // rad/s (project sends 0)
};

enum class ZModeSetting { ALTHOLD, DIRECT };  // low_level_controller.yaml z_mode

enum class FaultCode {  // WHAT was detected (the response is FaultState)
  NONE,
  ODOM_LOST, GEOFENCE,                // -> F1 FALLBACK
  LOW_BATTERY, CRASH, SIGNAL_LOSS,    // -> F1 FALLBACK
  FCU_DISARMED,                       // -> F1 FALLBACK (disarmed in the air)
  KILL_SWITCH,                        // -> F2 EMERGENCY_STOP
  LINK_LOST,                          // -> F1 (connected false / status too old)
  TOO_CLOSE, OFF_PATH, LAGGING        // freeze reasons only, never a fault state
};

struct DesiredState {  // high level -> low level, one per drone
  ReferencePoint ref;      // position + velocity feed-forward, yaw
  double stamp = 0.0;      // s
  bool valid = false;      // false -> low level holds (setpoint lost)
};

struct AttitudeThrustCommand {  // low level -> /droneK/rpty
  int roll_us = 1500;      // stick, microseconds
  int pitch_us = 1500;
  int throttle_us = 1500;
  int yaw_us = 1500;
  bool release = false;    // true -> all 0 once, magisros takes the sticks
};

struct ControllerDebug {  // per drone per tick, for the publisher only
  Vec3 vel_sp = Vec3::Zero();    // m/s
  Vec3 accel_sp = Vec3::Zero();  // m/s^2
  double roll_deg = 0.0, pitch_deg = 0.0, tilt_deg = 0.0;
  double yaw_deg = 0.0;          // desired yaw the cascade steers to
  double yaw_rate_deg_s = 0.0;   // commanded turn rate
};

// ---------------------------------------------------------------- parameters

struct SwarmParams {  // mission.yaml
  int num_drones;
  std::vector<int> swarm_ids;  // hardware ids
  int id_offset;               // name id = swarm_id + id_offset
  std::string namespace_format;
  ArenaBounds arena;
};

struct MissionParams {  // mission.yaml
  double control_rate;      // Hz
  double takeoff_height;    // m, h
  bool takeoff_together;
  double takeoff_timeout;   // s
  double arm_timeout;       // s, ARM error -> logged -> back to PREFLIGHT
  double initial_settle_pos_tol;     // m, take-off: |z - h|
  double initial_settle_drift_tol;   // m, take-off: xy drift from the start point
  double hover_hold_time;            // s, a take-off or a move group counts as settled after this long in tolerance
  double settle_tol;        // m, formation in tolerance
  double command_hold;      // s, hold after a command, then HOVER
  int max_replans;          // more -> plan rejected -> HOVER
  double precheck_retry;    // s
  double land_timeout;      // s, wait for disarm per drone
  bool script_enabled;                // run `script` after start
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
  int W_max;                               // max movers per move group
  double ds;                               // m, clearance sampling
  std::vector<double> park_spots;          // x0, y0, x1, y1, ...: the assigned parking spots (xy, m)
  double park_layer_dz;                    // m, parking layer height relative to the formation height (negative = below)
};

struct TransitionParams {  // high_level_controller.yaml
  double speed;        // m/s peak
  double accel;        // m/s^2 peak
  double freeze_ramp;  // s
};

struct HighLevelParams {  // high_level_controller.yaml
  FormationParams formation;
  PlannerParams planner;
  TransitionParams transition;
};

// Not a parameter: the wave type follows the existing formation (line -> LINEAR, circle -> CIRCULAR).
enum class WaveKind { LINEAR, CIRCULAR };

struct WaveParams {  // wave_parameters.yaml
  // linear: vertical sine travelling along the line
  double amplitude;   // m, A
  double period;      // s, one up-down cycle
  double phase_step;  // rad between neighbours
  int cycles;         // full cycles at full amplitude
  double ramp_time;   // s, amplitude 0 -> A and A -> 0
  double line_tol;    // m, max distance from the fitted line
  // circular: the ring turns while the drones bob (the vertical sine is the linear one; needs the xy circle)
  int laps;           // whole laps, so the drones end on their start points
  double lap_time;    // s, min-jerk duration of all laps
  double circle_tol;  // m, max radius deviation
  // both
  double max_speed;   // m/s, refuse if the wave would exceed it
};

enum class FaultResponse { LAND_DRONE, SWARM_HOVER };  // safety.yaml: fault_response

struct SafetyParams {  // safety.yaml
  double t_lost;              // s, odom age -> ODOM_LOST
  double fcu_timeout;         // s, magisros status age -> LINK_LOST
  double d_stop;              // m, live pair gap -> freeze
  double dz_layer;            // m
  double tol_path;            // m, off path -> freeze
  double max_lead;            // m, behind reference -> freeze
  double t_freeze_max;        // s, frozen longer -> replan
  bool check_battery;         // use fcu.low_battery
  double fault_persist_time;  // s, F1 still present -> LANDING
  FaultResponse fault_response;
};

struct LowLevelParams {  // low_level_controller.yaml
  // position + velocity
  double pos_kp_xy, pos_kp_z, max_vel_xy, max_vel_z;
  double vel_kp_xy, vel_ki_xy, vel_kd_xy;
  double vel_d_lpf_hz, vel_i_max;
  double max_accel_xy, max_accel_slew, drag_ff_xy;
  // attitude
  double max_tilt_deg, stick_per_deg;
  std::vector<double> tilt_map_deg;
  std::vector<double> tilt_map_us;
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

struct MoveGroup {  // drones that move together
  std::vector<DroneId> movers;
  std::vector<Path> paths;  // one polyline per mover, same order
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
const char* toString(ZModeSetting v);
const char* toString(FaultCode v);
const char* toString(PlanLevel v);
const char* toString(PhaseKind v);
const char* toString(WavePhase v);

}  // namespace magis_swarm_control
