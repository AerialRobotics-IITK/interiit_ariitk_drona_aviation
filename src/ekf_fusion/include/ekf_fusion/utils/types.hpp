// Shared data structures of ekf_fusion (no ROS) and ALL parameter structs.
//
// Parameter structs deliberately have NO default values: every tunable value lives in config/*.yaml and is filled by
// utils/param_reader (from the ROS parameter overrides in the node, from yaml-cpp in the offline replay). A missing,
// unknown or wrongly typed key stops the program (same contract as magis_swarm_control).
//
// Conventions (the same as magisros, aruco_detection, magis_swarm_control and Gazebo):
//   world ENU (x east, y north, z up, origin on the floor at the room centre), body FLU (REP-103 base_link),
//   attitude q = rotation body -> world (Hamilton, Eigen::Quaterniond), Euler angles ZYX (roll, pitch, yaw).
//   All times are seconds on the ROS clock (sim time in Gazebo). SI units everywhere; "noise" = 1 sigma.
#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace ekf_fusion {

// ---------------------------------------------------------------- core types

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;

// Error state of the filter (17): [dtheta(3) global attitude error, dv(3), dp(3), dbg(3) gyro bias,
// dba(3) accel bias, dbzc camera z bias, dbbaro baro offset]. Index constants in estimator/ekf2.hpp.
constexpr int kStates = 17;
using StateVec = Eigen::Matrix<double, kStates, 1>;
using StateMat = Eigen::Matrix<double, kStates, kStates>;

// ---------------------------------------------------------------- measurements
// t = MEASUREMENT time (camera: exposure; telemetry: magisros arrival stamp - configured delay),
// arrival = when it reached the node (used for the adaptive horizon and the fault injector's delays).

struct ImuSample {
  double t = 0.0, arrival = 0.0;
  Vec3 gyro = Vec3::Zero();   // rad/s, body FLU (MSP_RAW_IMU gyroADC)
  Vec3 accel = Vec3::Zero();  // m/s^2, specific force, body FLU (+9.81 on z at rest)
};

struct CameraSample {
  double t = 0.0, arrival = 0.0;
  Vec3 position = Vec3::Zero();  // m, world: the point camera.marker_dz above base_link along body z
  Mat3 cov = Mat3::Zero();       // m^2
  bool has_cov = false;
  double yaw = 0.0, var_yaw = 0.0;  // rad, rad^2
  bool has_yaw = false;
  Vec3 velocity = Vec3::Zero();  // m/s world (gazebo input only)
  double var_velocity = 0.0;
  bool has_velocity = false;
};

struct AttitudeSample {  // flight controller's own estimate (MSP_ATTITUDE)
  double t = 0.0, arrival = 0.0;
  double roll = 0.0, pitch = 0.0;  // rad
};

struct RangeSample {  // downward ToF (VL53L1X)
  double t = 0.0, arrival = 0.0;
  double range = 0.0;  // m
};

struct BaroSample {  // FC baro altitude (MSP_ALTITUDE), relative to boot
  double t = 0.0, arrival = 0.0;
  double altitude = 0.0;  // m
};

// ---------------------------------------------------------------- outputs

enum class Status { kInit, kTracking, kCoasting, kLost };
const char* toString(Status s);

struct Output {  // the published state at time t
  double t = 0.0;
  Quat q = Quat::Identity();
  Vec3 p = Vec3::Zero();  // m, base_link in world
  Vec3 v = Vec3::Zero();  // m/s, world frame
  Vec3 w = Vec3::Zero();  // rad/s, body rates (gyro - estimated bias)
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  Mat3 cov_p = Mat3::Zero(), cov_v = Mat3::Zero(), cov_att = Mat3::Zero();
  double var_rate = 0.0;
};

struct SensorCounters {
  long fused = 0;     // accepted by the innovation gate
  long rejected = 0;  // failed the gate (outlier)
  long late = 0;      // older than the fusion horizon when it arrived: dropped
};

struct Counters {
  SensorCounters cam_pos, cam_yaw, cam_vel, fc_att, gravity, tof, baro;
  SensorCounters cam_dvel;  // camera_velocity: one count per fused / rejected axis group (xy, z) of a frame pair
  long imu_samples = 0, imu_out_of_order = 0, imu_restamped = 0, imu_gaps = 0;
  long resets = 0;  // position resets after a lost track
  long yaw_resets = 0;  // yaw reset to the camera (consistent camera yaw rejected for yaw_reject_timeout)
};

struct Diagnostics {
  Status status = Status::kInit;
  Counters counters;
  Vec3 gyro_bias = Vec3::Zero(), accel_bias = Vec3::Zero();
  double cam_z_bias = 0.0, baro_offset = 0.0;
  double pos_sigma = 0.0;       // m, largest position sigma
  double att_sigma_deg = 0.0;   // deg, largest attitude sigma
  double horizon = 0.0;         // s, current fusion horizon
  double camera_age = 0.0;      // s, since the last fused camera position (at the output time)
  bool tof_active = false;
  double test_ratio_cam = 0.0, test_ratio_tof = 0.0, test_ratio_yaw = 0.0;
  double test_ratio_vel = 0.0;  // camera_velocity: last d^2 / threshold (> 1 = rejected)
};

// ---------------------------------------------------------------- parameters: the filter (config/ekf2.yaml)

enum class OutputMode { kReintegrate, kPredictor };

struct ImuParams {               // ekf2.yaml: imu
  double delay;                  // s, measurement time = magisros arrival stamp - delay
  double gyro_noise;             // rad/s per sample            (PX4 EKF2_GYR_NOISE)
  double accel_noise;            // m/s^2 per sample            (PX4 EKF2_ACC_NOISE)
  double gyro_bias_noise;        // rad/s^2 random walk         (PX4 EKF2_GYR_B_NOISE)
  double accel_bias_noise;       // m/s^3 random walk           (PX4 EKF2_ACC_B_NOISE)
  double gyro_bias_limit;        // rad/s                       (PX4 EKF2_GYR_B_LIM)
  double accel_bias_limit;       // m/s^2                       (PX4 EKF2_ABL_LIM)
  double nominal_rate;           // Hz, = magisros imu_rate (per-sample sigma -> noise density)
  double timeout;                // s, no IMU this long -> LOST
  double max_gap;                // s, longer gaps are bridged with held values and counted
  double restart_gap;            // s, no IMU for longer than this (drone power cycled): the filter starts again
  double gap_yaw_rate;           // rad/s, yaw random walk while the IMU is silent (> max_gap): the drone may be turning
                                 // unseen, so the camera yaw must be able to pull the estimate (it was frozen, 5 Dec)
  double camera_only_time;       // s, IMU silent (> timeout) but the camera fresh: still published (constant velocity
                                 // + camera, COASTING) up to this long, then LOST; <= timeout = off (LOST at timeout)
};

struct CameraParams {            // ekf2.yaml: camera (+ modes.yaml per mode)
  double rate_limit;             // Hz, 0 = fuse every sample
  double pos_noise_xy;           // m, floor on the sigma (message covariance used when larger)
  double pos_noise_z;            // m
  double cov_scale;              // x message covariance
  double pos_gate;               // sigma                       (PX4 EKF2_EV_POS_GATE)
  bool use_yaw;
  double yaw_noise;              // rad, floor
  double yaw_gate;               // sigma
  bool use_velocity;             // gazebo only
  double vel_noise;              // m/s
  double vel_gate;               // sigma
  double marker_dz;              // m, measured point above base_link along body z (raw: marker centre 0.032)
  bool use_z_bias;               // camera z bias state (observable only while the ToF is valid)
  double z_bias_noise;           // m/s
  double z_bias_init;            // m
};

// ekf2.yaml: camera_velocity. A velocity measurement from two consecutive camera positions that both passed the
// position gate, gated against the EKF's predicted velocity before it is fused (residual test with the covariance).
struct CameraVelocityParams {
  bool enabled;
  double min_dt;                 // s, a pair of frames closer than this is skipped (noise / dt blows up)
  double max_dt;                 // s, a pair further apart than this is skipped (a frame gap, not a velocity)
  double noise;                  // m/s, floor on the measurement sigma
  double noise_scale;            // R x this: the positions are already fused, do not trust them twice
  double gate_probability;       // chi-square gate (xy 2 dof, z 1 dof, or 3 dof joint)
  bool gate_z_separately;        // a z spike does not reject a good xy measurement
  double max_residual;           // m/s, rejected above this whatever the covariance
  double warn_reject_rate;       // 0..1, ekf2_node WARNs when more than this is rejected over 5 s
};

struct FcAttitudeParams {        // ekf2.yaml: fc_attitude
  bool enabled;
  double delay;                  // s
  double noise;                  // rad
  double gate;                   // sigma
};

struct GravityParams {           // ekf2.yaml: gravity (PX4 EKF2_IMU_CTRL bit 2)
  bool enabled;
  double noise;                  // m/s^2
  double accel_tolerance;        // m/s^2, only while | |f| - g | < this
  double gate;                   // sigma
};

struct TofParams {               // ekf2.yaml: tof (PX4 EKF2_RNG_*)
  bool enabled;
  double delay;                  // s
  double noise;                  // m
  double noise_scale;            // sigma = noise + noise_scale * range
  double gate;                   // sigma
  double min_range, max_range;   // m
  double max_tilt;               // rad
  Vec3 mount;                    // m, sensor position in body FLU
  double z_floor;                // m
  double valid_timeout;          // s, "active" while a reading passed within this time
};

struct BaroParams {              // ekf2.yaml: baro
  bool enabled;
  double delay;                  // s
  double noise;                  // m
  double gate;                   // sigma
  double bias_noise;             // m/s
};

struct FilterParams {            // ekf2.yaml: filter
  double horizon_delay;          // s, fixed horizon / upper limit of the adaptive one (PX4 EKF2_DELAY)
  bool horizon_adaptive;
  double horizon_min;            // s
  double horizon_quantile;       // 0..1 of the measured camera delays
  double horizon_margin;         // s
  OutputMode output_mode;        // reintegrate | predictor
  double output_tau_vel;         // s (PX4 EKF2_TAU_VEL)
  double output_tau_pos;         // s (PX4 EKF2_TAU_POS)
  double init_att_sigma;         // rad
  double init_vel_sigma;         // m/s
  double init_pos_sigma;         // m
  double init_gyro_bias_sigma;   // rad/s
  double init_accel_bias_sigma;  // m/s^2
  int init_samples;              // IMU samples averaged for the initial tilt
  double vel_limit;              // m/s
  double var_min;                // floor on every variance
};

struct LifecycleParams {         // ekf2.yaml: lifecycle
  double coast_warn;             // s without camera -> COASTING
  double coast_time;             // s without camera -> LOST, output stops (MoM safety rule)
  bool reacquire_reset;          // reset position / velocity on re-acquisition
  double reject_timeout;         // s, camera xy rejected continuously this long while frames arrive -> reset the
                                 // position to the camera (PX4: position fusion timeout -> reset)
  double yaw_reject_timeout;     // s, camera yaw rejected this long, its innovations consistent (not 180 deg flips)
                                 // -> the yaw is reset to the camera (5 Dec: a spin-up gyro glitch left it 50 deg off)
  double yaw_reset_spread;       // rad, >= 80 % of those innovations within this of their median
};

struct Ekf2Params {
  ImuParams imu;
  CameraParams camera;
  CameraVelocityParams camera_velocity;
  FcAttitudeParams fc_attitude;
  GravityParams gravity;
  TofParams tof;
  BaroParams baro;
  FilterParams filter;
  LifecycleParams lifecycle;
};

// ---------------------------------------------------------------- parameters: fault injection (config/faults.yaml)
// Applied to the inputs BEFORE the filter, identically online (node) and offline (replay). Times are seconds after the
// fault clock starts (node: a message on node.fault_start_topic; replay: --fault-t0).

struct SensorFaultParams {
  std::vector<double> dropouts;  // [start, end, start, end, ...] s: no samples inside these windows
  double off_after;              // s, the sensor dies for good after this (< 0: never)
  double extra_delay;            // s, every sample arrives this much later
  std::vector<double> noise;     // extra white noise sigma per channel (camera: x, y, z, yaw; imu: gyro, accel;
                                 //  tof: range; fc_attitude: roll/pitch)
  double outlier_rate;           // 0..1, share of samples replaced by an outlier
  double outlier_size;           // outlier offset (camera: m in a random direction; tof: m added; imu: m/s^2 accel)
  std::vector<double> bias;      // constant bias added from bias_at on (imu: gyro xyz, accel xyz; fc_attitude: r, p)
  double bias_at;                // s (< 0: never)
};

struct FaultParams {             // faults.yaml
  bool enabled;
  int seed;
  SensorFaultParams camera, imu, tof, fc_attitude;
  double camera_yaw_flip_rate;   // 0..1, share of camera yaws turned by 180 deg (ArUco ambiguity)
  int imu_decimate;              // keep every n-th IMU sample (1 = all): a slower link
};

// ---------------------------------------------------------------- parameters: the ROS node (config/node.yaml)

struct PnpParams {               // node.yaml: pnp (camera poses come from the launch file)
  double marker_size;            // m
  double r_px;                   // px, corner noise for the PnP covariance
  std::vector<int> camera_indices;  // camera_index of each camera (MarkerDetections.camera_index)
  std::vector<double> camera_R_wc;  // 9 per camera, row major, camera optical frame -> world
  std::vector<double> camera_c;     // 3 per camera, camera centre in the world [m]
};

struct NodeParams {              // node.yaml: node
  std::vector<int> drones;       // drone ids K (the launch starts one node per drone and mode)
  std::string mode;              // px4: selects the section of modes.yaml (set by the launch file)
  double output_rate;            // Hz
  double diag_rate;              // Hz
  std::string imu_topic, attitude_topic, altitude_topic, tof_topic;  // "{k}" = drone id
  std::string markers_topic;     // "{c}" = camera index
  std::string pnp_topic, out_topic, diag_topic;  // "{mode}" = mode
  std::string fault_start_topic;
  PnpParams pnp;
};

struct RecorderParams {          // recorder.yaml
  std::vector<int> drones;
  std::vector<std::string> modes;          // ekf2 modes whose output is recorded ("none" = no ekf2 stream)
  std::string out_dir;                     // CSV files go here (io/recording.hpp)
  double flush_period;                     // s
  std::vector<std::string> odom_streams;   // "label=topic" of the nav_msgs/Odometry streams ({k} = drone)
  std::string ekf2_topic;                  // ekf2 output, {k} and {mode}; recorded as ekf2_<mode>
  std::string imu_topic, attitude_topic, tof_topic, altitude_topic;
};

// ---------------------------------------------------------------- validate()
// Returns human-readable problems; empty = usable.
std::vector<std::string> validate(const Ekf2Params& p);
std::vector<std::string> validate(const FaultParams& p);
std::vector<std::string> validate(const NodeParams& p);

}  // namespace ekf_fusion
