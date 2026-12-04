// PX4-ekf2-style error-state EKF for ONE Pluto drone (plain C++17 + Eigen, no ROS).
//
// WHAT IT ESTIMATES
//   nominal state: q (body FLU -> world ENU), v (world, m/s), p (base_link, world, m), bg (gyro bias, rad/s),
//                  ba (accel bias, m/s^2), bzc (camera z bias, m; only while a ToF gives an independent height),
//                  bbaro (baro offset, m).
//   error state (17): [dtheta, dv, dp, dbg, dba, dbzc, dbbaro], global attitude error q_true = Exp(dtheta) q.
//
// HOW (the ekf2 recipe in ENU/FLU; docs/DESIGN.md has the derivation and the PX4 source file of every block)
//   1. Every input is queued with its MEASUREMENT time (camera: exposure, telemetry: arrival - delay).
//   2. The filter runs on a DELAYED HORIZON t_h = now - horizon (ekf2 "imu_delayed"): everything older has arrived,
//      so each measurement is fused in time order at its exact time (the prediction is split there). Older than
//      t_h on arrival -> "late", dropped and counted, like ekf2. The horizon is fixed (EKF2_DELAY) or ADAPTIVE (a
//      quantile of the measured camera delays) - see FilterParams.
//   3. PREDICTION with the IMU (strapdown, ekf2 predictState / predictCovariance). magisros delivers SNAPSHOTS at
//      25-100 Hz over Wi-Fi (not PX4's integrated delta angles), so the rates are linearly interpolated between
//      samples and integrated with the midpoint rule.
//   4. UPDATES, each gated with test_ratio = innov^2 / (gate^2 S) <= 1 per axis and a Joseph-form covariance update
//      (ekf2 fuse()): camera position (marker lever arm through the attitude), camera yaw, camera velocity
//      (gazebo input), FC roll / pitch, gravity, ToF range, baro. Unobservable states are INHIBITED (no covariance, no
//      correction), like ekf2's _accel_bias_inhibit.
//   5. OUTPUT at "now": reintegrate = the horizon state re-integrated over the buffered IMU to now (exact), or
//      predictor = ekf2's output predictor (output_predictor.cpp, Khosravian et al. 2015).
//   6. LIFECYCLE: INIT -> TRACKING -> COASTING (no camera > coast_warn) -> LOST (> coast_time: output() returns
//      nothing, so the controller's odometry timeout lands the drone) -> re-acquired (position reset).
#pragma once

#include <deque>
#include <optional>
#include <queue>
#include <vector>

#include "ekf_fusion/utils/types.hpp"

namespace ekf_fusion {

// error-state indices
constexpr int kAtt = 0, kVel = 3, kPos = 6, kBg = 9, kBa = 12, kBzc = 15, kBbaro = 16;

class Ekf2 {
 public:
  explicit Ekf2(const Ekf2Params& params);

  // ---- inputs (any order, any time; they are queued and fused when the horizon reaches them)
  void addImu(const ImuSample& s);
  void addCamera(const CameraSample& s);
  void addAttitude(const AttitudeSample& s);
  void addRange(const RangeSample& s);
  void addBaro(const BaroSample& s);

  // advance the horizon to now - horizon (never past the newest IMU sample), fusing what is due. Cheap; call it
  // from the output timer.
  void update(double now);

  // the state at `now`, or nothing while INIT / LOST
  std::optional<Output> output(double now) const;

  Status status(double now) const;
  // IMU silent longer than imu.timeout, but still published on the camera alone (status COASTING)
  bool cameraOnly(double now) const;
  Diagnostics diagnostics(double now) const;
  bool initialised() const { return initialised_; }
  const Counters& counters() const { return counters_; }
  double horizonTime() const { return t_; }
  double horizon() const { return horizon_; }

  // nominal state at the horizon (tests / replay)
  const Quat& q() const { return q_; }
  const Vec3& p() const { return p_; }
  const Vec3& v() const { return v_; }
  const Vec3& gyroBias() const { return bg_; }
  const Vec3& accelBias() const { return ba_; }
  double camZBias() const { return bzc_; }

 private:
  enum class Kind { kCamera, kAttitude, kRange, kBaro };
  struct Event {
    double t;
    long seq;
    Kind kind;
    CameraSample camera;
    double a = 0.0, b = 0.0;  // attitude: roll, pitch; range: range; baro: altitude
    bool operator>(const Event& o) const { return t > o.t || (t == o.t && seq > o.seq); }
  };

  // ---- ekf2.cpp: queueing, initialisation, prediction, lifecycle
  void push(Event e);
  void tryInit(double t_target);
  void restart();  // back to INIT, as new (counters and the camera delay horizon are kept)
  void imuAt(double t, Vec3& gyro, Vec3& accel) const;
  bool consistentYaw(double& median) const;
  void resetYaw(double delta, double r_yaw);
  bool imuGap(double ta, double tb) const;  // no IMU sample around [ta, tb] for longer than imu.max_gap
  void predictTo(double t_end);
  void predictStep(double ta, double tb);
  void conditionCovariance();
  void updateInhibition();
  void trackCameraDelay(double delay);
  void updateLifecycle();
  double cameraAge(double now) const;

  // ---- ekf2_updates.cpp: measurement updates
  bool fuse(SensorCounters& counter, double& ratio_out, const Eigen::MatrixXd& H, const Eigen::VectorXd& innov,
            const Eigen::MatrixXd& R, double gate);
  void inject(const StateVec& dx);
  template <typename F>
  Eigen::RowVector3d attitudeJacobian(F fn) const;  // d fn(q) / d dtheta, central differences
  void fuseCamera(const Event& e);
  // camera_velocity: the velocity from the last accepted frame to this one, gated against the predicted velocity
  // (residual with the covariance) and fused if it passes; point = this frame's marker point minus the lever
  void fuseCameraVelocity(double t, const Vec3& point, const Mat3& cov);
  void reacquire(const CameraSample& s, bool keep_velocity);
  bool consistentMedian(const std::vector<CameraSample>& frames, size_t n_max, CameraSample& median) const;
  void fuseAttitude(const Event& e);
  void fuseGravity(const ImuSample& s);
  void fuseRange(const Event& e);
  void fuseBaro(const Event& e);
  bool tofActive() const;

  // ---- ekf2_output.cpp: output at "now"
  void resetOutput();
  void outputPredict(double t, const Vec3& gyro, const Vec3& accel);
  void outputCorrect();
  void reintegrate(double now, Quat& q, Vec3& v, Vec3& p) const;

  Ekf2Params prm_;  // parameters

  // nominal state at the horizon time t_
  bool initialised_ = false;
  double t_ = 0.0;
  Quat q_ = Quat::Identity();
  Vec3 v_ = Vec3::Zero();
  Vec3 p_ = Vec3::Zero();
  Vec3 bg_ = Vec3::Zero(), ba_ = Vec3::Zero();
  double bzc_ = 0.0, bbaro_ = 0.0;
  bool baro_initialised_ = false;
  StateMat P_ = StateMat::Zero();
  Eigen::Matrix<bool, kStates, 1> active_;

  // queues
  std::deque<ImuSample> imu_;  // time ordered, from just before t_ to the newest
  std::priority_queue<Event, std::vector<Event>, std::greater<Event>> events_;
  long seq_ = 0;
  double last_imu_t_ = -1.0, last_imu_arrival_ = -1.0;
  std::deque<CameraSample> pending_camera_;  // before init
  double last_camera_rate_t_ = -1e9;

  // adaptive horizon
  std::deque<double> camera_delays_;
  double horizon_ = 0.0, horizon_floor_ = 0.0;

  // lifecycle / bookkeeping
  double t_last_camera_ = -1.0, t_last_tof_ = -1.0;  // last ACCEPTED camera xy / ToF (measurement time)
  double t_first_reject_ = -1.0;                      // start of the current run of rejected camera xy
  std::vector<CameraSample> rejected_;                // the frames of that run (robust reset)
  double t_first_yaw_reject_ = -1.0;                  // start of the current run of rejected camera yaw
  std::vector<double> yaw_rejected_;                  // their innovations (rad)
  bool lost_ = false;
  Counters counters_;
  double ratio_cam_ = 0.0, ratio_yaw_ = 0.0, ratio_tof_ = 0.0, ratio_other_ = 0.0, ratio_vel_ = 0.0;
  struct CameraPoint {     // camera_velocity: the last ACCEPTED camera frame (xy passed the position gate)
    bool valid = false;
    double t = 0.0;
    Vec3 point = Vec3::Zero();   // marker point minus the lever (base_link + the constant camera z bias)
    Mat3 cov = Mat3::Zero();     // its measurement covariance
    bool z_ok = false;           // its z passed too
  };
  CameraPoint last_cam_;

  // output predictor (filter.output_mode predictor)
  struct OutSample {
    double t;
    Quat q;
    Vec3 v, p;
  };
  double out_t_ = -1.0;
  Quat out_q_ = Quat::Identity();
  Vec3 out_v_ = Vec3::Zero(), out_p_ = Vec3::Zero();
  std::deque<OutSample> out_buf_;
  Vec3 out_dang_corr_ = Vec3::Zero(), out_vel_integ_ = Vec3::Zero(), out_pos_integ_ = Vec3::Zero();
  double out_last_corr_t_ = -1.0;
  bool out_have_imu_ = false;
  Vec3 out_last_gyro_ = Vec3::Zero(), out_last_accel_ = Vec3::Zero();
};

}  // namespace ekf_fusion
