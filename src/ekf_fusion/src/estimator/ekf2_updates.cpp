// Ekf2 measurement updates: the generic gated Joseph-form update (ekf2 fuse()) and one function per sensor.
#include <algorithm>
#include <cmath>

#include "ekf_fusion/estimator/ekf2.hpp"
#include "ekf_fusion/utils/rotation.hpp"

namespace ekf_fusion {

namespace {
const Vec3 kEz(0.0, 0.0, 1.0);
}  // namespace

// Generic EKF update of an m-dimensional measurement (m <= 3):
//   S = H P H' + R, per-axis test ratio innov_i^2 / (gate^2 S_ii) (ekf2 gating; any axis > 1 rejects all),
//   K = P H' S^-1 with the rows of inhibited states zeroed, Joseph form P = (I-KH) P (I-KH)' + K R K'.
bool Ekf2::fuse(SensorCounters& counter, double& ratio_out, const Eigen::MatrixXd& H, const Eigen::VectorXd& innov,
                const Eigen::MatrixXd& R, double gate) {
  const Eigen::MatrixXd PHt = P_ * H.transpose();
  const Eigen::MatrixXd S = H * PHt + R;
  // Gate. 1-D: ekf2's test ratio innov^2 / (gate^2 S). n-D: the Mahalanobis distance innov' S^-1 innov / gate^2
  // (ekf2 gates each axis on its own; for the correlated camera xy that let a 9 cm outlier through as 4.5 sigma per
  // axis while it was d^2 = 46 > 25 jointly - found by the fault campaign).
  double ratio = innov.size() == 1 ? innov(0) * innov(0) / (gate * gate * S(0, 0))
                                   : innov.dot(S.ldlt().solve(innov)) / (gate * gate);
  ratio_out = ratio;
  if (!(ratio <= 1.0)) {  // also catches NaN
    counter.rejected++;
    return false;
  }
  Eigen::MatrixXd K = PHt * S.inverse();
  for (int i = 0; i < kStates; ++i)
    if (!active_(i)) K.row(i).setZero();
  const StateVec dx = K * innov;
  const StateMat IKH = StateMat::Identity() - K * H;
  P_ = IKH * P_ * IKH.transpose() + K * R * K.transpose();
  conditionCovariance();
  inject(dx);
  counter.fused++;
  return true;
}

// error state -> nominal state (global attitude error, left multiplied)
void Ekf2::inject(const StateVec& dx) {
  q_ = (quatExp(dx.segment<3>(kAtt)) * q_).normalized();
  v_ += dx.segment<3>(kVel);
  p_ += dx.segment<3>(kPos);
  const double gl = prm_.imu.gyro_bias_limit, al = prm_.imu.accel_bias_limit;
  bg_ = (bg_ + dx.segment<3>(kBg)).cwiseMax(-gl).cwiseMin(gl);
  ba_ = (ba_ + dx.segment<3>(kBa)).cwiseMax(-al).cwiseMin(al);
  bzc_ += dx(kBzc);
  bbaro_ += dx(kBbaro);
}

// d fn(q) / d dtheta for an angle-valued fn, central differences on the global error (wrap-safe)
template <typename F>
Eigen::RowVector3d Ekf2::attitudeJacobian(F fn) const {
  constexpr double eps = 1e-6;
  Eigen::RowVector3d J;
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = eps;
    J(i) = wrapPi(fn(quatExp(d) * q_) - fn(quatExp(-d) * q_)) / (2.0 * eps);
  }
  return J;
}

// ---------------------------------------------------------------------------------------------- camera
// h(x) = p + R(q) (0, 0, dz) + (0, 0, bzc): the camera sees the marker centre, dz above base_link along body z
// (raw PnP; dz = 0 for an input that is already base_link). Horizontal and vertical are fused separately,
// as ekf2 does for external vision, so a z outlier does not cost the xy update.
void Ekf2::fuseCamera(const Event& e) {
  const CameraSample& s = e.camera;
  const CameraParams& c = prm_.camera;
  if (lost_) {  // re-acquire only on 3+ frames that agree (the first frame after a loss may be an outlier)
    last_cam_.valid = false;  // no velocity across a lost track
    rejected_.push_back(s);
    CameraSample median;
    if (consistentMedian(rejected_, 3, median)) reacquire(median, /*keep_velocity=*/false);  // last 3 frames
    else if (rejected_.size() > 100) rejected_.erase(rejected_.begin(), rejected_.begin() + 50);
    return;
  }
  const Mat3 R = q_.toRotationMatrix();
  const Vec3 lever = R * kEz * c.marker_dz;
  Mat3 Rm = Vec3(c.pos_noise_xy * c.pos_noise_xy, c.pos_noise_xy * c.pos_noise_xy,
                 c.pos_noise_z * c.pos_noise_z).asDiagonal();
  if (s.has_cov && s.cov.allFinite()) {
    const Mat3 scaled = c.cov_scale * s.cov;
    for (int i = 0; i < 3; ++i) Rm(i, i) = std::max(Rm(i, i), scaled(i, i));  // floor on the variances
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        if (i != j) Rm(i, j) = 0.5 * (scaled(i, j) + scaled(j, i));            // keep the correlations
  }
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kStates);
  H.block<3, 3>(0, kPos) = Mat3::Identity();
  H.block<3, 3>(0, kAtt) = -skew(lever);  // d (R e_z dz) / d dtheta = -[R e_z dz]x
  H(2, kBzc) = 1.0;
  const Vec3 h = p_ + lever + Vec3(0.0, 0.0, bzc_);
  // JOINT 3-D gate first: an outlier in a random direction is far away in 3-D even when each axis alone (or z with
  // the wide PnP depth covariance) would pass - the fault campaign showed z outliers slipping through a 1-D z gate,
  // corrupting velocity and attitude. Only frames that pass are fused, as xy then z (like ekf2 EV).
  const Vec3 innov3 = s.position - h;
  const Mat3 S3 = H * P_ * H.transpose() + Rm;
  const double d2 = innov3.dot(S3.ldlt().solve(innov3));
  ratio_cam_ = d2 / (c.pos_gate * c.pos_gate);
  bool ok_xy = false, ok_z = false;
  const Vec3 point = s.position - lever;  // this frame without the lever (what the velocity is computed from)
  if (!(ratio_cam_ <= 1.0)) {
    counters_.cam_pos.rejected++;
  } else {
    // camera_velocity BEFORE the position update: its residual is against the PREDICTED velocity. Only a frame that
    // passed the joint position gate is used (an outlier position never becomes a velocity).
    if (prm_.camera_velocity.enabled) fuseCameraVelocity(s.t, point, Rm);
    const Eigen::Vector2d innov_xy = innov3.head<2>();
    double r_xy = 0.0;
    ok_xy = fuse(counters_.cam_pos, r_xy, H.topRows(2), innov_xy, Rm.topLeftCorner<2, 2>(), c.pos_gate);
  }
  if (ok_xy) {  // vertical, re-linearised after the xy update
    const double hz = p_.z() + (q_.toRotationMatrix() * kEz).z() * c.marker_dz + bzc_;
    Eigen::VectorXd innov_z(1);
    innov_z(0) = s.position.z() - hz;
    double ratio_z = 0.0;
    ok_z = fuse(counters_.cam_pos, ratio_z, H.bottomRows(1), innov_z, Rm.bottomRightCorner<1, 1>(), c.pos_gate);
  }
  // only an accepted HORIZONTAL position keeps the track alive (z alone, e.g. from the ToF-checked camera height,
  // must not hide an xy estimate that drifted away)
  if (ok_xy) {
    last_cam_ = CameraPoint{true, s.t, point, Rm, ok_z};
    t_last_camera_ = s.t;
    t_first_reject_ = -1.0;
    rejected_.clear();
  } else {
    if (t_first_reject_ < 0.0) t_first_reject_ = s.t;
    // PX4: position fusion timed out while measurements keep coming -> reset the position to the measurement.
    // Robust version: only if the rejected frames AGREE with each other - their INNOVATIONS (frame - prediction,
    // which a moving drone does not spread) are within 5 cm of their median - then the estimate is wrong, not the
    // camera; the position moves by that median innovation, never to one frame that might itself be an outlier.
    CameraSample offset = s;
    offset.position = s.position - h;
    rejected_.push_back(offset);
    CameraSample median;
    if (s.t - t_first_reject_ > prm_.lifecycle.reject_timeout && consistentMedian(rejected_, 15, median)) {
      CameraSample target = s;
      target.position = h + median.position;
      reacquire(target, /*keep_velocity=*/true);
      return;
    }
    if (rejected_.size() > 100) rejected_.erase(rejected_.begin(), rejected_.begin() + 50);
  }

  if (c.use_yaw && s.has_yaw) {
    Eigen::MatrixXd Hy = Eigen::MatrixXd::Zero(1, kStates);
    Hy.block<1, 3>(0, kAtt) = attitudeJacobian([](const Quat& q) { return yawFromQuat(q); });
    Eigen::VectorXd innov(1);
    innov(0) = wrapPi(s.yaw - yawFromQuat(q_));
    Eigen::MatrixXd Ry(1, 1);
    Ry(0, 0) = std::max(c.yaw_noise * c.yaw_noise, s.var_yaw);
    if (fuse(counters_.cam_yaw, ratio_yaw_, Hy, innov, Ry, c.yaw_gate)) {  // 3 sigma: catches the 180 deg flips
      t_first_yaw_reject_ = -1.0;
      yaw_rejected_.clear();
    } else {
      // the yaw rescue (like the xy reject timeout): rejected for yaw_reject_timeout, the innovations agree with each
      // other -> the estimate is wrong, not the camera (a 180 deg flip is a single frame or alternates)
      if (t_first_yaw_reject_ < 0.0) t_first_yaw_reject_ = s.t;
      yaw_rejected_.push_back(innov(0));
      if (yaw_rejected_.size() > 60) yaw_rejected_.erase(yaw_rejected_.begin(), yaw_rejected_.begin() + 30);
      double median = 0.0;
      if (s.t - t_first_yaw_reject_ > prm_.lifecycle.yaw_reject_timeout && consistentYaw(median)) resetYaw(median, Ry(0, 0));
    }
  }
  if (c.use_velocity && s.has_velocity) {
    Eigen::MatrixXd Hv = Eigen::MatrixXd::Zero(3, kStates);
    Hv.block<3, 3>(0, kVel) = Mat3::Identity();
    const double r = std::max(c.vel_noise * c.vel_noise, s.var_velocity);
    const Eigen::VectorXd innov = s.velocity - v_;
    fuse(counters_.cam_vel, ratio_other_, Hv, innov, Eigen::MatrixXd::Identity(3, 3) * r, c.vel_gate);
  }
}

// quantile of the chi-square distribution with 1, 2 or 3 degrees of freedom (closed-form CDFs, bisection)
namespace {
double chi2Cdf(int dof, double x) {
  if (x <= 0.0) return 0.0;
  if (dof == 1) return std::erf(std::sqrt(x / 2.0));
  if (dof == 2) return 1.0 - std::exp(-x / 2.0);
  return std::erf(std::sqrt(x / 2.0)) - std::sqrt(2.0 * x / M_PI) * std::exp(-x / 2.0);  // dof 3
}
double chi2Quantile(int dof, double p) {
  double lo = 0.0, hi = 100.0;
  for (int i = 0; i < 100; ++i) {
    const double mid = 0.5 * (lo + hi);
    (chi2Cdf(dof, mid) < p ? lo : hi) = mid;
  }
  return 0.5 * (lo + hi);
}
}  // namespace

// camera_velocity: v = (this point - last accepted point) / dt, R = (cov_now + cov_last) / dt^2 (floored, scaled).
// Residual = v - predicted velocity; d^2 = residual' (P_vv + R)^-1 residual against a chi-square threshold
// (gate_probability), plus a hard cap max_residual. xy and z separately (gate_z_separately) or jointly.
// A rejected part is NOT fused (counted in cam_dvel.rejected). The measured value is the mean velocity over dt
// (about dt/2 = 17 ms older than the state at 30 fps: below its noise).
void Ekf2::fuseCameraVelocity(double t, const Vec3& point, const Mat3& cov) {
  const CameraVelocityParams& cv = prm_.camera_velocity;
  if (!last_cam_.valid) return;
  const double dt = t - last_cam_.t;
  if (dt < cv.min_dt || dt > cv.max_dt) return;
  const Vec3 vm = (point - last_cam_.point) / dt;
  Mat3 R = (cov + last_cam_.cov) / (dt * dt);
  for (int i = 0; i < 3; ++i) R(i, i) = std::max(R(i, i), cv.noise * cv.noise);
  R *= cv.noise_scale;
  const Vec3 innov = vm - v_;
  auto part = [&](const std::vector<int>& axes) {
    const int n = static_cast<int>(axes.size());
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, kStates);
    Eigen::VectorXd nu(n);
    Eigen::MatrixXd Rn(n, n);
    for (int a = 0; a < n; ++a) {
      H(a, kVel + axes[a]) = 1.0;
      nu(a) = innov(axes[a]);
      for (int b = 0; b < n; ++b) Rn(a, b) = R(axes[a], axes[b]);
    }
    if (nu.norm() > cv.max_residual || !nu.allFinite()) {   // hard cap: whatever the covariance (wide P after a reset)
      counters_.cam_dvel.rejected++;
      ratio_vel_ = 1e9;
      return;
    }
    fuse(counters_.cam_dvel, ratio_vel_, H, nu, Rn, std::sqrt(chi2Quantile(n, cv.gate_probability)));
  };
  if (cv.gate_z_separately) {
    part({0, 1});
    if (last_cam_.z_ok) part({2});
  } else if (last_cam_.z_ok) {
    part({0, 1, 2});
  } else {
    part({0, 1});
  }
}

// median position of the latest (at most n_max) frames, if there are at least 5 (3) and >= 80 % of them lie within 5 cm
// of it (a consistent camera, not scattered outliers)
bool Ekf2::consistentMedian(const std::vector<CameraSample>& frames, size_t n_max, CameraSample& median) const {
  const size_t n = std::min(frames.size(), n_max);
  if (n < std::min<size_t>(n_max, 5)) return false;  // >= 5 frames (LOST path: the last 3)
  std::vector<double> c[3];
  for (size_t i = frames.size() - n; i < frames.size(); ++i)
    for (int a = 0; a < 3; ++a) c[a].push_back(frames[i].position(a));
  Vec3 m;
  for (int a = 0; a < 3; ++a) {
    std::nth_element(c[a].begin(), c[a].begin() + static_cast<long>(n / 2), c[a].end());
    m(a) = c[a][n / 2];
  }
  size_t close = 0;
  for (size_t i = frames.size() - n; i < frames.size(); ++i)
    if ((frames[i].position - m).norm() < 0.05) close++;
  if (close * 10 < n * 8) return false;  // >= 80 % of them agree
  median = frames.back();
  median.position = m;
  median.has_velocity = false;
  return true;
}

// median of the latest (<= 15) rejected yaw innovations, if >= 5 and >= 80 % lie within yaw_reset_spread of it
bool Ekf2::consistentYaw(double& median) const {
  const size_t n = std::min<size_t>(yaw_rejected_.size(), 15);
  if (n < 5) return false;
  std::vector<double> v(yaw_rejected_.end() - static_cast<long>(n), yaw_rejected_.end());
  const double ref = v.back();
  for (double& x : v) x = ref + wrapPi(x - ref);  // unwrap around the newest (no jump across +-pi)
  std::vector<double> sorted = v;
  std::nth_element(sorted.begin(), sorted.begin() + static_cast<long>(n / 2), sorted.end());
  const double m = sorted[n / 2];
  size_t close = 0;
  for (double x : v)
    if (std::fabs(x - m) < prm_.lifecycle.yaw_reset_spread) close++;
  if (close * 10 < n * 8) return false;
  median = wrapPi(m);
  return true;
}

// rotate the attitude about the world z by the median innovation (the same global error the updates inject); the yaw
// variance from the camera, its cross-covariances cleared (ekf2 resetQuatStateYaw)
void Ekf2::resetYaw(double delta, double r_yaw) {
  q_ = (quatExp(Vec3(0.0, 0.0, delta)) * q_).normalized();
  P_.row(kAtt + 2).setZero();
  P_.col(kAtt + 2).setZero();
  P_(kAtt + 2, kAtt + 2) = 4.0 * r_yaw;
  t_first_yaw_reject_ = -1.0;
  yaw_rejected_.clear();
  counters_.yaw_resets++;
  resetOutput();
}

// Position (and, after a LOST track, velocity) reset to the camera; attitude and biases kept, cross-covariances
// cleared (ekf2 resetHorizontalPositionTo / resetVelocityTo). keep_velocity: the rejection-timeout reset (the IMU
// velocity is still good; a wide velocity covariance right after a reset would let the next outlier in).
void Ekf2::reacquire(const CameraSample& s, bool keep_velocity) {
  t_first_reject_ = -1.0;
  last_cam_.valid = false;  // no velocity across a reset
  rejected_.clear();
  if (!prm_.lifecycle.reacquire_reset) {
    lost_ = false;
    return;
  }
  p_ = s.position - q_.toRotationMatrix() * kEz * prm_.camera.marker_dz;
  if (!keep_velocity) v_ = s.has_velocity ? s.velocity : Vec3::Zero();
  // position variance from the camera itself (a consistent median of several frames: a few mm), NOT init_pos_sigma:
  // a wide covariance right after a reset opens the gate and lets the next outlier in (found by the fault campaign)
  const CameraParams& c = prm_.camera;
  const Vec3 floor(c.pos_noise_xy * c.pos_noise_xy, c.pos_noise_xy * c.pos_noise_xy, c.pos_noise_z * c.pos_noise_z);
  const double vv = prm_.filter.init_vel_sigma * prm_.filter.init_vel_sigma;
  for (int base : {kPos, kVel}) {
    if (base == kVel && keep_velocity) continue;
    P_.middleRows<3>(base).setZero();
    P_.middleCols<3>(base).setZero();
  }
  for (int i = 0; i < 3; ++i) P_(kPos + i, kPos + i) = 4.0 * std::max(floor(i), s.has_cov ? s.cov(i, i) : 0.0);
  if (!keep_velocity) P_.block<3, 3>(kVel, kVel) = Mat3::Identity() * vv;
  lost_ = false;
  t_last_camera_ = s.t;
  counters_.resets++;
  counters_.cam_pos.fused++;
  resetOutput();
}

// ---------------------------------------------------------------------------------------------- FC attitude
// The flight controller's own roll / pitch (complementary filter at the 1 kHz loop): h = roll(q), pitch(q).
void Ekf2::fuseAttitude(const Event& e) {
  const FcAttitudeParams& c = prm_.fc_attitude;
  const double meas[2] = {e.a, e.b};
  for (int axis = 0; axis < 2; ++axis) {
    auto fn = [axis](const Quat& q) { return eulerFromQuat(q)(axis); };
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, kStates);
    H.block<1, 3>(0, kAtt) = attitudeJacobian(fn);
    Eigen::VectorXd innov(1);
    innov(0) = wrapPi(meas[axis] - fn(q_));
    Eigen::MatrixXd R(1, 1);
    R(0, 0) = c.noise * c.noise;
    fuse(counters_.fc_att, ratio_other_, H, innov, R, c.gate);
  }
}

// ---------------------------------------------------------------------------------------------- gravity
// Accelerometer as a gravity direction while not accelerating (ekf2 EKF2_IMU_CTRL bit 2): h = R' (0,0,g) + ba.
void Ekf2::fuseGravity(const ImuSample& s) {
  const GravityParams& c = prm_.gravity;
  if (std::abs(s.accel.norm() - kGravity) > c.accel_tolerance) return;
  const Mat3 R = q_.toRotationMatrix();
  const Vec3 u(0.0, 0.0, kGravity);
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(3, kStates);
  H.block<3, 3>(0, kAtt) = R.transpose() * skew(u);
  H.block<3, 3>(0, kBa) = Mat3::Identity();
  const Eigen::VectorXd innov = s.accel - (R.transpose() * u + ba_);
  fuse(counters_.gravity, ratio_other_, H, innov, Eigen::MatrixXd::Identity(3, 3) * c.noise * c.noise, c.gate);
}

// ---------------------------------------------------------------------------------------------- ToF
// Downward range along the tilted body axis: h = (p_z + (R mount)_z - z_floor) / (R e_z)_z (ekf2 range fusion).
bool Ekf2::tofActive() const {
  return t_last_tof_ >= 0.0 && t_ - t_last_tof_ <= prm_.tof.valid_timeout;
}

void Ekf2::fuseRange(const Event& e) {
  const TofParams& c = prm_.tof;
  const double range = e.a;
  const Vec3 mount = c.mount;
  const double floor_z = c.z_floor;
  const double pz = p_.z();
  auto h_of = [&mount, floor_z, pz](const Quat& q) {
    const Mat3 R = q.toRotationMatrix();
    return (pz + (R * mount).z() - floor_z) / (R * kEz).z();
  };
  const double cos_tilt = (q_.toRotationMatrix() * kEz).z();
  if (range < c.min_range || range > c.max_range || cos_tilt < std::cos(c.max_tilt)) return;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, kStates);
  H(0, kPos + 2) = 1.0 / cos_tilt;
  constexpr double eps = 1e-6;  // attitude part: central differences (h is not an angle: no wrap)
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = eps;
    H(0, kAtt + i) = (h_of(quatExp(d) * q_) - h_of(quatExp(-d) * q_)) / (2.0 * eps);
  }
  Eigen::VectorXd innov(1);
  innov(0) = range - h_of(q_);
  Eigen::MatrixXd R(1, 1);
  const double sigma = c.noise + c.noise_scale * range;
  R(0, 0) = sigma * sigma;
  // tight gate: a drone flying underneath gives a sudden short range and must be rejected
  if (fuse(counters_.tof, ratio_tof_, H, innov, R, c.gate)) {
    t_last_tof_ = e.t;
    updateInhibition();
  }
}

// ---------------------------------------------------------------------------------------------- baro
// h = p_z + bbaro; the offset is initialised from the first reading (the FC's baro is relative to boot).
void Ekf2::fuseBaro(const Event& e) {
  const BaroParams& c = prm_.baro;
  if (!baro_initialised_) {
    bbaro_ = e.a - p_.z();
    baro_initialised_ = true;
    updateInhibition();
    return;
  }
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, kStates);
  H(0, kPos + 2) = 1.0;
  H(0, kBbaro) = 1.0;
  Eigen::VectorXd innov(1);
  innov(0) = e.a - (p_.z() + bbaro_);
  Eigen::MatrixXd R(1, 1);
  R(0, 0) = c.noise * c.noise;
  fuse(counters_.baro, ratio_other_, H, innov, R, c.gate);
}

}  // namespace ekf_fusion
