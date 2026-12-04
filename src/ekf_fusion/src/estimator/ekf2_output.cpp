// Ekf2 output at "now". The EKF state lives at the delayed horizon; two ways to bring it to the present:
//   reintegrate (default): the horizon state integrated over the buffered IMU samples up to now on every output.
//                exactly the EKF's own prediction; it moves by the size of each correction (mm).
//   predictor:   ekf2's output predictor (output_predictor.cpp, Khosravian et al. 2015): a second strapdown
//                integration at the newest IMU sample, pulled towards the delayed EKF state with time constants
//                tau_vel / tau_pos (and an attitude gain from the delay). Smooth, but adds its own tracking error.
//                PX4 uses it because a flight controller cannot afford the re-integration; a PC can.
// docs/RESULTS.md compares the two on the simulation recordings.
#include <algorithm>
#include <cmath>

#include "ekf_fusion/estimator/ekf2.hpp"
#include "ekf_fusion/utils/rotation.hpp"

namespace ekf_fusion {

// output state := EKF state at the horizon, then integrated over the buffered IMU samples up to the newest
void Ekf2::resetOutput() {
  out_t_ = t_;
  out_q_ = q_;
  out_v_ = v_;
  out_p_ = p_;
  out_buf_.clear();
  out_buf_.push_back({t_, q_, v_, p_});
  out_dang_corr_.setZero();
  out_vel_integ_.setZero();
  out_pos_integ_.setZero();
  out_last_corr_t_ = -1.0;
  imuAt(t_, out_last_gyro_, out_last_accel_);
  out_have_imu_ = !imu_.empty();
  for (const ImuSample& s : imu_)
    if (s.t > t_) outputPredict(s.t, s.gyro, s.accel);
}

// ekf2 OutputPredictor::calculateOutputStates: strapdown at the newest IMU time with the EKF biases plus the attitude
// correction; midpoint of the previous and this sample.
void Ekf2::outputPredict(double t, const Vec3& gyro, const Vec3& accel) {
  if (out_t_ < 0.0 || t <= out_t_) return;
  const double dt = t - out_t_;
  Vec3 g0 = out_have_imu_ ? out_last_gyro_ : gyro;
  Vec3 a0 = out_have_imu_ ? out_last_accel_ : accel;
  if (dt > prm_.imu.max_gap) {
    g0 = gyro;
    a0 = accel;
  }
  const Vec3 w = 0.5 * (g0 + gyro) - bg_;
  const Vec3 f = 0.5 * (a0 + accel) - ba_;
  const Vec3 a_w = (out_q_ * quatExp(0.5 * w * dt)).toRotationMatrix() * f + gravityWorld();
  out_p_ += out_v_ * dt + 0.5 * a_w * dt * dt;
  out_v_ += a_w * dt;
  out_q_ = (out_q_ * quatExp(w * dt + out_dang_corr_)).normalized();
  out_t_ = t;
  out_last_gyro_ = gyro;
  out_last_accel_ = accel;
  out_have_imu_ = true;
  out_buf_.push_back({t, out_q_, out_v_, out_p_});
}

// ekf2 OutputPredictor::correctOutputStates: compare the output history at the horizon time with the EKF state and
// pull the whole history (and the current output) towards it. ekf2 corrects once per EKF step (one IMU period);
// update() may run more or less often, so the correction is scaled by k = horizon time advanced / IMU period.
void Ekf2::outputCorrect() {
  while (out_buf_.size() > 1 && out_buf_[1].t <= t_) out_buf_.pop_front();
  if (out_buf_.empty()) return;
  OutSample s0 = out_buf_.front();
  if (out_buf_.size() > 1 && s0.t < t_ && t_ < out_buf_[1].t) {  // interpolate v, p to the exact horizon time
    const OutSample& s1 = out_buf_[1];
    const double w = (t_ - s0.t) / (s1.t - s0.t);
    s0.v += w * (s1.v - s0.v);
    s0.p += w * (s1.p - s0.p);
  }
  const FilterParams& c = prm_.filter;
  const double dt_imu = 1.0 / prm_.imu.nominal_rate;
  const double dt_corr = out_last_corr_t_ >= 0.0 ? t_ - out_last_corr_t_ : dt_imu;
  out_last_corr_t_ = t_;
  if (dt_corr <= 0.0) return;
  const double k = std::min(dt_corr / dt_imu, 10.0);
  const double delay = std::max(out_t_ - t_, dt_imu);
  const double att_gain = 0.5 * dt_imu / delay;  // applied on every IMU step of the output integration
  out_dang_corr_ = quatLog(s0.q.conjugate() * q_) * att_gain;  // body-frame rotation output -> EKF
  const double vel_gain = dt_imu / std::clamp(c.output_tau_vel, dt_imu, 10.0);
  const double pos_gain = dt_imu / std::clamp(c.output_tau_pos, dt_imu, 10.0);
  const Vec3 vel_err = v_ - s0.v, pos_err = p_ - s0.p;
  out_vel_integ_ += k * vel_err;
  out_pos_integ_ += k * pos_err;
  const Vec3 vel_corr = k * (vel_err * vel_gain + out_vel_integ_ * vel_gain * vel_gain * 0.1);
  const Vec3 pos_corr = k * (pos_err * pos_gain + out_pos_integ_ * pos_gain * pos_gain * 0.1);
  for (OutSample& o : out_buf_) {
    o.v += vel_corr;
    o.p += pos_corr;
  }
  out_v_ += vel_corr;
  out_p_ += pos_corr;
}

// the horizon state integrated over the buffered IMU samples to `now` (strapdown only, no covariance)
void Ekf2::reintegrate(double now, Quat& q, Vec3& v, Vec3& p) const {
  q = q_;
  v = v_;
  p = p_;
  double t = t_;
  // with IMU up to the newest sample (+ max_gap of holding), then constant velocity (IMU gap: see Ekf2::update)
  const double end = std::min(now, last_imu_t_ + prm_.imu.max_gap);
  std::vector<double> cuts;
  for (const ImuSample& s : imu_)
    if (s.t > t && s.t < end) cuts.push_back(s.t);
  cuts.push_back(end);
  for (double tb : cuts) {
    const double dt = tb - t;
    if (dt <= 0.0) continue;
    Vec3 ga, aa, gb, ab;
    imuAt(t, ga, aa);
    imuAt(tb, gb, ab);
    const Vec3 w = 0.5 * (ga + gb) - bg_;
    const Vec3 f = 0.5 * (aa + ab) - ba_;
    const Vec3 a_w = (q * quatExp(0.5 * w * dt)).toRotationMatrix() * f + gravityWorld();
    p += v * dt + 0.5 * a_w * dt * dt;
    v += a_w * dt;
    q = (q * quatExp(w * dt)).normalized();
    t = tb;
  }
  if (now > t) p += v * (now - t);  // IMU gap: constant velocity (camera only up to imu.camera_only_time, then LOST)
}

std::optional<Output> Ekf2::output(double now) const {
  const Status st = status(now);
  if (st == Status::kInit || st == Status::kLost || out_t_ < 0.0) return std::nullopt;
  Output o;
  o.t = now;
  o.w = out_last_gyro_ - bg_;
  if (prm_.filter.output_mode == OutputMode::kReintegrate) {
    reintegrate(now, o.q, o.v, o.p);
  } else {  // predictor, extrapolated from its newest sample with the held IMU (<= 0.1 s)
    const double dt = std::clamp(now - out_t_, 0.0, 0.1);
    const Vec3 a_w = out_q_.toRotationMatrix() * (out_last_accel_ - ba_) + gravityWorld();
    o.p = out_p_ + out_v_ * dt + 0.5 * a_w * dt * dt;
    o.v = out_v_ + a_w * dt;
    o.q = (out_q_ * quatExp(o.w * dt)).normalized();
  }
  const Vec3 rpy = eulerFromQuat(o.q);
  o.roll = rpy(0);
  o.pitch = rpy(1);
  o.yaw = rpy(2);
  o.cov_p = P_.block<3, 3>(kPos, kPos);
  o.cov_v = P_.block<3, 3>(kVel, kVel);
  o.cov_att = P_.block<3, 3>(kAtt, kAtt);
  o.var_rate = prm_.imu.gyro_noise * prm_.imu.gyro_noise;
  return o;
}

}  // namespace ekf_fusion
