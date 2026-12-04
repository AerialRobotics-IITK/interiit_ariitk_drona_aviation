// Ekf2: queueing, initialisation, IMU prediction, state inhibition, adaptive horizon and lifecycle.
// Measurement updates are in ekf2_updates.cpp, the output at "now" in ekf2_output.cpp.
#include "ekf_fusion/estimator/ekf2.hpp"

#include <algorithm>
#include <cmath>

#include "ekf_fusion/utils/rotation.hpp"

namespace ekf_fusion {

namespace {
const Vec3 kEz(0.0, 0.0, 1.0);
}  // namespace

Ekf2::Ekf2(const Ekf2Params& params) : prm_(params) {
  active_.setConstant(true);
  horizon_ = prm_.filter.horizon_delay;
  // The horizon can never be shorter than the fixed telemetry delays (or those samples would always be late), nor
  // than one IMU period (the prediction needs the sample after the horizon to interpolate).
  horizon_floor_ = std::max(prm_.filter.horizon_min, prm_.imu.delay + 1.0 / prm_.imu.nominal_rate);
  if (prm_.tof.enabled) horizon_floor_ = std::max(horizon_floor_, prm_.tof.delay + prm_.filter.horizon_margin);
  if (prm_.fc_attitude.enabled)
    horizon_floor_ = std::max(horizon_floor_, prm_.fc_attitude.delay + prm_.filter.horizon_margin);
  if (prm_.baro.enabled) horizon_floor_ = std::max(horizon_floor_, prm_.baro.delay + prm_.filter.horizon_margin);
}

// ============================================================================================ inputs

void Ekf2::addImu(const ImuSample& s_in) {
  ImuSample s = s_in;
  if (last_imu_t_ >= 0.0 && s.t - last_imu_t_ > prm_.imu.restart_gap) restart();
  if (last_imu_t_ >= 0.0 && s.t <= last_imu_t_) {
    // magisros stamps on arrival with the ROS clock; in simulation /clock ticks every 5 ms, so two replies can share
    // a stamp. Keep such a sample 1 ms after the previous one; drop it only if it is really out of order.
    if (last_imu_t_ - s.t > 0.005) {
      counters_.imu_out_of_order++;
      return;
    }
    s.t = last_imu_t_ + 0.001;
    counters_.imu_restamped++;
  }
  if (last_imu_t_ >= 0.0 && s.t - last_imu_t_ > prm_.imu.max_gap) counters_.imu_gaps++;
  imu_.push_back(s);
  last_imu_t_ = s.t;
  last_imu_arrival_ = s.arrival;
  counters_.imu_samples++;
  if (initialised_) outputPredict(s.t, s.gyro, s.accel);
}

void Ekf2::restart() {
  Ekf2 fresh{Ekf2Params(prm_)};
  fresh.counters_ = counters_;
  fresh.counters_.resets++;
  fresh.camera_delays_ = camera_delays_;
  fresh.horizon_ = horizon_;
  *this = std::move(fresh);
}

void Ekf2::addCamera(const CameraSample& s) {
  if (s.arrival > 0.0) trackCameraDelay(s.arrival - s.t);
  const double rl = prm_.camera.rate_limit;
  if (rl > 0.0 && s.t - last_camera_rate_t_ < 1.0 / rl - 1e-6) return;  // a faster camera input: rate_limit
  last_camera_rate_t_ = s.t;
  if (!initialised_) {
    pending_camera_.push_back(s);
    if (pending_camera_.size() > 50) pending_camera_.pop_front();
    return;
  }
  Event e{s.t, 0, Kind::kCamera, s};
  push(e);
}

void Ekf2::addAttitude(const AttitudeSample& s) {
  if (!prm_.fc_attitude.enabled) return;
  Event e{s.t, 0, Kind::kAttitude, CameraSample()};
  e.a = s.roll;
  e.b = s.pitch;
  push(e);
}

void Ekf2::addRange(const RangeSample& s) {
  if (!prm_.tof.enabled || !std::isfinite(s.range)) return;
  Event e{s.t, 0, Kind::kRange, CameraSample()};
  e.a = s.range;
  push(e);
}

void Ekf2::addBaro(const BaroSample& s) {
  if (!prm_.baro.enabled || !std::isfinite(s.altitude)) return;
  Event e{s.t, 0, Kind::kBaro, CameraSample()};
  e.a = s.altitude;
  push(e);
}

void Ekf2::push(Event e) {
  if (!initialised_) return;  // only the camera is kept before init (it initialises the filter)
  if (e.t < t_) {              // older than the horizon: ekf2 drops it too
    switch (e.kind) {
      case Kind::kCamera: counters_.cam_pos.late++; break;
      case Kind::kAttitude: counters_.fc_att.late++; break;
      case Kind::kRange: counters_.tof.late++; break;
      case Kind::kBaro: counters_.baro.late++; break;
    }
    return;
  }
  e.seq = ++seq_;
  events_.push(e);
}

void Ekf2::trackCameraDelay(double delay) {
  const FilterParams& f = prm_.filter;
  camera_delays_.push_back(std::max(delay, 0.0));
  if (camera_delays_.size() > 200) camera_delays_.pop_front();
  if (!f.horizon_adaptive) return;
  // fast attack: a frame later than the current horizon raises it at once (otherwise a sudden latency jump makes every
  // frame late until the next quantile update: E6 showed a 0.3 s output pause); the quantile below relaxes it again
  if (delay + f.horizon_margin > horizon_) horizon_ = std::min(delay + f.horizon_margin, f.horizon_delay);
  if (camera_delays_.size() < 20 || camera_delays_.size() % 10 != 0) return;
  std::vector<double> d(camera_delays_.begin(), camera_delays_.end());
  const size_t k = std::min(d.size() - 1, static_cast<size_t>(f.horizon_quantile * (d.size() - 1) + 0.5));
  std::nth_element(d.begin(), d.begin() + static_cast<long>(k), d.end());
  horizon_ = std::clamp(d[k] + f.horizon_margin, horizon_floor_, f.horizon_delay);
}

// ============================================================================================ main step

void Ekf2::update(double now) {
  if (last_imu_t_ < 0.0) return;
  // Normally the horizon never passes the newest IMU sample (it needs the next one to interpolate). During a real IMU
  // gap (Wi-Fi hiccup, > imu.max_gap) it does advance, with constant velocity (predictStep), so the camera keeps
  // being fused; imu.timeout still declares the filter LOST if the IMU does not come back.
  double t_target = now - horizon_;
  if (t_target <= last_imu_t_ + prm_.imu.max_gap) t_target = std::min(t_target, last_imu_t_);
  if (!initialised_) {
    tryInit(t_target);
    // keep the pre-init IMU buffer bounded
    while (!initialised_ && imu_.size() > static_cast<size_t>(4 * prm_.filter.init_samples + 50)) imu_.pop_front();
    return;
  }
  if (t_target <= t_) return;
  while (!events_.empty() && events_.top().t <= t_target) {
    const Event e = events_.top();
    events_.pop();
    predictTo(e.t);
    switch (e.kind) {
      case Kind::kCamera: fuseCamera(e); break;
      case Kind::kAttitude: fuseAttitude(e); break;
      case Kind::kRange: fuseRange(e); break;
      case Kind::kBaro: fuseBaro(e); break;
    }
  }
  predictTo(t_target);
  updateLifecycle();
  outputCorrect();
  while (imu_.size() > 2 && imu_[1].t <= t_) imu_.pop_front();  // keep one sample at / before the horizon
}

// ============================================================================================ init

void Ekf2::tryInit(double t_target) {
  while (!pending_camera_.empty() && pending_camera_.front().t <= t_target) {
    const CameraSample cam = pending_camera_.front();
    pending_camera_.pop_front();
    // average the last init_samples IMU samples before the frame: the tilt from gravity (ekf2 initialiseTilt)
    std::vector<const ImuSample*> before;
    for (const ImuSample& s : imu_)
      if (s.t <= cam.t) before.push_back(&s);
    if (static_cast<int>(before.size()) < prm_.filter.init_samples) continue;
    Vec3 acc = Vec3::Zero();
    for (size_t i = before.size() - prm_.filter.init_samples; i < before.size(); ++i) acc += before[i]->accel;
    acc /= prm_.filter.init_samples;
    if (std::abs(acc.norm() - kGravity) > 2.0) continue;  // accelerating hard or bad scale: wait

    t_ = cam.t;
    q_ = quatFromAccelYaw(acc, cam.has_yaw ? cam.yaw : 0.0);
    p_ = cam.position - q_.toRotationMatrix() * kEz * prm_.camera.marker_dz;
    v_ = cam.has_velocity ? cam.velocity : Vec3::Zero();
    const FilterParams& f = prm_.filter;
    StateVec d;
    d.segment<2>(kAtt).setConstant(f.init_att_sigma * f.init_att_sigma);
    d(kAtt + 2) = cam.has_yaw ? std::max(cam.var_yaw, prm_.camera.yaw_noise * prm_.camera.yaw_noise) : M_PI * M_PI;
    d.segment<3>(kVel).setConstant(f.init_vel_sigma * f.init_vel_sigma);
    d.segment<3>(kPos).setConstant(f.init_pos_sigma * f.init_pos_sigma);
    d.segment<3>(kBg).setConstant(f.init_gyro_bias_sigma * f.init_gyro_bias_sigma);
    d.segment<3>(kBa).setConstant(f.init_accel_bias_sigma * f.init_accel_bias_sigma);
    d(kBzc) = prm_.camera.z_bias_init * prm_.camera.z_bias_init;
    d(kBbaro) = prm_.baro.noise * prm_.baro.noise;
    P_ = d.asDiagonal();
    initialised_ = true;
    t_last_camera_ = cam.t;
    updateInhibition();
    for (const CameraSample& c : pending_camera_) push(Event{c.t, 0, Kind::kCamera, c});
    pending_camera_.clear();
    push(Event{cam.t, 0, Kind::kCamera, cam});
    resetOutput();
    return;
  }
}

// ============================================================================================ prediction

void Ekf2::imuAt(double t, Vec3& gyro, Vec3& accel) const {
  // linear interpolation between the snapshot samples; held at the ends and across gaps
  if (imu_.empty()) {
    gyro.setZero();
    accel = Vec3(0.0, 0.0, kGravity);
    return;
  }
  if (t <= imu_.front().t) {
    gyro = imu_.front().gyro;
    accel = imu_.front().accel;
    return;
  }
  const ImuSample* prev = &imu_.front();
  for (const ImuSample& s : imu_) {
    if (s.t >= t) {
      const double dt = s.t - prev->t;
      if (dt <= 0.0 || dt > prm_.imu.max_gap) {
        gyro = prev->gyro;
        accel = prev->accel;
      } else {
        const double w = (t - prev->t) / dt;
        gyro = prev->gyro + w * (s.gyro - prev->gyro);
        accel = prev->accel + w * (s.accel - prev->accel);
      }
      return;
    }
    prev = &s;
  }
  gyro = prev->gyro;
  accel = prev->accel;
}

bool Ekf2::imuGap(double ta, double tb) const {
  // the samples just before ta and just after tb are further apart than imu.max_gap
  double before = -1e18, after = 1e18;
  for (const ImuSample& s : imu_) {
    if (s.t <= ta) before = s.t;
    if (s.t >= tb) {
      after = s.t;
      break;
    }
  }
  return after - before > prm_.imu.max_gap;
}

void Ekf2::predictTo(double t_end) {
  if (t_end <= t_) return;
  // split at every IMU sample time: the midpoint rule is then exact for the piecewise-linear interpolation
  std::vector<double> cuts;
  for (const ImuSample& s : imu_)
    if (s.t > t_ && s.t < t_end) cuts.push_back(s.t);
  cuts.push_back(t_end);
  for (double tb : cuts) {
    predictStep(t_, tb);
    t_ = tb;
  }
}

void Ekf2::predictStep(double ta, double tb) {
  const double dt = tb - ta;
  if (dt <= 0.0) return;
  const ImuParams& c = prm_.imu;
  Vec3 ga, aa, gb, ab;
  imuAt(ta, ga, aa);
  imuAt(tb, gb, ab);
  Vec3 w = 0.5 * (ga + gb) - bg_;  // bias-corrected body rate (midpoint)
  Vec3 f = 0.5 * (aa + ab) - ba_;  // bias-corrected specific force (midpoint)
  const Mat3 R = q_.toRotationMatrix();
  const bool gap = imuGap(ta, tb);
  if (gap) {  // no IMU (Wi-Fi hiccup): a held old sample would be integrated as if true -> constant velocity instead
    w.setZero();
    f = R.transpose() * -gravityWorld();
  }

  // nominal state (ekf2 predictState); the velocity is rotated with the midpoint attitude (second order)
  const Mat3 R_mid = (q_ * quatExp(0.5 * w * dt)).toRotationMatrix();
  const Vec3 a_w = R_mid * f + gravityWorld();
  p_ += v_ * dt + 0.5 * a_w * dt * dt;
  v_ += a_w * dt;
  if (v_.norm() > prm_.filter.vel_limit) v_ *= prm_.filter.vel_limit / v_.norm();
  q_ = (q_ * quatExp(w * dt)).normalized();

  // error-state transition F = I + A dt (global attitude error, ekf2 derivation.py predict_covariance)
  StateMat F = StateMat::Identity();
  const Mat3 Rf = skew(R * f);
  F.block<3, 3>(kAtt, kBg) = -R * dt;                 // d dtheta / d dbg
  F.block<3, 3>(kVel, kAtt) = -Rf * dt;               // d dv / d dtheta
  F.block<3, 3>(kVel, kBa) = -R * dt;                 // d dv / d dba
  F.block<3, 3>(kPos, kVel) = Mat3::Identity() * dt;  // d dp / d dv
  F.block<3, 3>(kPos, kAtt) = -0.5 * Rf * dt * dt;
  F.block<3, 3>(kPos, kBa) = -0.5 * R * dt * dt;

  // process noise. ekf2 uses per-sample sigmas: var = (sigma * dt_imu)^2 per IMU step. Written as a density
  // sigma^2 * dt_imu so that a step split by a measurement time adds the same total noise.
  const double dt_imu = 1.0 / c.nominal_rate;
  const double q_ang = c.gyro_noise * c.gyro_noise * dt_imu * dt;
  // across an IMU gap the motion is unknown: acceleration uncertainty of a hovering quadrotor (~1 m/s^2)
  const double q_vel = gap ? 1.0 * dt : c.accel_noise * c.accel_noise * dt_imu * dt;
  StateMat P = F * P_ * F.transpose();
  // across an IMU gap the yaw rate is unknown too (the drone may keep turning on its last command): random walk on
  // the world-z attitude error, so the camera yaw is not refused by an overconfident frozen yaw
  if (gap) P(kAtt + 2, kAtt + 2) += c.gap_yaw_rate * c.gap_yaw_rate * dt;
  for (int i = 0; i < 3; ++i) {
    P(kAtt + i, kAtt + i) += q_ang;
    P(kVel + i, kVel + i) += q_vel;
    P(kPos + i, kPos + i) += q_vel * dt * dt / 3.0;
    P(kVel + i, kPos + i) += q_vel * dt * 0.5;
    P(kPos + i, kVel + i) += q_vel * dt * 0.5;
    P(kBg + i, kBg + i) += c.gyro_bias_noise * c.gyro_bias_noise * dt;
    P(kBa + i, kBa + i) += c.accel_bias_noise * c.accel_bias_noise * dt;
  }
  P(kBzc, kBzc) += prm_.camera.z_bias_noise * prm_.camera.z_bias_noise * dt;
  P(kBbaro, kBbaro) += prm_.baro.bias_noise * prm_.baro.bias_noise * dt;
  P_ = P;
  conditionCovariance();

  if (prm_.gravity.enabled) {
    for (const ImuSample& s : imu_)
      if (s.t > ta && s.t <= tb) fuseGravity(s);
  }
}

void Ekf2::conditionCovariance() {
  // symmetric, inhibited states without covariance, every variance >= var_min (ekf2 constrainStateVariances)
  P_ = 0.5 * (P_ + P_.transpose()).eval();
  for (int i = 0; i < kStates; ++i) {
    if (!active_(i)) {
      P_.row(i).setZero();
      P_.col(i).setZero();
    } else if (P_(i, i) < prm_.filter.var_min) {
      P_(i, i) = prm_.filter.var_min;
    }
  }
}

void Ekf2::updateInhibition() {
  // a state that is not observable keeps its value, has no covariance and gets no correction
  Eigen::Matrix<bool, kStates, 1> act;
  act.setConstant(true);
  act(kBzc) = prm_.camera.use_z_bias && tofActive();  // camera z bias: only against the ToF
  act(kBbaro) = prm_.baro.enabled && baro_initialised_;
  if (act(kBzc) && !active_(kBzc)) P_(kBzc, kBzc) = prm_.camera.z_bias_init * prm_.camera.z_bias_init;
  if (act(kBbaro) && !active_(kBbaro)) P_(kBbaro, kBbaro) = prm_.baro.noise * prm_.baro.noise;
  active_ = act;
}

// ============================================================================================ lifecycle

void Ekf2::updateLifecycle() {
  updateInhibition();
  if (t_last_camera_ >= 0.0 && t_ - t_last_camera_ > prm_.lifecycle.coast_time) lost_ = true;
}

double Ekf2::cameraAge(double now) const {
  if (t_last_camera_ < 0.0) return 1e9;
  return std::max(0.0, now - t_last_camera_ - horizon_);
}

Status Ekf2::status(double now) const {
  if (!initialised_) return Status::kInit;
  if (last_imu_arrival_ < 0.0) return Status::kLost;
  if (lost_) return Status::kLost;
  const double age = cameraAge(now);
  if (now - last_imu_arrival_ > prm_.imu.timeout) {
    // IMU silent (Wi-Fi stall of the drone's TCP link; the camera is not affected): update() already runs on
    // constant velocity + camera through the gap, so keep publishing while the camera is fresh, up to
    // imu.camera_only_time. COASTING = degraded but published.
    return cameraOnly(now) ? Status::kCoasting : Status::kLost;
  }
  if (age > prm_.lifecycle.coast_time) return Status::kLost;
  if (age > prm_.lifecycle.coast_warn) return Status::kCoasting;
  return Status::kTracking;
}

bool Ekf2::cameraOnly(double now) const {
  if (!initialised_ || lost_ || last_imu_arrival_ < 0.0) return false;
  const double silent = now - last_imu_arrival_;
  return silent > prm_.imu.timeout && silent <= prm_.imu.camera_only_time &&
         cameraAge(now) <= prm_.lifecycle.coast_warn;
}

Diagnostics Ekf2::diagnostics(double now) const {
  Diagnostics d;
  d.status = status(now);
  d.counters = counters_;
  d.gyro_bias = bg_;
  d.accel_bias = ba_;
  d.cam_z_bias = bzc_;
  d.baro_offset = bbaro_;
  d.pos_sigma = std::sqrt(P_.diagonal().segment<3>(kPos).maxCoeff());
  d.att_sigma_deg = std::sqrt(P_.diagonal().segment<3>(kAtt).maxCoeff()) * 180.0 / M_PI;
  d.horizon = horizon_;
  d.camera_age = cameraAge(now);
  d.tof_active = tofActive();
  d.test_ratio_cam = ratio_cam_;
  d.test_ratio_tof = ratio_tof_;
  d.test_ratio_yaw = ratio_yaw_;
  d.test_ratio_vel = ratio_vel_;
  return d;
}

}  // namespace ekf_fusion
