// Acceleration from odometry. nav_msgs/Odometry carries pose and twist but NO acceleration,
// so we differentiate the (world-frame) velocity between consecutive messages and low-pass
// the result. Pure Eigen, no ROS. Tuning values come in through AccelEstimatorConfig.
//
// Timing uses the odometry header stamps, not the arrival time, so network jitter and
// executor delays do not show up as fake acceleration.
#pragma once

#include <Eigen/Dense>

#include <cmath>
#include <stdexcept>
#include <string>

#include "dpos_to_rpty/position_controller.hpp"   // kPi, kEpsilon

namespace drone::control
{

struct AccelEstimatorConfig
{
  double cutoff_hz;   // first-order low-pass cutoff on the differentiated velocity
  double max_gap_s;   // a larger gap between stamps restarts the estimate (dropouts, resets)
};

inline void validate(const AccelEstimatorConfig & c)
{
  if (!std::isfinite(c.cutoff_hz) || c.cutoff_hz <= 0.0) {
    throw std::invalid_argument("invalid accel estimator config: cutoff_hz must be > 0");
  }
  if (!std::isfinite(c.max_gap_s) || c.max_gap_s <= 0.0) {
    throw std::invalid_argument("invalid accel estimator config: max_gap_s must be > 0");
  }
}

// Velocity in the world frame, whatever frame the odometry twist was given in.
inline Eigen::Vector3d world_velocity(
  const Eigen::Matrix3d & R_body_to_world, const Eigen::Vector3d & v, bool v_in_body_frame)
{
  return v_in_body_frame ? Eigen::Vector3d(R_body_to_world * v) : v;
}

class VelocityDifferentiator
{
public:
  explicit VelocityDifferentiator(const AccelEstimatorConfig & c)
  : cfg_(c)
  {
    validate(cfg_);
    // OK TO HARDCODE: time constant of a first-order low-pass, tau = 1 / (2 pi fc).
    tau_s_ = 1.0 / (2.0 * kPi * cfg_.cutoff_hz);
  }

  // Feed one sample. t_s: message stamp [s]; v: world-frame velocity [m/s].
  // Returns true when acceleration() holds a usable estimate.
  bool update(double t_s, const Eigen::Vector3d & v)
  {
    if (!std::isfinite(t_s) || !v.allFinite()) {
      reset();
      return false;
    }
    if (!has_prev_) {
      store(t_s, v);
      return false;
    }
    const double dt = t_s - t_prev_;
    if (dt <= kEpsilon) {
      // Duplicate or out-of-order stamp (e.g. two publishers, sim pause): skip it.
      return valid_;
    }
    if (dt > cfg_.max_gap_s) {
      // Too long since the last sample: (v - v_prev) / dt would not be an acceleration.
      reset();
      store(t_s, v);
      return false;
    }
    const Eigen::Vector3d raw = (v - v_prev_) / dt;
    if (!valid_) {
      accel_ = raw;                              // seed: no history to filter against
    } else {
      const double alpha = dt / (dt + tau_s_);   // exact for any dt, so irregular rates are fine
      accel_ += alpha * (raw - accel_);
    }
    valid_ = true;
    store(t_s, v);
    return true;
  }

  void reset()
  {
    has_prev_ = false;
    valid_ = false;
    accel_.setZero();
  }

  bool valid() const {return valid_;}
  const Eigen::Vector3d & acceleration() const {return accel_;}

private:
  void store(double t_s, const Eigen::Vector3d & v)
  {
    t_prev_ = t_s;
    v_prev_ = v;
    has_prev_ = true;
  }

  AccelEstimatorConfig cfg_;
  double tau_s_{0.0};
  bool has_prev_{false};
  bool valid_{false};
  double t_prev_{0.0};
  Eigen::Vector3d v_prev_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d accel_{Eigen::Vector3d::Zero()};
};

}  // namespace drone::control
