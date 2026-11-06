// Maps a desired attitude plus height/heading targets to Pluto/MagisV2 stick values (us).
// Pure Eigen, no ROS. Calibration values come in through StickConfig (no defaults).
//
// Stick conventions (Magis README section 6, altitude hold, aux1 = 1800):
//   roll  + = right side down          pitch + = nose down (flies forward)
//   yaw   + = clockwise seen from above, so an ENU yaw rate w maps to centre - k * w
//   throttle = climb rate (+ = up), with a deadband around centre
//
// Vertical loop: in altitude hold the firmware owns thrust and tracks a climb rate, so the
// height loop here is position -> climb rate:  climb = vz_d + z_kp * (z_d - z_now).
// vz_d is the setpoint's vertical velocity (feedforward); the firmware closes velocity -> thrust.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "dpos_to_rpty/position_controller.hpp"   // kPi, kEpsilon

namespace drone::control
{

struct StickConfig
{
  double center_us;            // stick centre
  double min_us;               // lowest stick value sent
  double max_us;               // highest stick value sent
  double tilt_us_per_deg;      // roll/pitch stick per degree of tilt
  double max_tilt_deg;         // tilt clamp (linear region of the firmware map)
  double yaw_us_per_radps;     // yaw stick per rad/s of turn rate
  double yaw_kp;               // 1/s: turn rate per rad of heading error
  double max_yaw_rate_radps;   // turn-rate clamp
  double climb_us_per_mps;     // throttle stick per m/s of climb rate
  double climb_min_offset_us;  // smallest offset that leaves the firmware deadband
  double climb_deadband_mps;   // below this commanded climb rate, send centre
  double z_kp;                 // 1/s: climb rate per m of height error
  double max_climb_mps;        // climb-rate clamp
};

struct Sticks
{
  double roll_us, pitch_us, throttle_us, yaw_us;          // what is sent
  double roll_deg, pitch_deg, climb_mps, yaw_rate_radps;  // why (for logging)
};

inline void validate(const StickConfig & c)
{
  auto req = [](bool ok, const std::string & what) {
      if (!ok) {throw std::invalid_argument("invalid stick config: " + what);}
    };
  req(std::isfinite(c.min_us) && std::isfinite(c.max_us) && c.min_us < c.max_us,
    "min_us must be < max_us");
  // rpty treats 0 as "release this channel": a commanded value must never reach it.
  req(c.min_us > 0.0, "min_us must be > 0 (0 means 'release' on rpty)");
  req(c.center_us > c.min_us && c.center_us < c.max_us,
    "center_us must lie between min_us and max_us");
  req(c.tilt_us_per_deg > 0.0, "tilt_us_per_deg must be > 0");
  req(c.max_tilt_deg > 0.0 && c.max_tilt_deg < 90.0, "max_tilt_deg must be in (0, 90)");
  req(c.yaw_us_per_radps > 0.0 && c.yaw_kp >= 0.0 && c.max_yaw_rate_radps > 0.0,
    "yaw values must be positive");
  req(c.climb_us_per_mps > 0.0 && c.climb_min_offset_us >= 0.0 && c.climb_deadband_mps >= 0.0,
    "climb values must be positive");
  req(c.z_kp >= 0.0 && c.max_climb_mps > 0.0, "z_kp must be >= 0 and max_climb_mps > 0");
}

inline double wrap_pi(double a) {return std::atan2(std::sin(a), std::cos(a));}

// R_d: desired attitude (body -> world, ENU). yaw_now: current heading [rad, ENU].
// vz_d: setpoint vertical velocity [m/s, up], pass 0 for no climb feedforward.
inline Sticks compute_sticks(
  const Eigen::Matrix3d & R_d, double yaw_now, double z_now, double z_d, double vz_d,
  double yaw_d, const StickConfig & c)
{
  if (!R_d.allFinite() || !std::isfinite(yaw_now) || !std::isfinite(z_now) ||
    !std::isfinite(z_d) || !std::isfinite(vz_d) || !std::isfinite(yaw_d))
  {
    throw std::invalid_argument("non-finite input (NaN or Inf)");
  }
  // OK TO HARDCODE: unit conversion.
  const double rad_to_deg = 180.0 / kPi;

  // Desired thrust direction in the CURRENT heading frame (the firmware applies
  // roll/pitch relative to the nose when aux1 = 1800).
  const Eigen::Vector3d r3 = R_d.col(2);
  if (r3.z() <= kEpsilon) {throw std::runtime_error("desired thrust does not point up");}
  const double cy = std::cos(yaw_now);
  const double sy = std::sin(yaw_now);
  const double forward = cy * r3.x() + sy * r3.y();
  const double left = -sy * r3.x() + cy * r3.y();

  Sticks s{};
  s.pitch_deg = std::clamp(std::atan2(forward, r3.z()) * rad_to_deg, -c.max_tilt_deg, c.max_tilt_deg);
  s.roll_deg = std::clamp(std::atan2(-left, r3.z()) * rad_to_deg, -c.max_tilt_deg, c.max_tilt_deg);
  s.yaw_rate_radps = std::clamp(
    c.yaw_kp * wrap_pi(yaw_d - yaw_now), -c.max_yaw_rate_radps, c.max_yaw_rate_radps);
  s.climb_mps = std::clamp(vz_d + c.z_kp * (z_d - z_now), -c.max_climb_mps, c.max_climb_mps);

  auto clamp_us = [&c](double v) {return std::clamp(v, c.min_us, c.max_us);};
  s.roll_us = clamp_us(c.center_us + c.tilt_us_per_deg * s.roll_deg);
  s.pitch_us = clamp_us(c.center_us + c.tilt_us_per_deg * s.pitch_deg);
  s.yaw_us = clamp_us(c.center_us - c.yaw_us_per_radps * s.yaw_rate_radps);
  if (std::abs(s.climb_mps) < c.climb_deadband_mps) {
    s.throttle_us = c.center_us;
  } else {
    const double offset = std::max(c.climb_min_offset_us, c.climb_us_per_mps * std::abs(s.climb_mps));
    s.throttle_us = clamp_us(c.center_us + std::copysign(offset, s.climb_mps));
  }
  return s;
}

}  // namespace drone::control
