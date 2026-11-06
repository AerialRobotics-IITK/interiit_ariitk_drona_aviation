// Geometric (SE(3)) position controller: Lee et al. / Mellinger & Kumar.
// Header-only, pure Eigen, no ROS. Every tunable value arrives through Config;
// nothing here has a default, so a Config must always be filled explicitly.
//
// Conventions (fixed by the maths, not tunable):
//   world frame: z UP (ROS ENU)     body frame: z along thrust (ROS FLU)
//   attitude R maps body -> world; its columns are the body axes in world coordinates.
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace drone::control
{

// OK TO HARDCODE: "up" in an ENU world frame is a definition, not a tuning value.
inline const Eigen::Vector3d kUp(0.0, 0.0, 1.0);

// OK TO HARDCODE: numerical guard against dividing by ~0. Not a physical or tuning value.
inline constexpr double kEpsilon = 1e-9;

// OK TO HARDCODE: mathematical constant (std::numbers::pi is C++20; Foxy builds with C++17).
inline constexpr double kPi = 3.14159265358979323846;

// All tunable values. Filled from ROS parameters by the node. No defaults on purpose.
struct Config
{
  double mass_kg;          // measured take-off mass incl. battery and payload
  double gravity_mps2;     // local gravitational acceleration
  Eigen::Vector3d kp;      // position gain per axis [x, y, z], N/m
  Eigen::Vector3d kv;      // velocity gain per axis [x, y, z], N/(m/s)
  Eigen::Vector3d ka;      // acceleration gain per axis [x, y, z], N/(m/s^2); 0 = measured
                           // acceleration is not fed back (classic Lee controller)
  double min_thrust_n;     // lower thrust bound sent to the vehicle
  double max_thrust_n;     // total maximum thrust of all motors
  double max_tilt_rad;     // maximum allowed tilt of the thrust vector from vertical
};

struct State
{
  Eigen::Vector3d position;   // world frame, m
  Eigen::Vector3d velocity;   // world frame, m/s
  Eigen::Matrix3d attitude;   // body -> world
  // world frame, m/s^2, kinematic (gravity NOT included; hovering = 0). Only used when ka != 0.
  // OK TO HARDCODE: zero means "no measurement", which is only valid with ka = 0 (the node checks).
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
};

struct Setpoint
{
  Eigen::Vector3d position;      // world frame, m
  Eigen::Vector3d velocity;      // world frame, m/s
  Eigen::Vector3d acceleration;  // world frame, m/s^2 (feedforward)
  double yaw_rad;                // heading about world z
};

struct Command
{
  double thrust_n{0.0};                                      // along body z
  Eigen::Matrix3d attitude{Eigen::Matrix3d::Identity()};     // desired body -> world
  Eigen::Vector3d euler_rpy{Eigen::Vector3d::Zero()};        // roll, pitch, yaw [rad]
  Eigen::Vector3d position_error{Eigen::Vector3d::Zero()};   // e_r, for logging
  bool tilt_limited{false};                                  // max_tilt_rad was applied
  bool thrust_saturated{false};                              // thrust hit min or max
};

// Rejects physically meaningless configurations before they reach the vehicle.
inline void validate(const Config & c)
{
  auto require = [](bool ok, const std::string & what) {
      if (!ok) {throw std::invalid_argument("invalid config: " + what);}
    };
  require(std::isfinite(c.mass_kg) && c.mass_kg > 0.0, "mass_kg must be > 0");
  require(std::isfinite(c.gravity_mps2) && c.gravity_mps2 > 0.0, "gravity_mps2 must be > 0");
  require(c.kp.allFinite() && (c.kp.array() >= 0.0).all(), "kp must be finite and >= 0");
  require(c.kv.allFinite() && (c.kv.array() >= 0.0).all(), "kv must be finite and >= 0");
  require(c.ka.allFinite() && (c.ka.array() >= 0.0).all(), "ka must be finite and >= 0");
  require(std::isfinite(c.min_thrust_n) && c.min_thrust_n >= 0.0, "min_thrust_n must be >= 0");
  require(std::isfinite(c.max_thrust_n) && c.max_thrust_n > c.min_thrust_n,
    "max_thrust_n must be > min_thrust_n");
  require(c.max_thrust_n > c.mass_kg * c.gravity_mps2,
    "max_thrust_n must exceed hover thrust (mass_kg * gravity_mps2)");
  require(std::isfinite(c.max_tilt_rad) && c.max_tilt_rad > 0.0 &&
    c.max_tilt_rad < kPi / 2.0, "max_tilt must be in (0, 90) degrees");
}

// Z-Y-X Euler angles. Roll and pitch come from the THIRD ROW of R.
// OK TO HARDCODE: these formulas follow from the definition R = Rz(yaw) Ry(pitch) Rx(roll).
inline Eigen::Vector3d euler_from_rotmat(const Eigen::Matrix3d & R)
{
  const double roll = std::atan2(R(2, 1), R(2, 2));
  const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));  // clamp guards rounding
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Eigen::Vector3d(roll, pitch, yaw);
}

inline Command compute(const State & s, const Setpoint & sp, const Config & c)
{
  if (!s.position.allFinite() || !s.velocity.allFinite() || !s.attitude.allFinite() ||
    !s.acceleration.allFinite() || !sp.position.allFinite() || !sp.velocity.allFinite() || !sp.acceleration.allFinite() ||
    !std::isfinite(sp.yaw_rad))
  {
    throw std::invalid_argument("non-finite input (NaN or Inf)");
  }

  Command cmd;

  // Step 1: translational errors
  const Eigen::Vector3d e_p = s.position - sp.position;
  const Eigen::Vector3d e_v = s.velocity - sp.velocity;
  const Eigen::Vector3d e_a = s.acceleration - sp.acceleration;
  cmd.position_error = e_p;

  // Step 2: desired force = PD (per-axis gains) + acceleration feedback + gravity + feedforward.
  // The ka term acts like extra virtual mass: it resists accelerations the setpoint did not ask
  // for (gusts, prop wash, payload swing). It needs a clean, low-latency acceleration estimate;
  // a heavily filtered one adds phase lag and can destabilise the loop, so raise ka gradually.
  Eigen::Vector3d F = -c.kp.cwiseProduct(e_p) - c.kv.cwiseProduct(e_v) -
    c.ka.cwiseProduct(e_a) + c.mass_kg * c.gravity_mps2 * kUp + c.mass_kg * sp.acceleration;

  // Step 2b: tilt limit. Keep the vertical component, shrink the horizontal one if needed.
  if (F.z() < kEpsilon) {
    throw std::runtime_error("desired force has no upward component; attitude undefined");
  }
  const double horizontal = F.head<2>().norm();
  const double horizontal_max = F.z() * std::tan(c.max_tilt_rad);
  if (horizontal > horizontal_max) {
    F.head<2>() *= horizontal_max / horizontal;
    cmd.tilt_limited = true;
  }

  // Step 3: thrust = component of F along the CURRENT body z-axis, within limits
  const double raw_thrust = F.dot(s.attitude * kUp);
  cmd.thrust_n = std::clamp(raw_thrust, c.min_thrust_n, c.max_thrust_n);
  cmd.thrust_saturated = (raw_thrust != cmd.thrust_n);

  // Step 4: desired attitude R_d = [r1 r2 r3]
  const Eigen::Vector3d r3 = F.normalized();
  const Eigen::Vector3d heading(std::cos(sp.yaw_rad), std::sin(sp.yaw_rad), 0.0);
  const Eigen::Vector3d y_axis = r3.cross(heading);
  const double ny = y_axis.norm();
  if (ny < kEpsilon) {
    throw std::runtime_error("thrust is parallel to the heading; attitude undefined");
  }
  const Eigen::Vector3d r2 = y_axis / ny;
  const Eigen::Vector3d r1 = r2.cross(r3);
  cmd.attitude.col(0) = r1;
  cmd.attitude.col(1) = r2;
  cmd.attitude.col(2) = r3;

  // Step 5: Euler angles (for logging or an Euler-angle inner loop)
  cmd.euler_rpy = euler_from_rotmat(cmd.attitude);
  return cmd;
}

}  // namespace drone::control
