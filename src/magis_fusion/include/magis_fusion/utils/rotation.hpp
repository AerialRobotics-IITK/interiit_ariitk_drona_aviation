// Rotation maths of the filter (no ROS). q rotates body FLU vectors into the world ENU frame: v_w = R(q) v_b.
// Attitude errors are GLOBAL (world-frame) rotation vectors, exactly as in PX4 ekf2 (derivation.py):
//   q_true = Exp(dtheta) * q_estimate.
// PX4 works in NED / FRD; the same physics in ENU / FLU only changes signs: gravity is (0, 0, -9.80665) and an
// accelerometer at rest reads +9.81 on body z.
#pragma once

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

constexpr double kGravity = 9.80665;                  // m/s^2
inline Vec3 gravityWorld() { return Vec3(0.0, 0.0, -kGravity); }

// [v]x such that skew(v) * w = v x w
Mat3 skew(const Vec3& v);

// rotation vector (axis * angle, rad) -> unit quaternion, exact (series near zero)
Quat quatExp(const Vec3& rv);

// unit quaternion -> rotation vector (inverse of quatExp)
Vec3 quatLog(const Quat& q);

// ZYX Euler angles (roll, pitch, yaw) of q; roll + = right side down, pitch + = nose down, yaw + = CCW (0 = east)
Vec3 eulerFromQuat(const Quat& q);
double yawFromQuat(const Quat& q);

// q of R = Rz(yaw) Ry(pitch) Rx(roll)
Quat quatFromEuler(double roll, double pitch, double yaw);

// attitude whose tilt makes the measured specific force f_body point to world up, with the given yaw
// (PX4 ekf2 initialiseTilt)
Quat quatFromAccelYaw(const Vec3& f_body, double yaw);

// angle wrapped to [-pi, pi)
double wrapPi(double a);

}  // namespace magis_fusion
