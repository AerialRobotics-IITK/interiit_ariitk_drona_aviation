#pragma once
// Small maths every module needs, written once (header-only). No ROS.

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// keeps x between lo and hi
inline double clamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

// turns any angle into the range -pi to pi
// wrap an angle to [-pi, pi)
inline double wrapPi(double a) {
  const double two_pi = 2.0 * M_PI;
  return std::fmod(std::fmod(a + M_PI, two_pi) + two_pi, two_pi) - M_PI;
}

// shortens a vector to at most this length, same direction
inline Vec3 limitNorm(const Vec3& v, double limit) {
  const double n = v.norm();
  return (n <= limit || n < 1e-9) ? v : Vec3(v * (limit / n));
}

// same, but only the horizontal part is shortened, z is kept
// limits only the x/y part, z untouched
inline Vec3 limitNormXY(const Vec3& v, double limit) {
  const double n = std::hypot(v.x(), v.y());
  if (n <= limit || n < 1e-9) return v;
  const double s = limit / n;
  return Vec3(v.x() * s, v.y() * s, v.z());
}

// heading angle from a quaternion
inline double yawFromQuat(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

// roll and pitch from a quaternion
// ZYX Euler roll and pitch (rad) of an FLU body in ENU: + roll = right side down, + pitch = nose down
inline void rollPitchFromQuat(double x, double y, double z, double w, double& roll, double& pitch) {
  roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  pitch = std::asin(clamp(2.0 * (w * y - z * x), -1.0, 1.0));
}

// total length of a path
inline double pathLength(const Path& path) {
  double l = 0.0;
  for (size_t i = 1; i < path.size(); ++i) l += (path[i] - path[i - 1]).norm();
  return l;
}

// the point at distance s along a path
// point at arc length s (clamped to the ends)
inline Vec3 pointAt(const Path& path, double s) {
  if (path.empty()) return Vec3::Zero();
  if (path.size() == 1 || s <= 0.0) return path.front();
  for (size_t i = 1; i < path.size(); ++i) {
    const double l = (path[i] - path[i - 1]).norm();
    if (s <= l && l > 0.0) return path[i - 1] + (s / l) * (path[i] - path[i - 1]);
    s -= l;
  }
  return path.back();
}

// unit direction of the path at distance s
// unit direction of the segment at arc length s (last non-empty segment past the end)
inline Vec3 directionAt(const Path& path, double s) {
  Vec3 last = Vec3::Zero();
  for (size_t i = 1; i < path.size(); ++i) {
    const double l = (path[i] - path[i - 1]).norm();
    if (l <= 0.0) continue;
    last = (path[i] - path[i - 1]) / l;
    if (s <= l) return last;
    s -= l;
  }
  return last;
}

// shortest distance from a point to a path
inline double distToPath(const Path& path, const Vec3& p) {
  if (path.empty()) return 0.0;
  if (path.size() == 1) return (p - path.front()).norm();
  double best = 1e300;
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec3 ab = path[i] - path[i - 1];
    const double l2 = ab.squaredNorm();
    const double t = l2 == 0.0 ? 0.0 : clamp((p - path[i - 1]).dot(ab) / l2, 0.0, 1.0);
    best = std::min(best, (p - (path[i - 1] + t * ab)).norm());
  }
  return best;
}

// arc length along the path of the point on it closest to p
inline double arcAlongPath(const Path& path, const Vec3& p) {
  if (path.size() < 2) return 0.0;
  double best = 1e300, arc = 0.0, run = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec3 ab = path[i] - path[i - 1];
    const double l = ab.norm(), l2 = ab.squaredNorm();
    const double t = l2 == 0.0 ? 0.0 : clamp((p - path[i - 1]).dot(ab) / l2, 0.0, 1.0);
    const double d = (p - (path[i - 1] + t * ab)).norm();
    if (d < best) {
      best = d;
      arc = run + t * l;
    }
    run += l;
  }
  return arc;
}

// rounds a value to a whole stick value limited to 1000..2000 us
// stick value in us, clamped to 1000..2000 (never 0, which would release the channel)
inline int stick(double us) { return static_cast<int>(std::lround(clamp(us, 1000.0, 2000.0))); }

}  // namespace magis_swarm_control
