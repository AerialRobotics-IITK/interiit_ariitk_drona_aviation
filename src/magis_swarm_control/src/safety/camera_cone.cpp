#include "magis_swarm_control/safety/camera_cone.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double RESTORE_RATE = 1.0;    // 1/s, speed pushing a drone back in per metre it is closer than stop_margin
constexpr double RESTORE_MAX = 0.30;    // m/s, largest push-back speed
}  // namespace

// the vertex is above the middle of the arena at apex_z, the base is a circle of base_radius at base_z
CameraCone::CameraCone(const CameraConeParams& params, const ArenaBounds& arena) : p_(params) {
  apex_ = Vec3(0.5 * (arena.min.x() + arena.max.x()), 0.5 * (arena.min.y() + arena.max.y()), p_.apex_z);
  height_ = std::max(1e-6, apex_.z() - p_.base_z);
  const double slant = std::hypot(p_.base_radius, height_);
  cos_a_ = height_ / slant;
  sin_a_ = p_.base_radius / slant;
}

double CameraCone::radiusAt(double z) const { return p_.base_radius * (apex_.z() - z) / height_; }

// d = (radius of the cone at this height - radial distance) * cos(half angle); the outward normal tilts up by the half angle
double CameraCone::depth(const Vec3& p, Vec3* outward_normal) const {
  const double dx = p.x() - apex_.x(), dy = p.y() - apex_.y();
  const double r = std::hypot(dx, dy);
  if (outward_normal) {
    const double rx = r > 1e-6 ? dx / r : 1.0, ry = r > 1e-6 ? dy / r : 0.0;
    *outward_normal = Vec3(cos_a_ * rx, cos_a_ * ry, sin_a_);
  }
  return (radiusAt(p.z()) - r) * cos_a_;
}

// the largest outward speed u from which a stop (lag + deceleration) still ends stop_margin inside the surface
Vec3 CameraCone::limit(const Vec3& p, const Vec3& v, bool* limited, double* depth_out) const {
  Vec3 n;
  const double d = depth(p, &n);
  if (depth_out) *depth_out = d;
  if (limited) *limited = false;
  const double out = v.dot(n);   // outward speed
  if (out <= 0.0 && d >= p_.stop_margin) return v;   // moving inward or along the surface, well inside
  double u_max;
  if (d >= p_.stop_margin) {
    const double aL = p_.a_brake * p_.lag;
    u_max = -aL + std::sqrt(aL * aL + 2.0 * p_.a_brake * (d - p_.stop_margin));
  } else {
    u_max = -std::min(RESTORE_MAX, RESTORE_RATE * (p_.stop_margin - d));   // too close or outside: push back in
  }
  if (out <= u_max) return v;
  if (limited) *limited = true;
  return v - (out - u_max) * n;
}

}  // namespace magis_swarm_control
