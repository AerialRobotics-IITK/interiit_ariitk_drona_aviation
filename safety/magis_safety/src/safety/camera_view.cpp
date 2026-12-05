#include "magis_swarm_control/safety/camera_view.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double RESTORE_RATE = 1.0;    // 1/s, speed pushing a drone back in per metre it is closer than stop_margin (the same restoring push the old camera cone used)
constexpr double RESTORE_MAX = 0.30;    // m/s, largest push-back speed of the hard wall
constexpr double MIN_NXY = 0.2;         // an edge plane flatter than this (horizontal part of its unit normal) is not used
}  // namespace

CameraView::CameraView(const CameraViewParams& params) : p_(params) {
  if (!p_.enabled || !p_.pose_loaded || p_.R_wc.size() != 9 || p_.fx <= 0.0 || p_.fy <= 0.0 || p_.width <= 0.0 || p_.height <= 0.0) return;
  c_ = p_.position;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) R_(r, c) = p_.R_wc[static_cast<size_t>(3 * r + c)];
  const double m = std::max(0.0, p_.margin_px);
  const double u0 = m, u1 = p_.width - m, v0 = m, v1 = p_.height - m;
  if (u1 <= u0 || v1 <= v0) return;   // the margin leaves no picture
  auto ray = [&](double u, double v) { return (R_ * Vec3((u - p_.cx) / p_.fx, (v - p_.cy) / p_.fy, 1.0)).normalized(); };
  rays_ = {ray(u0, v0), ray(u1, v0), ray(u1, v1), ray(u0, v1)};   // top-left, top-right, bottom-right, bottom-left of the usable picture
  const Vec3 axis = ray(0.5 * (u0 + u1), 0.5 * (v0 + v1));        // a ray that is surely inside
  bool any = false;
  for (size_t i = 0; i < 4; ++i) {
    Vec3 n = rays_[i].cross(rays_[(i + 1) % 4]);
    if (n.norm() < 1e-9) continue;
    n.normalize();
    if (n.dot(axis) > 0.0) n = -n;                                // the normal points out of the pyramid, away from the inside ray
    Edge e;
    e.n = n;
    e.o = c_;
    e.nxy = std::hypot(n.x(), n.y());
    e.ok = e.nxy >= MIN_NXY;
    if (e.ok) e.nh = Vec3(n.x() / e.nxy, n.y() / e.nxy, 0.0);
    edges_[i] = e;
    any = any || e.ok;
  }
  valid_ = any;
  if (valid_ && p_.box_enabled) {
    const Vec3 dirs[4] = {Vec3::UnitX(), -Vec3::UnitX(), Vec3::UnitY(), -Vec3::UnitY()};
    for (size_t i = 0; i < 4; ++i) {
      Edge e;
      e.nh = dirs[i];
      e.n = Vec3(dirs[i].x(), dirs[i].y(), p_.box_taper).normalized();   // leans inward with height
      e.nxy = std::hypot(e.n.x(), e.n.y());
      e.o = dirs[i] * (i < 2 ? p_.box_half_x : p_.box_half_y);
      e.ok = true;
      edges_[4 + i] = e;
    }
  }
}

// d3 = perpendicular distance to the plane (positive inside); moving horizontally by s along the outward horizontal direction changes the
// plane equation by s * |n_xy|, so the horizontal distance to the plane at p's height is d3 / |n_xy|
double CameraView::edgeDepth(const Edge& e, const Vec3& p) const { return -e.n.dot(p - e.o) / e.nxy; }

double CameraView::depth(const Vec3& p, Vec3* outward) const {
  double best = 1e9;
  Vec3 nh = Vec3::UnitX();
  if (valid_) {
    for (const Edge& e : edges_) {
      if (!e.ok) continue;
      const double d = edgeDepth(e, p);
      if (d < best) { best = d; nh = e.nh; }
    }
  }
  if (outward) *outward = nh;
  return best;
}

Vec3 CameraView::fieldPush(const Vec3& p) const {
  Vec3 push = Vec3::Zero();
  if (!valid_ || p_.field_width <= 0.0 || p_.push_speed <= 0.0) return push;
  for (const Edge& e : edges_) {
    if (!e.ok) continue;
    const double d = edgeDepth(e, p);
    if (d >= p_.field_width) continue;
    const double strength = std::min(1.0, (p_.field_width - d) / p_.field_width);   // 0 at the edge of the zone, 1 at the view's edge and beyond
    push -= e.nh * (p_.push_speed * strength);
  }
  const double norm = push.norm();
  if (norm > p_.push_speed) push *= p_.push_speed / norm;
  const double dz = ceilingDepth(p);   // the ceiling: a downward push, on its own (a drone in a corner near the top gets both)
  if (dz < p_.field_width) push.z() -= p_.push_speed * std::min(1.0, (p_.field_width - dz) / p_.field_width);
  return push;
}

double CameraView::ceilingZ() const {
  return std::min(p_.ceiling_z, c_.z() - std::max(0.0, p_.ceiling_min_below_camera));
}

Vec3 CameraView::limit(const Vec3& p, const Vec3& v, bool* limited, double* depth_out) const {
  Vec3 out = v;
  bool any = false;
  double nearest = 1e9;
  if (valid_) {
    for (const Edge& e : edges_) {
      if (!e.ok) continue;
      const double d = edgeDepth(e, p);
      nearest = std::min(nearest, d);
      const double u = out.dot(e.nh);   // outward speed through this edge
      if (u <= 0.0 && d >= p_.stop_margin) continue;
      double u_max;
      if (d >= p_.stop_margin) {
        const double aL = p_.a_brake * p_.lag;
        u_max = -aL + std::sqrt(aL * aL + 2.0 * p_.a_brake * (d - p_.stop_margin));   // fastest outward speed that still stops in time
      } else {
        u_max = -std::min(RESTORE_MAX, RESTORE_RATE * (p_.stop_margin - d));          // too close or outside: pushed back in
      }
      if (u > u_max) {
        out -= (u - u_max) * e.nh;
        any = true;
      }
    }
    if (ceilingOn()) {   // the top: the same rule on the vertical speed
      const double d = ceilingDepth(p);
      double u_max;
      if (d >= p_.stop_margin) {
        if (out.z() > 0.0) {
          const double aL = p_.a_brake * p_.lag;
          u_max = -aL + std::sqrt(aL * aL + 2.0 * p_.a_brake * (d - p_.stop_margin));
          if (out.z() > u_max) { out.z() = u_max; any = true; }
        }
      } else {
        u_max = -std::min(RESTORE_MAX, RESTORE_RATE * (p_.stop_margin - d));
        if (out.z() > u_max) { out.z() = u_max; any = true; }
      }
    }
  }
  if (limited) *limited = any;
  if (depth_out) *depth_out = nearest;
  return out;
}

std::array<Vec3, 4> CameraView::cornersAt(double z) const {
  std::array<Vec3, 4> out;
  out.fill(Vec3::Zero());
  if (!valid_) return out;
  for (size_t i = 0; i < 4; ++i) {
    if (rays_[i].z() >= -1e-9) return std::array<Vec3, 4>{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};   // not looking down
    out[i] = c_ + rays_[i] * ((z - c_.z()) / rays_[i].z());
  }
  return out;
}

CameraViewGuard::Result CameraViewGuard::apply(double now, const Vec3& position, bool odom_fresh, const Vec3& nominal_velocity) {
  Result r;
  r.velocity = nominal_velocity;
  r.depth = view_->depth(position);
  if (odom_fresh) {   // a stale odometry keeps the clock as it is: the position is not known, ODOM_LOST deals with it
    if (r.depth < 0.0) {
      if (outside_since_ < 0.0) outside_since_ = now;
    } else {
      outside_since_ = -1.0;
    }
  }
  r.outside_for = outside_since_ >= 0.0 ? now - outside_since_ : 0.0;
  const Vec3 origin(p_.origin.size() >= 2 ? p_.origin[0] : 0.0, p_.origin.size() >= 2 ? p_.origin[1] : 0.0, position.z());
  if (!returning_ && odom_fresh && outside_since_ >= 0.0 && r.outside_for >= p_.outside_return_after) {
    returning_ = true;
    start_ = now;
    r.event = Event::RETURN_STARTED;
  }
  Vec3 to = origin - position;
  to.z() = 0.0;
  r.distance_to_origin = to.norm();
  if (returning_ && r.event != Event::RETURN_STARTED) {
    const bool arrived = r.distance_to_origin <= p_.return_tolerance && r.depth >= p_.field_width;
    if (arrived || now - start_ > kReturnTimeout) {
      returning_ = false;
      outside_since_ = -1.0;
      r.event = arrived ? Event::RETURN_DONE : Event::RETURN_TIMEOUT;
    }
  }
  r.returning = returning_;
  if (returning_) {
    if (odom_fresh) {   // the horizontal setpoint flies to the origin; the height stays the mission's
      const double d = r.distance_to_origin;
      const double speed = std::min(p_.return_speed, 0.1 + d);
      const Vec3 v = d > 1e-6 ? Vec3(to / d * speed) : Vec3::Zero();
      r.velocity.x() = v.x();
      r.velocity.y() = v.y();
    }
  } else {
    r.velocity += view_->fieldPush(position);   // the backward force field, once
  }
  return r;
}

}  // namespace magis_swarm_control
