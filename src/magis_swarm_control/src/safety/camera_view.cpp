#include "magis_swarm_control/safety/camera_view.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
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
    e.nxy = std::hypot(n.x(), n.y());
    e.ok = e.nxy >= MIN_NXY;
    if (e.ok) e.nh = Vec3(n.x() / e.nxy, n.y() / e.nxy, 0.0);
    edges_[i] = e;
    any = any || e.ok;
  }
  valid_ = any;
}

// d3 = perpendicular distance to the plane (positive inside); moving horizontally by s along the outward horizontal direction changes the
// plane equation by s * |n_xy|, so the horizontal distance to the plane at p's height is d3 / |n_xy|
double CameraView::edgeDepth(const Edge& e, const Vec3& p) const { return -e.n.dot(p - c_) / e.nxy; }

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

}  // namespace magis_swarm_control
