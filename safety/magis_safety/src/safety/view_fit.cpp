#include "magis_swarm_control/safety/view_fit.hpp"

namespace magis_swarm_control {

Vec3 pullIntoView(const CameraView& view, const Vec3& p, double inside) {
  if (!view.valid()) return p;
  Vec3 q = p;
  Vec3 best = p;
  double best_depth = view.depth(p);
  // step straight in through the nearest edge; near a corner the next edge is handled by the next step
  for (int it = 0; it < 20; ++it) {
    Vec3 out = Vec3::Zero();
    const double d = view.depth(q, &out);
    if (d > best_depth) {
      best_depth = d;
      best = q;
    }
    if (d >= inside - 1e-6) return q;
    if (out.head<2>().norm() < 1e-9) break;
    q.head<2>() -= out.head<2>().normalized() * (inside - d + 1e-4);
  }
  return view.depth(q) > best_depth ? q : best;
}

bool clearOfViewEdge(const CameraView& view, const Vec3& p, double inside) {
  return !view.valid() || view.depth(p) >= inside - 1e-6;
}

std::vector<int> slotsNearViewEdge(const CameraView& view, const std::vector<Vec3>& slots, double inside) {
  std::vector<int> bad;
  if (!view.valid()) return bad;
  for (size_t i = 0; i < slots.size(); ++i)
    if (!clearOfViewEdge(view, slots[i], inside)) bad.push_back(static_cast<int>(i));
  return bad;
}

}  // namespace magis_swarm_control
