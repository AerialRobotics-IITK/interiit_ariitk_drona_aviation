#include "magis_swarm_control/safety/start_spread.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/safety/view_fit.hpp"

namespace magis_swarm_control {

namespace {

double clampTo(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }

std::string marginText(double m, double need) {
  char buf[120];
  std::snprintf(buf, sizeof(buf), "margin %.3f m, needs %.3f m", m, need);
  return buf;
}

}  // namespace

bool startsClear(const std::vector<Vec3>& p, const PlannerParams& planner, double extra) {
  for (size_t i = 0; i < p.size(); ++i)
    for (size_t j = i + 1; j < p.size(); ++j)
      if (SeparationChecker::pairMargin(p[i], p[j], planner) < planner.ds + extra) return false;
  return true;
}

SpreadResult computeStartSpread(const std::vector<Vec3>& p, const PlannerParams& planner, const ArenaBounds& arena,
                                const CameraView* view, double view_inside) {
  SpreadResult r;
  const int n = static_cast<int>(p.size());
  r.targets = p;
  r.moved.assign(n, false);
  const double need = planner.ds;                       // what the planner checks
  const double slack = std::max(0.0, planner.spread_slack);
  r.closest_margin = 1e9;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      const double m = SeparationChecker::pairMargin(p[i], p[j], planner);
      if (m < r.closest_margin) {
        r.closest_margin = m;
        r.closest_a = i;
        r.closest_b = j;
      }
    }
  if (n < 2 || r.closest_margin >= need) return r;   // nothing to do
  r.needed = true;

  // ---- 1. horizontal push apart (each pair to D = d_safe + ds + slack centre to centre)
  const double D = planner.drone_diameter + planner.min_gap + need + slack;
  const double wall = 0.5 * planner.drone_diameter;   // keep the drone body inside the arena
  const double xlo = arena.min.x() + wall, xhi = arena.max.x() - wall;
  const double ylo = arena.min.y() + wall, yhi = arena.max.y() - wall;
  const bool use_view = view && view->valid();
  // a pushed target: inside the arena and, with a camera view, in its clear part (pullIntoView moves it straight in)
  auto fit = [&](const Vec3& q) {
    Vec3 f(clampTo(q.x(), xlo, xhi), clampTo(q.y(), ylo, yhi), q.z());
    if (use_view) f = pullIntoView(*view, f, view_inside);
    return f;
  };
  std::vector<Vec3> t = p;
  bool converged = false;
  for (int it = 0; it < 50 && !converged; ++it) {
    converged = true;
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j) {
        if (SeparationChecker::pairMargin(t[i], t[j], planner) >= need + 0.5 * slack) continue;   // apart vertically or horizontally
        double dx = t[i].x() - t[j].x(), dy = t[i].y() - t[j].y();
        double d = std::hypot(dx, dy);
        if (d < 1e-6) {   // on top of each other: split along +x
          dx = 1.0;
          dy = 0.0;
          d = 1e-6;
        }
        const double ux = dx / d, uy = dy / d;
        const double push = 0.5 * (D - d);
        if (push <= 0.0) continue;
        converged = false;
        // each drone half; what the arena wall takes from one goes to the other
        const Vec3 wi = fit(Vec3(t[i].x() + ux * push, t[i].y() + uy * push, t[i].z()));
        const Vec3 wj = fit(Vec3(t[j].x() - ux * push, t[j].y() - uy * push, t[j].z()));
        // how far each one actually moved APART along the push line (the arena wall or the view pull can shorten or turn it)
        const double got_i = std::max(0.0, (wi.x() - t[i].x()) * ux + (wi.y() - t[i].y()) * uy);
        const double got_j = std::max(0.0, -((wj.x() - t[j].x()) * ux + (wj.y() - t[j].y()) * uy));
        t[i] = wi;
        t[j] = wj;
        const double rest_i = push - got_j, rest_j = push - got_i;   // the partner's shortfall
        if (rest_i > 1e-6) t[i] = fit(Vec3(t[i].x() + ux * rest_i, t[i].y() + uy * rest_i, t[i].z()));
        if (rest_j > 1e-6) t[j] = fit(Vec3(t[j].x() - ux * rest_j, t[j].y() - uy * rest_j, t[j].z()));
      }
  }
  double max_move = 0.0;
  for (int i = 0; i < n; ++i) max_move = std::max(max_move, (t[i] - p[i]).norm());
  if (converged && startsClear(t, planner, 0.5 * slack) && max_move <= planner.spread_max_move) {
    r.targets = t;
    r.max_move = max_move;
    for (int i = 0; i < n; ++i) r.moved[i] = (t[i] - p[i]).norm() > 1e-4;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "horizontal push apart, largest move %.3f m", max_move);
    r.reason = buf;
    return r;
  }

  // ---- 2. fallback: one drone of every remaining too-close pair steps up (or down) out of the conflict
  const double dz = planner.dz_safe + 2.0 * planner.e_z + need + slack;
  const double zlo = std::max(planner.z_min, arena.min.z()), zhi = std::min(planner.z_max, arena.max.z());
  t = p;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      if (SeparationChecker::pairMargin(t[i], t[j], planner) >= need + 0.5 * slack) continue;
      // the drone with the larger index steps (the other keeps the formation height), up first
      bool placed = false;
      for (int who : {j, i}) {
        const int other = who == j ? i : j;
        for (double dir : {+1.0, -1.0}) {
          Vec3 c = t[who];
          c.z() = t[other].z() + dir * dz;
          if (c.z() < zlo || c.z() > zhi) continue;
          // never closer to the camera view edge than now (the view is smaller lower down): the marker must stay seen
          if (use_view && view->depth(c) < std::min(view_inside, view->depth(t[who])) - 1e-6) continue;
          std::vector<Vec3> trial = t;
          trial[who] = c;
          bool clear = true;   // the stepped drone must be clear of everyone, not only of its partner
          for (int k = 0; k < n && clear; ++k)
            if (k != who && SeparationChecker::pairMargin(trial[who], trial[k], planner) < need + 0.5 * slack) clear = false;
          if (!clear) continue;
          t[who] = c;
          placed = true;
          break;
        }
        if (placed) break;
      }
      if (!placed) {
        r.ok = false;
        r.fail_a = i;
        r.fail_b = j;
        r.reason = "no room to push apart within spread_max_move and no free height layer (" +
                   marginText(SeparationChecker::pairMargin(p[i], p[j], planner), need) + ")";
        return r;
      }
    }
  if (!startsClear(t, planner, 0.5 * slack)) {
    r.ok = false;
    r.fail_a = r.closest_a;
    r.fail_b = r.closest_b;
    r.reason = "the vertical fallback still leaves a pair too close";
    return r;
  }
  r.vertical = true;
  r.targets = t;
  for (int i = 0; i < n; ++i) {
    r.moved[i] = (t[i] - p[i]).norm() > 1e-4;
    r.max_move = std::max(r.max_move, (t[i] - p[i]).norm());
  }
  char buf[240];
  std::snprintf(buf, sizeof(buf), "vertical fallback (horizontal push %s, needed %.3f m > spread_max_move %.3f m), step %.3f m",
                converged ? "too long" : "did not converge", max_move, planner.spread_max_move, dz);
  r.reason = buf;
  return r;
}

}  // namespace magis_swarm_control
