#include "magis_swarm_control/safety/takeoff_stagger.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>

#include "magis_swarm_control/safety/view_fit.hpp"

namespace magis_swarm_control {

namespace {

using V2 = Eigen::Vector2d;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kHeightStep = 0.02;   // m, a vertical climb is checked at every this many metres (and its two ends)
constexpr double kPad = 0.005;         // m, added to every disc that is checked at sampled heights: covers the heights in between
constexpr double kSegmentStep = 0.02;  // m, a placed line is turned into discs this far apart

V2 xy(const Vec3& v) { return v.head<2>(); }

struct Disc {
  V2 c = V2::Zero();
  double r = 0.0;
};

bool cameraOn(const StaggerScene& s, const TakeoffStaggerParams& p) { return p.occlusion_check && s.view && s.view->valid(); }
bool viewOn(const StaggerScene& s) { return s.view && s.view->valid(); }

// the shadow of a drone at o on the plane at height z (o above z): the points there the camera cannot see past o
bool shadowDisc(const Vec3& C, const Vec3& o, double z, const TakeoffStaggerParams& p, Disc* d, double pad = kPad) {
  if (o.z() <= z + 1e-3 || C.z() <= o.z() + 1e-3) return false;
  const double a = (C.z() - z) / (C.z() - o.z());
  d->c = xy(C) + (xy(o) - xy(C)) * a;
  d->r = p.occlusion_radius * a + p.occlusion_margin + pad;
  return true;
}

// the points at height zq from which a drone would hide the marker of a drone at s (s below zq): turned round shadowDisc,
// centre C + (s - C) (cz - zq) / (cz - zs), radius occlusion_radius + occlusion_margin (cz - zq) / (cz - zs)
bool hideDisc(const Vec3& C, const Vec3& s, double zq, const TakeoffStaggerParams& p, Disc* d) {
  if (zq <= s.z() + 1e-3 || C.z() <= zq + 1e-3) return false;
  const double b = (C.z() - zq) / (C.z() - s.z());
  d->c = xy(C) + (xy(s) - xy(C)) * b;
  d->r = p.occlusion_radius + p.occlusion_margin * b + kPad;
  return true;
}

// z1, z1 + step, ..., z2 (both ends included)
std::vector<double> heights(double z1, double z2) {
  std::vector<double> z;
  if (z2 < z1) std::swap(z1, z2);
  for (double v = z1; v < z2 - 1e-9; v += kHeightStep) z.push_back(v);
  z.push_back(z2);
  return z;
}

// discs of radius r every kSegmentStep along a -> b
void segmentDiscs(const V2& a, const V2& b, double r, std::vector<Disc>* out) {
  const double L = (b - a).norm();
  const int n = std::max(1, static_cast<int>(std::ceil(L / kSegmentStep)));
  for (int k = 0; k <= n; ++k) out->push_back({a + (b - a) * (static_cast<double>(k) / n), r});
}

bool outside(const std::vector<Disc>& discs, const V2& q) {
  for (const Disc& d : discs)
    if ((q - d.c).squaredNorm() < d.r * d.r) return false;
  return true;
}

bool inArena(const StaggerScene& s, const V2& q) {
  return q.x() >= s.arena.min.x() && q.x() <= s.arena.max.x() && q.y() >= s.arena.min.y() && q.y() <= s.arena.max.y();
}

bool inView(const StaggerScene& s, const V2& q, double z) {
  return !viewOn(s) || s.view->depth(Vec3(q.x(), q.y(), z)) >= s.field_width;
}

V2 dir(double deg) { return V2(std::cos(deg * M_PI / 180.0), std::sin(deg * M_PI / 180.0)); }

std::string fmt(const char* f, double a = 0, double b = 0, double c = 0, double d = 0, double e = 0) {
  char t[256];
  std::snprintf(t, sizeof(t), f, a, b, c, d, e);
  return t;
}

// What a later-wave drone starting at `s` must keep away from. side: the sideways line at the side height; a disc that already holds
// the start (the drone stands next to a hovering one, inside its downwash disc) may not be entered any deeper (reff = the start distance).
// fin: a final point at (q, h) with its climb from the side height.
struct Field {
  V2 s = V2::Zero();
  double zs = 0.0, h = 0.0;
  std::vector<Disc> side;
  std::vector<double> reff;   // effective radius of each side disc for rays starting at s
  std::vector<Disc> fin;
  const StaggerScene* scene = nullptr;

  void finish() {
    reff.resize(side.size());
    for (size_t k = 0; k < side.size(); ++k) {
      const double d0 = (s - side[k].c).norm();
      reff[k] = d0 < side[k].r ? d0 - 1e-6 : side[k].r;
    }
  }
  bool sideOk(const V2& q) const {
    if (!inArena(*scene, q) || !inView(*scene, q, zs)) return false;
    for (size_t k = 0; k < side.size(); ++k)
      if ((q - side[k].c).squaredNorm() < reff[k] * reff[k]) return false;
    return true;
  }
  bool finalOk(const V2& q) const { return inArena(*scene, q) && inView(*scene, q, h) && outside(fin, q); }
};

// first t along o + t u (t from t0 by `step` up to t_max) where finalOk holds, while sideOk holds all the way; kInf if none
double castRay(const Field& F, const V2& o, const V2& u, double t0, double t_max, double step) {
  for (double t = t0; t <= t_max + 1e-9; t += step) {
    const V2 q = o + t * u;
    if (!F.sideOk(q)) return kInf;
    if (F.finalOk(q)) return t;
  }
  return kInf;
}

// the field of one later-wave drone: the airborne drones, the floor drones, the other drones of its wave, the paths already placed
Field buildField(const V2& s, int self, const std::vector<Vec3>& wave_spots, const std::vector<std::pair<V2, V2>>& placed_lines,
                 const std::vector<V2>& placed_finals, const StaggerScene& scene, const TakeoffStaggerParams& p) {
  Field F;
  F.s = s;
  F.scene = &scene;
  F.zs = staggerSideHeight(scene, p);
  F.h = scene.h;
  const bool cam = cameraOn(scene, p);
  const Vec3 C = cam ? scene.view->centre() : Vec3::Zero();
  const std::vector<double> climb = heights(F.zs, F.h);
  Disc d;
  for (const AirborneDrone& a : scene.airborne) {
    for (const Vec3& P : {a.hold, a.measured}) {
      F.side.push_back({xy(P), p.downwash_radius});                    // never under a hovering drone
      F.fin.push_back({xy(P), p.min_gap_xy});                          // the final point keeps the gap
      if (!cam) continue;
      if (shadowDisc(C, P, F.zs, p, &d)) F.side.push_back(d);          // seen on the whole sideways line
      for (double z : climb)
        if (shadowDisc(C, P, z, p, &d)) F.fin.push_back(d);            // seen on the whole climb at f
    }
  }
  std::vector<Vec3> floor = scene.ground;   // drones on the floor: the later waves and the other drones of this wave (still climbing)
  for (size_t j = 0; j < wave_spots.size(); ++j)
    if (static_cast<int>(j) != self) floor.push_back(wave_spots[j]);
  for (size_t j = 0; j < floor.size(); ++j) {
    const Vec3& g = floor[j];
    F.fin.push_back({xy(g), p.min_gap_xy});
    const bool same_wave = j >= scene.ground.size();
    if (same_wave) F.side.push_back({xy(g), p.min_gap_xy});           // it climbs there at the same time
    if (!cam) continue;
    if (hideDisc(C, g, F.zs, p, &d)) F.side.push_back(d);              // the sideways line hides no floor drone
    for (double z : climb)
      if (hideDisc(C, g, z, p, &d)) F.fin.push_back(d);                // neither does the climb at f
  }
  for (const auto& L : placed_lines) {                                 // the drones of this wave placed before
    segmentDiscs(L.first, L.second, p.min_gap_xy, &F.side);
    segmentDiscs(L.first, L.second, p.min_gap_xy, &F.fin);
  }
  for (const V2& f : placed_finals) {
    F.side.push_back({f, p.min_gap_xy});
    F.fin.push_back({f, p.min_gap_xy});
  }
  F.finish();
  return F;
}

// the climb at the spot itself (floor -> side height) is hidden by an airborne drone
bool startHidden(const V2& s, const StaggerScene& scene, const TakeoffStaggerParams& p, std::string* who) {
  if (!cameraOn(scene, p)) return false;
  const Vec3 C = scene.view->centre();
  Disc d;
  for (size_t k = 0; k < scene.airborne.size(); ++k)
    for (const Vec3& P : {scene.airborne[k].hold, scene.airborne[k].measured})
      for (double z : heights(scene.floor_z, staggerSideHeight(scene, p)))
        if (shadowDisc(C, P, z, p, &d) && (s - d.c).norm() < d.r) {
          if (who) *who = fmt("airborne drone at (%.2f, %.2f) hides it at %.2f m", P.x(), P.y(), z);
          return true;
        }
  return false;
}

struct Choice {
  bool ok = false;
  bool two_leg = false;
  V2 bend = V2::Zero();
  V2 f = V2::Zero();
  double length = kInf;
  int directions = 0;   // rays with a straight candidate (how free the drone is)
};

Choice choose(const Field& F, const TakeoffStaggerParams& p) {
  Choice c;
  const double step = std::max(0.005, p.search_step);
  for (double a = 0.0; a < 360.0 - 1e-9; a += p.ray_step_deg) {
    const double t = castRay(F, F.s, dir(a), 0.0, p.search_max_radius, step);
    if (t == kInf) continue;
    ++c.directions;
    if (t < c.length - 1e-9) {
      c.ok = true;
      c.length = t;
      c.f = F.s + t * dir(a);
    }
  }
  if (c.ok || !p.two_leg_enabled) return c;
  // one bend: the first leg to a point b the drone can reach, the second leg from b like a straight ray
  const double a_step1 = std::max(15.0, p.ray_step_deg), a_step2 = std::max(10.0, p.ray_step_deg), t_step1 = std::max(0.10, step);
  for (double a1 = 0.0; a1 < 360.0 - 1e-9; a1 += a_step1) {
    const V2 u1 = dir(a1);
    for (double t1 = t_step1; t1 <= p.search_max_radius; t1 += t_step1) {
      const V2 b = F.s + t1 * u1;
      if (!F.sideOk(b)) break;
      if (t1 >= c.length) break;
      for (double a2 = 0.0; a2 < 360.0 - 1e-9; a2 += a_step2) {
        if (std::fabs(std::remainder(a2 - a1, 360.0)) < 10.0) continue;   // straight on: already tried
        const double t2 = castRay(F, b, dir(a2), step, std::min(p.search_max_radius, c.length - t1), step);
        if (t2 == kInf || t1 + t2 >= c.length) continue;
        c.ok = true;
        c.two_leg = true;
        c.length = t1 + t2;
        c.bend = b;
        c.f = b + t2 * dir(a2);
      }
    }
  }
  return c;
}

// popcount without builtins (portable)
int bits(uint32_t m) {
  int n = 0;
  for (; m; m &= m - 1) ++n;
  return n;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ geometry

bool staggerHiddenBy(const Vec3& camera, const Vec3& q, const Vec3& o, const TakeoffStaggerParams& p) {
  Disc d;
  return shadowDisc(camera, o, q.z(), p, &d, 0.0) && (xy(q) - d.c).norm() < d.r;
}

double staggerSideHeight(const StaggerScene& scene, const TakeoffStaggerParams& p) {
  double zs = scene.floor_z + p.side_height;
  zs = std::min(zs, scene.h - p.vertical_clearance);
  return std::max(zs, scene.floor_z + p.side_height_min);
}

// ------------------------------------------------------------------------------------------------ 1. waves

StaggerWaves planTakeoffWaves(const std::vector<Vec3>& spots, const TakeoffStaggerParams& p, const Vec3* camera) {
  StaggerWaves out;
  const int n = static_cast<int>(spots.size());
  if (n == 0) return out;
  std::vector<std::vector<int>> nb(n);
  if (p.enabled)
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j)
        if ((xy(spots[i]) - xy(spots[j])).norm() < p.min_gap_xy) {
          nb[i].push_back(j);
          nb[j].push_back(i);
          out.close_pairs.push_back({i, j});
        }
  if (out.close_pairs.empty()) {   // nobody is close (or switched off): one wave of everybody
    out.waves.emplace_back();
    for (int i = 0; i < n; ++i) out.waves.back().push_back(i);
    return out;
  }
  // distance from the point under the camera: the outer drone of a close pair flies first (its shadow falls away from the other)
  std::vector<double> rad(n, 0.0);
  if (camera && p.outer_first)
    for (int i = 0; i < n; ++i) rad[i] = (xy(spots[i]) - xy(*camera)).norm();

  if (n <= std::min(p.exact_max_drones, 20)) {
    // exact: f[m] = fewest waves for the drones of mask m, over the independent (conflict-free) subsets
    std::vector<uint32_t> adj(n, 0);
    for (int i = 0; i < n; ++i)
      for (int j : nb[i]) adj[i] |= 1u << j;
    const uint32_t N = 1u << n;
    std::vector<char> indep(N, 0);
    indep[0] = 1;
    for (uint32_t m = 1; m < N; ++m) {
      int low = 0;
      while (!(m >> low & 1u)) ++low;
      indep[m] = indep[m & (m - 1)] && !(adj[low] & m);
    }
    std::vector<int> f(N, 1 << 20);
    f[0] = 0;
    for (uint32_t m = 1; m < N; ++m) {
      const uint32_t lb = m & (~m + 1u), rest = m ^ lb;
      for (uint32_t s = rest;; s = (s - 1) & rest) {
        const uint32_t sub = s | lb;
        if (indep[sub]) f[m] = std::min(f[m], 1 + f[m ^ sub]);
        if (s == 0) break;
      }
    }
    // the waves, one after the other: of the subsets that keep the minimum, the largest, then the most outer-first, then the lowest index
    auto outer = [&](uint32_t sub, uint32_t rem) {
      int score = 0;
      for (int i = 0; i < n; ++i)
        if (sub >> i & 1u)
          for (int j : nb[i])
            if ((rem >> j & 1u) && !(sub >> j & 1u) && rad[i] > rad[j] + 1e-6) ++score;
      return score;
    };
    uint32_t rem = N - 1;
    while (rem) {
      const int k = f[rem];
      uint32_t best = 0;
      int best_size = -1, best_outer = -1;
      for (uint32_t s = rem; s; s = (s - 1) & rem) {
        if (!indep[s] || f[rem ^ s] != k - 1) continue;
        const int size = bits(s), o = outer(s, rem);
        bool better = size > best_size || (size == best_size && o > best_outer);
        if (!better && size == best_size && o == best_outer) {
          const uint32_t x = s ^ best;               // the lowest index that differs belongs to s: s is lexicographically smaller
          better = (s & (x & (~x + 1u))) != 0;
        }
        if (better) {
          best = s;
          best_size = size;
          best_outer = o;
        }
      }
      out.waves.emplace_back();
      for (int i = 0; i < n; ++i)
        if (best >> i & 1u) out.waves.back().push_back(i);
      rem ^= best;
    }
    return out;
  }

  // DSATUR (more drones than exact_max_drones): the drone with the most different waves among its neighbours first
  out.exact = false;
  std::vector<int> colour(n, -1);
  for (int step = 0; step < n; ++step) {
    int pick = -1, pick_sat = -1, pick_deg = -1;
    for (int i = 0; i < n; ++i) {
      if (colour[i] >= 0) continue;
      std::vector<char> seen(n, 0);
      int sat = 0;
      for (int j : nb[i])
        if (colour[j] >= 0 && !seen[colour[j]]) {
          seen[colour[j]] = 1;
          ++sat;
        }
      const int deg = static_cast<int>(nb[i].size());
      const bool better = sat > pick_sat || (sat == pick_sat && deg > pick_deg) ||
                          (sat == pick_sat && deg == pick_deg && pick >= 0 && rad[i] > rad[pick] + 1e-6);
      if (pick < 0 || better) {
        pick = i;
        pick_sat = sat;
        pick_deg = deg;
      }
    }
    std::vector<char> used(n + 1, 0);
    for (int j : nb[pick])
      if (colour[j] >= 0) used[colour[j]] = 1;
    int c = 0;
    while (used[c]) ++c;
    colour[pick] = c;
  }
  int k = 0;
  for (int c : colour) k = std::max(k, c + 1);
  out.waves.assign(k, {});
  for (int i = 0; i < n; ++i) out.waves[colour[i]].push_back(i);
  std::stable_sort(out.waves.begin(), out.waves.end(), [](const std::vector<int>& a, const std::vector<int>& b) { return a.size() > b.size(); });
  return out;
}

// ------------------------------------------------------------------------------------------------ 2. wave 1

std::vector<Vec3> placeFirstWave(const std::vector<Vec3>& spots, const StaggerScene& scene, const TakeoffStaggerParams& p,
                                 std::vector<std::string>* notes) {
  std::vector<Vec3> out;
  const bool cam = cameraOn(scene, p);
  const Vec3 C = cam ? scene.view->centre() : Vec3::Zero();
  // the points at the hover height that would hide a floor drone, while it stands there and while it climbs to the side height
  std::vector<Disc> hide;
  Disc d;
  if (cam)
    for (const Vec3& g : scene.ground)
      for (double z : heights(g.z(), staggerSideHeight(scene, p)))
        if (hideDisc(C, Vec3(g.x(), g.y(), z), scene.h, p, &d)) hide.push_back(d);
  const double step = std::max(0.005, p.search_step);
  if (notes) notes->assign(spots.size(), "");
  for (size_t si = 0; si < spots.size(); ++si) {
    const Vec3& s = spots[si];
    const Vec3 above(s.x(), s.y(), scene.h);
    const Vec3 t0 = viewOn(scene) ? pullIntoView(*scene.view, above, scene.field_width) : above;
    auto ok = [&](const V2& q) {
      if (!inArena(scene, q) || !inView(scene, q, scene.h) || !outside(hide, q)) return false;
      for (const Vec3& o : out)
        if ((q - xy(o)).norm() < p.min_gap_xy) return false;
      return true;
    };
    if (ok(xy(t0))) {
      out.push_back(t0);
      continue;
    }
    double best = kInf;
    V2 bq = xy(t0);
    for (double a = 0.0; a < 360.0 - 1e-9; a += p.ray_step_deg)
      for (double t = step; t <= p.search_max_radius && t < best; t += step) {
        const V2 q = xy(t0) + t * dir(a);
        if (!inArena(scene, q) || !inView(scene, q, scene.h)) break;
        if (ok(q)) {
          best = t;
          bq = q;
          break;
        }
      }
    out.push_back(Vec3(bq.x(), bq.y(), scene.h));
    if (notes)
      (*notes)[si] = (best < kInf ? fmt("hold point moved %.0f cm to (%.2f, %.2f): straight above it would hide a drone on the floor "
                                         "from the camera, or be closer than min_gap_xy to another wave-1 drone",
                                         100.0 * best, bq.x(), bq.y())
                                   : fmt("no hold point within %.2f m keeps every floor drone visible: straight above its spot",
                                         p.search_max_radius));
  }
  return out;
}

// ------------------------------------------------------------------------------------------------ 3. later waves

std::vector<StaggerPath> placeWave(const std::vector<Vec3>& spots, const StaggerScene& scene, const TakeoffStaggerParams& p) {
  const int n = static_cast<int>(spots.size());
  std::vector<StaggerPath> out(n);
  const double zs = staggerSideHeight(scene, p);
  // most constrained first: the drone with the fewest free directions (counted with nothing of this wave placed yet)
  std::vector<int> order(n), free_dirs(n, 0);
  for (int i = 0; i < n; ++i) {
    order[i] = i;
    if (n < 2) break;
    TakeoffStaggerParams q = p;
    q.two_leg_enabled = false;
    free_dirs[i] = choose(buildField(xy(spots[i]), i, spots, {}, {}, scene, p), q).directions;
  }
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return free_dirs[a] < free_dirs[b]; });

  std::vector<std::pair<V2, V2>> lines;
  std::vector<V2> finals;
  for (int i : order) {
    StaggerPath& P = out[i];
    const V2 s = xy(spots[i]);
    P.side_height = zs;
    std::string who;
    if (startHidden(s, scene, p, &who)) {
      P.start_hidden = true;
      P.note = "its spot is hidden from the camera on the climb to the side height (" + who + ")";
      continue;
    }
    const Field F = buildField(s, i, spots, lines, finals, scene, p);
    const Choice c = choose(F, p);
    if (!c.ok) {
      P.note = std::string("no point within ") + fmt("%.2f", p.search_max_radius) + " m: no " +
               (p.two_leg_enabled ? "straight or one-bend" : "straight") + " line the camera sees all the way to a point " +
               fmt("%.2f", p.min_gap_xy) + " m from every drone, inside the view and the arena";
      continue;
    }
    auto add = [&](const V2& q, double z) {
      const Vec3 w(q.x(), q.y(), z);
      if (P.waypoints.empty() || (P.waypoints.back() - w).norm() > 1e-3) P.waypoints.push_back(w);
    };
    add(s, zs);
    if (c.two_leg) add(c.bend, zs);
    add(c.f, zs);
    add(c.f, scene.h);
    P.ok = true;
    P.two_leg = c.two_leg;
    P.length = c.length;
    P.final_point = Vec3(c.f.x(), c.f.y(), scene.h);
    P.note = fmt("climbs to %.2f m, ", zs) +
             (c.length < 1e-3 ? std::string("no sideways move") :
              (c.two_leg ? fmt("sideways %.2f m with one bend at (%.2f, %.2f)", c.length, c.bend.x(), c.bend.y())
                         : fmt("sideways %.2f m in a straight line", c.length))) +
             fmt(" to (%.2f, %.2f), climbs to %.2f m", c.f.x(), c.f.y(), scene.h);
    if (c.two_leg) lines.push_back({s, c.bend}), lines.push_back({c.bend, c.f});
    else lines.push_back({s, c.f});
    finals.push_back(c.f);
  }
  return out;
}

// ------------------------------------------------------------------------------------------------ make room

RoomMove makeRoom(const Vec3& spot, const std::vector<Vec3>& wave_spots, const StaggerScene& scene, const TakeoffStaggerParams& p) {
  RoomMove r;
  if (!p.make_room_enabled || scene.airborne.empty() || p.make_room_max_move <= 0.0) return r;
  // the hovering drones nearest the spot first (they are the ones in the way, or whose shadow covers it)
  std::vector<int> cand(scene.airborne.size());
  for (size_t k = 0; k < cand.size(); ++k) cand[k] = static_cast<int>(k);
  std::sort(cand.begin(), cand.end(), [&](int a, int b) {
    return (xy(scene.airborne[a].hold) - xy(spot)).norm() < (xy(scene.airborne[b].hold) - xy(spot)).norm();
  });
  if (cand.size() > 4) cand.resize(4);
  std::vector<Vec3> others;   // the other drones of the wave: they stay on the floor while the spot is tried alone
  for (const Vec3& w : wave_spots)
    if ((xy(w) - xy(spot)).norm() > 1e-6) others.push_back(w);
  TakeoffStaggerParams q = p;   // coarser search inside the loop (it runs many placements)
  q.ray_step_deg = std::max(5.0, p.ray_step_deg);
  q.search_step = std::max(0.02, p.search_step);
  q.two_leg_enabled = false;
  const bool cam = cameraOn(scene, p);
  const Vec3 C = cam ? scene.view->centre() : Vec3::Zero();
  std::vector<Vec3> floor = scene.ground;
  floor.push_back(spot);
  floor.insert(floor.end(), others.begin(), others.end());
  for (double t = 0.10; t <= p.make_room_max_move + 1e-9; t += 0.10) {
    for (int k : cand) {
      const Vec3 from = scene.airborne[k].hold;
      for (double a = 0.0; a < 360.0 - 1e-9; a += 30.0) {
        const V2 to = xy(from) + t * dir(a);
        if (!inArena(scene, to) || !inView(scene, to, from.z())) continue;
        bool ok = true;
        for (size_t j = 0; j < scene.airborne.size() && ok; ++j) {   // its new point and its move keep the gap to the others
          if (static_cast<int>(j) == k) continue;
          for (const Vec3& P : {scene.airborne[j].hold, scene.airborne[j].measured}) {
            std::vector<Disc> line;
            segmentDiscs(xy(from), to, 0.0, &line);
            for (const Disc& d : line)
              if ((d.c - xy(P)).norm() < p.min_gap_xy) ok = false;
          }
        }
        Disc d;
        if (ok && cam)   // it hides no floor drone at its new point
          for (const Vec3& g : floor)
            for (double z : heights(g.z(), staggerSideHeight(scene, p)))
              if (hideDisc(C, Vec3(g.x(), g.y(), z), from.z(), p, &d) && (to - d.c).norm() < d.r) ok = false;
        if (!ok) continue;
        StaggerScene s2 = scene;
        s2.airborne[k].hold = s2.airborne[k].measured = Vec3(to.x(), to.y(), from.z());
        s2.ground.insert(s2.ground.end(), others.begin(), others.end());
        if (!placeWave({spot}, s2, q)[0].ok) continue;
        r.found = true;
        r.airborne_index = k;
        r.to = s2.airborne[k].hold;
        r.note = fmt("moves %.2f m from (%.2f, %.2f) to (%.2f, %.2f) to make room", t, from.x(), from.y(), to.x(), to.y());
        return r;
      }
    }
  }
  r.note = fmt("no hovering drone move up to %.2f m opens a path", p.make_room_max_move);
  return r;
}

}  // namespace magis_swarm_control
