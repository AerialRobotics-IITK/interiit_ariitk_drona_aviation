#include "magis_swarm_control/safety/separation_guard.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/safety/view_fit.hpp"

namespace magis_swarm_control {

namespace {
constexpr double MIN_XY = 1e-3;       // m, two centres closer than this in XY have no line to brake along (one exactly above the other)
constexpr double LEAVE_HYST = 0.01;   // m, a started brake is kept until the pair is this far outside where it started
constexpr double TRAVEL_STEP = 0.005; // m/s, resolution of the travel() table
constexpr double TRAVEL_MAX = 3.0;    // m/s, the table's top (faster: extrapolated as v^2)
}  // namespace

SeparationGuard::SeparationGuard(const SeparationGuardParams& params, double dt) : p_(params), dt_(dt) {
  // travel(c): reaction lag + the S-curve at a_firm (jerk limited) from closing speed c to rest
  const int m = static_cast<int>(TRAVEL_MAX / TRAVEL_STEP) + 1;
  travel_.resize(m);
  for (int k = 0; k < m; ++k) {
    const double v = k * TRAVEL_STEP;
    double d = v * p_.lag;
    Side s;
    s.c = v;
    for (int it = 0; it < 100000 && s.c > 0.0; ++it) {
      const double before = s.c;
      step(s, p_.a_firm);
      d += 0.5 * (before + s.c) * dt_;
    }
    travel_[k] = d;
  }
}

double SeparationGuard::travel(double c) const {
  if (c <= 0.0 || travel_.empty()) return 0.0;
  const double x = c / TRAVEL_STEP;
  const size_t k = static_cast<size_t>(x);
  if (k + 1 >= travel_.size()) return travel_.back() * (c / TRAVEL_MAX) * (c / TRAVEL_MAX);
  return travel_[k] + (x - k) * (travel_[k + 1] - travel_[k]);
}

double SeparationGuard::brakeStart(double c_own, double c_other) const {
  return std::max(p_.min_xy, p_.stop_xy + travel(c_own) + travel(std::max(0.0, c_other)));
}

double SeparationGuard::xy(const Vec3& a, const Vec3& b) { return std::hypot(a.x() - b.x(), a.y() - b.y()); }

bool SeparationGuard::sameLayer(const Vec3& a, const Vec3& b) const { return std::fabs(a.z() - b.z()) < p_.same_layer_dz; }

// one tick of the S-curve: the deceleration moves toward a_target at most max_jerk per second, but never above the most from which it
// can still fade to 0 (at max_jerk, in steps of dt) exactly when the closing speed reaches 0: a^2/(2J) + a dt/2 <= c. No step in
// speed or deceleration.
void SeparationGuard::step(Side& s, double a_target) const {
  if (s.c <= 0.0) {
    s.c = 0.0;
    s.a = 0.0;
    return;
  }
  const double J = p_.max_jerk;
  s.a += std::max(-J * dt_, std::min(J * dt_, a_target - s.a));
  const double h = 0.5 * J * dt_;
  s.a = std::max(0.0, std::min(s.a, -h + std::sqrt(h * h + 2.0 * J * s.c)));
  s.c = std::max(0.0, s.c - s.a * dt_);
  if (s.c <= 1e-4) {
    s.c = 0.0;
    s.a = 0.0;
  }
}

// the deceleration needed to stop the closing speed c within `room` m (the drone's reaction lag already taken off): c^2 / (2 room),
// with 30 % extra for the S-curve's smooth rise and fade; a_max when there is no room left
double SeparationGuard::target(double room, double c) const {
  return room > 0.01 ? 1.3 * c * c / (2.0 * room) : p_.a_max;
}

double SeparationGuard::stopDistance(double v) const {
  if (v <= 0.0) return 0.0;
  double d = v * p_.lag;   // the drone keeps its speed while it reacts
  Side s;
  s.c = v;
  double x = p_.min_xy - d;
  for (int k = 0; k < 100000 && s.c > 0.0; ++k) {
    const double before = s.c;
    step(s, std::min(p_.a_max, std::max(x < p_.firm_xy ? p_.a_firm : p_.a_gentle,
                                        target(x - p_.stop_xy - p_.lag * s.c, s.c))));
    const double moved = 0.5 * (before + s.c) * dt_;
    d += moved;
    x -= moved;
  }
  return d;
}

std::vector<GuardDrone> SeparationGuard::apply(const std::vector<CollisionAgent>& agents) {
  const size_t n = agents.size();
  std::vector<GuardDrone> out(n);
  for (size_t i = 0; i < n; ++i) out[i].velocity = agents[i].velocity;
  close_.clear();
  if (n_ != n) {
    n_ = n;
    sides_.assign(n * n, Side());
  }
  if (!p_.enabled) return out;

  struct Limit {
    Vec3 dir;          // unit, XY, from the braking drone to its neighbour (fixed when the brake started)
    double allowed;    // m/s, largest velocity component along dir
    int other;
    double xy;
    double decel;
    bool ramp;         // the ramp is still running
  };
  std::vector<std::vector<Limit>> limits(n);
  const double k_f = dt_ / (p_.speed_filter + dt_);   // low-pass of the measured closing speed

  for (size_t i = 0; i < n; ++i)
    for (size_t j = i + 1; j < n; ++j) {
      const CollisionAgent& ai = agents[i];
      const CollisionAgent& aj = agents[j];
      Side& sij = sides_[i * n + j];   // i braking for j
      Side& sji = sides_[j * n + i];
      if (!ai.valid || !aj.valid) {
        sij = Side();
        sji = Side();
        continue;
      }
      const double d = xy(ai.position, aj.position);
      const double dz = std::fabs(ai.position.z() - aj.position.z());
      const bool held = sij.active || sji.active;
      // height: a brake starts within same_layer_dz; once started it is kept until the heights are more than release_dz apart
      const bool layer = dz < (held ? p_.release_dz : p_.same_layer_dz);
      if (layer && d <= p_.clear_xy) close_.push_back({static_cast<int>(i), static_cast<int>(j), d});
      const Vec3 n_now = d >= MIN_XY ? Vec3((aj.position.x() - ai.position.x()) / d, (aj.position.y() - ai.position.y()) / d, 0.0)
                                     : Vec3::UnitX();
      for (int side = 0; side < 2; ++side) {
        const size_t b = side == 0 ? i : j, o = side == 0 ? j : i;
        const CollisionAgent& ab = agents[b];
        const CollisionAgent& ao = agents[o];
        Side& s = side == 0 ? sij : sji;
        const Vec3 dir_now = side == 0 ? n_now : Vec3(-n_now);   // b -> o
        // b's own closing speed toward o, measured, smoothed (vertical and sideways speed play no part)
        const double c_meas = (ab.has_measured ? ab.measured : ab.velocity).dot(dir_now);
        s.cf = s.cf_init ? s.cf + k_f * (c_meas - s.cf) : c_meas;
        s.cf_init = true;
        // the neighbour's own measured speed toward b (head-on: both use up the room between them)
        const double c_other = std::max(0.0, -(ao.has_measured ? ao.measured : ao.velocity).dot(dir_now));
        const double c_cmd = ab.velocity.dot(dir_now);
        const double c_own = std::max(s.cf, c_cmd);
        const double start_now = brakeStart(std::max(0.0, c_own), c_other);
        const bool inside = layer && d >= MIN_XY && d <= (s.active ? s.start_d + LEAVE_HYST : start_now);
        if (!inside || !ab.controlled || ab.stale) {   // outside (or not ours to steer): the brake is forgotten, the filter kept
          s.active = false;
          s.c = 0.0;
          s.a = 0.0;
          continue;
        }
        // the neighbour's speed toward b, taken by b when the neighbour is not steered by this node (released, stale odometry)
        const bool o_steered = ao.controlled && !ao.stale;
        double extra = 0.0;
        if (!o_steered) extra = ao.stale ? p_.stale_speed : std::max(0.0, -(ao.has_measured ? ao.measured : ao.velocity).dot(dir_now));
        if (!s.active) {
          const double closing = c_own + extra;
          // a minute speed (hover wobble, odometry noise) is ignored, nothing is braked. Below firm_xy the dead band is halved, so a
          // slow steady creep that stayed under it is still stopped there (once started, a brake allows no closing at all inside min_xy)
          if (closing <= (d < p_.firm_xy ? 0.5 * p_.on_speed : p_.on_speed)) continue;
          s.active = true;
          s.dir = dir_now;
          s.c = closing;   // from the speed it has: no step in the command
          s.a = 0.0;
          s.start_d = std::max(d, p_.min_xy);
          const double t_own = travel(closing), t_oth = o_steered ? travel(c_other) : 0.0;   // an unsteered one is in `extra`
          s.share = t_own + t_oth > 1e-6 ? t_own / (t_own + t_oth) : 1.0;
        }
        // S-curve toward rest: a_gentle above firm_xy, a_firm below; more (up to a_max) when its share of the room to stop_xy needs it
        const double room = s.share * (d - p_.stop_xy) - p_.lag * s.c;
        step(s, std::min(p_.a_max, std::max(d < p_.firm_xy ? p_.a_firm : p_.a_gentle, target(room, s.c))));
        limits[b].push_back({s.dir, s.c - extra, static_cast<int>(o), d, s.a, s.c > 0.0});
      }
    }

  for (size_t b = 0; b < n; ++b) {
    if (limits[b].empty()) continue;
    Vec3 v = agents[b].velocity;
    for (int pass = 0; pass < 5; ++pass)   // several neighbours: sweep the limits until they all hold
      for (const Limit& l : limits[b]) {
        const double over = v.dot(l.dir) - l.allowed;
        if (over > 0.0) v -= over * l.dir;
      }
    out[b].velocity = v;
    out[b].limited = (agents[b].velocity - v).norm() > 1e-6;
    double best = 1e9;
    for (const Limit& l : limits[b]) {
      if (l.ramp) {
        out[b].braking = true;
        out[b].decel = std::max(out[b].decel, l.decel);
      }
      if (l.xy < best) {
        best = l.xy;
        out[b].nearest = l.other;
        out[b].nearest_xy = l.xy;
      }
    }
  }
  return out;
}

bool SeparationGuard::pushTargets(const Vec3& pa, const Vec3& ra, bool steer_a, const Vec3& pb, const Vec3& rb, bool steer_b,
                                  const CameraView& view, double view_inside, double z_min, double z_max, Vec3* ta, Vec3* tb) const {
  (void)z_min;   // HORIZONTAL ONLY: every target keeps the drone's own reference height
  (void)z_max;
  if (!steer_a && !steer_b) return false;
  const double D = p_.separate_to_xy;
  // the references are already far enough apart: the drones are on their way apart, the position loop separates them
  if (xy(ra, rb) >= D - 0.005) return false;
  // direction b -> a from the measured positions (the references when the drones sit exactly on top of each other)
  Vec3 u(pa.x() - pb.x(), pa.y() - pb.y(), 0.0);
  if (u.norm() < MIN_XY) u = Vec3(ra.x() - rb.x(), ra.y() - rb.y(), 0.0);
  if (u.norm() < MIN_XY) u = Vec3(1.0, 0.0, 0.0);
  u.normalize();
  Vec3 a = ra, b = rb;
  if (steer_a && steer_b) {
    const Vec3 m = 0.5 * (pa + pb);
    a = pullIntoView(view, Vec3(m.x() + 0.5 * D * u.x(), m.y() + 0.5 * D * u.y(), ra.z()), view_inside);
    b = pullIntoView(view, Vec3(m.x() - 0.5 * D * u.x(), m.y() - 0.5 * D * u.y(), rb.z()), view_inside);
    if (xy(a, b) < D - 0.005) {   // the view edge took part of one move: the other drone makes up for it
      const Vec3 a2 = pullIntoView(view, Vec3(b.x() + D * u.x(), b.y() + D * u.y(), ra.z()), view_inside);
      const Vec3 b2 = pullIntoView(view, Vec3(a.x() - D * u.x(), a.y() - D * u.y(), rb.z()), view_inside);
      if (xy(a2, b) >= xy(a, b2)) a = a2;
      else b = b2;
    }
  } else if (steer_a) {
    a = pullIntoView(view, Vec3(pb.x() + D * u.x(), pb.y() + D * u.y(), ra.z()), view_inside);
  } else {
    b = pullIntoView(view, Vec3(pa.x() - D * u.x(), pa.y() - D * u.y(), rb.z()), view_inside);
  }
  *ta = a;
  *tb = b;
  return true;
}

}  // namespace magis_swarm_control
