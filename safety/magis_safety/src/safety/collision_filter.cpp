#include "magis_swarm_control/safety/collision_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace magis_swarm_control {

namespace {
constexpr double MIN_H = 1e-3;         // m, horizontal centre distance below which a pair counts as stacked
constexpr double SWITCH_MARGIN = 0.05;  // m/s, the other drone must approach faster than the braking one by this to take over
constexpr double MIN_RELEASE_SPEED = 0.05;   // m/s, below this the drone stays stopped
constexpr double FAR_EXTRA = 0.05;      // m, pairs farther than the stopping distance + this are not looked at
constexpr int MAX_STEPS = 2000;         // loop guard for the ramp simulation

// S-curve fall from c0 to 0: acceleration rises at jerk J to -ap, stays, and returns to 0 exactly when the speed reaches 0
double fallSpeed(double c0, double ap, double J, double t) {
  const double t1 = ap / J, t2 = std::max(0.0, (c0 - ap * ap / J) / ap), T = 2.0 * t1 + t2;
  if (t >= T) return 0.0;
  if (t < t1) return c0 - 0.5 * J * t * t;
  if (t < t1 + t2) return c0 - ap * ap / (2.0 * J) - ap * (t - t1);
  const double r = T - t;
  return 0.5 * J * r * r;
}
double fallDuration(double c0, double ap, double J) { return 2.0 * ap / J + std::max(0.0, (c0 - ap * ap / J) / ap); }
}  // namespace

CollisionFilter::CollisionFilter(const CollisionFilterParams& params, double radius, double dt)
    : p_(params), radius_(radius), dt_(dt), x_plan_(params.target_gap + params.stop_margin), x_plan_z_(params.target_gap + params.z_stop_margin),
      lag_(params.t_delay + params.tau + dt), lag_z_(params.z_t_delay + params.z_tau + dt) {}   // + one control tick: the command is computed from the state of the tick before

// starts a ramp from closing speed c0: the deceleration rises at max_jerk to a_peak (a_brake, or less when c0 is small:
// a_peak = sqrt(c0 * jerk), a triangle), stays there, and falls at max_jerk to 0 exactly when the closing speed reaches 0
void CollisionFilter::startRamp(PairState& ps, double c0) const {
  ps.braking = true;
  ps.t = 0.0;
  ps.c0 = c0;
  ps.a_peak = std::min(p_.a_brake, std::sqrt(c0 * p_.max_jerk));
  ps.emergency = false;
  ps.c = c0;
}

double CollisionFilter::rampDuration(const PairState& ps) const {
  if (ps.emergency) return ps.t_e + ps.c_e / p_.a_brake;
  const double t1 = ps.a_peak / p_.max_jerk;
  const double t2 = std::max(0.0, (ps.c0 - ps.a_peak * ps.a_peak / p_.max_jerk) / ps.a_peak);
  return 2.0 * t1 + t2;
}

double CollisionFilter::rampSpeed(const PairState& ps, double t) const {
  if (ps.emergency) return std::max(0.0, ps.c_e - p_.a_brake * (t - ps.t_e));
  const double J = p_.max_jerk, ap = ps.a_peak;
  const double t1 = ap / J, t2 = std::max(0.0, (ps.c0 - ap * ap / J) / ap), T = 2.0 * t1 + t2;
  if (t >= T) return 0.0;
  if (t < t1) return ps.c0 - 0.5 * J * t * t;
  if (t < t1 + t2) return ps.c0 - ap * ap / (2.0 * J) - ap * (t - t1);
  const double r = T - t;
  return 0.5 * J * r * r;
}

// distance still to be travelled from time t until rest
double CollisionFilter::rampRemaining(const PairState& ps, double t) const {
  const double T = rampDuration(ps);
  double d = 0.0;
  for (double u = t; u < T; u += dt_) d += 0.5 * (rampSpeed(ps, u) + rampSpeed(ps, std::min(u + dt_, T))) * std::min(dt_, T - u);
  return d;
}

// the whole S-curve distance from c0 plus what the neighbour (which is left alone) can add by speeding up toward us meanwhile
double CollisionFilter::requiredDistance(double c0, double neighbour_accel, double lag) const {
  if (c0 <= 0.0) return 0.0;
  PairState ps;
  startRamp(ps, c0);
  const double T = rampDuration(ps);
  const double d = 0.5 * c0 * T;   // symmetric S-curve: mean speed c0 / 2
  const double tt = T + lag;
  return d + 0.5 * neighbour_accel * tt * tt;
}

// closed form for the numbers shown in logs: ramp from rest-acceleration plus the lag
double CollisionFilter::stopDistance(double v) const {
  if (v <= 0.0) return 0.0;
  const double a = p_.a_brake, J = p_.max_jerk;
  const double ramp = v >= a * a / J ? v * v / (2.0 * a) + v * a / (2.0 * J) : std::pow(v, 1.5) / std::sqrt(J);
  return ramp + v * lag_;
}

// true if starting the ramp one tick later would no longer stop at the planned gap
// the largest closing speed (up to c_max) whose stop (S-curve + lag + neighbour) uses at most approach_fraction of the room left
double CollisionFilter::safeClosingSpeed(double c_max, double gap, double neighbour_accel, double x_plan, double lag) const {
  double lo = 0.0, hi = std::max(c_max, 0.0);
  const double room = p_.approach_fraction * (gap - x_plan);
  auto fits = [&](double c) { return c * dt_ + c * lag + requiredDistance(c, neighbour_accel, lag) <= room; };
  if (fits(hi)) return hi;
  for (int k = 0; k < 30; ++k) {
    const double mid = 0.5 * (lo + hi);
    if (fits(mid)) lo = mid;
    else hi = mid;
  }
  return lo;
}

bool CollisionFilter::needBrake(double c, double gap, double neighbour_accel, double x_plan, double lag) const {
  if (c <= 0.0) return false;
  const double available = gap - x_plan - c * lag;
  const double coast = c * dt_;
  return coast + requiredDistance(c, neighbour_accel, lag) >= available;
}

std::vector<CollisionResult> CollisionFilter::apply(const std::vector<CollisionAgent>& agents) {
  const size_t n = agents.size();
  std::vector<CollisionResult> results(n);
  for (size_t i = 0; i < n; ++i) results[i].velocity = agents[i].velocity;
  if (n_ != n) {
    n_ = n;
    pairs_h_.assign(n * n, PairState());
    pairs_v_.assign(n * n, PairState());
  }
  if (!p_.enabled) return results;

  std::vector<std::vector<Limit>> limits(n);
  for (size_t i = 0; i < n; ++i)
    for (size_t j = i + 1; j < n; ++j) {
      channel(pairs_h_[i * n + j], i, j, false, agents, limits, results);
      channel(pairs_v_[i * n + j], i, j, true, agents, limits, results);
    }

  for (size_t b = 0; b < n; ++b) {
    if (limits[b].empty()) continue;
    // all limits together: v.dir may not exceed (nominal v.dir - excess) for every neighbour and channel
    Vec3 v = agents[b].velocity;
    for (int it = 0; it < p_.passes; ++it)
      for (const Limit& l : limits[b]) {
        const double want = agents[b].velocity.dot(l.dir) - l.excess;
        const double over = v.dot(l.dir) - want;
        if (over > 0.0) v -= over * l.dir;
      }
    results[b].velocity = v;
    results[b].blocked = (agents[b].velocity - v).norm() > p_.block_min_change;
  }
  if (p_.push_enabled) push(agents, results);
  return results;
}

// active push: every controlled, tracked drone is pushed away from every neighbour at about its height that is closer than
// push_gap. The push only opens the gap, so it never undoes the brake above.
void CollisionFilter::push(const std::vector<CollisionAgent>& agents, std::vector<CollisionResult>& results) const {
  const size_t n = agents.size();
  for (size_t i = 0; i < n; ++i) {
    if (!agents[i].valid || !agents[i].controlled || agents[i].stale) continue;
    Vec3 total = Vec3::Zero();
    for (size_t j = 0; j < n; ++j) {
      if (j == i || !agents[j].valid) continue;
      const Vec3 d = agents[i].position - agents[j].position;   // from the neighbour to this drone
      if (std::fabs(d.z()) >= p_.push_dz) continue;              // another layer: the planner keeps layers apart, nothing to push
      const double dh = std::hypot(d.x(), d.y());
      if (dh < MIN_H) continue;                                  // stacked: no horizontal direction
      const double gap = d.norm() - 2.0 * radius_;
      if (gap >= p_.push_gap) continue;
      const double s = std::min(1.0, (p_.push_gap - gap) / p_.push_gap);
      total += p_.push_speed * s * Vec3(d.x() / dh, d.y() / dh, 0.0);
      if (results[i].push_from < 0 || gap < results[i].push_gap) {
        results[i].push_from = static_cast<int>(j);
        results[i].push_gap = gap;
      }
    }
    const double mag = total.norm();
    if (mag <= 0.0) continue;
    if (mag > p_.push_speed) total *= p_.push_speed / mag;       // several neighbours: never faster than push_speed
    results[i].push = total;
    results[i].velocity += total;
    results[i].pushed = true;
  }
}

// One channel of one pair. horizontal: the line joining the two centres in the xy plane; vertical: the z axis.
// Two bodies offset by o in the other channel touch at a centre distance sqrt((2r)^2 - o^2) along this one, so the room left is
// measured against sqrt((2r + planned gap)^2 - o^2); at or above o = 2r + planned gap they cannot meet. The offset used is the one
// the pair will have at the end of the stop (the other channel is not braked by this one, so it may shrink meanwhile).
void CollisionFilter::channel(PairState& ps, size_t i, size_t j, bool vertical, const std::vector<CollisionAgent>& agents,
                              std::vector<std::vector<Limit>>& limits, std::vector<CollisionResult>& results) const {
  const CollisionAgent& ai = agents[i];
  const CollisionAgent& aj = agents[j];
  if (!ai.valid || !aj.valid) {
    ps = PairState();
    return;
  }
  const Vec3 D3 = aj.position - ai.position;
  const double dh = std::hypot(D3.x(), D3.y());
  const double dz = D3.z();
  const double xp = vertical ? x_plan_z_ : x_plan_;   // planned stop gap of this channel
  const double lg = vertical ? lag_z_ : lag_;         // lag of this channel's velocity loop
  const double touch = 2.0 * radius_ + xp;
  const double own = vertical ? std::fabs(dz) : dh;   // centre distance along this channel
  if (own < MIN_H) {                                   // no line to brake along (stacked / level)
    ps = PairState();
    return;
  }
  const Vec3 n_ij = vertical ? Vec3(0.0, 0.0, dz > 0.0 ? 1.0 : -1.0) : Vec3(D3.x() / dh, D3.y() / dh, 0.0);   // from i to j
  const double surface_gap = D3.norm() - 2.0 * radius_;   // for the log

  // who brakes: a drone this node steers; if both are, the one approaching faster (the other one is left alone)
  const bool can_i = ai.controlled && !ai.stale, can_j = aj.controlled && !aj.stale;
  if (!can_i && !can_j) {
    ps = PairState();
    return;
  }
  // velocities seen by the pair: a stale neighbour is assumed to fly straight at the other drone
  const Vec3 vi_eff = ai.stale ? Vec3(p_.stale_speed * n_ij) : ai.velocity;
  const Vec3 vj_eff = aj.stale ? Vec3(-p_.stale_speed * n_ij) : aj.velocity;
  int braker;
  if (can_i && !can_j) braker = static_cast<int>(i);
  else if (can_j && !can_i) braker = static_cast<int>(j);
  else {
    const double approach_i = vi_eff.dot(n_ij), approach_j = -vj_eff.dot(n_ij);
    braker = ps.braker;
    if (braker < 0) braker = approach_j > approach_i ? static_cast<int>(j) : static_cast<int>(i);
    else if (!ps.braking) {   // may hand over, but never in the middle of a brake
      if (braker == static_cast<int>(i) && approach_j > approach_i + SWITCH_MARGIN) braker = static_cast<int>(j);
      else if (braker == static_cast<int>(j) && approach_i > approach_j + SWITCH_MARGIN) braker = static_cast<int>(i);
    }
  }
  if (braker != ps.braker) ps = PairState();
  ps.braker = braker;

  const bool b_is_i = braker == static_cast<int>(i);
  const Vec3 dir = b_is_i ? n_ij : Vec3(-n_ij);        // braking drone -> neighbour
  const Vec3 vb = b_is_i ? vi_eff : vj_eff;            // the braking drone's nominal velocity
  const Vec3 vo = b_is_i ? vj_eff : vi_eff;            // the neighbour's velocity (left as it is)
  const double c_nom = (vb - vo).dot(dir);             // closing speed the nominal setpoints would give
  // the drone's real speed lags its setpoint (it can still be faster than the setpoint is now): plan the stop from the larger
  const CollisionAgent& ab = b_is_i ? ai : aj;
  const CollisionAgent& ao = b_is_i ? aj : ai;
  // closing speeds commanded within the lag window are still on their way to the drone: the real speed can still rise to them
  ps.hpos = (ps.hpos + 1) % PairState::HN;
  ps.hist[ps.hpos] = c_nom;   // overwritten below with what is really commanded
  ps.hcount = std::min(ps.hcount + 1, PairState::HN);
  double c_pipe = c_nom;
  for (int k = 0, n_w = std::min(ps.hcount, static_cast<int>(lg / dt_) + 1); k < n_w; ++k)
    c_pipe = std::max(c_pipe, ps.hist[(ps.hpos - k + PairState::HN) % PairState::HN]);
  double c_real = c_pipe;
  if (ab.has_measured && ao.has_measured) c_real = std::max(c_real, (ab.measured - ao.measured).dot(dir));
  else if (ab.has_measured && !ao.stale) c_real = std::max(c_real, (ab.measured - vo).dot(dir));

  // offset in the other channel at the end of the stop
  double other = vertical ? dh : std::fabs(dz);
  double other_closing;   // m/s, how fast that offset shrinks at the nominal setpoints
  if (vertical) other_closing = dh > MIN_H ? -(Vec3(D3.x(), D3.y(), 0.0) / dh).dot(Vec3(vj_eff.x() - vi_eff.x(), vj_eff.y() - vi_eff.y(), 0.0)) : 0.0;
  else other_closing = -(dz >= 0.0 ? 1.0 : -1.0) * (vj_eff.z() - vi_eff.z());
  if (other_closing > 0.0 && c_real > 0.0) {
    PairState probe;
    startRamp(probe, c_real);
    other = std::max(0.0, other - other_closing * (rampDuration(probe) + lg));
  }
  if (other >= touch) {   // clear of each other in the other channel for the whole stop: nothing to brake here
    ps = PairState();
    return;
  }
  const double gap = own - std::sqrt(touch * touch - other * other) + xp;   // = surface gap when the other offset is 0

  // how fast the neighbour is speeding up toward me (measured); the stop is planned with that, up to neighbour_accel
  const double approach_o = -vo.dot(dir);
  if (ps.seen) ps.accel_obs += 0.3 * ((approach_o - ps.approach_prev) / dt_ - ps.accel_obs);
  ps.approach_prev = approach_o;
  ps.seen = true;
  const double a_n = std::min(std::max(ps.accel_obs, 0.0), p_.neighbour_accel);

  if (!ps.braking) {
    const double far = xp + stopDistance(std::max(c_real, 0.0)) + (lg - lag_) * std::max(c_real, 0.0) + FAR_EXTRA;
    if (c_real <= 0.0 || gap > far || !needBrake(c_real, gap, a_n, xp, lg)) return;
    startRamp(ps, c_real);   // from the closing speed, acceleration 0
  }

  if (ps.cruise) {   // holding a closing speed that was safe: brake again when it no longer is
    if (needBrake(ps.c, gap, a_n, xp, lg)) {
      const double c_now = ps.c;
      ps.cruise = false;
      startRamp(ps, c_now);
    }
  }
  if (!ps.releasing && !ps.cruise) {
    // continue the ramp; if the planned gap would be missed (the pair was already too close), brake at a_brake at once
    ps.t += dt_;
    const double c_ramp = rampSpeed(ps, ps.t);
    const double available = gap - xp - c_ramp * lg;
    const double tt = std::max(0.0, rampDuration(ps) - ps.t) + lg;
    if (!ps.emergency && rampRemaining(ps, ps.t) + 0.5 * a_n * tt * tt > available) {
      ps.emergency = true;
      ps.c_e = c_ramp;
      ps.t_e = ps.t;
    }
    ps.c = rampSpeed(ps, ps.t);
    // the brake is done (stopped): let the allowed closing speed rise, jerk limited, to the largest speed from which a stop fits
    // at this gap (at most the nominal one), so the drone creeps closer instead of staying where the fast stop ended
    if (ps.t >= rampDuration(ps) && c_nom > 0.0) {
      const double c_safe = safeClosingSpeed(c_nom, gap, a_n, xp, lg);
      if (c_safe >= MIN_RELEASE_SPEED) {
        ps.releasing = true;
        ps.t_r = 0.0;
        ps.c_r0 = ps.c;
        ps.c_tgt = c_safe;
        ps.a_peak_r = std::min(p_.a_brake, std::sqrt((ps.c_tgt - ps.c_r0) * p_.max_jerk));
      }
    }
  }
  if (ps.releasing) {
    ps.t_r += dt_;
    const double delta = ps.c_tgt - ps.c_r0;
    if (delta <= 1e-6 || ps.t_r >= fallDuration(delta, ps.a_peak_r, p_.max_jerk)) {   // risen to the target
      if (ps.c_tgt >= c_nom - 0.005) {   // the nominal speed itself is safe: fully released
        ps = PairState();
        ps.braker = braker;
        ps.seen = true;
        ps.approach_prev = approach_o;
        return;
      }
      ps.releasing = false;   // cruise at the safe speed until a brake is needed again
      ps.cruise = true;
      ps.c = ps.c_tgt;
    } else {
      ps.c = ps.c_tgt - fallSpeed(delta, ps.a_peak_r, p_.max_jerk, ps.t_r);
      if (needBrake(ps.c, gap, a_n, xp, lg)) {   // closing in again while rising: brake from the speed reached
        const double c_now = ps.c;
        ps.releasing = false;
        startRamp(ps, c_now);
      }
    }
  }

  // done: the nominal closing speed is below the ramp and no brake is needed any more
  if (!ps.releasing && c_nom <= ps.c && !needBrake(std::max(c_nom, 0.0), gap, a_n, xp, lg)) {
    ps.braking = false;
    return;
  }
  const double excess = c_nom - std::min(c_nom, ps.c);
  ps.hist[ps.hpos] = c_nom - excess;   // what is really commanded
  if (excess > 0.0) limits[braker].push_back({dir, excess});
  CollisionResult& r = results[braker];
  if (r.nearest < 0 || surface_gap < r.nearest_gap) {
    r.nearest = static_cast<int>(b_is_i ? j : i);
    r.nearest_gap = surface_gap;
  }
}

}  // namespace magis_swarm_control
