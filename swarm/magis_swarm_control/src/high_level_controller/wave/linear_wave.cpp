#include "magis_swarm_control/high_level_controller/wave/linear_wave.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"

namespace magis_swarm_control {

namespace {
constexpr double TWO_PI = 6.283185307179586;

// formats two numbers into a refusal message
std::string text(const char* format, double a, double b) {
  char buffer[160];
  std::snprintf(buffer, sizeof(buffer), format, a, b);
  return buffer;
}
}  // namespace

// stores the wave settings
LinearWave::LinearWave(const WaveParams& p) : p_(p), hold_time_(p.cycles * p.period) {}

// checks the drones lie on a line (within line_tol) and sorts them along it; that order sets each drone's wave phase
LinearWave::CheckResult LinearWave::check(const std::vector<DroneId>& drones, const SwarmSnapshot& snap) const {
  CheckResult r;
  const int n = static_cast<int>(drones.size());
  if (n < 2) {
    r.reason = "a linear wave needs at least 2 drones";
    return r;
  }
  std::vector<Vec3> pts;
  for (DroneId d : drones) {
    if (d < 0 || d >= static_cast<int>(snap.drones.size())) {
      r.reason = "unknown drone id in the wave";
      return r;
    }
    pts.push_back(snap.drones[d].position);
  }

  // best-fit direction in xy: principal axis of the covariance of the points
  double mx = 0.0, my = 0.0, mz = 0.0;
  for (const Vec3& q : pts) { mx += q.x(); my += q.y(); mz += q.z(); }
  mx /= n; my /= n; mz /= n;
  double sxx = 0.0, sxy = 0.0, syy = 0.0;
  for (const Vec3& q : pts) {
    sxx += (q.x() - mx) * (q.x() - mx);
    sxy += (q.x() - mx) * (q.y() - my);
    syy += (q.y() - my) * (q.y() - my);
  }
  const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  double dx = std::cos(angle), dy = std::sin(angle);
  if (dx < -1e-9 || (std::fabs(dx) <= 1e-9 && dy < 0.0)) { dx = -dx; dy = -dy; }   // point to +x (then +y)

  // deviation = distance to the horizontal line through the centroid (perpendicular in xy, plus height)
  std::vector<std::pair<double, DroneId>> along;
  for (int i = 0; i < n; ++i) {
    const double ex = pts[i].x() - mx, ey = pts[i].y() - my, ez = pts[i].z() - mz;
    const double s = ex * dx + ey * dy;
    const double perp = -ex * dy + ey * dx;
    r.max_deviation = std::max(r.max_deviation, std::sqrt(perp * perp + ez * ez));
    along.emplace_back(s, drones[i]);
  }
  std::sort(along.begin(), along.end());
  for (const auto& a : along) r.order.push_back(a.second);
  if (r.max_deviation > p_.line_tol) {
    r.reason = text("not in the expected formation: drones are up to %.3f m off a line (line_tol %.3f m)",
                    r.max_deviation, p_.line_tol);
    return r;
  }
  r.ok = true;
  return r;
}

// refuses if the peak speed 2 pi A / period is above max_speed
std::string LinearWave::startRefusal() const {
  const double peak = TWO_PI * p_.amplitude / p_.period;
  if (peak > p_.max_speed)
    return text("wave refused: peak speed %.3f m/s is above max_speed %.3f m/s", peak, p_.max_speed);
  return "";
}

// stores the order and every drone's start point and starts the wave clock
void LinearWave::start(const std::vector<DroneId>& order, const SwarmSnapshot& snap, double now) {
  order_ = order;
  start_points_.clear();
  for (DroneId d : order_) {
    start_points_.push_back(d >= 0 && d < static_cast<int>(snap.drones.size()) ? snap.drones[d].position
                                                                                : Vec3::Zero());
  }
  t0_ = now;
  stopping_ = false;
  phase_ = WavePhase::RUNNING;
}

// starts the ramp down from the amplitude it has now
void LinearWave::stop(double now) {
  if (phase_ != WavePhase::RUNNING) return;
  double a = 0.0, da = 0.0;
  amplitude(now, a, da);
  stopping_ = true;
  stop_time_ = now;
  stop_amplitude_ = a;
  phase_ = WavePhase::STOPPING;
}

// moves the wave phase on: running -> done after the ramps and all cycles, stopping -> done after ramp_time
void LinearWave::step(double now) {
  const double t = now - t0_;
  if (phase_ == WavePhase::RUNNING) {
    if (t >= 2.0 * p_.ramp_time + hold_time_) phase_ = WavePhase::DONE;
  } else if (phase_ == WavePhase::STOPPING) {
    if (now - stop_time_ >= p_.ramp_time) phase_ = WavePhase::DONE;
  }
}

// wave height a(t) and its rate: ramps up (min jerk), holds for cycles x period, ramps down; after a stop it falls from the height it had
void LinearWave::amplitude(double now, double& a, double& da) const {
  a = 0.0;
  da = 0.0;
  if (phase_ == WavePhase::IDLE) return;
  const double R = p_.ramp_time;
  if (stopping_) {   // falls from the amplitude it had when STOP came
    const double tau = (now - stop_time_) / R;
    if (tau >= 1.0) return;
    const MinJerkSample m = minJerk(std::max(0.0, tau));
    a = stop_amplitude_ * (1.0 - m.s);
    da = -stop_amplitude_ * m.ds / R;
    return;
  }
  const double t = now - t0_;
  const double hold_end = R + hold_time_;
  if (t <= 0.0) return;
  if (t < R) {
    const MinJerkSample m = minJerk(t / R);
    a = p_.amplitude * m.s;
    da = p_.amplitude * m.ds / R;
  } else if (t < hold_end) {
    a = p_.amplitude;
  } else if (t < hold_end + R) {
    const MinJerkSample m = minJerk((t - hold_end) / R);
    a = p_.amplitude * (1.0 - m.s);
    da = -p_.amplitude * m.ds / R;
  }
}

// wanted point of one drone: its start x, y and z + a sin(w t - j phase_step), with the velocity of that (the drone's place in the line is j)
ReferencePoint LinearWave::reference(DroneId d, double now) const {
  ReferencePoint ref;
  const auto it = std::find(order_.begin(), order_.end(), d);
  if (it == order_.end()) return ref;
  const int j = static_cast<int>(it - order_.begin());
  ref.position = start_points_[j];
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return ref;   // back at the start point, at rest
  double a = 0.0, da = 0.0;
  amplitude(now, a, da);
  const double t = now - t0_;
  const double w = TWO_PI / p_.period;
  const double arg = w * t - j * p_.phaseStepFor(static_cast<int>(order_.size()));
  ref.position.z() += a * std::sin(arg);
  ref.velocity.z() = da * std::sin(arg) + a * w * std::cos(arg);
  return ref;
}

}  // namespace magis_swarm_control
