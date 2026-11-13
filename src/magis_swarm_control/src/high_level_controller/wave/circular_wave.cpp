#include "magis_swarm_control/high_level_controller/wave/circular_wave.hpp"

#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <sstream>

namespace magis_swarm_control {

namespace {
constexpr double kTwoPi = 6.283185307179586;
constexpr double kEps = 1e-9;

// formats the speeds into a refusal message
std::string fmtSpeed(const char* fmt, double a, double b, double c, double d) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), fmt, a, b, c, d);
  return buf;
}
}  // namespace

// stores the settings and builds the up and down wave that runs inside the ring
CircularWave::CircularWave(const WaveParams& p) : p_(p), wave_(p) {}

// ----------------------------------------------------------------------------------------------- fit

// centre and radius of the circle the drones lie on, and each drone's distance and angle; fails if there are fewer than 3 drones or they are on a line
CircularWave::Fit CircularWave::fitCircle(const std::vector<Vec3>& pts) {
  Fit f{false, Vec3::Zero(), 0.0, {}, {}, ""};
  const size_t n = pts.size();
  if (n < 3) {
    f.reason = "not in the expected formation: a circle needs at least 3 drones";
    return f;
  }
  double mx = 0.0, my = 0.0, mz = 0.0;
  for (const auto& q : pts) { mx += q.x(); my += q.y(); mz += q.z(); }
  mx /= n; my /= n; mz /= n;
  double suu = 0, svv = 0, suv = 0, suuu = 0, svvv = 0, suvv = 0, svuu = 0;
  for (const auto& q : pts) {
    const double u = q.x() - mx, v = q.y() - my;
    suu += u * u; svv += v * v; suv += u * v;
    suuu += u * u * u; svvv += v * v * v; suvv += u * v * v; svuu += v * u * u;
  }
  const double det = suu * svv - suv * suv;
  const double scale = (suu + svv) * (suu + svv);
  if (scale <= 0.0 || det < 1e-9 * scale) {
    f.reason = "not in the expected formation: the drones are on a line, not on a circle";
    return f;
  }
  const double b1 = 0.5 * (suuu + suvv), b2 = 0.5 * (svvv + svuu);
  const double uc = (b1 * svv - b2 * suv) / det;
  const double vc = (suu * b2 - suv * b1) / det;
  f.centre = Vec3(mx + uc, my + vc, mz);
  f.radius = std::sqrt(uc * uc + vc * vc + (suu + svv) / n);
  for (const auto& q : pts) {
    const double dx = q.x() - f.centre.x(), dy = q.y() - f.centre.y();
    f.dist.push_back(std::hypot(dx, dy));
    f.angle.push_back(std::atan2(dy, dx));
  }
  f.ok = true;
  return f;
}

// checks the drones surround a circle (no angular gap of pi or more) and are within circle_tol of it; sorts them by angle
CircularWave::CheckResult CircularWave::check(const std::vector<DroneId>& drones, const SwarmSnapshot& snap) const {
  CheckResult r;
  std::vector<Vec3> pts;
  for (DroneId d : drones) {
    if (d < 0 || d >= static_cast<int>(snap.drones.size())) {
      r.reason = "not in the expected formation: unknown drone id";
      return r;
    }
    pts.push_back(snap.drones[d].position);
  }
  const Fit f = fitCircle(pts);
  if (!f.ok) {
    r.reason = f.reason;
    return r;
  }
  r.centre = f.centre;
  r.radius = f.radius;

  // the drones must be spread around the ring: the largest angular gap between neighbours stays below pi
  std::vector<size_t> idx(drones.size());
  std::iota(idx.begin(), idx.end(), 0);
  std::sort(idx.begin(), idx.end(), [&](size_t a, size_t b) { return f.angle[a] < f.angle[b]; });
  double max_gap = 0.0;
  for (size_t k = 0; k < idx.size(); ++k) {
    const double a = f.angle[idx[k]];
    const double b = f.angle[idx[(k + 1) % idx.size()]];
    double gap = b - a;
    if (gap <= 0.0) gap += kTwoPi;
    max_gap = std::max(max_gap, gap);
  }
  if (max_gap >= 3.141592653589793) {
    r.reason = "not in the expected formation: the drones are not spread around a circle";
    return r;
  }
  for (size_t k = 0; k < drones.size(); ++k) {
    const double dev = std::fabs(f.dist[k] - f.radius);
    r.max_deviation = std::max(r.max_deviation, dev);
  }
  if (r.max_deviation > p_.circle_tol) {
    std::ostringstream os;
    os << "not in the expected formation: a drone is " << r.max_deviation << " m off the fitted circle (radius "
       << f.radius << " m, circle_tol " << p_.circle_tol << " m)";
    r.reason = os.str();
    return r;
  }
  for (size_t k : idx) r.order.push_back(drones[k]);
  r.ok = true;
  return r;
}

// refuses if the combined peak speed (rotation + vertical) is above max_speed
std::string CircularWave::startRefusal(const WaveParams& p, double radius) {
  const double rot = PEAK_SPEED * radius * kTwoPi * p.laps / p.lap_time;   // m/s, peak of the min-jerk rotation
  const double vert = kTwoPi * p.amplitude / p.period;                     // m/s, peak of the vertical sine
  const double peak = std::sqrt(rot * rot + vert * vert);
  if (peak <= p.max_speed) return "";
  return fmtSpeed("wave refused: combined peak speed %.3f m/s (rotation %.3f + vertical %.3f) is above max_speed %.3f m/s",
                  peak, rot, vert, p.max_speed);
}

// the same check with this wave's settings and radius
std::string CircularWave::startRefusal() const { return startRefusal(p_, radius_); }

// ----------------------------------------------------------------------------------------------- rotation

// ring angle phi and turning speed omega now: min jerk over lap_time, or the stopping curve after a STOP
void CircularWave::rotation(double now, double& phi, double& omega) const {
  phi = 0.0;
  omega = 0.0;
  if (phase_ == WavePhase::IDLE) return;
  if (stopping_ && now >= stop_.t0) {
    const double t = now - stop_.t0;
    if (t >= stop_.T) {
      phi = stop_.phi_end;
      return;
    }
    const double* c = stop_.c;
    phi = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    omega = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])));
    return;
  }
  const double tau = (now - t0_) / p_.lap_time;
  const MinJerkSample m = minJerk(tau);
  phi = kTwoPi * p_.laps * m.s;
  omega = tau >= 1.0 ? 0.0 : kTwoPi * p_.laps * m.ds / p_.lap_time;
}

// true when the ring has finished turning
bool CircularWave::rotationDone(double now) const {
  if (phase_ == WavePhase::IDLE) return true;
  if (stopping_) return now - stop_.t0 >= stop_.T;
  return now - t0_ >= p_.lap_time;
}

// plans how to finish the lap after a STOP: a smooth curve to the next start point that never reverses; false if none fits (the rotation then runs to its normal end)
// Finish the current lap: a quintic from the present angle, speed and acceleration to the next multiple of 2 pi
// with zero speed and acceleration. The shortest duration whose speed never goes negative (never reverses) and
// stays below the larger of the present speed and the normal peak is used; if the lap end is too close to stop
// smoothly, the next multiple of 2 pi is tried, up to the normal end of the rotation.
bool CircularWave::planStop(double now) {
  const double tau = (now - t0_) / p_.lap_time;
  if (tau >= 1.0) return false;   // the rotation is finished already
  const MinJerkSample m = minJerk(tau);
  const double L = kTwoPi * p_.laps;
  const double phi0 = L * m.s, w0 = L * m.ds / p_.lap_time, a0 = L * m.dds / (p_.lap_time * p_.lap_time);
  const double w_cap = std::max(w0, PEAK_SPEED * L / p_.lap_time) * 1.0001;
  stop_ = Stop();
  stop_.t0 = now;
  stop_.phi0 = phi0;
  stop_.omega0 = w0;
  stop_.alpha0 = a0;
  for (int k = static_cast<int>(std::ceil(phi0 / kTwoPi - kEps)); k <= p_.laps; ++k) {
    const double target = kTwoPi * k;
    const double D = target - phi0;
    if (D < kEps && w0 < kEps) {   // already on a start point and at rest
      stop_.T = 0.0;
      stop_.phi_end = target;
      return true;
    }
    if (D <= 0.0) continue;
    for (double T = T_MIN; T < 4.0 * p_.lap_time + T_MIN; T *= 1.05) {
      const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
      double c[6];
      c[0] = phi0;
      c[1] = w0;
      c[2] = a0 / 2.0;
      c[3] = (20.0 * D - 12.0 * w0 * T - 3.0 * a0 * T2) / (2.0 * T3);
      c[4] = (-30.0 * D + 16.0 * w0 * T + 3.0 * a0 * T2) / (2.0 * T4);
      c[5] = (12.0 * D - 6.0 * w0 * T - a0 * T2) / (2.0 * T5);
      bool ok = true;
      for (int i = 0; i <= 400 && ok; ++i) {
        const double t = T * i / 400.0;
        const double w = c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5])));
        if (w < -kEps || w > w_cap) ok = false;
      }
      if (!ok) continue;
      for (int i = 0; i < 6; ++i) stop_.c[i] = c[i];
      stop_.T = T;
      stop_.phi_end = target;
      return true;
    }
  }
  return false;
}

// ----------------------------------------------------------------------------------------------- run

// starts the up and down wave, fits the circle from the present positions and stores each drone's radius and angle
void CircularWave::start(const std::vector<DroneId>& order, const SwarmSnapshot& snap, double now) {
  wave_.start(order, snap, now);
  t0_ = now;
  stopping_ = false;
  r_.clear();
  theta_.clear();
  std::vector<Vec3> pts;
  for (DroneId d : wave_.order()) pts.push_back(d >= 0 && d < static_cast<int>(snap.drones.size()) ? snap.drones[d].position : Vec3::Zero());
  const Fit f = fitCircle(pts);
  if (!f.ok) {   // check() should have caught this
    phase_ = WavePhase::DONE;
    return;
  }
  centre_ = f.centre;
  radius_ = f.radius;
  r_ = f.dist;
  theta_ = f.angle;
  phase_ = WavePhase::RUNNING;
}

// ramps the up and down wave down and plans the smooth end of the rotation
void CircularWave::stop(double now) {
  if (phase_ != WavePhase::RUNNING) return;
  wave_.stop(now);   // amplitude ramps down
  if (!rotationDone(now)) {
    if (planStop(now)) {
      stopping_ = true;
    }   // else: the rotation runs on to its normal end (min-jerk, ends on the start points)
  }
  phase_ = WavePhase::STOPPING;
}

// moves on; done only when both the up and down wave and the rotation are done
void CircularWave::step(double now) {
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return;
  wave_.step(now);
  if (wave_.phase() == WavePhase::DONE && rotationDone(now)) phase_ = WavePhase::DONE;
}

// wanted point of one drone: its angle plus the ring rotation on the circle, with the up and down wave for z
ReferencePoint CircularWave::reference(DroneId d, double now) const {
  ReferencePoint ref = wave_.reference(d, now);   // start point, z and vertical velocity from the vertical wave
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return ref;
  const auto& order = wave_.order();
  const auto it = std::find(order.begin(), order.end(), d);
  if (it == order.end()) return ref;
  const size_t j = static_cast<size_t>(it - order.begin());
  if (j >= r_.size()) return ref;
  double phi = 0.0, omega = 0.0;
  rotation(now, phi, omega);
  const double th = theta_[j] + phi;
  ref.position.x() = centre_.x() + r_[j] * std::cos(th);
  ref.position.y() = centre_.y() + r_[j] * std::sin(th);
  ref.velocity.x() = -r_[j] * omega * std::sin(th);
  ref.velocity.y() = r_[j] * omega * std::cos(th);
  return ref;
}

}  // namespace magis_swarm_control
