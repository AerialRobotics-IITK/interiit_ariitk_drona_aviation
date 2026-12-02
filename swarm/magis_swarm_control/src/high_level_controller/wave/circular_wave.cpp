#include "magis_swarm_control/high_level_controller/wave/circular_wave.hpp"

#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"
#include "magis_swarm_control/high_level_controller/wave/ring_profile.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <sstream>

namespace magis_swarm_control {

namespace {
constexpr double kTwoPi = 6.283185307179586;
constexpr double kEps = 1e-9;
constexpr double kMaxRingAccel = 1.0;   // m/s^2, continuous mode: largest ring acceleration (centripetal + tangential) accepted

// the vertical wave's settings: CONTINUOUS computes z itself (the LinearWave keeps only the order, start points and timing)
WaveParams verticalParams(const WaveParams& p) { return p; }

// formats the speeds into a refusal message
std::string fmtSpeed(const char* fmt, double a, double b, double c, double d) {
  char buf[256];
  std::snprintf(buf, sizeof(buf), fmt, a, b, c, d);
  return buf;
}
}  // namespace

// stores the settings and builds the up and down wave that runs inside the ring
CircularWave::CircularWave(const WaveParams& p)
    : p_(p), wave_(verticalParams(p)), continuous_(p.circle_mode == CircleMode::CONTINUOUS) {
  // CONTINUOUS: the LinearWave's timing matches the rotation (2 ramp + hold = turn / omega + ramp); its own sine is not used
  if (continuous_) wave_.setHoldTime(kTwoPi * p_.ring_laps / p_.ring_omega - p_.ramp_time);
}

// s the ring turns: the whole wave time (rotate_once), or ring_laps laps at ring_omega plus one ramp (continuous)
double CircularWave::rotationDuration() const {
  return continuous_ ? constantSpeedRingDuration(p_.ring_omega, p_.ramp_time, kTwoPi * p_.ring_laps) : p_.lap_time;
}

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
  // continuous: the equations put the drones exactly 2 pi / N apart; each must be within circle_tol of its point
  if (p_.circle_mode == CircleMode::CONTINUOUS) {
    std::vector<double> ang;
    for (size_t k : idx) ang.push_back(f.angle[k]);
    const double th0 = evenOffset(ang);
    const size_t n = idx.size();
    for (size_t j = 0; j < n; ++j) {
      const double th = th0 + kTwoPi * j / n;
      const Vec3& q = pts[idx[j]];
      const double off = std::hypot(q.x() - (f.centre.x() + f.radius * std::cos(th)), q.y() - (f.centre.y() + f.radius * std::sin(th)));
      if (off > p_.circle_tol) {
        std::ostringstream os;
        os << "not in the expected formation: the drones are not evenly spaced round the ring (one is " << off
           << " m from its point 2 pi / " << n << " apart, circle_tol " << p_.circle_tol << " m)";
        r.reason = os.str();
        return r;
      }
    }
  }
  for (size_t k : idx) r.order.push_back(drones[k]);
  r.ok = true;
  return r;
}

// theta0 = circular mean of (angle_j - 2 pi j / N): the evenly spaced pattern nearest to the measured angles
double CircularWave::evenOffset(const std::vector<double>& ang) {
  double sx = 0.0, sy = 0.0;
  const size_t n = ang.size();
  for (size_t j = 0; j < n; ++j) {
    const double d = ang[j] - kTwoPi * j / n;
    sx += std::cos(d);
    sy += std::sin(d);
  }
  return std::atan2(sy, sx);
}

// refuses a wave that is too big or too fast (see the header); the climb rate against the low level and the heights
// and arena are checked by the high level
std::string CircularWave::startRefusal(const WaveParams& p, double radius, int n) {
  if (p.circle_mode == CircleMode::CONTINUOUS) {
    const double w = p.ring_omega, wz = p.ringOmegaZ(n);   // omega_z = k (N/2) omega
    if (radius > p.ring_max_radius)
      return fmtSpeed("wave refused: ring radius %.3f m is above ring_max_radius %.3f m (%.0f drones, A %.2f m)", radius,
                      p.ring_max_radius, static_cast<double>(n), p.ring_amplitude);
    if (p.ring_amplitude > p.ring_max_amplitude)
      return fmtSpeed("wave refused: ring_amplitude %.3f m is above ring_max_amplitude %.3f m (%.0f drones, R %.2f m)",
                      p.ring_amplitude, p.ring_max_amplitude, static_cast<double>(n), radius);
    if (radius * w > p.max_speed_xy)
      return fmtSpeed("wave refused: ring speed R omega = %.3f x %.3f = %.3f m/s is above max_speed_xy %.3f m/s", radius, w,
                      radius * w, p.max_speed_xy);
    if (p.ring_amplitude * wz > p.max_speed_z)
      return fmtSpeed("wave refused: z speed A k (N/2) omega = %.3f x %.3f = %.3f m/s is above max_speed_z %.3f m/s",
                      p.ring_amplitude, wz, p.ring_amplitude * wz, p.max_speed_z);
    // centripetal R w^2 at full speed; tangential R alpha peaks at 1.875 w / ramp_time mid-ramp (counted together: safe side)
    const double a_c = radius * w * w, a_t = p.ramp_time > 0.0 ? radius * PEAK_SPEED * w / p.ramp_time : 0.0;
    const double acc = std::sqrt(a_c * a_c + a_t * a_t);
    if (acc > kMaxRingAccel)
      return fmtSpeed("wave refused: ring acceleration %.3f m/s^2 (centripetal %.3f, tangential %.3f) is above %.1f m/s^2", acc, a_c, a_t,
                      kMaxRingAccel);
    if (kTwoPi * p.ring_laps / w < p.ramp_time)
      return fmtSpeed("wave refused: %.0f lap(s) at %.3f rad/s take %.2f s, less than ramp_time %.2f s", p.ring_laps, w,
                      kTwoPi * p.ring_laps / w, p.ramp_time);
    return "";
  }
  const double rot = PEAK_SPEED * radius * kTwoPi * p.laps / p.lap_time;   // m/s, peak of the min-jerk rotation
  const double vert = kTwoPi * p.amplitude / p.period;                     // m/s, peak of the vertical sine
  const double peak = std::sqrt(rot * rot + vert * vert);
  if (peak <= p.max_speed) return "";
  return fmtSpeed("wave refused: combined peak speed %.3f m/s (rotation %.3f + vertical %.3f) is above max_speed %.3f m/s",
                  peak, rot, vert, p.max_speed);
}

// ----------------------------------------------------------------------------------------------- rotation

// ring angle phi and turning speed omega now (see the 4-argument version)
void CircularWave::rotation(double now, double& phi, double& omega) const {
  double alpha = 0.0;
  rotation(now, phi, omega, alpha);
}

// ring angle, speed and acceleration now: min jerk over lap_time (rotate_once), constant speed with min-jerk ramps
// (continuous), or the stopping curve after a STOP
void CircularWave::rotation(double now, double& phi, double& omega, double& alpha) const {
  phi = 0.0;
  omega = 0.0;
  alpha = 0.0;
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
    alpha = 2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5]));
    return;
  }
  if (continuous_) {
    const RingAngle r = constantSpeedRing(now - t0_, p_.ring_omega, p_.ramp_time, kTwoPi * p_.ring_laps);
    phi = r.phi;
    omega = r.omega;
    alpha = r.alpha;
    return;
  }
  const double tau = (now - t0_) / p_.lap_time;
  const MinJerkSample m = minJerk(tau);
  phi = kTwoPi * p_.laps * m.s;
  omega = tau >= 1.0 ? 0.0 : kTwoPi * p_.laps * m.ds / p_.lap_time;
  alpha = tau >= 1.0 || tau < 0.0 ? 0.0 : kTwoPi * p_.laps * m.dds / (p_.lap_time * p_.lap_time);
}

// true when the ring has finished turning
bool CircularWave::rotationDone(double now) const {
  if (phase_ == WavePhase::IDLE) return true;
  if (stopping_) return now - stop_.t0 >= stop_.T;
  return now - t0_ >= rotationDuration();
}

// plans how to finish the lap after a STOP: a smooth curve to the next start point that never reverses; false if none fits (the rotation then runs to its normal end)
// Finish the current lap: a quintic from the present angle, speed and acceleration to the next multiple of 2 pi
// with zero speed and acceleration. The shortest duration whose speed never goes negative (never reverses) and
// stays below the larger of the present speed and the normal peak is used; if the lap end is too close to stop
// smoothly, the next multiple of 2 pi is tried, up to the normal end of the rotation.
bool CircularWave::planStop(double now) {
  if (rotationDone(now)) return false;   // the rotation is finished already
  // the present state of whichever profile runs (called before stopping_ is set)
  double phi0 = 0.0, w0 = 0.0, a0 = 0.0;
  rotation(now, phi0, w0, a0);
  const int laps = continuous_ ? p_.ring_laps : p_.laps;
  const double peak = continuous_ ? p_.ring_omega : PEAK_SPEED * kTwoPi * p_.laps / p_.lap_time;
  const double w_cap = std::max(w0, peak) * 1.0001;
  stop_ = Stop();
  stop_.t0 = now;
  stop_.phi0 = phi0;
  stop_.omega0 = w0;
  stop_.alpha0 = a0;
  for (int k = static_cast<int>(std::ceil(phi0 / kTwoPi - kEps)); k <= laps; ++k) {
    const double target = kTwoPi * k;
    const double D = target - phi0;
    if (D < kEps && w0 < kEps) {   // already on a start point and at rest
      stop_.T = 0.0;
      stop_.phi_end = target;
      return true;
    }
    if (D <= 0.0) continue;
    for (double T = T_MIN; T < 4.0 * rotationDuration() + T_MIN; T *= 1.05) {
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
  if (continuous_) {   // the equations: one radius R, drones exactly 2 pi / N apart from the formation's orientation
    const size_t n = theta_.size();
    const double th0 = evenOffset(theta_);
    for (size_t j = 0; j < n; ++j) {
      r_[j] = radius_;
      theta_[j] = th0 + kTwoPi * j / n;
    }
  }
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
  double phi = 0.0, omega = 0.0, alpha = 0.0;
  rotation(now, phi, omega, alpha);
  const double th = theta_[j] + phi;
  const double c = std::cos(th), s = std::sin(th);
  ref.position.x() = centre_.x() + r_[j] * c;
  ref.position.y() = centre_.y() + r_[j] * s;
  ref.velocity.x() = -r_[j] * omega * s;
  ref.velocity.y() = r_[j] * omega * c;
  // tangential (alpha) and centripetal (omega^2) parts; not used by the low level today (no acceleration feed-forward)
  ref.acceleration.x() = -r_[j] * (alpha * s + omega * omega * c);
  ref.acceleration.y() = r_[j] * (alpha * c - omega * omega * s);
  if (continuous_ && p_.ring_omega > 0.0) {
    // Z = z0 + A s sin(k phi - phz j), s = omega(t) / omega_ring, k = z_omega_k N / 2 (z_omega_k = the k of WAVE [k], default 1)
    const double k = p_.z_omega_k * 0.5 * static_cast<double>(order.size());
    const double arg = k * phi - p_.z_phase_step * static_cast<double>(j);
    const double A = p_.ring_amplitude, sc = omega / p_.ring_omega, dsc = alpha / p_.ring_omega;
    ref.position.z() = wave_.startPoints()[j].z() + A * sc * std::sin(arg);
    ref.velocity.z() = A * (dsc * std::sin(arg) + sc * k * omega * std::cos(arg));
  }
  return ref;
}

}  // namespace magis_swarm_control
