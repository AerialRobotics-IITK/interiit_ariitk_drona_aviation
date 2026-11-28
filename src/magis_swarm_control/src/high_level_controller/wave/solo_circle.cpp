#include "magis_swarm_control/high_level_controller/wave/solo_circle.hpp"

#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double kTwoPi = 6.283185307179586;

// integral of the min-jerk curve s from 0 to tau (0..1): the angle covered while speeding up, in units of w * ramp
double minJerkArea(double tau) {
  const double t4 = tau * tau * tau * tau;
  return t4 * (2.5 - 3.0 * tau + tau * tau);
}
}  // namespace

// one radius from the drone toward the room centre (xy); the drone itself sits on the circle
Vec3 SoloCircle::centreFor(const Vec3& start, const Vec3& room_centre, double radius) {
  double dx = room_centre.x() - start.x(), dy = room_centre.y() - start.y();
  const double d = std::hypot(dx, dy);
  if (d < 0.05) {
    dx = -1.0;
    dy = 0.0;
  } else {
    dx /= d;
    dy /= d;
  }
  return Vec3(start.x() + radius * dx, start.y() + radius * dy, start.z());
}

// stores the circle and starts the clock
void SoloCircle::start(DroneId drone, const Vec3& start, const Vec3& centre, double lap_time, int laps, double ramp_time, double now) {
  drone_ = drone;
  start_ = start;
  centre_ = centre;
  radius_ = std::hypot(start.x() - centre.x(), start.y() - centre.y());
  theta0_ = std::atan2(start.y() - centre.y(), start.x() - centre.x());
  lap_time_ = lap_time;
  laps_ = laps;
  ramp_ = ramp_time;
  t0_ = now;
  phase_ = WavePhase::RUNNING;
}

// the slow-down begins at laps * lap_time, so ending after k laps needs k * lap_time >= the time passed
void SoloCircle::stop(double now) {
  if (phase_ != WavePhase::RUNNING) return;
  const int reachable = std::max(1, static_cast<int>(std::ceil((now - t0_) / lap_time_)));
  laps_ = std::min(laps_, std::max(reachable, static_cast<int>(std::ceil(ramp_ / lap_time_))));
  phase_ = WavePhase::STOPPING;
}

// done when the whole time has passed
void SoloCircle::step(double now) {
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return;
  if (now - t0_ >= duration()) phase_ = WavePhase::DONE;
}

// ring angle and turning speed: speed up, constant, slow down
void SoloCircle::angle(double t, double& phi, double& omega) const {
  const double w = kTwoPi / lap_time_;
  const double constant_end = laps_ * lap_time_;   // = ramp + (laps * lap_time - ramp) of constant speed
  if (t <= 0.0) {
    phi = 0.0;
    omega = 0.0;
  } else if (t >= duration()) {
    phi = kTwoPi * laps_;
    omega = 0.0;
  } else if (t < ramp_ && t < constant_end) {
    phi = w * ramp_ * minJerkArea(t / ramp_);
    omega = w * minJerk(t / ramp_).s;
  } else if (t < constant_end) {
    phi = w * (t - 0.5 * ramp_);
    omega = w;
  } else {
    const double u = t - constant_end;
    phi = w * (constant_end - 0.5 * ramp_) + w * (u - ramp_ * minJerkArea(u / ramp_));
    omega = w * (1.0 - minJerk(u / ramp_).s);
  }
}

// wanted point on the circle with its velocity; the start point before and after
ReferencePoint SoloCircle::reference(DroneId d, double now) const {
  ReferencePoint ref;
  if (d != drone_) return ref;
  ref.position = start_;
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return ref;
  double phi = 0.0, omega = 0.0;
  angle(now - t0_, phi, omega);
  const double th = theta0_ + phi;
  ref.position.x() = centre_.x() + radius_ * std::cos(th);
  ref.position.y() = centre_.y() + radius_ * std::sin(th);
  ref.velocity.x() = -radius_ * omega * std::sin(th);
  ref.velocity.y() = radius_ * omega * std::cos(th);
  return ref;
}

}  // namespace magis_swarm_control
