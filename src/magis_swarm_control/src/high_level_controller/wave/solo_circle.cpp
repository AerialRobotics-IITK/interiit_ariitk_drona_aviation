#include "magis_swarm_control/high_level_controller/wave/solo_circle.hpp"

#include "magis_swarm_control/high_level_controller/wave/ring_profile.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double kTwoPi = 6.283185307179586;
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

// ring angle and turning speed: speed up, constant, slow down (ring_profile.hpp)
void SoloCircle::angle(double t, double& phi, double& omega) const {
  const RingAngle r = constantSpeedRing(t, kTwoPi / lap_time_, ramp_, kTwoPi * laps_);
  phi = r.phi;
  omega = r.omega;
}

// wanted point on the circle with its velocity; the start point before and after
ReferencePoint SoloCircle::reference(DroneId d, double now) const {
  ReferencePoint ref;
  if (d != drone_) return ref;
  ref.position = start_;
  if (phase_ == WavePhase::IDLE || phase_ == WavePhase::DONE) return ref;
  const RingAngle r = constantSpeedRing(now - t0_, kTwoPi / lap_time_, ramp_, kTwoPi * laps_);
  const double phi = r.phi, omega = r.omega, alpha = r.alpha;
  const double th = theta0_ + phi;
  ref.position.x() = centre_.x() + radius_ * std::cos(th);
  ref.position.y() = centre_.y() + radius_ * std::sin(th);
  ref.velocity.x() = -radius_ * omega * std::sin(th);
  ref.velocity.y() = radius_ * omega * std::cos(th);
  // centripetal + tangential feed-forward: without it the feedback alone has to bend the path and the circle comes out too wide
  ref.acceleration.x() = -radius_ * (alpha * std::sin(th) + omega * omega * std::cos(th));
  ref.acceleration.y() = radius_ * (alpha * std::cos(th) - omega * omega * std::sin(th));
  return ref;
}

}  // namespace magis_swarm_control
