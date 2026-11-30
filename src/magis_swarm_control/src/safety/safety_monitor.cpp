#include "magis_swarm_control/safety/safety_monitor.hpp"

#include <algorithm>
#include <cstdio>
#include <string>

namespace magis_swarm_control {

namespace {

// true if the drone is in a flying state (checked for faults only while airborne)
bool isAirborne(FlightState s) {
  return s == FlightState::TAKING_OFF || s == FlightState::HOVER || s == FlightState::FORMATION_MAKING_CIRCLE ||
         s == FlightState::FORMATION_MAKING_LINEAR || s == FlightState::WAVE;
}

// formats two numbers into text for a fault message
std::string fmt(const char* format, double a, double b) {
  char buf[96];
  std::snprintf(buf, sizeof(buf), format, a, b);
  return buf;
}

}  // namespace

// stores the arena, the timeouts and the last cause of every drone
SafetyMonitor::SafetyMonitor(const SwarmControlParams& params)
    : swarm_(params.swarm), safety_(params.safety), pyramid_(params.safety.pyramid),
      last_(static_cast<size_t>(params.swarm.num_drones), FaultCode::NONE) {}

// finds the one cause that applies to a drone, in this order
// LINK_LOST > ODOM_LOST > CRASH > FCU_DISARMED > GEOFENCE > LOW_BATTERY > SIGNAL_LOSS
// One cause per drone, by priority:
// LINK_LOST > ODOM_LOST > CRASH > FCU_DISARMED > GEOFENCE > LOW_BATTERY > SIGNAL_LOSS
SafetyMonitor::Found SafetyMonitor::evaluate(const DroneState& d, FlightState flight, double now) const {
  const FcuStatus& f = d.fcu;
  const bool status_age_known = f.stamp >= 0.0;
  const double status_age = status_age_known ? now - f.stamp : 0.0;

  if (safety_.link_lost_enabled && (!f.connected || !status_age_known || status_age > safety_.fcu_timeout)) {
    if (!f.connected) return {FaultCode::LINK_LOST, "detected by the magisros state message: connected == false (the FCU link is down)"};
    if (!status_age_known) return {FaultCode::LINK_LOST, "detected by the magisros state message: none received yet"};
    return {FaultCode::LINK_LOST, fmt("detected by the magisros state message: last one is %.2f s old > fcu_timeout %.2f s", status_age, safety_.fcu_timeout)};
  }
  if (safety_.odom_lost_enabled && !d.odom_fresh) {
    const double age = d.stamp >= 0.0 ? now - d.stamp : -1.0;
    return {FaultCode::ODOM_LOST,
            age >= 0.0 ? fmt("detected by the odometry topic: last message is %.2f s old > t_lost %.2f s", age, safety_.t_lost)
                       : std::string("detected by the odometry topic: no message received")};
  }
  if (safety_.crash_enabled && f.crash) return {FaultCode::CRASH, "detected by the magisros state message: crash == true (the FCU crash flag)"};
  if (safety_.fcu_disarmed_enabled && !f.armed) return {FaultCode::FCU_DISARMED, "detected by the magisros state message: armed == false while the drone is airborne"};

  const Vec3& p = d.position;
  Vec3 lo = swarm_.arena.min;
  Vec3 hi = swarm_.arena.max;
  for (int k = 0; k < 2; ++k) {   // the fault line of x and y moves with the geofence profile
    lo[k] -= fence_offset_;
    hi[k] += fence_offset_;
  }
  // the lower z limit does not apply while climbing out from the ground
  const bool check_floor = flight != FlightState::TAKING_OFF;
  if (safety_.geofence_enabled && (p.x() < lo.x() || p.x() > hi.x() || p.y() < lo.y() || p.y() > hi.y() || p.z() > hi.z() ||
      (check_floor && p.z() < lo.z()))) {
    // says which axis crossed which arena limit (the odometry position is compared with swarm.arena_min / arena_max)
    std::string axes;
    auto add = [&axes](const char* name, double v, double limit, bool above) {
      char buf[96];
      std::snprintf(buf, sizeof(buf), "%s%s = %.2f m %s arena %s %.2f m", axes.empty() ? "" : ", ", name, v, above ? ">" : "<",
                    above ? "max" : "min", limit);
      axes += buf;
    };
    if (p.x() < lo.x()) add("x", p.x(), lo.x(), false);
    if (p.x() > hi.x()) add("x", p.x(), hi.x(), true);
    if (p.y() < lo.y()) add("y", p.y(), lo.y(), false);
    if (p.y() > hi.y()) add("y", p.y(), hi.y(), true);
    if (p.z() > hi.z()) add("z", p.z(), hi.z(), true);
    if (check_floor && p.z() < lo.z()) add("z", p.z(), lo.z(), false);
    return {FaultCode::GEOFENCE, "detected by the odometry position: " + axes};
  }
  if (safety_.pyramid_enabled) {   // outside the geofence pyramid
    const double depth = pyramid_.depth(p);
    if (depth < 0.0) {
      char buf[200];
      std::snprintf(buf, sizeof(buf), "detected by the odometry position: (%.2f, %.2f, %.2f) m is %.2f m outside the geofence pyramid",
                    p.x(), p.y(), p.z(), -depth);
      return {FaultCode::GEOFENCE_PYRAMID, buf};
    }
  }
  if (safety_.low_battery_enabled && f.low_battery)
    return {FaultCode::LOW_BATTERY, "detected by the magisros state message: low_battery == true (check_battery is on)"};
  if (safety_.signal_loss_enabled && f.signal_loss) return {FaultCode::SIGNAL_LOSS, "detected by the magisros state message: signal_loss == true (the FCU signal-loss flag)"};
  return {};
}

// every tick: an event only when a drone's cause changes (a new cause, or a cause that cleared); killed drones are skipped
std::vector<FaultEvent> SafetyMonitor::check(const SwarmSnapshot& snap, const std::vector<DroneRecord>& records,
                                             double now) {
  std::vector<FaultEvent> events;
  const size_t n = std::min(snap.drones.size(), records.size());
  if (last_.size() < n) last_.resize(n, FaultCode::NONE);

  for (size_t i = 0; i < n; ++i) {
    const DroneRecord& r = records[i];
    if (r.fault == FaultState::F2_EMERGENCY_STOP) continue;   // killed: nothing more to monitor

    Found found;
    if (isAirborne(r.flight)) found = evaluate(snap.drones[i], r.flight, now);
    if (found.code == last_[i]) continue;                      // no change: no event

    FaultEvent e;
    e.drone = static_cast<DroneId>(i);
    e.emergency_stop = false;
    e.stamp = now;
    if (found.code == FaultCode::NONE) {                       // the cause went away (or the drone landed)
      e.code = last_[i];
      e.cleared = true;
      e.detail = "cause cleared";
    } else {
      e.code = found.code;
      e.cleared = false;
      e.detail = found.detail;
    }
    last_[i] = found.code;
    events.push_back(e);
  }
  return events;
}

}  // namespace magis_swarm_control
