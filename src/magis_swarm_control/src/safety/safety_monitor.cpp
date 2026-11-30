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
    : swarm_(params.swarm), safety_(params.safety),
      last_(static_cast<size_t>(params.swarm.num_drones), FaultCode::NONE) {}

// finds the one cause that applies to a drone, in this order
// LINK_LOST > ODOM_LOST > CRASH > FCU_DISARMED > LOW_BATTERY > SIGNAL_LOSS
// One cause per drone, by priority:
// LINK_LOST > ODOM_LOST > CRASH > FCU_DISARMED > LOW_BATTERY > SIGNAL_LOSS
SafetyMonitor::Found SafetyMonitor::evaluate(const DroneState& d, double now) const {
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
    if (isAirborne(r.flight)) found = evaluate(snap.drones[i], now);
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
