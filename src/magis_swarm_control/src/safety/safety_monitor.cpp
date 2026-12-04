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
      last_(static_cast<size_t>(params.swarm.num_drones), FaultCode::NONE), view_(params.safety.view),
      above_since_(static_cast<size_t>(params.swarm.num_drones), -1.0),
      out_since_(static_cast<size_t>(params.swarm.num_drones), -1.0), out_last_(static_cast<size_t>(params.swarm.num_drones), -1.0) {}

// finds the one cause that applies to a drone, in this order
// One cause per drone, by priority:
// LINK_LOST > ODOM_LOST > CRASH > FCU_DISARMED > ABOVE_CEILING > LOW_BATTERY > SIGNAL_LOSS
// above_for: s the drone has been above the camera view's ceiling (0 = below)
SafetyMonitor::Found SafetyMonitor::evaluate(const DroneState& d, double now, double above_for) const {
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
  if (safety_.above_ceiling_enabled && view_.ceilingOn() && above_for >= safety_.above_ceiling_persist)
    return {FaultCode::ABOVE_CEILING, fmt("detected by the odometry: z %.2f m is above the camera view ceiling %.2f m", d.position.z(), view_.ceilingZ()) +
                                          fmt(" for %.1f s (persist_time %.1f s)", above_for, safety_.above_ceiling_persist)};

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
  if (above_since_.size() < n) above_since_.resize(n, -1.0);

  if (out_since_.size() < n) { out_since_.resize(n, -1.0); out_last_.resize(n, -1.0); }

  for (size_t i = 0; i < n; ++i) {
    const DroneRecord& r = records[i];
    if (r.fault == FaultState::F2_EMERGENCY_STOP) continue;   // killed: nothing more to monitor

    // the ceiling clock: only a fresh position counts (a stale one keeps the clock; ODOM_LOST deals with it)
    const DroneState& d = snap.drones[i];
    if (!isAirborne(r.flight) || !view_.ceilingOn()) above_since_[i] = -1.0;
    else if (d.odom_fresh && d.stamp >= 0.0) {
      if (view_.ceilingDepth(d.position) < 0.0) { if (above_since_[i] < 0.0) above_since_[i] = now; }
      else above_since_[i] = -1.0;
    }
    const double above_for = above_since_[i] >= 0.0 ? now - above_since_[i] : 0.0;

    // past the view limit: a stale position keeps the clock running (a drone that leaves and then goes blind is still caught)
    if (!safety_.out_of_view_enabled || !view_.valid() || !isAirborne(r.flight)) {
      out_since_[i] = -1.0;
    } else if (d.odom_fresh && d.stamp >= 0.0) {
      if (view_.depth(d.position) < -safety_.out_of_view_distance) {
        if (out_since_[i] < 0.0) out_since_[i] = now;
        out_last_[i] = now;
      } else {
        out_since_[i] = -1.0;
      }
    }
    // blind: two positions at least 0.1 s apart must have been out, so one bad sample before a dropout kills nothing
    const bool out = out_since_[i] >= 0.0 && now - out_since_[i] >= safety_.out_of_view_persist &&
                     (d.odom_fresh || out_last_[i] - out_since_[i] >= 0.1);

    Found found;
    if (isAirborne(r.flight)) found = evaluate(d, now, above_for);
    if (out) {
      const bool can_land = d.odom_fresh && d.fcu.connected;
      found = {FaultCode::OUT_OF_VIEW, fmt("more than %.0f cm past the camera view's edge for %.1f s", 100.0 * safety_.out_of_view_distance,
                                           now - out_since_[i]) + (can_land ? "" : "; no controlled landing possible: KILL")};
      if (!can_land) {
        FaultEvent k;
        k.drone = static_cast<DroneId>(i);
        k.emergency_stop = true;
        k.stamp = now;
        k.code = found.code;
        k.detail = found.detail;
        events.push_back(k);
        last_[i] = found.code;
        continue;
      }
    }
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
