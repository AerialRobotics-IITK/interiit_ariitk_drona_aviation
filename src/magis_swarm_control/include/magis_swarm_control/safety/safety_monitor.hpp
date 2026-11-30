#pragma once
// Per-tick fault check for every airborne drone. Every fault found here is an F1_FALLBACK cause; the mission
// decides the reaction. An event is emitted only when a drone's fault CHANGES (new / changed cause), and one
// with cleared = true when the cause goes away. Core library: no ROS.
#include <vector>

#include "magis_swarm_control/safety/geofence_pyramid.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class SafetyMonitor {
 public:
  explicit SafetyMonitor(const SwarmControlParams& params);

  // The GEOFENCE fault line lies this far OUTSIDE the arena edge in x and y (m, from the geofence profile: it moves 10 cm with the
  // first hover). 0 = the edge itself. The z limits are not moved.
  void setFenceOffset(double metres) { fence_offset_ = metres; }

  // snap.drones and records are indexed by DroneId. Returns the fault events of this tick.
  std::vector<FaultEvent> check(const SwarmSnapshot& snap, const std::vector<DroneRecord>& records, double now);

 private:
  struct Found {
    FaultCode code = FaultCode::NONE;
    std::string detail;
  };
  Found evaluate(const DroneState& d, FlightState flight, double now) const;

  SwarmParams swarm_;
  SafetyParams safety_;
  GeofencePyramid pyramid_;
  double fence_offset_ = 0.0;     // m, see setFenceOffset
  std::vector<FaultCode> last_;   // cause reported last for each drone (NONE = no open fault)
};

}  // namespace magis_swarm_control
