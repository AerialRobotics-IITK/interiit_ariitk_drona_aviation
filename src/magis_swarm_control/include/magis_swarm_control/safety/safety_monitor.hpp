#pragma once
#include "magis_swarm_control/safety/camera_view.hpp"
// Per-tick fault check for every airborne drone. Every fault found here is an F1_FALLBACK cause; the mission
// decides the reaction. An event is emitted only when a drone's fault CHANGES (new / changed cause), and one
// with cleared = true when the cause goes away. Core library: no ROS.
#include <vector>

#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class SafetyMonitor {
 public:
  explicit SafetyMonitor(const SwarmControlParams& params);

  // snap.drones and records are indexed by DroneId. Returns the fault events of this tick.
  std::vector<FaultEvent> check(const SwarmSnapshot& snap, const std::vector<DroneRecord>& records, double now);

 private:
  struct Found {
    FaultCode code = FaultCode::NONE;
    std::string detail;
  };
  Found evaluate(const DroneState& d, double now, double above_for) const;

  SwarmParams swarm_;
  SafetyParams safety_;
  std::vector<FaultCode> last_;   // cause reported last for each drone (NONE = no open fault)
  CameraView view_;               // for the ceiling of the camera view (ABOVE_CEILING)
  std::vector<double> above_since_;   // s, since when each drone is above the ceiling (-1 = below)
  std::vector<double> out_since_, out_last_;   // s, first and latest fresh position past the view limit (-1 = inside)
};

}  // namespace magis_swarm_control
