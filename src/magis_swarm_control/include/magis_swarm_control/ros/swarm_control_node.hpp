#pragma once
// The node: builds every module and runs the 50 Hz control tick for the whole swarm.
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/low_level_controller/low_level_controller.hpp"
#include "magis_swarm_control/mission/mission_decision.hpp"
#include "magis_swarm_control/safety/safety_monitor.hpp"
#include "magis_swarm_control/safety/camera_cone.hpp"
#include "magis_swarm_control/safety/geofence_limit.hpp"
#include "magis_swarm_control/safety/collision_filter.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/ros/params.hpp"
#include "magis_swarm_control/ros/publisher.hpp"
#include "magis_swarm_control/ros/subscriber.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class SwarmControlNode : public rclcpp::Node {
 public:
  SwarmControlNode();

 private:
  void controlTick();   // 50 Hz, never blocks

  SwarmControlParams params_;
  std::vector<DroneTopics> topics_;
  std::unique_ptr<Subscriber> subscriber_;
  std::unique_ptr<Publisher> publisher_;
  std::unique_ptr<SafetyMonitor> safety_;
  std::unique_ptr<SeparationChecker> separation_;
  std::unique_ptr<HighLevelController> high_level_;
  std::unique_ptr<MissionDecision> mission_;
  std::unique_ptr<CollisionFilter> collision_;
  std::unique_ptr<CameraCone> cone_;
  std::unique_ptr<GeofenceLimit> geo_limit_;
  std::vector<double> last_cone_log_;                // s, last boundary-limit log line per drone (at most one every 5 s)
  std::vector<bool> prev_cone_limited_;              // to log only when the cone starts limiting a drone
  std::vector<LowLevelController> low_level_;        // one per drone
  std::vector<double> blocked_since_;                // s, when the filter started braking a drone without a break (-1 none)
  std::vector<bool> prev_blocked_;                   // to log only when the filter starts braking a drone
  std::vector<ControllerState> prev_controller_;     // to detect IDLE <-> ACTIVE
  double last_tick_ = -1.0;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace magis_swarm_control
