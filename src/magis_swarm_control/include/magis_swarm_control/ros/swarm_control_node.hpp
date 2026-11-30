#pragma once
// The node: builds every module and runs the 50 Hz control tick for the whole swarm.
#include <array>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/low_level_controller/low_level_controller.hpp"
#include "magis_swarm_control/mission/mission_decision.hpp"
#include "magis_swarm_control/safety/safety_monitor.hpp"
#include "magis_swarm_control/safety/geofence_pyramid.hpp"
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
  void reportLimits(size_t i, unsigned limits, double now, MissionOutput& out);   // prints a drone reaching / leaving a maximum

  SwarmControlParams params_;
  std::vector<DroneTopics> topics_;
  std::unique_ptr<Subscriber> subscriber_;
  std::unique_ptr<Publisher> publisher_;
  std::unique_ptr<SafetyMonitor> safety_;
  std::unique_ptr<SeparationChecker> separation_;
  std::unique_ptr<HighLevelController> high_level_;
  std::unique_ptr<MissionDecision> mission_;
  std::unique_ptr<CollisionFilter> collision_;
  std::unique_ptr<GeofencePyramid> pyramid_;
  std::vector<double> last_pyramid_log_;                // s, last boundary-limit log line per drone (at most one every 5 s)
  std::vector<bool> prev_pyramid_limited_;              // to log only when the pyramid starts limiting a drone
  bool fence_tight_ = false;                         // true from the first hover until landing: the geofence rest lines are inside the arena
  std::vector<bool> prev_wall_active_;               // per drone: the geofence profile was active in the last tick (log when it starts / ends)
  std::vector<bool> prev_wall_reached_;              // per drone: the profile was at the stop line in the last tick (report the first tick)
  std::vector<LowLevelController> low_level_;        // one per drone
  std::vector<double> blocked_since_;                // s, when the filter started braking a drone without a break (-1 none)
  std::vector<bool> prev_blocked_;                   // to log only when the filter starts braking a drone
  static constexpr int kLimits = 7;                  // LimitBit count
  std::vector<std::array<double, kLimits>> limit_since_;     // s, when a drone reached each limit (-1 = not at it)
  std::vector<std::array<double, kLimits>> limit_reported_;  // s, the limit start that was printed (-1 = none)
  std::vector<double> limit_last_report_;                    // s, last [LIMIT] start line of a drone
  std::vector<ControllerState> prev_controller_;     // to detect IDLE <-> ACTIVE
  double last_tick_ = -1.0;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace magis_swarm_control
