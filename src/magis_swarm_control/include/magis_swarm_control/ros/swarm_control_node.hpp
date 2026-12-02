#pragma once
// The node: builds every module and runs the 50 Hz control tick for the whole swarm.
#include <array>
#include <map>
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/low_level_controller/low_level_controller.hpp"
#include "magis_swarm_control/mission/mission_decision.hpp"
#include "magis_swarm_control/safety/safety_monitor.hpp"
#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/collision_filter.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/safety/separation_guard.hpp"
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
  std::unique_ptr<SeparationGuard> guard_;           // XY separation guard (safety.separation_guard)
  std::vector<bool> prev_guard_brake_;               // to log only when the guard starts / stops braking a drone
  std::vector<double> guard_brake_since_;            // s, start of the current guard brake (-1 none)
  std::vector<double> guard_brake_min_;              // m, smallest XY distance during it
  std::vector<int> guard_brake_for_;                 // the neighbour it braked for
  std::map<std::pair<int, int>, double> push_since_; // pair (a < b) inside min_xy at rest since (push apart after push_apart.after)
  std::unique_ptr<CameraView> view_;                 // the force field at the edge of the camera's picture (safety.camera_view)
  std::vector<CameraViewGuard> view_guard_;          // per drone: the force field, the outside timer and the return to the origin
  std::vector<bool> prev_view_limited_;              // to log only when the wall of the view starts to act on a drone
  std::vector<double> last_view_log_;                // s, last such line per drone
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
