#pragma once
// Where a drone holds when an F1 fault (odom lost, link lost, ...) clears in time. No ROS.
//
// During F1 the controller is released and the firmware holds the drone with its barometer, so it drifts (0.3-1.8 m in z
// indoors). Holding "the current position" afterwards would make every dropout move the hover point a bit more (1 Dec 2026:
// drone3's target climbed from 1.00 to 1.65 m, drone2's sank to 0.64 m). So the drone goes back to the reference it had when
// the fault started:
//   - z always back to the saved reference (the height is what the barometer ruins);
//   - x/y back too when the drone is within max_return_xy of it horizontally, otherwise x/y stay where the drone is now
//     (a long sideways return could cross a neighbour that moved meanwhile);
//   - no saved reference -> the current position (the old behaviour).
// The low level limits velocity, acceleration and jerk, so the return is flown smoothly, and the collision filter stays on.

#include <cmath>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct FaultResume {
  Vec3 hold = Vec3::Zero();
  bool restored_z = false;    // z taken from the saved reference
  bool restored_xy = false;   // x/y taken from the saved reference
};

inline FaultResume resumeHoldAfterFault(const Vec3& current, bool have_saved, const Vec3& saved, double max_return_xy) {
  FaultResume r;
  r.hold = current;
  if (!have_saved) return r;
  r.hold.z() = saved.z();
  r.restored_z = true;
  const double dxy = std::hypot(saved.x() - current.x(), saved.y() - current.y());
  if (dxy <= max_return_xy) {
    r.hold.x() = saved.x();
    r.hold.y() = saved.y();
    r.restored_xy = true;
  }
  return r;
}

}  // namespace magis_swarm_control
