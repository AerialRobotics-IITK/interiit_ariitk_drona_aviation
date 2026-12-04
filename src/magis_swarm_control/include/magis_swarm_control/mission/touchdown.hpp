#pragma once
// Has a controlled landing stopped going down? No ROS. 4 Dec 2026: drone1 stood on the floor with the motors running because the
// floor read 14 cm higher where it landed than where it took off, so land_disarm_height was never reached.

namespace magis_swarm_control {

struct LandStall {
  double low_z = 0.0;     // m, the lowest height that counted
  double since = -1.0;    // s, when it was reached (-1 = no sample yet)
};

// true once z has not gone `drop` below the lowest height for `time` s (time <= 0: never)
inline bool landingStalled(LandStall& s, double now, double z, double drop, double time) {
  if (time <= 0.0) return false;
  if (s.since < 0.0 || z < s.low_z - drop) {
    s.low_z = z;
    s.since = now;
    return false;
  }
  return now - s.since >= time;
}

}  // namespace magis_swarm_control
