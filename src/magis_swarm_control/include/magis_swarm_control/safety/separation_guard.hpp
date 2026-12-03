#pragma once
// XY SEPARATION GUARD (safety.yaml: separation_guard). Every distance is XY (horizontal), CENTRE TO CENTRE; only pairs at about the same
// height (a brake starts within same_layer_dz, a running one lets go above release_dz). HORIZONTAL ONLY: no z speed is ever changed.
//   > brake start               nothing. The brake start is min_xy (0.40) for a slow drone, further out for a fast one: just far enough
//                               that the stop ends by stop_xy (0.28): stop_xy + travel(own closing) + travel(neighbour's closing),
//                               travel = reaction lag + S-curve (brakeStart)
//   <= brake start, closing faster than on_speed (smoothed; vertical and sideways speed ignored)
//                              BRAKE: the closing speed toward the other drone is brought to 0 along a jerk-limited S-curve: the
//                              deceleration rises smoothly to a_gentle (1.0 m/s^2), to a_firm (2.0) once below firm_xy (0.35), and
//                              fades to 0 exactly when the closing speed reaches 0. Firmer (up to a_max 3.0) only when that would
//                              not stop the drone by stop_xy (0.28). Direction fixed when the brake starts. After the stop
//                              the drone may not close in again while inside min_xy (moving apart is never limited).
//   at rest inside min_xy      SEPARATE (separateTargets + HighLevelController::startMove, in the node): both drones move straight apart on a
//                              minimum-jerk move to separate_to_xy (0.42), arriving at rest
//   swarm reactions (mission)  a brake holds the swarm (HOVER pause / formation GUARD_PAUSE / wave GUARD_HOLD); at rest and apart -> what
//                              was running resumes (GOTO again, formation re-plan, wave restart)
//   < emergency land_xy (0.20, prop tips touching) and still closing faster than closing_speed -> both land (mission, last resort)
// Works on the velocity setpoint handed to the low level (the low-level controller itself is not touched). Plain C++ + Eigen, no ROS.
#include <vector>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// one drone as the guard sees it this tick
struct GuardAgent {
  Vec3 position = Vec3::Zero();   // m, measured
  Vec3 velocity = Vec3::Zero();   // m/s, what the drone is asked to do (nominal setpoint) or measured when not controlled
  Vec3 measured = Vec3::Zero();   // m/s, the velocity the drone actually has (odometry); the stop is planned from the larger of this and the setpoint
  bool has_measured = false;
  bool valid = false;             // false: never seen, ignored
  bool stale = false;             // odometry too old: assumed to be flying straight at its neighbours
  bool controlled = false;        // this node steers it (its velocity may be changed)
};

struct GuardDrone {
  Vec3 velocity = Vec3::Zero();   // m/s, setpoint after the guard (= the input when nothing is close)
  bool limited = false;           // a guard limit changed the setpoint this tick (any amount)
  bool braking = false;           // a brake ramp is running for this drone (from the tick it crossed min_xy closing in to its stop)
  int nearest = -1;               // the neighbour it brakes for (-1 none)
  double nearest_xy = 0.0;        // m, XY centre distance to it
  double decel = 0.0;             // m/s^2, deceleration of its ramp now (for the log)
};

struct GuardPair {   // a same-layer pair closer than clear_xy (both drones known)
  int a = -1, b = -1;
  double xy = 0.0;   // m, XY centre to centre
};

class SeparationGuard {
 public:
  SeparationGuard(const SeparationGuardParams& params, double dt);

  // one result per agent, same order; agents that are not controlled come back unchanged. Keeps the brake state of every pair.
  std::vector<GuardDrone> apply(const std::vector<GuardAgent>& agents);
  const std::vector<GuardPair>& closePairs() const { return close_; }   // of the last apply()

  // XY centre distance
  static double xy(const Vec3& a, const Vec3& b);

  // SEPARATE: targets separate_to_xy apart (XY) along the line joining the two drones, each at its own reference height (horizontal only).
  // Both steerable: both move, half each, about the middle of their measured positions. Only one: it moves away from the other.
  // A target that the camera view pulls back in is made up for by the other drone. false: nothing to do (the references are already
  // separate_to_xy apart: the drones are on their way apart; or neither drone can be moved). ra / rb: hold point of a drone this node
  // flies, else its measured position. z_min / z_max are not used (no vertical move).
  bool separateTargets(const Vec3& pa, const Vec3& ra, bool steer_a, const Vec3& pb, const Vec3& rb, bool steer_b, const CameraView& view,
                   double view_inside, double z_min, double z_max, Vec3* ta, Vec3* tb) const;

  // m, from crossing min_xy at closing speed v to rest: reaction lag + S-curve (gentle, firm below firm_xy). For the start-up log.
  double stopDistance(double closing_speed) const;
  // m, XY centre distance where the brake starts for a drone closing in at c_own toward a neighbour closing in at c_other (its speed
  // toward this drone, 0 when it does not move): max(min_xy, stop_xy + travel(c_own) + travel(c_other))
  double brakeStart(double c_own, double c_other) const;
  double travel(double c) const;   // m, reaction lag + S-curve at a_firm from closing speed c to rest

 private:
  struct Side {             // one drone of a pair (drone b braking for drone o)
    double cf = 0.0;        // m/s, b's own closing speed toward o, measured and low-pass filtered
    bool cf_init = false;
    bool active = false;    // a brake started (and the pair has not left min_xy since)
    Vec3 dir = Vec3::UnitX();   // fixed at the start: b -> o, XY
    double c = 0.0;         // m/s, closing speed the ramp allows now
    double a = 0.0;         // m/s^2, deceleration of the ramp now
    double start_d = 0.0;   // m, XY distance where it started (kept braking until the pair is farther apart than this)
    double share = 1.0;     // 0..1, its part of the room to stop_xy (both closing: split by their stopping travels)
  };
  void step(Side& s, double a_target) const;   // one tick of the jerk-limited S-curve toward rest
  double target(double room, double c) const;   // deceleration aimed at with `room` m left to its stop point, closing speed c
  std::vector<double> travel_;                 // travel() table, every TRAVEL_STEP m/s

  SeparationGuardParams p_;
  double dt_;
  size_t n_ = 0;
  std::vector<Side> sides_;   // n x n: sides_[b * n + o] = drone b braking for drone o
  std::vector<GuardPair> close_;
};

}  // namespace magis_swarm_control
