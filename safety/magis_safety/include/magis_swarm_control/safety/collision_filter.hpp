#pragma once
// Drone-to-drone brake. For every pair of close drones ONE drone (the one approaching faster; the other is left alone) has
// its closing speed brought to zero, so that the surface gap never goes below target_gap. Two channels, each braked in the same
// way and planned separately: the horizontal line joining the two drones (xy velocity along it) and the vertical line (z velocity).
// A pair that is horizontally or vertically clear of each other (offset of one diameter + the planned gap, still true at the end of
// the stop) is not braked in the other channel. The brake is a jerk-limited ramp (S-curve): the braking acceleration rises and falls at max_jerk, never above
// a_brake, and it starts as late as the stop at the planned gap allows, so planned motion at the planner's clearances is
// never touched. It works on the velocity setpoint of the low level, so it also acts in HOVER and in waves.
// After the brake, the ACTIVE PUSH (push_enabled): every controlled drone closer than push_gap (surface to surface) to a neighbour at
// about the same height (|dz| < push_dz) gets a velocity away from it along the horizontal joining line, linear from 0 at push_gap to
// push_speed at contact. Both drones of a pair are pushed, so the one that is approached moves out of the way even when the other is
// pushed by hand. push_gap is below the planner's clearance (min_gap), so planned motion is never pushed.
// Plain C++ + Eigen, no ROS.
//   planned stop gap = target_gap + stop_margin               (m, surface to surface)
//   distance used    = closing speed * (t_delay + tau + one tick)   (the lag of the drone's velocity loop)
//                      + S-curve distance  v^2 / (2 a) + v a / (2 jerk)
//                      + 0.5 * a_n * (stop time + lag)^2  (the neighbour is not braked: it may speed up toward us;
//                        a_n = its measured acceleration toward us, at most neighbour_accel)
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct CollisionAgent {
  Vec3 position = Vec3::Zero();   // m, measured
  Vec3 velocity = Vec3::Zero();   // m/s, what the drone is asked to do (nominal setpoint) or measured when not controlled
  Vec3 measured = Vec3::Zero();   // m/s, the velocity the drone actually has (odometry); the stop is planned from the larger of this and the setpoint
  bool has_measured = false;
  bool valid = false;             // false: never seen, ignored
  bool stale = false;             // odometry too old: assumed to be flying straight at its neighbours
  bool controlled = false;        // this node steers it (its velocity may be changed)
};

struct CollisionResult {
  Vec3 velocity = Vec3::Zero();   // m/s, filtered setpoint (equal to the nominal one when nothing is close)
  bool blocked = false;           // a limit changed the setpoint by more than block_min_change this tick
  int nearest = -1;               // neighbour this drone is braking for (-1 none)
  double nearest_gap = 0.0;       // m, surface gap to it
  bool pushed = false;            // the active push moved this drone away from a neighbour this tick
  int push_from = -1;             // the closest neighbour it is pushed away from (-1 none)
  double push_gap = 0.0;          // m, surface gap to it
  Vec3 push = Vec3::Zero();       // m/s, the push added to the setpoint
};

class CollisionFilter {
 public:
  // radius: bounding sphere radius of one drone (planner.drone_diameter / 2); dt: control period
  CollisionFilter(const CollisionFilterParams& params, double radius, double dt);

  // one result per agent, same order; agents that are not controlled come back unchanged. Keeps the braking state of every pair.
  std::vector<CollisionResult> apply(const std::vector<CollisionAgent>& agents);

  double stopGap() const { return x_plan_; }                  // m, surface gap the brake plans to stop at
  double stopDistance(double closing_speed) const;            // m, from this closing speed to rest (S-curve + lag)

 private:
  // the braking ramp of one pair: closed-form S-curve c(t) from the closing speed c0 at the onset to rest
  struct PairState {
    bool braking = false;
    int braker = -1;        // the drone that brakes (-1 not chosen yet)
    double t = 0.0;         // s, time since the ramp started
    double c0 = 0.0;        // m/s, closing speed at the onset
    double a_peak = 0.0;    // m/s^2, largest deceleration of this ramp
    bool emergency = false; // the planned gap would be missed: constant a_brake from (c_e, t_e), no jerk limit
    double c_e = 0.0, t_e = 0.0;
    double c = 0.0;         // m/s, closing speed the ramp allows now
    double approach_prev = 0.0;   // m/s, the neighbour's speed toward the braking drone last tick
    double accel_obs = 0.0;       // m/s^2, how fast that speed has been rising (low-pass filtered)
    bool seen = false;
    // release: once the brake is done and the nominal closing speed is safe again, the allowed closing speed rises along a
    // jerk-limited S-curve from c_r0 to c_tgt instead of staying at zero for ever
    bool releasing = false;
    bool cruise = false;   // risen to a speed that is safe at this gap (below the nominal one): held there until a brake is needed again
    double t_r = 0.0, c_r0 = 0.0, c_tgt = 0.0, a_peak_r = 0.0;
    // closing speeds commanded in the last ticks: a command reaches the drone after the lag, so these are still on their way
    static constexpr int HN = 96;
    double hist[HN] = {};
    int hpos = 0, hcount = 0;
  };
  void push(const std::vector<CollisionAgent>& agents, std::vector<CollisionResult>& results) const;   // the active push, after the brake
  void startRamp(PairState& ps, double c0) const;
  double rampSpeed(const PairState& ps, double t) const;             // m/s, c(t) of the ramp
  double rampDuration(const PairState& ps) const;                    // s, until rest
  double rampRemaining(const PairState& ps, double t) const;         // m, travelled from time t until rest
  double requiredDistance(double c0, double neighbour_accel, double lag) const;  // m, S-curve from c0 + the neighbour speeding up meanwhile
  double safeClosingSpeed(double c_max, double gap, double neighbour_accel, double x_plan, double lag) const;   // m/s, the largest closing speed from which a stop still fits
  bool needBrake(double c, double gap, double neighbour_accel, double x_plan, double lag) const;   // true: coasting one more tick would stop short of the planned gap

  CollisionFilterParams p_;
  double radius_, dt_;
  double x_plan_, x_plan_z_;   // m, target_gap + stop_margin (horizontal channel, vertical channel)
  double lag_, lag_z_;         // s, t_delay + tau + one tick (horizontal channel, vertical channel)
  struct Limit {
    Vec3 dir;       // unit vector from the braking drone to its neighbour
    double excess;  // m/s, how much of the closing speed has to go
  };
  // one channel of a pair: the horizontal line joining the two drones, or the vertical line
  void channel(PairState& ps, size_t i, size_t j, bool vertical, const std::vector<CollisionAgent>& agents,
               std::vector<std::vector<Limit>>& limits, std::vector<CollisionResult>& results) const;

  std::vector<PairState> pairs_h_, pairs_v_;   // n x n each, only i < j used
  size_t n_ = 0;
};

}  // namespace magis_swarm_control
