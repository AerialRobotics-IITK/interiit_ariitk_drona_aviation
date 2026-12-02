#pragma once
// Take-off stagger (safety.yaml, takeoff_stagger): drones standing close together on the floor never take off at the same time, and the
// TAKEOFF is never refused for it. Plain C++ + Eigen, no ROS (unit tested in test/takeoff_stagger_test.cpp).
//
// 1. WAVES (planTakeoffWaves, at TAKEOFF). Two drones whose XY centre distance is below min_gap_xy conflict. The drones are split into
//    waves with no conflicting pair in a wave: first the FEWEST waves possible (minimum colouring of the conflict graph, exact up to
//    exact_max_drones by dynamic programming over subsets, DSATUR above), then the most drones as early as possible (largest wave 1,
//    then wave 2, ...), then the outer drone of a close pair first (outer_first: farther from the point under the camera, its camera
//    shadow then falls away from the one left on the floor), then the lower index.
//
// 2. WAVE 1 HOLD POINTS (placeFirstWave). Straight up above the own spot (pulled into the clear camera view); moved the shortest way only
//    when that point would hide a drone still on the floor from the camera, or is closer than min_gap_xy to another wave-1 point.
//
// 3. LATER WAVES (placeWave), computed right before the wave lifts off from the live positions. Each drone flies three straight lines:
//    climb at its spot to the side height, sideways at that height to (f, zs), climb at f to the take-off height. f and the line are
//    BUILT by ray casting from the spot: along every ray the drone may go as far as nothing blocks the sideways line (shadows of the
//    airborne drones at the side height, their downwash discs, the camera view, the arena, the paths of the drones of the same wave),
//    and the first point on it where a final point is allowed (min_gap_xy from every drone, the climb at f seen by the camera at every
//    height, it hides no drone on the floor, inside the view and the arena) is its candidate. The shortest candidate wins. No straight
//    line: a path with one bend (two_leg_enabled). Several drones of one wave: the one with the fewest allowed directions first; its
//    final point and its lines are then obstacles of the others.
//
// The shadow: the camera at C sees a point q (height z) along C -> q. A drone at o (height zo > z) hides q when that line passes within
// occlusion_radius of o. In the plane of q that is a disc:  centre C + (o - C) (cz - z) / (cz - zo),  radius occlusion_radius (cz - z) /
// (cz - zo) + occlusion_margin. It moves outward and grows the lower q is. Without a camera pose (mocap) there are no shadows and no view.

#include <string>
#include <utility>
#include <vector>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// ---- 1. waves
struct StaggerWaves {
  std::vector<std::vector<int>> waves;          // indices into the spots, wave 0 first; one wave of everybody when nobody is close
  std::vector<std::pair<int, int>> close_pairs; // i < j, XY centre distance below min_gap_xy
  bool exact = true;                            // false: more than exact_max_drones, DSATUR was used
};
// camera: the camera centre for outer_first (nullptr: no camera, the index decides)
StaggerWaves planTakeoffWaves(const std::vector<Vec3>& spots, const TakeoffStaggerParams& p, const Vec3* camera = nullptr);

// ---- the world the points are chosen in
struct AirborneDrone {
  Vec3 hold = Vec3::Zero();       // its hold point (reference)
  Vec3 measured = Vec3::Zero();   // where it is now; both count, so a wobbling drone is still respected
};
struct StaggerScene {
  const CameraView* view = nullptr;   // nullptr or not valid: no view limit and no shadows
  double field_width = 0.0;           // m, points are kept this far inside the usable view
  ArenaBounds arena;                  // the arena box (opened to +-1e6 m when swarm.arena_enabled is false)
  double h = 1.0;                     // m, absolute z of the hover layer (the take-off height)
  double floor_z = 0.0;               // m, z of the floor
  std::vector<AirborneDrone> airborne;   // every drone in the air
  std::vector<Vec3> ground;              // spots of the drones that stay on the floor while this wave flies (later waves)
};

// ---- 2. wave 1
// the hold point of every wave-1 drone (same order as spots); notes (same order): why a point had to move, empty when it did not
std::vector<Vec3> placeFirstWave(const std::vector<Vec3>& spots, const StaggerScene& scene, const TakeoffStaggerParams& p,
                                 std::vector<std::string>* notes = nullptr);

// ---- 3. later waves
struct StaggerPath {
  bool ok = false;
  std::vector<Vec3> waypoints;          // (s, zs), [bend at zs], (f, zs), (f, h): flown in this order from the spot
  Vec3 final_point = Vec3::Zero();      // (f, h): the take-off hold point
  double side_height = 0.0;             // m, absolute z of the sideways move
  double length = 0.0;                  // m, horizontal length of the sideways move
  bool two_leg = false;                 // the path has one bend
  bool start_hidden = false;            // the climb at the spot itself is hidden by an airborne drone: only moving that drone helps
  std::string note;                     // what was chosen, or why nothing was
};
// absolute z of the sideways move: floor + side_height, at least vertical_clearance below h, never below floor + side_height_min
double staggerSideHeight(const StaggerScene& scene, const TakeoffStaggerParams& p);
// one path per spot (same order)
std::vector<StaggerPath> placeWave(const std::vector<Vec3>& spots, const StaggerScene& scene, const TakeoffStaggerParams& p);

// ---- make room: no path for `spot` -> one airborne drone moves at the hover height to a new hold point (shortest move first) so that
// the spot gets a path. found = false: nothing within make_room_max_move helps.
struct RoomMove {
  bool found = false;
  int airborne_index = -1;   // index into scene.airborne
  Vec3 to = Vec3::Zero();    // its new hold point
  std::string note;
};
RoomMove makeRoom(const Vec3& spot, const std::vector<Vec3>& wave_spots, const StaggerScene& scene, const TakeoffStaggerParams& p);

// ---- geometry, exposed for the tests
// true when a drone at o hides the marker of a drone at q from the camera at `camera` (o above q)
bool staggerHiddenBy(const Vec3& camera, const Vec3& q, const Vec3& o, const TakeoffStaggerParams& p);

}  // namespace magis_swarm_control
