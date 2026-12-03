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
//    when that point would hide a drone still on the floor from the camera (up to that drone's own side height), or is closer than
//    min_gap_xy to another wave-1 point; a moved point never comes closer (XY) to a floor drone than its spot was, up to
//    downwash_radius (it never parks above a drone that still has to take off).
//
// 3. LATER WAVES (placeWave), computed right before the wave lifts off from the live positions. Each drone flies three straight lines:
//    climb at its spot to the side height, sideways at that height to (f, zs), climb at f to the take-off height. f and the line are
//    BUILT by ray casting from the spot: along every ray the drone may go as far as nothing blocks the sideways line (shadows of the
//    airborne drones at the side height, their downwash discs, the camera view, the paths of the drones of the same wave),
//    and the first point on it where a final point is allowed (min_gap_xy from every drone, the climb at f seen by the camera at every
//    height, it hides no drone on the floor, inside the view) is its candidate. The shortest candidate wins. No straight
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
  double inside_margin = 0.0;         // m, points are kept this far inside the usable view (camera_view.inside_margin)
  double h = 1.0;                     // m, absolute z of the hover layer (the take-off height)
  double floor_z = 0.0;               // m, z of the floor
  std::vector<AirborneDrone> airborne;   // every drone in the air
  std::vector<Vec3> ground;              // spots of the drones that stay on the floor while this wave flies (later waves)
  // shift_early only (empty otherwise): per ground drone (same order), the height its own climb at the spot reaches (h for the last
  // wave, which climbs straight up; its side height for a middle wave) and where that climb ends (the last wave's hold point, pulled
  // into the view). The drones placed now must keep that whole climb visible and never hover over it.
  std::vector<double> ground_top;
  std::vector<Vec3> ground_final;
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
// the same for a floor at floor_z (each drone on the floor climbs to its own)
double staggerSideHeightAt(double floor_z, double h, const TakeoffStaggerParams& p);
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

// ---- 4. SHIFT EARLY (mode shift_early): the whole take-off is planned once, at TAKEOFF, before any motor spins.
//    The waves fly one after the other. Every wave except the LAST one lifts at its spot to its side height, slides sideways in a
//    straight line (or one bend) to a new point f, and climbs to h at f. The LAST wave climbs straight up from its spots. So the
//    drones in the air make the room, and the drones that take off last have nothing to plan.
//    f of a drone of wave j is the shortest move from its spot (ray casting, as in placeWave) such that:
//      * f is inside the clear camera view at h, the sideways line inside the view at the side height;
//      * f keeps min_gap_xy from every other final point and max(min_gap_xy, downwash_radius) from the climb of every later drone;
//      * hovering at f (and climbing there) it never hides a later drone anywhere on that drone's climb (the last wave: up to h);
//      * its sideways line never passes under, and is never in the shadow of, a drone of an earlier wave (at any height of that
//        drone's climb at its own f), and never hides a drone on the floor.
//    The last wave's hold points are fixed first (straight above the spots, pulled into the view, apart by min_gap_xy), then waves
//    1, 2, ... are placed in that order. The wave order: largest wave last (the most drones go straight up), ties: the wave nearest the
//    point under the camera last. No plan in that order: the other orders are tried (fewer than 5 waves, within plan_time_budget),
//    the one with all drones placed and the shortest total move wins. ok false: no order works (the caller falls back to shift_late).
struct ShiftPlan {
  bool ok = false;
  std::vector<std::vector<int>> waves;       // indices into the spots, in flight order; the last wave climbs straight up
  std::vector<std::vector<Vec3>> waypoints;  // per spot: (s, zs), [bend], (f, zs), (f, h); EMPTY for a drone of the last wave
  std::vector<Vec3> final_point;             // per spot: its hold point at h
  std::vector<double> side_height;           // per spot: absolute z of its sideways move (0 for the last wave)
  std::vector<std::string> notes;            // per spot: what it does
  double total_move = 0.0;                   // m, sum of all sideways moves
  int orders_tried = 0;
  std::string note;                          // why there is no plan
};
ShiftPlan planShiftEarly(const std::vector<Vec3>& spots, const std::vector<std::vector<int>>& waves, const StaggerScene& base,
                         const TakeoffStaggerParams& p);

// shift_early: may the next wave lift off? Every drone of the waves already launched that is still taking off without a fault must
// be handed over, its REFERENCE past every sideways leg (on the final climb at its point, or straight up for the last wave), its
// measured position within xy_tol of its planned final point, and at least at its side height minus 0.10 m above its spot.
// At least one such drone. (Only the distance was checked first: with a 0.13 m sideways move a drone still at its spot already
// passed a 0.10 m tolerance and the next wave lifted off 0.8 s after the first; Gazebo, 2 Dec 2026.)
struct ShiftReleaseDrone {
  bool taking_off = false;
  bool faulty = false;
  bool active = false;
  double xy_error = 0.0;     // m, horizontal distance to its planned final point
  double height = 0.0;       // m, measured z minus the z of its take-off spot
  double side_above = 0.0;   // m, its side height above its spot (0 for a drone of the last wave)
  bool path_done = false;    // its reference has finished every sideways leg (always true for a drone of the last wave)
};
bool shiftWaveReleased(const std::vector<ShiftReleaseDrone>& launched, double xy_tol);

// the rest of a take-off path for a drone at `at` (its fault cleared mid-path): back to the side height at the nearest point of the
// sideways legs, then the remaining waypoints; only the final climb when it is already past the sideways move (above the side height
// near its final point). The planned line is kept: the drone never cuts across to its final point.
std::vector<Vec3> resumeStaggerPath(const std::vector<Vec3>& waypoints, const Vec3& at);

// ---- release: may the next wave lift off while this one is still climbing?
struct ReleaseDrone {
  bool taking_off = false;    // still in TAKING_OFF (a drone that landed or was refused no longer counts)
  bool faulty = false;        // in a fault: not waited for
  bool active = false;        // handed over, the controller flies it
  double height = 0.0;        // m, measured z minus the z of its take-off spot
};
// true when release_height > 0 and every drone of the wave that is still taking off without a fault is active and at least
// release_height above its spot (at least one such drone). False otherwise: the next wave waits for hover.
bool staggerWaveReleased(const std::vector<ReleaseDrone>& wave, double release_height);

// ---- the take-off hold point inside the camera view (used for every take-off point, also with the stagger off)
// A drone near the edge of the picture is not seen well and its take-off does not settle (1 Dec 2026: drone3 took off at y 0.77,
// view edge 0.83, and sat 18 cm off for the whole flight). p moved horizontally (z kept) the shortest way to at least `inside` m
// (camera_view.inside_margin) inside the usable view at p's height. p itself when the view is not valid or p is already there. If
// the view at that height is too small to be `inside` deep anywhere, the deepest point found.
Vec3 pullIntoView(const CameraView& view, const Vec3& p, double inside);

// ---- geometry, exposed for the tests
// true when a drone at o hides the marker of a drone at q from the camera at `camera` (o above q)
bool staggerHiddenBy(const Vec3& camera, const Vec3& q, const Vec3& o, const TakeoffStaggerParams& p);

}  // namespace magis_swarm_control
