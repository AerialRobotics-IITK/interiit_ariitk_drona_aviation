#pragma once
// Collision retreat (safety.collision_filter.retreat_*): a hovering drone the collision filter has braked for retreat_after s gets a
// new hold point retreat_distance (centre to centre) from its neighbour. Pure geometry, no ROS (test/retreat_test.cpp).
//
// 1 Dec 2026 (run 20261201_065118) the old rule, while drone2 was falling, (1) took the drone's MEASURED height as the new hold height
// (0.51-0.59 m: the falling drone was told to stay low), (2) put it exactly retreat_distance from the neighbour although the two were
// already 0.8-1.9 m apart (it moved it TOWARD drone1), and (3) only clamped to the +-10 m arena (one target at y 1.22, out of the view).
// Now: no retreat when the pair is already retreat_distance apart; the height is the drone's own reference height; the drone is only
// ever moved away (never closer horizontally); the result is kept inside z_min..z_max and field_width inside the camera view.
#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct RetreatLimits {
  double distance = 0.45;   // m, centre to centre after the retreat
  double z_min = 0.5;       // m, planner height range
  double z_max = 2.3;
  double view_inside = 0.35;   // m, camera_view.field_width
};

// position / reference: the braked drone's measured position and its current reference (hold) point; neighbour: the other drone.
// false (target untouched): no retreat needed, the pair is already `distance` apart.
bool retreatTarget(const Vec3& position, const Vec3& reference, const Vec3& neighbour, const RetreatLimits& lim, const CameraView& view,
                   Vec3* target);

}  // namespace magis_swarm_control
