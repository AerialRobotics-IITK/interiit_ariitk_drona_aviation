#pragma once
// Fitting targets into the CLEAR part of the camera's usable view: at least `inside` m (normally camera_view.field_width) inside the
// nearest edge at the point's height, where the backward force field does not push. A target closer to the edge (or outside it) is
// never held: the force field / hard wall pushes the drone back and it waits there with a steady offset, so a take-off, a SPREAD or a
// formation that needs it never settles (1 Dec 2026: drone3 took off at y 0.77 with the wall at 0.73 and sat 18 cm off for the whole
// flight; slot y +0.75 of the y-axis line was out of reach). Used by the take-off, the start spread and the formation slot check.
// Plain C++ + Eigen, no ROS.
#include <string>
#include <vector>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// p moved horizontally (z kept) the shortest way to at least `inside` m inside the usable view at p's height. p itself when the view
// is not valid or p is already there. If the view at that height is too small to be `inside` deep anywhere, the deepest point found.
Vec3 pullIntoView(const CameraView& view, const Vec3& p, double inside);

// true when the view is not valid (nothing to check) or p is at least `inside` m inside it
bool clearOfViewEdge(const CameraView& view, const Vec3& p, double inside);

// slots closer than `inside` to the view edge: their indices (empty = all clear, or the view is not valid)
std::vector<int> slotsNearViewEdge(const CameraView& view, const std::vector<Vec3>& slots, double inside);

}  // namespace magis_swarm_control
