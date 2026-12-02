// Take-off stagger (safety/takeoff_stagger): the waves (fewest, largest first, outer first) and the points and straight-line paths of
// the later waves (gap to every drone, never under an airborne drone, seen by the camera the whole way, inside the view). No ROS.
// The camera is the Jetson pole camera of config/localization/calibration/cameras_calibrated.yaml (30 Nov), as in view_fit_test.cpp.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <set>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/takeoff_stagger.hpp"

using namespace magis_swarm_control;

namespace {

CameraViewParams jetson() {
  CameraViewParams p;
  p.enabled = true;
  p.pose_loaded = true;
  p.position = Vec3(-0.0235544276954035, -0.03578539555027452, 3.2204957336093925);
  p.R_wc = {0.9981255623299846, -0.04502225564336081, 0.04145308577459858, -0.04217649491327637, -0.9968518541598117,
            -0.0671380974929727, 0.04434529400379181, 0.06526390545262672, -0.9968821984290761};
  p.fx = 1137.57221; p.fy = 1137.775149; p.cx = 957.856265; p.cy = 601.086591;
  p.width = 1920.0; p.height = 1080.0;
  p.margin_px = 90.0;
  p.field_width = 0.35; p.push_speed = 0.5; p.stop_margin = 0.10; p.a_brake = 1.5; p.lag = 0.5;
  p.outside_return_after = 1.0; p.origin = {0.0, 0.0}; p.return_speed = 0.6; p.return_tolerance = 0.15;
  return p;
}

TakeoffStaggerParams params() {   // safety.yaml values
  TakeoffStaggerParams p;
  p.enabled = true; p.min_gap_xy = 0.50; p.exact_max_drones = 16; p.outer_first = true;
  p.side_height = 0.40; p.side_height_min = 0.30; p.vertical_clearance = 0.30; p.downwash_radius = 0.40;
  p.occlusion_check = true; p.occlusion_radius = 0.13; p.occlusion_margin = 0.05;
  p.ray_step_deg = 2.0; p.search_step = 0.01; p.search_max_radius = 1.50;
  p.two_leg_enabled = true; p.make_room_enabled = true; p.make_room_max_move = 0.60;
  return p;
}

ArenaBounds openArena() {   // arena_enabled false: opened to +-1e6 m
  ArenaBounds a;
  a.min = Vec3(-1e6, -1e6, -1e6);
  a.max = Vec3(1e6, 1e6, 1e6);
  a.enabled = false;
  return a;
}

StaggerScene scene(const CameraView* view) {
  StaggerScene s;
  s.view = view;
  s.field_width = 0.35;
  s.arena = openArena();
  s.h = 1.0;
  s.floor_z = 0.0;
  return s;
}

double dxy(const Vec3& a, const Vec3& b) { return (a - b).head<2>().norm(); }

bool independent(const std::vector<Vec3>& spots, const std::vector<int>& wave, double gap) {
  for (size_t a = 0; a < wave.size(); ++a)
    for (size_t b = a + 1; b < wave.size(); ++b)
      if (dxy(spots[wave[a]], spots[wave[b]]) < gap) return false;
  return true;
}

// the fewest waves by brute force (backtracking colouring), to check the exact split
int chromatic(const std::vector<Vec3>& s, double gap) {
  const int n = static_cast<int>(s.size());
  for (int k = 1; k <= n; ++k) {
    std::vector<int> c(n, -1);
    std::function<bool(int)> go = [&](int i) {
      if (i == n) return true;
      for (int col = 0; col < k; ++col) {
        bool ok = true;
        for (int j = 0; j < i && ok; ++j) ok = !(c[j] == col && dxy(s[i], s[j]) < gap);
        if (!ok) continue;
        c[i] = col;
        if (go(i + 1)) return true;
      }
      c[i] = -1;
      return false;
    };
    if (go(0)) return k;
  }
  return n;
}

// every point of the path (climbs and sideways lines, every 1 cm) is seen by the camera: no airborne drone hides it
void expectSeenAllTheWay(const Vec3& camera, const Vec3& spot, const StaggerPath& P, const std::vector<AirborneDrone>& air,
                         const TakeoffStaggerParams& p) {
  std::vector<Vec3> pts{spot};
  pts.insert(pts.end(), P.waypoints.begin(), P.waypoints.end());
  for (size_t k = 0; k + 1 < pts.size(); ++k) {
    const double L = (pts[k + 1] - pts[k]).norm();
    const int n = std::max(1, static_cast<int>(L / 0.01));
    for (int i = 0; i <= n; ++i) {
      const Vec3 q = pts[k] + (pts[k + 1] - pts[k]) * (static_cast<double>(i) / n);
      for (const AirborneDrone& a : air)
        EXPECT_FALSE(staggerHiddenBy(camera, q, a.hold, p)) << "hidden at (" << q.x() << ", " << q.y() << ", " << q.z() << ")";
    }
  }
}

}  // namespace

// ------------------------------------------------------------------------------------------------ waves

TEST(TakeoffStaggerWaves, NobodyCloseIsOneWave) {
  const std::vector<Vec3> s{{-0.8, 0, 0}, {0, 0, 0}, {0.8, 0, 0}};
  const auto w = planTakeoffWaves(s, params());
  ASSERT_EQ(w.waves.size(), 1u);
  EXPECT_EQ(w.waves[0].size(), 3u);
  EXPECT_TRUE(w.close_pairs.empty());
}

TEST(TakeoffStaggerWaves, SwitchedOffIsOneWaveEvenWhenClose) {
  auto p = params();
  p.enabled = false;
  const auto w = planTakeoffWaves({{0, 0, 0}, {0.2, 0, 0}}, p);
  ASSERT_EQ(w.waves.size(), 1u);
  EXPECT_EQ(w.waves[0].size(), 2u);
}

// the operator's example: 4 drones, only 2 and 4 close -> 1, 3 and one of the pair fly first, the other alone after; the outer one first
TEST(TakeoffStaggerWaves, OnePairOnlyOneWaits) {
  const std::vector<Vec3> s{{-1.0, 0.5, 0}, {0.05, 0.0, 0}, {1.0, 0.5, 0}, {0.35, 0.0, 0}};
  const Vec3 cam(0, 0, 3.2);
  const auto w = planTakeoffWaves(s, params(), &cam);
  ASSERT_EQ(w.waves.size(), 2u);
  EXPECT_EQ(w.waves[0], (std::vector<int>{0, 2, 3}));   // index 3 (drone 4) is farther out than index 1: it flies first
  EXPECT_EQ(w.waves[1], (std::vector<int>{1}));
}

TEST(TakeoffStaggerWaves, ChainBothEndsFirst) {
  const std::vector<Vec3> s{{0, 0, 0}, {0.4, 0, 0}, {0.8, 0, 0}};
  const auto w = planTakeoffWaves(s, params());
  ASSERT_EQ(w.waves.size(), 2u);
  EXPECT_EQ(w.waves[0], (std::vector<int>{0, 2}));
  EXPECT_EQ(w.waves[1], (std::vector<int>{1}));
}

TEST(TakeoffStaggerWaves, ClusterOfThreeNeedsThreeWaves) {
  const std::vector<Vec3> s{{0, 0, 0}, {0.3, 0, 0}, {0.15, 0.26, 0}, {1.5, 0, 0}};
  const auto w = planTakeoffWaves(s, params());
  ASSERT_EQ(w.waves.size(), 3u);
  EXPECT_EQ(w.waves[0].size(), 2u);   // the free drone flies with the first of the cluster
}

TEST(TakeoffStaggerWaves, TwoPairsTwoWavesOfTwo) {
  const std::vector<Vec3> s{{0, 0, 0}, {0.3, 0, 0}, {1.5, 0, 0}, {1.8, 0, 0}};
  const auto w = planTakeoffWaves(s, params());
  ASSERT_EQ(w.waves.size(), 2u);
  EXPECT_EQ(w.waves[0].size(), 2u);
  EXPECT_EQ(w.waves[1].size(), 2u);
}

// ten drones packed together: the split has exactly the fewest waves (brute force), every wave conflict-free, every drone once
TEST(TakeoffStaggerWaves, TenDronesFewestWavesExact) {
  std::vector<Vec3> s;
  unsigned seed = 7;
  auto rnd = [&]() { seed = seed * 1103515245u + 12345u; return ((seed >> 16) & 0x7fff) / 32767.0; };
  for (int i = 0; i < 10; ++i) s.push_back(Vec3(-0.8 + 1.6 * rnd(), -0.6 + 1.2 * rnd(), 0.0));
  const auto p = params();
  const auto w = planTakeoffWaves(s, p);
  EXPECT_TRUE(w.exact);
  EXPECT_EQ(static_cast<int>(w.waves.size()), chromatic(s, p.min_gap_xy));
  std::set<int> all;
  for (const auto& wave : w.waves) {
    EXPECT_TRUE(independent(s, wave, p.min_gap_xy));
    all.insert(wave.begin(), wave.end());
  }
  EXPECT_EQ(all.size(), 10u);
  for (size_t k = 1; k < w.waves.size(); ++k) EXPECT_GE(w.waves[k - 1].size(), w.waves[k].size());   // the most drones early
}

TEST(TakeoffStaggerWaves, ManyDronesUseDsaturAndStayConflictFree) {
  std::vector<Vec3> s;
  for (int i = 0; i < 5; ++i)
    for (int j = 0; j < 5; ++j) s.push_back(Vec3(0.3 * i, 0.3 * j, 0.0));   // 25 drones on a 30 cm grid
  auto p = params();
  const auto w = planTakeoffWaves(s, p);
  EXPECT_FALSE(w.exact);
  size_t total = 0;
  for (const auto& wave : w.waves) {
    EXPECT_TRUE(independent(s, wave, p.min_gap_xy));
    total += wave.size();
  }
  EXPECT_EQ(total, 25u);
}

// ------------------------------------------------------------------------------------------------ paths

TEST(TakeoffStaggerPath, SideHeightKeepsClearOfTheHoverLayer) {
  auto p = params();
  StaggerScene sc = scene(nullptr);
  EXPECT_NEAR(staggerSideHeight(sc, p), 0.40, 1e-9);
  sc.h = 0.6;
  EXPECT_NEAR(staggerSideHeight(sc, p), 0.30, 1e-9);   // 0.6 - vertical_clearance
  sc.h = 0.4;
  EXPECT_NEAR(staggerSideHeight(sc, p), 0.30, 1e-9);   // never below side_height_min
}

// the drone 25 cm INWARD of a hovering one (the outer drone of the pair flew first): straight lines, the gap kept, never under it,
// seen the whole way, inside the view
TEST(TakeoffStaggerPath, LaterWaveDroneGetsAStraightVisiblePath) {
  const CameraView view(jetson());
  ASSERT_TRUE(view.valid());
  const auto p = params();
  StaggerScene sc = scene(&view);
  AirborneDrone a;
  a.hold = a.measured = Vec3(0.75, 0.0, 1.0);
  sc.airborne = {a};
  const Vec3 spot(0.5, 0.0, 0.0);
  const auto paths = placeWave({spot}, sc, p);
  ASSERT_TRUE(paths[0].ok) << paths[0].note;
  const StaggerPath& P = paths[0];
  EXPECT_FALSE(P.two_leg);
  EXPECT_NEAR(P.waypoints.front().z(), 0.40, 1e-9);                   // first the climb at the spot
  EXPECT_NEAR(dxy(P.waypoints.front(), spot), 0.0, 1e-9);
  EXPECT_NEAR(P.waypoints.back().z(), 1.0, 1e-9);                     // last the climb to the take-off height
  EXPECT_GE(dxy(P.final_point, a.hold), p.min_gap_xy - 1e-6);         // the gap
  EXPECT_GE(view.depth(P.final_point), 0.35 - 1e-6);                  // inside the clear view
  // the sideways line never gets closer to the hovering drone than where it started (it stood inside its downwash disc)
  const Vec3 s1 = P.waypoints[0], s2 = P.waypoints[P.waypoints.size() - 2];
  for (int i = 0; i <= 100; ++i) {
    const Vec3 q = s1 + (s2 - s1) * (i / 100.0);
    EXPECT_GE(dxy(q, a.hold), std::min(p.downwash_radius, dxy(spot, a.hold)) - 1e-3);
  }
  expectSeenAllTheWay(view.centre(), spot, P, sc.airborne, p);
}

// two drones of one wave next to the same hovering drone: both placed, their points and lines keep the gap
TEST(TakeoffStaggerPath, TwoDronesOfOneWaveKeepTheGap) {
  const CameraView view(jetson());
  const auto p = params();
  StaggerScene sc = scene(&view);
  AirborneDrone a;
  a.hold = a.measured = Vec3(0.0, 0.0, 1.0);
  sc.airborne = {a};
  const std::vector<Vec3> spots{{0.3, 0.0, 0.0}, {-0.3, 0.05, 0.0}};
  const auto paths = placeWave(spots, sc, p);
  ASSERT_TRUE(paths[0].ok) << paths[0].note;
  ASSERT_TRUE(paths[1].ok) << paths[1].note;
  EXPECT_GE(dxy(paths[0].final_point, paths[1].final_point), p.min_gap_xy - 1e-6);
  for (int k = 0; k < 2; ++k) {
    EXPECT_GE(dxy(paths[k].final_point, a.hold), p.min_gap_xy - 1e-6);
    expectSeenAllTheWay(view.centre(), spots[k], paths[k], sc.airborne, p);
  }
}

// the mocap (no camera pose): no view and no shadows, only the gaps
TEST(TakeoffStaggerPath, WithoutCameraOnlyTheGaps) {
  const auto p = params();
  StaggerScene sc = scene(nullptr);
  AirborneDrone a;
  a.hold = a.measured = Vec3(0.0, 0.0, 1.0);
  sc.airborne = {a};
  const auto paths = placeWave({Vec3(0.2, 0.0, 0.0)}, sc, p);
  ASSERT_TRUE(paths[0].ok) << paths[0].note;
  EXPECT_NEAR(dxy(paths[0].final_point, a.hold), p.min_gap_xy, 0.02);   // the shortest move: just at the gap
}

// a floor drone 20 cm outward of a wave-1 drone would be hidden by it at the hover height: the wave-1 hold point moves
TEST(TakeoffStaggerPath, FirstWaveHidesNoFloorDrone) {
  const CameraView view(jetson());
  const auto p = params();
  StaggerScene sc = scene(&view);
  const Vec3 floor_drone(0.95, 0.0, 0.0);
  sc.ground = {floor_drone};
  std::vector<std::string> notes;
  const auto holds = placeFirstWave({Vec3(0.75, 0.0, 0.0)}, sc, p, &notes);
  ASSERT_EQ(holds.size(), 1u);
  EXPECT_FALSE(notes[0].empty());   // it had to move
  for (double z = 0.0; z <= 0.40 + 1e-9; z += 0.05)
    EXPECT_FALSE(staggerHiddenBy(view.centre(), Vec3(floor_drone.x(), floor_drone.y(), z), holds[0], p)) << "z " << z;
}

// boxed in by four hovering drones within the search radius: no path, until one of them makes room
TEST(TakeoffStaggerPath, MakeRoomWhenBoxedIn) {
  auto p = params();
  p.search_max_radius = 0.6;
  StaggerScene sc = scene(nullptr);
  for (const Vec3& h : {Vec3(0.45, 0, 1), Vec3(-0.45, 0, 1), Vec3(0, 0.45, 1), Vec3(0, -0.45, 1)}) {
    AirborneDrone a;
    a.hold = a.measured = h;
    sc.airborne.push_back(a);
  }
  const Vec3 spot(0.0, 0.0, 0.0);
  EXPECT_FALSE(placeWave({spot}, sc, p)[0].ok);
  const RoomMove m = makeRoom(spot, {spot}, sc, p);
  ASSERT_TRUE(m.found) << m.note;
  StaggerScene s2 = sc;
  s2.airborne[m.airborne_index].hold = s2.airborne[m.airborne_index].measured = m.to;
  EXPECT_TRUE(placeWave({spot}, s2, p)[0].ok);
}

// the drone 25 cm OUTWARD of a hovering one sits in its camera shadow on the floor: no path can help (its own climb is hidden), only
// moving the hovering drone does; after make room it has a path the camera sees all the way
TEST(TakeoffStaggerPath, SpotInAShadowGetsRoom) {
  const CameraView view(jetson());
  const auto p = params();
  StaggerScene sc = scene(&view);
  AirborneDrone a;
  a.hold = a.measured = Vec3(0.5, 0.0, 1.0);
  sc.airborne = {a};
  const Vec3 spot(0.75, 0.0, 0.0);
  const StaggerPath before = placeWave({spot}, sc, p)[0];
  EXPECT_FALSE(before.ok);
  EXPECT_TRUE(before.start_hidden);
  const RoomMove m = makeRoom(spot, {spot}, sc, p);
  ASSERT_TRUE(m.found) << m.note;
  StaggerScene s2 = sc;
  s2.airborne[0].hold = s2.airborne[0].measured = m.to;
  const StaggerPath after = placeWave({spot}, s2, p)[0];
  ASSERT_TRUE(after.ok) << after.note;
  expectSeenAllTheWay(view.centre(), spot, after, s2.airborne, p);
}
