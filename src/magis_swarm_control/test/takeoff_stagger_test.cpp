// Take-off stagger (safety/takeoff_stagger): the waves (fewest, largest first, outer first) and the points and straight-line paths of
// the later waves (gap to every drone, never under an airborne drone, seen by the camera the whole way, inside the view). No ROS.
// Also the take-off hold point pulled into the camera view (pullIntoView). The camera is the Jetson pole camera of
// calibration/output/cameras_calibrated.yaml (30 Nov, the one the 1 Dec flights used).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <chrono>
#include <cstdio>
#include <random>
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
  p.inside_margin = 0.35;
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

StaggerScene scene(const CameraView* view) {
  StaggerScene s;
  s.view = view;
  s.inside_margin = 0.35;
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

// ------------------------------------------------------------------------------------------------ early release (release_height)

namespace {
ReleaseDrone climbing(double height, bool active = true) {
  ReleaseDrone d;
  d.taking_off = true;
  d.active = active;
  d.height = height;
  return d;
}
}  // namespace

TEST(TakeoffStaggerRelease, OffWhenReleaseHeightIsZero) {
  EXPECT_FALSE(staggerWaveReleased({climbing(0.9)}, 0.0));
}

TEST(TakeoffStaggerRelease, EveryDroneOfTheWaveMustBeUp) {
  EXPECT_FALSE(staggerWaveReleased({climbing(0.55), climbing(0.45)}, 0.50));
  EXPECT_TRUE(staggerWaveReleased({climbing(0.55), climbing(0.50)}, 0.50));
}

TEST(TakeoffStaggerRelease, NoHandOffYetIsNotUp) {
  EXPECT_FALSE(staggerWaveReleased({climbing(0.60, /*active=*/false)}, 0.50));
}

TEST(TakeoffStaggerRelease, FaultyOrLandedDronesAreNotWaitedFor) {
  ReleaseDrone faulty = climbing(0.10);
  faulty.faulty = true;
  ReleaseDrone landed = climbing(0.0, false);
  landed.taking_off = false;
  EXPECT_TRUE(staggerWaveReleased({climbing(0.52), faulty, landed}, 0.50));
  EXPECT_FALSE(staggerWaveReleased({faulty, landed}, 0.50)) << "nobody is flying: nothing to release";
}

// wave 2 is placed while wave 1 is still climbing: the climbing drone counts where it is (0.55 m) and where it ends (h); the later
// drone's path keeps the gap and the downwash distance from both and the camera sees it all the way
TEST(TakeoffStaggerRelease, LaterWavePlacedWhileTheFirstStillClimbs) {
  const CameraView view(jetson());
  StaggerScene s = scene(&view);
  AirborneDrone a;
  a.measured = Vec3(0.60, 0.00, 0.55);   // the outer drone of the pair flew first (outer_first)
  a.hold = Vec3(0.60, 0.00, 1.00);
  s.airborne.push_back(a);
  const TakeoffStaggerParams p = params();
  const Vec3 spot(0.35, 0.00, 0.0);   // stood 25 cm from it, nearer the point under the camera
  const StaggerPath P = placeWave({spot}, s, p)[0];
  ASSERT_TRUE(P.ok) << P.note;
  EXPECT_GE(dxy(P.final_point, a.hold), p.min_gap_xy - 1e-6);
  EXPECT_LT(P.side_height, a.measured.z()) << "the sideways move stays below the climbing drone";
  expectSeenAllTheWay(view.centre(), spot, P, s.airborne, p);
}

// ------------------------------------------------------------------------------------------------ the 2 Dec 01:26 take-off 4 (real data)
// Camera = the roof pose of 1 Dec (calibration/output/cameras_calibrated.yaml, session roof_20261201_2253). Three drones put down in
// the top-left of the view, 16-28 cm apart: wave 1 = drone2, drone4; drone1 waits. Before the fixes drone2's hold point was moved
// right above drone1 (7 cm), drone1 then had no path (start hidden at 0.53 m) and drone2 had to be moved away first.

namespace {
CameraViewParams roof1201() {
  CameraViewParams p = jetson();
  p.position = Vec3(0.10645280776246197, -0.5170664826606483, 3.365848951210114);
  p.R_wc = {0.99901265025428, 0.04435920971220084, -0.0024464557281139473, 0.0444208481266319, -0.9964794926115521,
            0.07110139981979373, 0.000716158942789656, -0.07113987150910837, -0.9974660925555495};
  return p;
}
TakeoffStaggerParams params040() {   // safety.yaml of 2 Dec: min_gap_xy 0.40
  TakeoffStaggerParams p = params();
  p.min_gap_xy = 0.40;
  return p;
}
const Vec3 kD1(-1.124, 0.406, 0.20), kD2(-0.962, 0.446, 0.059), kD4(-1.383, 0.486, 0.102);   // spots (odometry; note drone1 z 0.20)
}  // namespace

TEST(TakeoffStaggerRealRun, FirstWaveNeverParksAboveTheDroneLeftOnTheFloor) {
  const CameraView view(roof1201());
  StaggerScene s = scene(&view);
  s.ground = {kD1};
  s.floor_z = std::min(kD2.z(), kD4.z());
  const TakeoffStaggerParams p = params040();
  const std::vector<Vec3> spots{kD2, kD4};
  const auto holds = placeFirstWave(spots, s, p);
  ASSERT_EQ(holds.size(), 2u);
  for (size_t k = 0; k < holds.size(); ++k)
    EXPECT_GE(dxy(holds[k], kD1), std::min(p.downwash_radius, dxy(spots[k], kD1)) - 1e-9)
        << "wave-1 hold " << k << " came closer to the floor drone than its spot was";
  EXPECT_GE(dxy(holds[0], holds[1]), p.min_gap_xy - 1e-9);
}

TEST(TakeoffStaggerRealRun, TheDroneBetweenTwoHoveringOnesGetsAPath) {
  const CameraView view(roof1201());
  StaggerScene s0 = scene(&view);
  s0.ground = {kD1};
  s0.floor_z = std::min(kD2.z(), kD4.z());
  TakeoffStaggerParams p = params040();
  const auto holds = placeFirstWave({kD2, kD4}, s0, p);
  StaggerScene s = scene(&view);
  s.floor_z = kD1.z();
  for (const Vec3& h : holds) {
    AirborneDrone a;
    a.hold = h;
    a.measured = Vec3(h.x(), h.y(), 0.55);   // the release: wave 1 still climbing
    s.airborne.push_back(a);
  }
  const StaggerPath P = placeWave({kD1}, s, p)[0];
  ASSERT_TRUE(P.ok) << P.note;
  EXPECT_FALSE(P.start_hidden) << "its own climb is checked up to its own side height";
  for (const AirborneDrone& a : s.airborne) EXPECT_GE(dxy(P.final_point, a.hold), p.min_gap_xy - 1e-9);
  EXPECT_GE(view.depth(P.final_point), s.inside_margin - 1e-6) << "the final point is inside the clear view";
  expectSeenAllTheWay(view.centre(), kD1, P, s.airborne, p);
  p.downwash_slack = 0.0;   // strictly "only away": boxed in, no direction moves away from both
  EXPECT_FALSE(placeWave({kD1}, s, p)[0].ok);
}

// ------------------------------------------------------------------------------------------------ shift_early (the whole plan at TAKEOFF)
// Every planned take-off is checked against the rules directly (independent of how the planner builds it):
//   the last wave goes straight up; every final point inside the clear view and min_gap_xy from every other; an early drone's final point
//   keeps max(min_gap_xy, downwash_radius) from every later drone's climb; hovering (or climbing at its point) it hides no later drone on
//   that drone's climb (the last wave up to h); its sideways line keeps downwash_radius from every earlier drone's climb, is never in an
//   earlier drone's shadow and hides no drone on the floor.

namespace {

CameraViewParams gazeboCam() {   // src/aruco_detection/config/cameras_sim.yaml as the launch file reads it
  CameraViewParams p = jetson();
  p.position = Vec3(0.0, 0.0, 3.0);
  p.R_wc = {1.0, 0.0, 0.0, -0.0, -0.9999621571482306, 0.008699670767189605, 0.0, -0.008699670767189605, -0.9999621571482306};
  p.fx = p.fy = 1360.8867518292534;
  p.cx = 959.5;
  p.cy = 539.5;
  return p;
}

// the spawn grid of sim.launch.py: ceil(sqrt(N)) columns, centred on the origin
std::vector<Vec3> simGrid(int n, double spacing) {
  const int cols = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(n))));
  const int rows = (n + cols - 1) / cols;
  std::vector<Vec3> s;
  for (int i = 0; i < n; ++i)
    s.push_back(Vec3(((i % cols) - (cols - 1) / 2.0) * spacing, ((i / cols) - (rows - 1) / 2.0) * spacing, 0.05));
  return s;
}

std::vector<Vec3> segmentPoints(const Vec3& a, const Vec3& b, double step) {
  std::vector<Vec3> out;
  const int n = std::max(1, static_cast<int>((b - a).norm() / step));
  for (int i = 0; i <= n; ++i) out.push_back(a + (b - a) * (static_cast<double>(i) / n));
  return out;
}

void expectValidShiftPlan(const std::vector<Vec3>& spots, const ShiftPlan& P, const CameraView& view, const TakeoffStaggerParams& p,
                          double h, double inside_margin) {
  ASSERT_TRUE(P.ok) << P.note;
  const size_t n = spots.size();
  std::vector<int> wave_of(n, -1);
  size_t count = 0;
  for (size_t w = 0; w < P.waves.size(); ++w)
    for (int i : P.waves[w]) wave_of[i] = static_cast<int>(w), ++count;
  ASSERT_EQ(count, n) << "every drone is in exactly one wave";
  const int last = static_cast<int>(P.waves.size()) - 1;
  const Vec3 C = view.centre();
  const double keep = std::max(p.min_gap_xy, p.downwash_radius);
  for (size_t i = 0; i < n; ++i) {
    EXPECT_GE(view.depth(P.final_point[i]), inside_margin - 1e-6) << "final point of " << i << " inside the clear view";
    EXPECT_NEAR(P.final_point[i].z(), h, 1e-9);
    if (wave_of[i] == last) EXPECT_TRUE(P.waypoints[i].empty()) << i << " is in the last wave: straight up";
    else EXPECT_FALSE(P.waypoints[i].empty()) << i << " flies early: it has a path";
    for (size_t j = i + 1; j < n; ++j) EXPECT_GE(dxy(P.final_point[i], P.final_point[j]), p.min_gap_xy - 1e-6) << i << "/" << j;
  }
  for (size_t i = 0; i < n; ++i) {
    if (wave_of[i] == last) continue;
    const double zs = P.side_height[i];
    std::vector<Vec3> climb_i = segmentPoints(Vec3(P.final_point[i].x(), P.final_point[i].y(), zs), P.final_point[i], 0.02);
    for (size_t l = 0; l < n; ++l) {
      if (wave_of[l] <= wave_of[i]) continue;   // l flies later than i
      EXPECT_GE(dxy(P.final_point[i], spots[l]), keep - 1e-6) << i << " hovers over the climb of the later " << l;
      if (wave_of[l] != last) continue;
      // the later drone l climbs straight up to h while i hovers or climbs at its point: never hidden by i
      for (const Vec3& col : {spots[l], P.final_point[l]})
        for (double z = spots[l].z(); z < h - 0.04; z += 0.02)
          for (const Vec3& o : climb_i)
            if (o.z() > z + 0.03) {
              EXPECT_FALSE(staggerHiddenBy(C, Vec3(col.x(), col.y(), z), o, p)) << i << " at z " << o.z() << " hides " << l << " at z " << z;
            }
    }
    // its sideways path (all legs at the side height): away from every earlier drone's climb, never in its shadow
    std::vector<Vec3> path;
    for (size_t k = 0; k + 1 < P.waypoints[i].size(); ++k) {
      if (std::fabs(P.waypoints[i][k].z() - P.waypoints[i][k + 1].z()) > 1e-6) continue;   // a climb, not a sideways leg
      for (const Vec3& q : segmentPoints(P.waypoints[i][k], P.waypoints[i][k + 1], 0.01)) path.push_back(q);
    }
    for (const Vec3& q : path)
      for (size_t e = 0; e < n; ++e) {
        if (wave_of[e] >= wave_of[i]) continue;
        EXPECT_GE(dxy(q, P.final_point[e]), p.downwash_radius - 1e-3) << i << "'s path passes under the earlier " << e;
        for (double z = P.side_height[e]; z <= h + 1e-9; z += 0.05)
          EXPECT_FALSE(staggerHiddenBy(C, q, Vec3(P.final_point[e].x(), P.final_point[e].y(), z), p)) << i << "'s path in " << e << "'s shadow";
      }
    // ... and hides no floor drone: a drone that lifts right next to a floor drone hides it at the start (unavoidable; the planner only
    // lets the path move out of that zone, never deeper), so then only the end of the path must be clear
    if (path.empty()) continue;
    for (size_t l = 0; l < n; ++l) {
      if (wave_of[l] <= wave_of[i]) continue;
      if (staggerHiddenBy(C, spots[l], path.front(), p)) EXPECT_FALSE(staggerHiddenBy(C, spots[l], path.back(), p)) << i << "'s path still hides " << l;
      else
        for (const Vec3& q : path) EXPECT_FALSE(staggerHiddenBy(C, spots[l], q, p)) << i << "'s path hides " << l;
    }
  }
}

ShiftPlan shiftPlan(const std::vector<Vec3>& spots, const CameraView& view, const TakeoffStaggerParams& p, StaggerScene* used = nullptr,
                    double h = 1.0) {
  StaggerScene s = scene(&view);
  s.h = h;
  const Vec3 c = view.centre();
  const StaggerWaves w = planTakeoffWaves(spots, p, &c);
  if (used) *used = s;
  return planShiftEarly(spots, w.waves, s, p);
}

}  // namespace

TEST(TakeoffStaggerShiftEarly, ReleaseWhenEveryLaunchedDroneIsAtItsPoint) {
  ShiftReleaseDrone a;
  a.taking_off = a.active = a.path_done = true;
  a.xy_error = 0.05;
  a.height = 0.36;
  a.side_above = 0.40;
  EXPECT_TRUE(shiftWaveReleased({a}, 0.10));
  ShiftReleaseDrone sliding = a;
  sliding.xy_error = 0.20;   // still on its sideways line
  EXPECT_FALSE(shiftWaveReleased({a, sliding}, 0.10));
  ShiftReleaseDrone low = a;
  low.height = 0.20;   // not yet at its side height
  EXPECT_FALSE(shiftWaveReleased({low}, 0.10));
  ShiftReleaseDrone faulty = sliding;
  faulty.faulty = true;   // a faulty drone is not waited for
  EXPECT_TRUE(shiftWaveReleased({a, faulty}, 0.10));
  ShiftReleaseDrone idle = a;
  idle.active = false;   // no hand-off yet
  EXPECT_FALSE(shiftWaveReleased({idle}, 0.10));
  EXPECT_FALSE(shiftWaveReleased({}, 0.10));
  ShiftReleaseDrone not_done = a;
  not_done.path_done = false;   // close to its point (a short move) but its reference is still on the sideways leg
  EXPECT_FALSE(shiftWaveReleased({not_done}, 0.10));
}

TEST(TakeoffStaggerShiftEarly, NobodyCloseNeedsNoPlan) {
  const CameraView view(gazeboCam());
  const std::vector<Vec3> spots{{-0.6, 0, 0.05}, {0.0, 0, 0.05}, {0.6, 0, 0.05}};
  EXPECT_FALSE(shiftPlan(spots, view, params040()).ok);   // one wave: the caller flies everybody straight up
}

TEST(TakeoffStaggerShiftEarly, RealRunTakeoff4ThreeDronesInTheCorner) {
  const CameraView view(roof1201());
  const TakeoffStaggerParams p = params040();
  const std::vector<Vec3> spots{kD1, kD2, kD4};
  const ShiftPlan P = shiftPlan(spots, view, p);
  expectValidShiftPlan(spots, P, view, p, 1.0, 0.35);
}

TEST(TakeoffStaggerShiftEarly, RealRunTakeoff3ThreeDronesInARow) {
  const CameraView view(roof1201());
  const TakeoffStaggerParams p = params040();
  const std::vector<Vec3> spots{{0.735, 0.244, 0.063}, {0.574, 0.216, 0.059}, {0.403, 0.215, 0.081}};
  const ShiftPlan P = shiftPlan(spots, view, p);
  expectValidShiftPlan(spots, P, view, p, 1.0, 0.35);
}

// the 10-drone simulation: the Gazebo camera (70 deg C920 model at 3 m) leaves only ~1.9 x 0.6 m clear at 1.0 m, room for 8 drones with
// these rules; 10 fit at the lowest take-off height 0.6 m (spawn spacing 0.30 m). 8 drones at 1.0 m.
TEST(TakeoffStaggerShiftEarly, TenDronesOnTheGazeboGridAt60cm) {
  const CameraView view(gazeboCam());
  const TakeoffStaggerParams p = params040();
  struct Case { int n; double spacing, h; };
  for (const Case& c : {Case{10, 0.30, 0.6}, Case{8, 0.25, 1.0}, Case{8, 0.30, 1.0}, Case{8, 0.35, 1.0}}) {
    const std::vector<Vec3> spots = simGrid(c.n, c.spacing);
    const auto t0 = std::chrono::steady_clock::now();
    const ShiftPlan P = shiftPlan(spots, view, p, nullptr, c.h);
    const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    SCOPED_TRACE(::testing::Message() << c.n << " drones, spacing " << c.spacing << ", h " << c.h);
    expectValidShiftPlan(spots, P, view, p, c.h, 0.35);
    EXPECT_LT(sec, p.plan_time_budget + 1.0);
    std::printf("  %d drones, spacing %.2f m, h %.1f: %zu waves, last wave %zu straight up, %d order(s), total move %.2f m, %.3f s\n", c.n,
                c.spacing, c.h, P.waves.size(), P.waves.empty() ? 0 : P.waves.back().size(), P.orders_tried, P.total_move, sec);
  }
}

// the real Jetson camera (1 Dec pose): 10 drones at 1.0 m, put down 0.30 or 0.35 m apart around the point under the camera. A 0.25 m
// pack (props 5 cm apart) has no plan: its middle drones cannot get out without hiding the floor drones around them (shift_late then).
TEST(TakeoffStaggerShiftEarly, TenDronesWithTheRealCameraAt1m) {
  const CameraView view(roof1201());
  const TakeoffStaggerParams p = params040();
  for (double spacing : {0.30, 0.35}) {
    std::vector<Vec3> spots = simGrid(10, spacing);
    for (Vec3& v : spots) v += Vec3(0.10, -0.25, 0.0);   // the clear view's middle at 1 m
    const ShiftPlan P = shiftPlan(spots, view, p, nullptr, 1.0);
    SCOPED_TRACE(::testing::Message() << "spacing " << spacing);
    expectValidShiftPlan(spots, P, view, p, 1.0, 0.35);
    std::printf("  real camera, 10 drones, spacing %.2f m, h 1.0: %zu waves, total move %.2f m\n", spacing, P.waves.size(), P.total_move);
  }
}

TEST(TakeoffStaggerShiftEarly, RandomClustersUpToTenDronesAreValidWhenPlanned) {
  const CameraView view(gazeboCam());
  const TakeoffStaggerParams p = params040();
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> ux(-0.9, 0.9), uy(-0.35, 0.35);
  int planned = 0, tried = 0;
  for (int n = 4; n <= 10; ++n)
    for (int rep = 0; rep < 3; ++rep) {
      std::vector<Vec3> spots;   // random spots inside the clear view, at least 0.22 m apart (a drone is 0.20 m wide)
      for (int guard = 0; static_cast<int>(spots.size()) < n && guard < 5000; ++guard) {
        const Vec3 q(ux(rng), uy(rng), 0.05);
        bool ok = true;
        for (const Vec3& o : spots) ok = ok && dxy(o, q) >= 0.22;
        if (ok) spots.push_back(q);
      }
      const ShiftPlan P = shiftPlan(spots, view, p);
      if (P.waves.size() < 2 && !P.ok) continue;   // nobody close
      ++tried;
      if (!P.ok) continue;
      ++planned;
      SCOPED_TRACE(::testing::Message() << n << " drones, rep " << rep);
      expectValidShiftPlan(spots, P, view, p, 1.0, 0.35);
    }
  std::printf("  random clusters: %d of %d planned\n", planned, tried);
  EXPECT_GE(planned, tried * 2 / 3) << "most random layouts inside the view get a plan";
}

// how many drones fit, by take-off height, with the Gazebo camera (printed, for choosing the 10-drone simulation)
TEST(TakeoffStaggerShiftEarly, CapacityOfTheGazeboView) {
  const CameraView view(gazeboCam());
  const TakeoffStaggerParams p = params040();
  for (double h : {1.0, 0.8, 0.6})
    for (double spacing : {0.25, 0.30, 0.35}) {
      std::string line;
      for (int n = 4; n <= 12; ++n) {
        const ShiftPlan P = shiftPlan(simGrid(n, spacing), view, p, nullptr, h);
        line += P.ok ? " " + std::to_string(n) + ":ok" : " " + std::to_string(n) + ":--";
      }
      std::printf("  h %.1f spacing %.2f:%s\n", h, spacing, line.c_str());
    }
}

// a drone whose fault cleared mid-path goes back onto its planned path, never straight across to its final point
TEST(TakeoffStaggerShiftEarly, ResumeKeepsThePlannedPath) {
  const std::vector<Vec3> wp{{0.0, 0.0, 0.40}, {0.30, 0.0, 0.40}, {0.30, 0.30, 0.40}, {0.30, 0.30, 1.00}};   // one bend
  // still at the lift-off point: the whole path
  auto r = resumeStaggerPath(wp, Vec3(0.02, 0.01, 0.35));
  ASSERT_EQ(r.size(), 4u);
  EXPECT_NEAR(r[0].x(), 0.02, 1e-9);
  EXPECT_NEAR(r[0].z(), 0.40, 1e-9);
  // halfway along the second leg, a bit high: back to the side height on that leg, then the rest
  r = resumeStaggerPath(wp, Vec3(0.33, 0.15, 0.55));
  ASSERT_EQ(r.size(), 3u);
  EXPECT_NEAR(r[0].x(), 0.30, 1e-9);
  EXPECT_NEAR(r[0].y(), 0.15, 1e-9);
  EXPECT_NEAR(r[0].z(), 0.40, 1e-9);
  EXPECT_NEAR((r[1] - wp[2]).norm(), 0.0, 1e-9);
  EXPECT_NEAR((r[2] - wp[3]).norm(), 0.0, 1e-9);
  // on the final climb: only the climb
  r = resumeStaggerPath(wp, Vec3(0.31, 0.30, 0.70));
  ASSERT_EQ(r.size(), 1u);
  EXPECT_NEAR((r[0] - wp[3]).norm(), 0.0, 1e-9);
}

// ---------------------------------------------------------------- the take-off hold point inside the camera view (pullIntoView)
// at z = 1 m the usable view is x -1.64..1.84, y -1.08..0.83 (the controller's start-up line of 1 Dec 2026), inside_margin 0.35 m.
constexpr double kInside = 0.35;

TEST(TakeoffHoldPointInView, TheViewOfTheLastFlightIsWhatTheTestsAssume) {
  const CameraView v(jetson());
  ASSERT_TRUE(v.valid());
  // the controller's start-up line prints the bounding box of the corners at 1 m: x -1.64..1.84, y -1.08..0.83
  double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  for (const Vec3& c : v.cornersAt(1.0)) {
    x0 = std::min(x0, c.x()); x1 = std::max(x1, c.x());
    y0 = std::min(y0, c.y()); y1 = std::max(y1, c.y());
  }
  EXPECT_NEAR(x0, -1.64, 0.02);
  EXPECT_NEAR(x1, 1.84, 0.02);
  EXPECT_NEAR(y0, -1.08, 0.02);
  EXPECT_NEAR(y1, 0.83, 0.02);
}

// 1 Dec 2026: drone3 took off at (-0.09, 0.77): 6 cm inside the edge. Its hold point moves in to 0.35 m deep.
TEST(TakeoffHoldPointInView, TakeOffSpotAtTheEdgeIsPulledIntoTheClearView) {
  const CameraView v(jetson());
  const Vec3 spot(-0.09, 0.77, 1.0);
  const Vec3 q = pullIntoView(v, spot, kInside);
  EXPECT_GE(v.depth(q), kInside - 1e-6);
  EXPECT_NEAR(q.z(), 1.0, 1e-12);                        // height untouched
  EXPECT_LT(q.y(), spot.y());                            // moved in (toward -y), not sideways
  EXPECT_NEAR(q.x(), spot.x(), 0.03);
  EXPECT_LT((q - spot).norm(), kInside);                  // the shortest way, not to the centre
}

TEST(TakeoffHoldPointInView, ASpotAlreadyClearIsNotMoved) {
  const CameraView v(jetson());
  const Vec3 spot(0.04, -0.11, 1.0);                     // drone1 of the same flight
  EXPECT_TRUE(pullIntoView(v, spot, kInside).isApprox(spot));
  EXPECT_GE(v.depth(spot), kInside);
}

TEST(TakeoffHoldPointInView, AnInvalidViewChangesNothing) {
  CameraViewParams p = jetson();
  p.pose_loaded = false;
  const CameraView v(p);
  ASSERT_FALSE(v.valid());
  const Vec3 spot(5.0, 5.0, 1.0);
  EXPECT_TRUE(pullIntoView(v, spot, kInside).isApprox(spot));
}

TEST(TakeoffHoldPointInView, OutsideTheViewNearACornerComesBackIn) {
  const CameraView v(jetson());
  const Vec3 q = pullIntoView(v, Vec3(2.5, 1.5, 1.0), kInside);
  EXPECT_GE(v.depth(q), kInside - 1e-6);
}
