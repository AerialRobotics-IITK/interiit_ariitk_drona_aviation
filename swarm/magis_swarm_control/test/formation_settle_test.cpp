// The hold check of SETTLE and HOLD (FormationChecker::checkWindow, mission.settle_tol / settle_peak_tol). No ROS.
// 1 Dec 2026 (run 20261201_051214): a finished line sat 39 s in SETTLE because drone3 bobbed ~10 cm around its slot and was never
// 2 s in a row inside settle_tol, although its 2-s mean error was 8 cm. The check now uses the mean over the window plus a peak limit.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/high_level_controller/formation_transition/formation_check.hpp"

using namespace magis_swarm_control;

namespace {

constexpr double kDt = 0.02;   // 50 Hz, the control rate

MissionParams mission() {
  MissionParams m{};
  m.settle_tol = 0.10;
  m.settle_peak_tol = 0.20;
  return m;
}

// two drones at 1 m; drone 0 sits on its slot, drone 1 is placed by `offset(t)` from its slot
template <class F>
SwarmSnapshot snapAt(double t, F offset) {
  SwarmSnapshot s;
  s.drones.resize(2);
  s.drones[0].position = Vec3(-0.25, 0.0, 1.0);
  s.drones[1].position = Vec3(0.25, 0.0, 1.0) + offset(t);
  return s;
}

const std::vector<DroneId> kDrones = {0, 1};
const std::vector<Vec3> kSlots = {Vec3(-0.25, 0.0, 1.0), Vec3(0.25, 0.0, 1.0)};

// runs the check every tick from 0 to `until`, returns the first time it says settled (-1 never)
template <class F>
double firstSettled(F offset, double window, double until) {
  FormationChecker c(mission());
  for (double t = 0.0; t <= until; t += kDt) {
    if (c.checkWindow(kDrones, kSlots, snapAt(t, offset), t, window).settled) return t;
  }
  return -1.0;
}

}  // namespace

// drone3 of 1 Dec: bobbing 13 cm up and down at 1 Hz (the sample error leaves 10 cm every half second) -> settled after the window
TEST(FormationSettle, ABobbingDroneOnItsSlotSettles) {
  const auto bob = [](double t) { return Vec3(0.0, 0.0, 0.13 * std::sin(2.0 * M_PI * 1.0 * t)); };
  // the old rule: never 2 s in a row inside 10 cm
  FormationChecker old_rule(mission());
  double in_since = -1.0;
  bool old_passed = false;
  for (double t = 0.0; t <= 20.0; t += kDt) {
    const FormationCheck fc = old_rule.check(kDrones, kSlots, snapAt(t, bob), t);
    in_since = fc.in_tolerance_since;
    if (fc.in_tolerance && in_since >= 0.0 && t - in_since >= 2.0) old_passed = true;
  }
  EXPECT_FALSE(old_passed);
  const double t = firstSettled(bob, 2.0, 20.0);
  EXPECT_GE(t, 0.98 * 2.0 - 1e-9);   // the window allows 2 % tick jitter
  EXPECT_LT(t, 2.1);
}

TEST(FormationSettle, AnOffsetDroneDoesNotSettle) {   // 12 cm beside its slot the whole time: the mean is above settle_tol
  EXPECT_LT(firstSettled([](double) { return Vec3(0.12, 0.0, 0.0); }, 2.0, 20.0), 0.0);
}

TEST(FormationSettle, ADroneSwingingOutBeyondThePeakDoesNotSettle) {   // mostly on the slot, but a 25 cm swing every 1.5 s
  const auto swing = [](double t) { return Vec3(std::fmod(t, 1.5) < 0.1 ? 0.25 : 0.0, 0.0, 0.0); };
  EXPECT_LT(firstSettled(swing, 2.0, 20.0), 0.0);
}

TEST(FormationSettle, OnTheSlotItNeedsTheWholeWindow) {   // perfect drones: not before the history covers the window
  const double t = firstSettled([](double) { return Vec3::Zero(); }, 2.5, 10.0);
  EXPECT_GE(t, 0.98 * 2.5 - 1e-9);
  EXPECT_LT(t, 2.6);
}

TEST(FormationSettle, ResetStartsTheWindowAgain) {
  FormationChecker c(mission());
  const auto on = [](double) { return Vec3::Zero(); };
  double t = 0.0;
  for (; t <= 3.0; t += kDt) c.checkWindow(kDrones, kSlots, snapAt(t, on), t, 2.0);
  EXPECT_TRUE(c.checkWindow(kDrones, kSlots, snapAt(t, on), t, 2.0).settled);
  c.reset();
  EXPECT_FALSE(c.checkWindow(kDrones, kSlots, snapAt(t + kDt, on), t + kDt, 2.0).settled);
}
