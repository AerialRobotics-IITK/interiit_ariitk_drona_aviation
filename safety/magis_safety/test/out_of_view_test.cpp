#include <gtest/gtest.h>

#include "magis_swarm_control/safety/safety_monitor.hpp"

using namespace magis_swarm_control;

namespace {

struct Rig {
  SwarmControlParams p{};
  SwarmSnapshot snap;
  std::vector<DroneRecord> records;
  Rig() {
    p.swarm.num_drones = 1;
    p.safety.view.enabled = true;
    p.safety.view.pose_loaded = true;   // straight down from 3 m
    p.safety.view.position = Vec3(0.0, 0.0, 3.0);
    p.safety.view.R_wc = {1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0};
    p.safety.view.fx = p.safety.view.fy = 1000.0;
    p.safety.view.cx = 960.0;
    p.safety.view.cy = 540.0;
    p.safety.view.width = 1920.0;
    p.safety.view.height = 1080.0;
    p.safety.view.margin_px = 0.0;
    p.safety.out_of_view_enabled = true;
    snap.drones.resize(1);
    records.resize(1);
    records[0].flight = FlightState::HOVER;
    snap.drones[0].fcu.connected = true;
  }
  // at z 1 the view's edge is at x = 0.96 * 2 = 1.92
  std::vector<FaultEvent> tick(SafetyMonitor& m, double t, double x, bool fresh) {
    snap.drones[0].position = Vec3(x, 0.0, 1.0);
    snap.drones[0].odom_fresh = fresh;
    snap.drones[0].stamp = t;
    return m.check(snap, records, t);
  }
};

}  // namespace

TEST(OutOfView, LandsAfterThePersistTimeAndNotWithin10cm) {
  Rig r;
  SafetyMonitor m(r.p);
  for (int i = 0; i < 50; ++i) EXPECT_TRUE(r.tick(m, 0.02 * i, 1.97, true).empty());
  std::vector<FaultEvent> ev;
  for (int i = 50; i < 80 && ev.empty(); ++i) ev = r.tick(m, 0.02 * i, 2.10, true);
  ASSERT_EQ(ev.size(), 1u);
  EXPECT_EQ(ev[0].code, FaultCode::OUT_OF_VIEW);
  EXPECT_FALSE(ev[0].emergency_stop);
}

TEST(OutOfView, KillsWhenTheOdometryIsLostOutThere) {
  Rig r;
  SafetyMonitor m(r.p);
  for (int i = 0; i < 8; ++i) EXPECT_TRUE(r.tick(m, 0.02 * i, 2.10, true).empty());
  bool killed = false;
  for (int i = 8; i < 30 && !killed; ++i)
    for (const FaultEvent& e : r.tick(m, 0.02 * i, 2.10, false)) killed = killed || (e.emergency_stop && e.code == FaultCode::OUT_OF_VIEW);
  EXPECT_TRUE(killed);
}

TEST(OutOfView, OneBadSampleBeforeADropoutDoesNotKill) {
  Rig r;
  SafetyMonitor m(r.p);
  r.tick(m, 0.0, 2.10, true);
  for (int i = 1; i < 40; ++i)
    for (const FaultEvent& e : r.tick(m, 0.02 * i, 2.10, false)) EXPECT_FALSE(e.emergency_stop);
}

TEST(AllowedArea, TheNearerOfViewAndBoxLimits) {
  Rig r;   // view at z 1: |x| <= 1.92, |y| <= 1.08
  r.p.safety.view.box_enabled = true;
  r.p.safety.view.box_half_x = r.p.safety.view.box_half_y = 1.30;
  r.p.safety.view.stop_margin = 0.10;
  r.p.safety.view.field_width = 0.35;
  r.p.safety.view.push_speed = 0.5;
  r.p.safety.view.a_brake = 1.5;
  const CameraView v(r.p.safety.view);
  EXPECT_NEAR(v.depth(Vec3(1.0, 0.0, 1.0)), 0.30, 1e-6);    // box wall in x
  EXPECT_NEAR(v.depth(Vec3(0.0, 1.0, 1.0)), 0.08, 1e-6);    // view edge in y is nearer than the box
  EXPECT_GT(v.fieldPush(Vec3(-1.1, 0.0, 1.0)).x(), 0.0);
  EXPECT_LT(v.limit(Vec3(1.25, 0.0, 1.0), Vec3(0.5, 0.0, 0.0)).x(), 0.0);   // past the wall: pushed back
}

TEST(AllowedArea, NarrowsWithHeight) {
  Rig r;
  r.p.safety.view.box_enabled = true;
  r.p.safety.view.box_half_x = r.p.safety.view.box_half_y = 1.40;
  r.p.safety.view.box_taper = 0.50;
  const CameraView v(r.p.safety.view);
  EXPECT_NEAR(v.depth(Vec3(0.75, 0.0, 1.0)), 0.15, 1e-6);
  EXPECT_NEAR(v.depth(Vec3(0.0, -0.75, 1.0)), 0.15, 1e-6);
  EXPECT_NEAR(v.depth(Vec3(1.0, 0.0, 0.0)), 0.40, 1e-6);
}
