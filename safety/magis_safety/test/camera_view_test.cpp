// Unit tests of CameraView (the force field at the edge of the camera's picture). No ROS.
// The geometry is checked against an INDEPENDENT pinhole projection: a point is inside the usable view exactly when it projects into the
// picture shrunk by margin_px in front of the camera. The camera is the Jetson pole camera of config/localization/calibration/cameras_calibrated.yaml
// (29 Nov 2026): 3.26 m high, tilted 5.7 degrees from straight down.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "magis_swarm_control/safety/camera_view.hpp"

using magis_swarm_control::CameraView;
using magis_swarm_control::CameraViewParams;
using magis_swarm_control::Vec3;

namespace {

CameraViewParams jetson() {
  CameraViewParams p;
  p.enabled = true;
  p.pose_loaded = true;
  p.position = Vec3(-0.2224491263638943, -0.29161188171734126, 3.2617715870983988);
  p.R_wc = {0.9948388480176454, -0.02798805135053604, 0.09753120247655893, -0.026141652486487515, -0.9994549794115718,
            -0.02015832668378802, 0.09804223824556178, 0.017504659694331588, -0.9950282942754876};
  p.fx = 1137.57221; p.fy = 1137.775149; p.cx = 957.856265; p.cy = 601.086591;
  p.width = 1920.0; p.height = 1080.0;
  p.margin_px = 90.0;
  p.field_width = 0.35; p.push_speed = 0.5; p.stop_margin = 0.10; p.a_brake = 1.5; p.lag = 0.5;
  p.outside_return_after = 1.0; p.origin = {0.0, 0.0}; p.return_speed = 0.6; p.return_tolerance = 0.15;
  return p;
}

// independent: does the world point p project into [m, W-m] x [m, H-m] in front of the camera?
bool inPicture(const CameraViewParams& q, const Vec3& p) {
  Eigen::Matrix3d R;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) R(r, c) = q.R_wc[static_cast<size_t>(3 * r + c)];
  const Vec3 pc = R.transpose() * (p - q.position);   // in the camera axes
  if (pc.z() <= 1e-6) return false;
  const double u = q.fx * pc.x() / pc.z() + q.cx, v = q.fy * pc.y() / pc.z() + q.cy;
  return u >= q.margin_px && u <= q.width - q.margin_px && v >= q.margin_px && v <= q.height - q.margin_px;
}

}  // namespace

TEST(CameraView, DepthSignAgreesWithTheProjection) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  ASSERT_TRUE(view.valid());
  std::mt19937 gen(7);
  std::uniform_real_distribution<double> ux(-3.0, 3.0), uy(-3.0, 3.0), uz(0.0, 2.5);
  int checked = 0;
  for (int i = 0; i < 4000; ++i) {
    const Vec3 p(ux(gen), uy(gen), uz(gen));
    const double d = view.depth(p);
    if (std::abs(d) < 1e-3) continue;   // on the edge itself
    EXPECT_EQ(d > 0.0, inPicture(q, p)) << "p = " << p.transpose() << " depth " << d;
    ++checked;
  }
  EXPECT_GT(checked, 3000);
}

TEST(CameraView, MovingOutByTheDepthLandsOnTheEdge) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  for (const Vec3& p : {Vec3(0, 0, 1), Vec3(0.3, -0.4, 1.2), Vec3(-0.5, 0.2, 0.6)}) {
    Vec3 n;
    const double d = view.depth(p, &n);
    ASSERT_GT(d, 0.0);
    EXPECT_NEAR(n.z(), 0.0, 1e-12);
    EXPECT_NEAR(n.norm(), 1.0, 1e-9);
    EXPECT_NEAR(view.depth(p + n * d), 0.0, 1e-6) << "p = " << p.transpose();
  }
}

TEST(CameraView, TheCommandedPointOfTheLastFlightIsOutside) {
  // 29 Nov flight: GOTO 1 1 1 1 -> (1, 1, 1): the marker left the picture at the top edge
  const CameraView view(jetson());
  EXPECT_LT(view.depth(Vec3(1.0, 1.0, 1.0)), 0.0);
  EXPECT_GT(view.depth(Vec3(0.0, 0.0, 1.0)), 0.5);   // the middle of the room is well inside
}

TEST(CameraView, FieldPushPointsInwardAndIsZeroDeepInside) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  EXPECT_NEAR(view.fieldPush(Vec3(0, 0, 1)).norm(), 0.0, 1e-12);
  // 5 cm inside the nearest edge: pushed back in, less than the full strength; at the edge: the full strength
  for (const Vec3& start : {Vec3(0, 0, 1)}) {
    Vec3 n;
    const double d = view.depth(start, &n);
    const Vec3 near = start + n * (d - 0.05), edge = start + n * d;
    const Vec3 a = view.fieldPush(near), b = view.fieldPush(edge);
    EXPECT_LT(a.dot(n), 0.0);                       // inward
    EXPECT_GT(a.norm(), 0.5 * q.push_speed);        // 5 cm into a 35 cm field
    EXPECT_LT(a.norm(), q.push_speed + 1e-9);
    EXPECT_NEAR(b.norm(), q.push_speed, 1e-6);      // at the edge: push_speed
    EXPECT_NEAR(view.fieldPush(Vec3(1, 1, 1)).norm(), q.push_speed, 1e-6);   // outside: capped at push_speed
  }
}

TEST(CameraView, LimitStopsTheDroneInsideTheEdgeAndIsIdempotent) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  Vec3 n;
  const Vec3 start(0, 0, 1);
  const double d0 = view.depth(start, &n);
  // simulate a drone told to fly OUT at 1 m/s: its setpoint is limited every 20 ms, the drone follows the setpoint exactly
  Vec3 p = start;
  double min_depth = 1e9;
  for (int i = 0; i < 2000; ++i) {
    const Vec3 v = view.limit(p, n * 1.0);
    const Vec3 again = view.limit(p, v);
    ASSERT_LT((again - v).norm(), 1e-9) << "limit must be idempotent";
    p += v * 0.02;
    min_depth = std::min(min_depth, view.depth(p));
  }
  EXPECT_GT(min_depth, 0.0) << "the drone left the view (start " << d0 << " m inside)";
  EXPECT_NEAR(view.depth(p), q.stop_margin, 0.03);   // it ends up stop_margin inside the edge
  // a drone that is OUTSIDE is pushed back in
  const Vec3 outside = start + n * (d0 + 0.2);
  EXPECT_LT(view.limit(outside, Vec3::Zero()).dot(n), 0.0);
  // a velocity along the edge or inward is not touched deep inside
  EXPECT_EQ((view.limit(start, Vec3(0.1, 0.0, 0.0)) - Vec3(0.1, 0.0, 0.0)).norm(), 0.0);
}

TEST(CameraView, ForceFieldPlusWallHoldsADroneThatThePositionLoopPullsOut) {
  // a mission that wants the drone at a point 1 m OUTSIDE the edge: nominal velocity = 1.5 * error, at most 1 m/s
  const CameraViewParams q = jetson();
  const CameraView view(q);
  Vec3 n;
  const Vec3 start(0, 0, 1);
  const double d0 = view.depth(start, &n);
  const Vec3 target = start + n * (d0 + 1.0);
  Vec3 p = start;
  double min_depth = 1e9;
  for (int i = 0; i < 3000; ++i) {
    Vec3 v = 1.5 * (target - p);
    if (v.norm() > 1.0) v *= 1.0 / v.norm();
    v += view.fieldPush(p);
    v = view.limit(p, v);
    p += v * 0.02;
    min_depth = std::min(min_depth, view.depth(p));
  }
  EXPECT_GT(min_depth, 0.0);
  EXPECT_GT(view.depth(p), 0.05);   // it waits inside, not on the edge
}

TEST(CameraView, SwitchedOffOrWithoutAPoseNothingHappens) {
  CameraViewParams q = jetson();
  q.pose_loaded = false;
  const CameraView off(q);
  EXPECT_FALSE(off.valid());
  EXPECT_EQ(off.fieldPush(Vec3(5, 5, 1)).norm(), 0.0);
  EXPECT_EQ((off.limit(Vec3(5, 5, 1), Vec3(1, 1, 0)) - Vec3(1, 1, 0)).norm(), 0.0);
  q = jetson();
  q.margin_px = 2000.0;   // leaves no picture
  EXPECT_FALSE(CameraView(q).valid());
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// CameraViewGuard: the three behaviours that were asked for
//   1. told to go outside: held inside by the force field and the wall, the mission carries on
//   2. pushed outside by an error: held, and if it is outside longer than outside_return_after it returns to the origin
//   3. stale odometry, a short excursion: no return
// ---------------------------------------------------------------------------------------------------------------------------------------
using magis_swarm_control::CameraViewGuard;

namespace {
struct Sim {   // one drone that follows its velocity setpoint exactly, plus an unmodelled disturbance velocity (wind, a bad estimate)
  CameraViewParams q = jetson();
  CameraView view{q};
  CameraViewGuard guard{view, q};
  Vec3 p = Vec3(0, 0, 1);
  double t = 0.0;
  int started = 0, done = 0, timeout = 0;
  double min_depth = 1e9, max_outside_for = 0.0;
  bool fresh = true;
  // nominal: the mission's velocity; disturbance: added to the motion after the limits
  void step(const Vec3& nominal, const Vec3& disturbance = Vec3::Zero(), double dt = 0.02) {
    auto r = guard.apply(t, p, fresh, nominal);
    switch (r.event) {
      case CameraViewGuard::Event::RETURN_STARTED: ++started; break;
      case CameraViewGuard::Event::RETURN_DONE: ++done; break;
      case CameraViewGuard::Event::RETURN_TIMEOUT: ++timeout; break;
      default: break;
    }
    max_outside_for = std::max(max_outside_for, r.outside_for);
    const Vec3 v = view.limit(p, r.velocity);
    p += (v + disturbance) * dt;
    t += dt;
    min_depth = std::min(min_depth, view.depth(p));
  }
};
}  // namespace

TEST(CameraViewGuard, CommandedOutsideTheDroneIsHeldInsideAndNeverReturns) {   // behaviours 1 and 2a
  Sim s;
  Vec3 n;
  const double d0 = s.view.depth(s.p, &n);
  const Vec3 target = s.p + n * (d0 + 1.0);       // a GOTO / a formation slot 1 m outside the usable view
  for (int i = 0; i < 4000; ++i) {                // 80 s
    Vec3 v = 1.5 * (target - s.p);
    if (v.norm() > 1.0) v *= 1.0 / v.norm();
    s.step(v);
  }
  EXPECT_GT(s.min_depth, 0.0);                    // never outside
  EXPECT_EQ(s.started, 0);                        // so never sent back to the origin: the mission was never interrupted
  EXPECT_GT(s.view.depth(s.p), 0.03);
}

TEST(CameraViewGuard, ADroneBlownOutsideLongerThanOneSecondReturnsToTheOrigin) {   // behaviour 2b
  Sim s;
  Vec3 n;
  const double d0 = s.view.depth(s.p, &n);
  // 1.5 m/s of disturbance toward the edge for 2 s: more than the wall can hold back (the wall limits the SETPOINT, not the wind)
  for (int i = 0; i < 100; ++i) s.step(Vec3::Zero(), n * 1.5);
  EXPECT_LT(s.min_depth, 0.0) << "the test must really push the drone out (start " << d0 << " m inside)";
  for (int i = 0; i < 1500 && s.done == 0; ++i) s.step(Vec3::Zero());   // wind gone: the return finishes
  EXPECT_EQ(s.started, 1);
  EXPECT_EQ(s.done, 1);
  EXPECT_LT(std::hypot(s.p.x(), s.p.y()), s.q.return_tolerance + 1e-6);   // back at the origin
  EXPECT_GE(s.view.depth(s.p), s.q.field_width);
  EXPECT_FALSE(s.guard.returning());
}

TEST(CameraViewGuard, TheReturnStartsAfterOneSecondNotBefore) {
  CameraViewParams q = jetson();
  CameraView view(q);
  CameraViewGuard guard(view, q);
  Vec3 n;
  const Vec3 base(0, 0, 1);
  const double d0 = view.depth(base, &n);
  const Vec3 out = base + n * (d0 + 0.3);         // 30 cm outside the usable view, standing still
  double t = 10.0;
  for (; t < 10.0 + q.outside_return_after - 0.05; t += 0.02) {
    auto r = guard.apply(t, out, true, Vec3::Zero());
    EXPECT_NE(r.event, CameraViewGuard::Event::RETURN_STARTED) << "t - 10 = " << (t - 10.0);
    EXPECT_FALSE(r.returning);
  }
  bool started = false;
  for (; t < 10.0 + q.outside_return_after + 0.1; t += 0.02)
    started = started || guard.apply(t, out, true, Vec3::Zero()).event == CameraViewGuard::Event::RETURN_STARTED;
  EXPECT_TRUE(started);
  // while returning the horizontal setpoint points at the origin, the height is the mission's
  auto r = guard.apply(t, out, true, Vec3(0.2, -0.3, 0.4));
  ASSERT_TRUE(r.returning);
  const Vec3 to_origin = Vec3(-out.x(), -out.y(), 0.0).normalized();
  EXPECT_GT(Vec3(r.velocity.x(), r.velocity.y(), 0.0).normalized().dot(to_origin), 0.999);
  EXPECT_NEAR(r.velocity.z(), 0.4, 1e-12);
  EXPECT_LE(Vec3(r.velocity.x(), r.velocity.y(), 0.0).norm(), q.return_speed + 1e-9);
}

TEST(CameraViewGuard, AShortExcursionAndAStaleOdometryNeverStartAReturn) {
  Sim s;
  Vec3 n;
  const double d0 = s.view.depth(s.p, &n);
  s.p += n * (d0 - 0.15);                                            // 15 cm inside the edge
  for (int i = 0; i < 25; ++i) s.step(Vec3::Zero(), n * 1.0);        // 0.5 s of a gust of 1 m/s through the edge
  EXPECT_LT(s.min_depth, 0.0) << "the gust must really push the drone out";
  for (int i = 0; i < 400; ++i) s.step(Vec3::Zero());                // the force field and the wall bring it back in well within a second
  EXPECT_LT(s.max_outside_for, s.q.outside_return_after);
  EXPECT_EQ(s.started, 0);
  EXPECT_GT(s.view.depth(s.p), 0.0);
  Sim stale;                                                          // outside for 3 s but the position is old: not acted on
  Vec3 m;
  const double d = stale.view.depth(stale.p, &m);
  stale.p += m * (d + 0.4);
  stale.fresh = false;
  for (int i = 0; i < 150; ++i) {
    auto r = stale.guard.apply(stale.t, stale.p, false, Vec3::Zero());
    EXPECT_EQ(r.event, CameraViewGuard::Event::NONE);
    stale.t += 0.02;
  }
  EXPECT_FALSE(stale.guard.returning());
}

TEST(CameraViewGuard, AReturnThatCannotSettleGivesTheDroneBackAfterThirtySeconds) {
  CameraViewParams q = jetson();
  q.origin = {5.0, 5.0};                          // an origin far outside the view: the drone can never settle there
  CameraView view(q);
  CameraViewGuard guard(view, q);
  Vec3 n;
  Vec3 p(0, 0, 1);
  const double d0 = view.depth(p, &n);
  p += n * (d0 + 0.3);
  int started = 0, timeout = 0;
  for (double t = 0.0; t < 40.0; t += 0.02) {
    auto r = guard.apply(t, p, true, Vec3::Zero());
    started += r.event == CameraViewGuard::Event::RETURN_STARTED;
    timeout += r.event == CameraViewGuard::Event::RETURN_TIMEOUT;
    p += (view.limit(p, r.velocity) + n * 1.0) * 0.02;   // a steady 1 m/s of wind through the edge keeps it outside
  }
  EXPECT_GE(started, 1);
  EXPECT_GE(timeout, 1);                          // the first return ends by the timeout, not never
}

// ------------------------------------------------------------------------------------------------ the ceiling (top of the view)

namespace {
CameraViewParams withCeiling() {
  CameraViewParams q = jetson();
  q.ceiling_enabled = true;
  q.ceiling_z = 1.60;
  q.ceiling_min_below_camera = 1.0;
  return q;
}
}  // namespace

TEST(CameraViewCeiling, OffByDefaultNothingVertical) {
  const CameraView view(jetson());
  EXPECT_FALSE(view.ceilingOn());
  EXPECT_DOUBLE_EQ(view.fieldPush(Vec3(0, 0, 2.5)).z(), 0.0);
  EXPECT_DOUBLE_EQ(view.limit(Vec3(0, 0, 2.5), Vec3(0, 0, 1.0)).z(), 1.0);
}

TEST(CameraViewCeiling, HeightIsTheLowerOfZAndTheCameraLimit) {
  CameraViewParams q = withCeiling();
  EXPECT_DOUBLE_EQ(CameraView(q).ceilingZ(), 1.60);
  q.ceiling_z = 3.0;   // above camera z 3.26 - 1.0
  EXPECT_NEAR(CameraView(q).ceilingZ(), q.position.z() - 1.0, 1e-12);
}

TEST(CameraViewCeiling, PushIsDownwardOnlyNearTheCeiling) {
  const CameraView view(withCeiling());
  EXPECT_DOUBLE_EQ(view.fieldPush(Vec3(0, 0, 1.00)).z(), 0.0);           // the hover layer: untouched
  EXPECT_DOUBLE_EQ(view.fieldPush(Vec3(0, 0, 1.15)).z(), 0.0);           // a wave crest: untouched (field starts at 1.25)
  EXPECT_LT(view.fieldPush(Vec3(0, 0, 1.40)).z(), 0.0);
  EXPECT_NEAR(view.fieldPush(Vec3(0, 0, 1.80)).z(), -0.5, 1e-12);        // above: the full push
}

TEST(CameraViewCeiling, WallCutsOnlyUpwardSpeedAndIsIdempotent) {
  const CameraView view(withCeiling());
  bool lim = false;
  const Vec3 down = view.limit(Vec3(0, 0, 1.45), Vec3(0, 0, -0.4), &lim);
  EXPECT_FALSE(lim);
  EXPECT_DOUBLE_EQ(down.z(), -0.4);                                      // descending is never touched
  const Vec3 up = view.limit(Vec3(0, 0, 1.45), Vec3(0.1, 0, 1.0), &lim);
  EXPECT_TRUE(lim);
  EXPECT_LT(up.z(), 1.0);
  EXPECT_DOUBLE_EQ(up.x(), 0.1);                                         // the horizontal part is the sides' business
  EXPECT_DOUBLE_EQ(view.limit(Vec3(0, 0, 1.45), up).z(), up.z());
  EXPECT_LT(view.limit(Vec3(0, 0, 1.70), Vec3(0, 0, 0.0)).z(), 0.0);     // above it: pushed down
}

TEST(CameraViewCeiling, AMissionThatWantsTwoMetresStaysBelowTheCeiling) {
  // the same loop as the side test: a target 2.5 m high, nominal climb = 1.5 * error at most 1 m/s
  const CameraView view(withCeiling());
  Vec3 p(0, 0, 1.0);
  double top = 0.0;
  for (int i = 0; i < 3000; ++i) {
    Vec3 v = 1.5 * (Vec3(0, 0, 2.5) - p);
    if (v.norm() > 1.0) v *= 1.0 / v.norm();
    v += view.fieldPush(p);
    v = view.limit(p, v);
    p += v * 0.02;
    top = std::max(top, p.z());
  }
  EXPECT_LT(top, view.ceilingZ());
  EXPECT_LT(p.z(), view.ceilingZ() - 0.05);   // it waits below, not on the ceiling
}
