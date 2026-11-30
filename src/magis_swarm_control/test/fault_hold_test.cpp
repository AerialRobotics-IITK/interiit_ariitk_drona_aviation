// Unit tests of the hold point after an F1 fault clears (fault_hold.hpp, safety.fault_handling.fault_return_max_xy). No ROS.
// 1 Dec 2026 flight: every odom dropout re-held the drone where the firmware had let it drift, so its hover point moved
// (drone3 1.00 -> 1.65 m). Now it goes back to the reference it had when the fault started.
#include <gtest/gtest.h>

#include "magis_swarm_control/mission/fault_hold.hpp"

using magis_swarm_control::FaultResume;
using magis_swarm_control::resumeHoldAfterFault;
using magis_swarm_control::Vec3;

TEST(FaultHold, NoSavedReferenceHoldsTheCurrentPosition) {
  const Vec3 now(0.4, -0.2, 1.3);
  const FaultResume r = resumeHoldAfterFault(now, false, Vec3(9.0, 9.0, 9.0), 0.30);
  EXPECT_TRUE(r.hold.isApprox(now));
  EXPECT_FALSE(r.restored_z);
  EXPECT_FALSE(r.restored_xy);
}

TEST(FaultHold, SmallDriftGoesBackToTheWholePreFaultPoint) {
  const Vec3 saved(-0.33, 0.14, 1.00);
  const Vec3 now(-0.25, 0.10, 1.46);   // the barometer altitude hold climbed 46 cm, 9 cm sideways
  const FaultResume r = resumeHoldAfterFault(now, true, saved, 0.30);
  EXPECT_TRUE(r.hold.isApprox(saved));
  EXPECT_TRUE(r.restored_z);
  EXPECT_TRUE(r.restored_xy);
}

TEST(FaultHold, LargeSidewaysDriftRestoresOnlyTheHeight) {
  const Vec3 saved(0.53, 0.86, 1.00);
  const Vec3 now(0.10, 0.60, 0.64);    // 50 cm sideways: x/y stay, z goes back to 1.00
  const FaultResume r = resumeHoldAfterFault(now, true, saved, 0.30);
  EXPECT_NEAR(r.hold.x(), 0.10, 1e-12);
  EXPECT_NEAR(r.hold.y(), 0.60, 1e-12);
  EXPECT_NEAR(r.hold.z(), 1.00, 1e-12);
  EXPECT_TRUE(r.restored_z);
  EXPECT_FALSE(r.restored_xy);
}

TEST(FaultHold, RepeatedDropoutsDoNotMoveTheHoverPoint) {
  // the old rule (hold = current) ratcheted: each dropout added its drift. With the fix the target stays at the first one.
  const Vec3 target(-0.33, 0.14, 1.00);
  Vec3 hold = target;
  const double dz[] = {+0.12, +0.20, -0.08, +0.15, +0.11};
  for (double d : dz) {
    const Vec3 drifted = hold + Vec3(0.03, -0.02, d);
    hold = resumeHoldAfterFault(drifted, true, hold, 0.30).hold;
  }
  EXPECT_TRUE(hold.isApprox(target));
}

TEST(FaultHold, ExactlyAtTheLimitStillReturns) {
  const FaultResume r = resumeHoldAfterFault(Vec3(0.30, 0.0, 1.2), true, Vec3(0.0, 0.0, 1.0), 0.30);
  EXPECT_TRUE(r.restored_xy);
  EXPECT_TRUE(r.hold.isApprox(Vec3(0.0, 0.0, 1.0)));
}
