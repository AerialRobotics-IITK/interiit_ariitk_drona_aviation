// A command typed while a formation runs is queued until HOVER, and the same command typed again at once is queued only once.
// "The same" is decided by sameCommand(): the drone, point, k and speed count too, they are not part of the log line toString().
// (2 Dec 2026 review: the first version compared toString(), so GOTO 1 ... and GOTO 2 ... were one command and the second was dropped.) No ROS.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/utils/mission_types.hpp"

using namespace magis_swarm_control;

namespace {

OperatorCommand goTo(int drone, double x, double y, double z) {
  OperatorCommand c;
  c.type = OperatorCommandType::GOTO;
  c.num_drones = drone;
  c.target = drone - 1;
  c.point = Vec3(x, y, z);
  c.has_point = true;
  return c;
}

OperatorCommand wave(double k, double speed) {
  OperatorCommand c;
  c.type = OperatorCommandType::WAVE;
  c.z_k = k;
  c.speed = speed;
  return c;
}

}  // namespace

TEST(CommandQueue, TheSameCommandIsTheSame) {
  OperatorCommand a = goTo(1, 0.5, 0.0, 1.0);
  OperatorCommand b = a;
  b.stamp = 12.5;   // only the time it was typed differs
  EXPECT_TRUE(sameCommand(a, b));
  EXPECT_TRUE(sameCommand(wave(1.0, 1.0), wave(1.0, 1.0)));
}

TEST(CommandQueue, AnotherDroneOrPointIsAnotherCommand) {
  EXPECT_EQ(toString(goTo(1, 0.5, 0.0, 1.0)), toString(goTo(2, -0.5, 0.0, 1.0)));   // the log line cannot tell them apart
  EXPECT_FALSE(sameCommand(goTo(1, 0.5, 0.0, 1.0), goTo(2, -0.5, 0.0, 1.0)));
  EXPECT_FALSE(sameCommand(goTo(1, 0.5, 0.0, 1.0), goTo(1, 0.5, 0.0, 1.2)));
}

TEST(CommandQueue, AnotherWaveSettingIsAnotherCommand) {
  EXPECT_FALSE(sameCommand(wave(2.0, 1.0), wave(3.0, 1.0)));
  EXPECT_FALSE(sameCommand(wave(1.0, 1.0), wave(1.0, 0.5)));
}

TEST(CommandQueue, AFormationWithoutAnAngleEqualsItself) {
  OperatorCommand a;
  a.type = OperatorCommandType::FORMATION;
  a.num_drones = 3;
  a.shape = "line";
  ASSERT_TRUE(std::isnan(a.angle_deg));   // NaN != NaN, sameCommand must not call two such commands different
  OperatorCommand b = a;
  EXPECT_TRUE(sameCommand(a, b));
  b.angle_deg = 90.0;
  EXPECT_FALSE(sameCommand(a, b));
  b = a;
  b.shape = "circle";
  EXPECT_FALSE(sameCommand(a, b));
}
