#include <gtest/gtest.h>
#include "hw_arm_hardware/j3_breakaway.hpp"

using hw_arm_hardware::J3Breakaway;
constexpr double dt = 0.008;
constexpr double speed = 0.01;
constexpr double tick = 25.0 / 65535.0;

TEST(J3Breakaway, AStalledJointGetsOneBoundedPulseInEitherDirection) {
  for (int dir : {-1, 1}) {
    J3Breakaway assist;
    double peak = 0.0, previous = 0.0;
    for (int i = 0; i < 240; ++i) {
      double ref = dir * speed * dt * i;
      double output = dir * assist.update(ref, 0.0, dir * speed, dt);
      EXPECT_GE(output, 0.0);
      EXPECT_LE(output, 0.40);
      EXPECT_LE(output - previous, 1.5 * dt + 1e-12);
      EXPECT_LE(previous - output, 4.0 * dt + 1e-12);
      if (i * dt < 0.08 || std::abs(ref) < 3 * tick || i * dt > 0.85) {
        EXPECT_DOUBLE_EQ(output, 0.0);
      }
      peak = std::max(peak, output);
      previous = output;
    }
    EXPECT_DOUBLE_EQ(peak, 0.40);
  }
}

TEST(J3Breakaway, QuantizedMotionAndAheadOfReferenceDoNotTrigger) {
  J3Breakaway tracking, ahead;
  for (int i = 0; i < 400; ++i) {
    const double ref = speed * dt * i;
    EXPECT_DOUBLE_EQ(tracking.update(ref, std::round((ref - 0.012) / tick) * tick, speed, dt), 0);
    EXPECT_DOUBLE_EQ(ahead.update(ref, 0.04, speed, dt), 0);
  }
}

TEST(J3Breakaway, MovementReleasesAndNewStallCanRearm) {
  J3Breakaway assist;
  double ref = 0, output = 0;
  auto step = [&](double actual) {
    ref += speed * dt;
    return assist.update(ref, actual, speed, dt);
  };
  for (int i = 0; i < 35; ++i) output = step(0);
  ASSERT_GT(output, 0);
  EXPECT_LT(step(3 * tick), output);
  for (int i = 0; i < 10; ++i) output = step(3 * tick);
  EXPECT_DOUBLE_EQ(output, 0);
  for (int i = 0; i < 30; ++i) output = step(3 * tick);
  EXPECT_GT(output, 0);
}

TEST(J3Breakaway, StopReverseAndInvalidInputsClearAssist) {
  J3Breakaway active;
  for (int i = 0; i < 40; ++i) active.update(i * dt * speed, 0, speed, dt);
  for (auto command : {0.0, -speed, 0.2}) {
    auto copy = active;
    EXPECT_DOUBLE_EQ(copy.update(0.0032, 0, command, dt), 0);
  }
  for (auto period : {0.0, 0.2}) {
    auto copy = active;
    EXPECT_DOUBLE_EQ(copy.update(0.0032, 0, speed, period), 0);
  }
  EXPECT_DOUBLE_EQ(active.update(0.0032, -0.09, speed, dt), 0);
}
