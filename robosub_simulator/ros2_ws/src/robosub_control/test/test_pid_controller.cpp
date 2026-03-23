#include <gtest/gtest.h>
#include "robosub_control/pid_controller.hpp"

using robosub_control::PIDController;

// ─── Proportional Only ────────────────────────────────────────────────────────

TEST(PIDControllerTest, ProportionalOnly)
{
  PIDController pid("test");
  pid.setGains(2.0, 0.0, 0.0);
  pid.setOutputLimits(-100.0, 100.0);

  double output = pid.update(5.0, 0.1);  // error=5, dt=0.1
  EXPECT_NEAR(output, 10.0, 1e-6);       // kp * error = 2*5 = 10
}

// ─── Integral Accumulation ────────────────────────────────────────────────────

TEST(PIDControllerTest, IntegralAccumulates)
{
  PIDController pid("test");
  pid.setGains(0.0, 1.0, 0.0);          // Pure integral
  pid.setOutputLimits(-100.0, 100.0);
  pid.setIntegralLimit(1000.0);

  double output = pid.update(1.0, 0.1); // integral += 1.0 * 0.1 = 0.1
  EXPECT_NEAR(output, 0.1, 1e-6);

  output = pid.update(1.0, 0.1);       // integral += 0.1 -> total = 0.2
  EXPECT_NEAR(output, 0.2, 1e-6);
}

// ─── Integral Clamping ────────────────────────────────────────────────────────

TEST(PIDControllerTest, IntegralClamps)
{
  PIDController pid("test");
  pid.setGains(0.0, 1.0, 0.0);
  pid.setOutputLimits(-100.0, 100.0);
  pid.setIntegralLimit(0.5);           // Clamp at ±0.5

  for (int i = 0; i < 100; ++i) {
    pid.update(1.0, 0.1);             // Try to accumulate to 10.0
  }
  double output = pid.update(0.0, 0.1);
  EXPECT_LE(output, 0.5 + 1e-6);
  EXPECT_GE(output, -0.5 - 1e-6);
}

// ─── Output Saturation ────────────────────────────────────────────────────────

TEST(PIDControllerTest, OutputSaturates)
{
  PIDController pid("test");
  pid.setGains(100.0, 0.0, 0.0);    // Very high gain
  pid.setOutputLimits(-1.0, 1.0);

  double output = pid.update(10.0, 0.1);  // Would be 1000 without clamping
  EXPECT_NEAR(output, 1.0, 1e-6);

  output = pid.update(-10.0, 0.1);
  EXPECT_NEAR(output, -1.0, 1e-6);
}

// ─── Zero DT returns zero ─────────────────────────────────────────────────────

TEST(PIDControllerTest, ZeroDtReturnsZero)
{
  PIDController pid("test");
  pid.setGains(1.0, 1.0, 1.0);
  double output = pid.update(5.0, 0.0);
  EXPECT_NEAR(output, 0.0, 1e-9);
}

// ─── Reset clears state ───────────────────────────────────────────────────────

TEST(PIDControllerTest, ResetClearsState)
{
  PIDController pid("test");
  pid.setGains(0.0, 1.0, 0.0);
  pid.setOutputLimits(-100.0, 100.0);
  pid.setIntegralLimit(1000.0);

  // Accumulate integral
  for (int i = 0; i < 10; ++i) pid.update(1.0, 0.1);
  double before_reset = pid.integral();
  EXPECT_GT(before_reset, 0.0);

  pid.reset();
  EXPECT_NEAR(pid.integral(), 0.0, 1e-9);

  // First output after reset should only be fresh integral
  double output = pid.update(1.0, 0.1);
  EXPECT_NEAR(output, 0.1, 1e-6);
}

// ─── Angle wrapping utility ───────────────────────────────────────────────────

TEST(AngleWrapTest, WrapsBeyond180)
{
  // Simulate the wrap function from DepthHeadingController
  auto wrap = [](double a) {
    while (a >  180.0) a -= 360.0;
    while (a < -180.0) a += 360.0;
    return a;
  };

  EXPECT_NEAR(wrap(190.0),  -170.0, 1e-9);
  EXPECT_NEAR(wrap(-200.0),  160.0, 1e-9);
  EXPECT_NEAR(wrap(360.0),    0.0,  1e-9);
  EXPECT_NEAR(wrap(-360.0),   0.0,  1e-9);
  EXPECT_NEAR(wrap(45.0),    45.0,  1e-9);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
