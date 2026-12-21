#include <gtest/gtest.h>

#include "ff/control.hpp"
#include "ff/sim.hpp"
using namespace ff;

TEST(Kinematics, StraightLineAndAccelerationLimit) {
  Pose p;
  Limits L;
  double dt = 0.01, prevV = 0;
  for (int i = 0; i < 300; ++i) {
    stepKinematics(p, 1.0, 0, L, dt);
    EXPECT_LE(std::fabs(p.v - prevV), L.maxAccel * dt + 1e-12);
    prevV = p.v;
  }
  EXPECT_NEAR(p.v, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 0, 1e-12);
  EXPECT_NEAR(p.x, 0.5 * 1.0 * 1.0 + 1.0 * 2.0, 0.02);  // 1 s ramp then 2 s cruise
}
TEST(Kinematics, TurnsInPlaceFullCircle) {
  Pose p;
  Limits L;
  L.maxAlpha = 1e6;
  for (int i = 0; i < 1000; ++i) stepKinematics(p, 0, 1.0, L, 0.01);  // 10 s at 1 rad/s
  EXPECT_NEAR(wrapAngle(p.theta - 10.0), 0, 1e-9);
  EXPECT_NEAR(p.x, 0, 1e-12);
}
TEST(Pid, VelocityStepResponseSettlesWithBoundedOvershoot) {
  // PI loop around an acceleration-limited plant: v' = clamp(u - v, +-a).
  Pid pid{0.5, 2.0, 0.0, -1.5, 1.5, 1.0};  // gains chosen by sweep, see docs/CONTROL.md
  Pose p;
  Limits L;
  double dt = 0.01;
  std::vector<double> y{0};
  for (int i = 0; i < 1000; ++i) {
    stepKinematics(p, pid.update(1.0 - p.v, dt), 0, L, dt);
    y.push_back(p.v);
  }
  auto m = analyzeStep(y, 1.0, dt);
  EXPECT_TRUE(m.stable);
  EXPECT_LT(m.overshootPct, 5.0);
  EXPECT_GT(m.settlingTime, 0);
  EXPECT_LT(m.settlingTime, 2.0);
  EXPECT_LT(m.steadyStateError, 0.005);
}
TEST(Pid, AntiWindupLimitsIntegral) {
  Pid pid{0, 5.0, 0, -1, 1, 0.5};
  for (int i = 0; i < 1000; ++i) pid.update(10.0, 0.01);
  EXPECT_LE(pid.integral, 0.5 + 1e-9);
}
static std::vector<Point> lPath() { return {{0, 0}, {3, 0}, {3, 3}, {0, 3}}; }

TEST(Follower, TracksPolylineToGoalWithinTolerance) {
  Pose p;
  Limits L;
  WaypointFollower f(lPath(), {}, L);
  double dt = 0.01, maxCte = 0;
  int i = 0;
  for (; i < 6000 && !f.done(); ++i) {
    auto [v, w] = f.command(p, dt);
    double prevV = p.v;
    stepKinematics(p, v, w, L, dt);
    EXPECT_LE(std::fabs(p.v - prevV), L.maxAccel * dt + 1e-9);
    maxCte = std::max(maxCte, crossTrack(lPath(), p.x, p.y));
  }
  ASSERT_TRUE(f.done()) << "did not finish in " << i << " steps";
  EXPECT_LT(std::hypot(p.x - 0, p.y - 3), 0.1);
  EXPECT_LT(maxCte, 0.35);  // measured bound for corner cutting at waypointTol 0.15 (see docs/CONTROL.md)
}
TEST(Follower, EmergencyBrakeStopsWithinPhysicalDistance) {
  Pose p;
  Limits L;
  WaypointFollower f({{0, 0}, {50, 0}}, {}, L);
  double dt = 0.01;
  for (int i = 0; i < 500; ++i) {
    auto [v, w] = f.command(p, dt);
    stepKinematics(p, v, w, L, dt);
  }
  ASSERT_GT(p.v, 1.0);
  double v0 = p.v, x0 = p.x;
  f.emergencyStop();
  for (int i = 0; i < 1000 && p.v > 1e-9; ++i) {
    auto [v, w] = f.command(p, dt);
    stepKinematics(p, v, w, L, dt, true);
  }
  EXPECT_NEAR(p.v, 0, 1e-9);
  EXPECT_LE(p.x - x0, v0 * v0 / (2 * L.maxBrake) + 0.05);
}
TEST(Follower, DeterministicAndFiniteUnderSensorNoise) {
  auto run = [] {
    Pose p;
    Limits L;
    WaypointFollower f(lPath(), {}, L);
    Rng rng(9);
    double sum = 0;
    for (int i = 0; i < 6000 && !f.done(); ++i) {
      Pose meas = p;
      meas.x += (rng.uniform() - 0.5) * 0.02;
      meas.y += (rng.uniform() - 0.5) * 0.02;
      meas.theta += (rng.uniform() - 0.5) * 0.02;
      auto [v, w] = f.command(meas, 0.01);
      stepKinematics(p, v, w, L, 0.01);
      sum += p.x + p.y;
      EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y));
    }
    return sum;
  };
  EXPECT_EQ(run(), run());
}
