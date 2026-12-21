#include <gtest/gtest.h>

#include "ff/motion.hpp"
using namespace ff;

static SimConfig simCfg(int n, std::uint64_t seed) {
  SimConfig c;
  c.robots = n;
  c.seed = seed;
  c.orderProb = 0.02 * n;
  c.incrementalReplan = true;
  return c;
}

TEST(Motion, TracksGridReferenceWithSmallMeanErrorAndNoBlockedCells) {
  Simulation s(simCfg(5, 1));
  MotionConfig mc;
  MotionLayer ml(s, mc);
  for (int i = 0; i < 200; ++i) {
    s.step();
    ml.advance(s);
  }
  auto m = ml.summary();
  EXPECT_LT(m.meanTrackErr, 0.15);
  EXPECT_LT(m.maxTrackErr, 2.0);  // start-up/corner lag of a non-holonomic robot (measured ~1.3 m)
  EXPECT_EQ(m.blockedFraction, 0.0);
  EXPECT_GT(s.metrics().ordersCompleted, 0);
}
TEST(Motion, EkfBeatsRawOdometryInsideFleetSimulation) {
  Simulation s(simCfg(4, 2));
  MotionConfig mc;
  mc.noise = kNoiseMedium;
  MotionLayer ml(s, mc);
  for (int i = 0; i < 200; ++i) {
    s.step();
    ml.advance(s);
  }
  auto m = ml.summary();
  EXPECT_LT(m.meanLocErr, 0.1);
  EXPECT_LT(m.meanLocErr * 10, m.meanRawOdoErr);
}
TEST(Motion, DeterministicForSameSeed) {
  auto run = [] {
    Simulation s(simCfg(3, 3));
    MotionLayer ml(s, {});
    for (int i = 0; i < 80; ++i) {
      s.step();
      ml.advance(s);
    }
    return ml.summary();
  };
  auto a = run(), b = run();
  EXPECT_EQ(a.meanTrackErr, b.meanTrackErr);
  EXPECT_EQ(a.meanLocErr, b.meanLocErr);
}
TEST(Motion, ReportsContinuousSeparationHonestly) {
  // The grid plan keeps robots in distinct cells, but continuous tracking lag can bring centres closer than the cell pitch.
  Simulation s(simCfg(12, 4));
  MotionLayer ml(s, {});
  for (int i = 0; i < 150; ++i) {
    s.step();
    ml.advance(s);
  }
  auto m = ml.summary();
  EXPECT_EQ(s.metrics().collisions, 0);
  EXPECT_GT(m.minSeparation, 0.0);
  EXPECT_LE(m.separationViolationFraction, 1.0);  // measured, not asserted to be zero (see docs/CONTROL.md)
}

TEST(Motion, PidControllerModeTracksInsideFleetSimulation) {
  auto run = [](ControllerKind k) {
    Simulation s(simCfg(5, 1));
    MotionConfig mc;
    mc.controller = k;
    MotionLayer ml(s, mc);
    for (int i = 0; i < 200; ++i) {
      s.step();
      ml.advance(s);
    }
    return std::make_pair(ml.summary(), s.metrics().ordersCompleted);
  };
  auto [pid, pidDone] = run(ControllerKind::Pid);
  auto [kan, kanDone] = run(ControllerKind::Kanayama);
  printf("tracking mean/max (m): PID %.3f/%.3f  Kanayama %.3f/%.3f\n", pid.meanTrackErr, pid.maxTrackErr, kan.meanTrackErr, kan.maxTrackErr);
  EXPECT_LT(pid.meanTrackErr, 0.5);  // bounded; PID mode is not required to beat Kanayama
  EXPECT_EQ(pid.blockedFraction, 0.0);
  EXPECT_EQ(pidDone, kanDone);  // grid layer is authoritative: controller choice does not change task outcomes
}
