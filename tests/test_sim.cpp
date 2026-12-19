#include <gtest/gtest.h>
#include "ff/sim.hpp"
using namespace ff;

static SimConfig cfg(int robots, std::uint64_t seed, PlannerKind k = PlannerKind::Prioritized) {
  SimConfig c; c.robots = robots; c.seed = seed; c.ticks = 800; c.planner = k; c.orderProb = 0.08; return c;
}
TEST(Sim, DeterministicForSameSeed) {
  Simulation a(cfg(6, 5)), b(cfg(6, 5));
  a.run(); b.run();
  EXPECT_EQ(a.metrics().ordersCompleted, b.metrics().ordersCompleted);
  EXPECT_EQ(a.metrics().totalDistance, b.metrics().totalDistance);
  EXPECT_EQ(a.metrics().nodesExpanded, b.metrics().nodesExpanded);
  for (size_t i = 0; i < a.robots().size(); ++i) EXPECT_EQ(a.robots()[i].pos, b.robots()[i].pos);
}
TEST(Sim, SeedsChangeWorkload) {
  Simulation a(cfg(6, 1)), b(cfg(6, 2));
  a.run(); b.run();
  EXPECT_NE(a.metrics().totalDistance, b.metrics().totalDistance);
}
TEST(Sim, NoCollisionsAndOrdersCompleteAcrossSeeds) {
  for (std::uint64_t seed = 1; seed <= 6; ++seed) {
    Simulation s(cfg(8, seed));
    s.run();
    EXPECT_EQ(s.metrics().collisions, 0) << "seed " << seed;
    EXPECT_GT(s.metrics().ordersCompleted, 5) << "seed " << seed;
    for (auto& r : s.robots()) { EXPECT_GE(r.battery, 0); EXPECT_LE(r.battery, 100.0 + 1e-9); }
  }
}
TEST(Sim, CbsModeCollisionFree) {
  Simulation s(cfg(4, 3, PlannerKind::Cbs));
  s.run();
  EXPECT_EQ(s.metrics().collisions, 0);
  EXPECT_GT(s.metrics().ordersCompleted, 0);
}
TEST(Sim, BatteryDrainsAndChargingRestores) {
  SimConfig c = cfg(1, 1); c.moveDrain = 1.0; c.ticks = 1500; c.orderProb = 0.02;
  Simulation s(c);
  double minB = 100; bool charged = false;
  while (s.tick() < c.ticks) {
    s.step();
    minB = std::min(minB, s.robots()[0].battery);
    if (minB < 60 && s.robots()[0].battery > minB + 10) charged = true;
  }
  EXPECT_LT(minB, 60);
  EXPECT_TRUE(charged);
  EXPECT_EQ(s.metrics().collisions, 0);
}
TEST(Sim, DeadRobotIsObstacleNotCollision) {
  SimConfig c = cfg(3, 2); c.initialBattery = 0.5; c.moveDrain = 0.3; c.lowBattery = 0; c.ticks = 400;
  Simulation s(c); s.run();
  EXPECT_EQ(s.metrics().collisions, 0);
}
