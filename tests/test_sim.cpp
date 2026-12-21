#include <gtest/gtest.h>

#include "ff/sim.hpp"
using namespace ff;

static SimConfig cfg(int robots, std::uint64_t seed, PlannerKind k = PlannerKind::Prioritized) {
  SimConfig c;
  c.robots = robots;
  c.seed = seed;
  c.ticks = 800;
  c.planner = k;
  c.orderProb = 0.08;
  return c;
}
TEST(Sim, DeterministicForSameSeed) {
  Simulation a(cfg(6, 5)), b(cfg(6, 5));
  a.run();
  b.run();
  EXPECT_EQ(a.metrics().ordersCompleted, b.metrics().ordersCompleted);
  EXPECT_EQ(a.metrics().totalDistance, b.metrics().totalDistance);
  EXPECT_EQ(a.metrics().nodesExpanded, b.metrics().nodesExpanded);
  for (size_t i = 0; i < a.robots().size(); ++i) EXPECT_EQ(a.robots()[i].pos, b.robots()[i].pos);
}
TEST(Sim, SeedsChangeWorkload) {
  Simulation a(cfg(6, 1)), b(cfg(6, 2));
  a.run();
  b.run();
  EXPECT_NE(a.metrics().totalDistance, b.metrics().totalDistance);
}
TEST(Sim, NoCollisionsAndOrdersCompleteAcrossSeeds) {
  for (std::uint64_t seed = 1; seed <= 6; ++seed) {
    Simulation s(cfg(8, seed));
    s.run();
    EXPECT_EQ(s.metrics().collisions, 0) << "seed " << seed;
    EXPECT_GT(s.metrics().ordersCompleted, 5) << "seed " << seed;
    for (auto& r : s.robots()) {
      EXPECT_GE(r.battery, 0);
      EXPECT_LE(r.battery, 100.0 + 1e-9);
    }
  }
}
TEST(Sim, CbsModeCollisionFree) {
  Simulation s(cfg(4, 3, PlannerKind::Cbs));
  s.run();
  EXPECT_EQ(s.metrics().collisions, 0);
  EXPECT_GT(s.metrics().ordersCompleted, 0);
}
TEST(Sim, BatteryDrainsAndChargingRestores) {
  SimConfig c = cfg(1, 1);
  c.moveDrain = 0.4;
  c.ticks = 1500;
  c.orderProb = 0.02;
  Simulation s(c);
  double minB = 100;
  bool charged = false;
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
  SimConfig c = cfg(3, 2);
  c.initialBattery = 0.5;
  c.moveDrain = 0.3;
  c.lowBattery = 0;
  c.ticks = 400;
  Simulation s(c);
  s.run();
  EXPECT_EQ(s.metrics().collisions, 0);
}

#include <algorithm>
#include <numeric>
TEST(Hungarian, MatchesBruteForceOnRandomMatrices) {
  Rng rng(11);
  for (int it = 0; it < 200; ++it) {
    int R = 1 + rng.below(5), C = 1 + rng.below(5);
    std::vector<std::vector<long>> a(R, std::vector<long>(C));
    for (auto& row : a)
      for (auto& x : row) x = rng.below(30);
    auto asg = hungarian(a);
    long got = 0;
    int matched = 0;
    for (int i = 0; i < R; ++i)
      if (asg[i] >= 0) {
        got += a[i][asg[i]];
        ++matched;
      }
    EXPECT_EQ(matched, std::min(R, C));
    // brute force over permutations of the larger side
    int n = std::max(R, C);
    std::vector<int> perm(n);
    std::iota(perm.begin(), perm.end(), 0);
    long best = 1L << 40;
    do {
      long c = 0;
      for (int i = 0; i < R; ++i)
        if (perm[i] < C) c += a[i][perm[i]];
      int m = 0;
      for (int i = 0; i < R; ++i)
        if (perm[i] < C) ++m;
      if (m == std::min(R, C)) best = std::min(best, c);
    } while (std::next_permutation(perm.begin(), perm.end()));
    EXPECT_EQ(got, best);
  }
}
TEST(Scheduler, AllStrategiesCollisionFreeAndProductive) {
  for (auto k : {SchedulerKind::Nearest, SchedulerKind::Priority, SchedulerKind::Deadline, SchedulerKind::Hungarian}) {
    SimConfig c = cfg(6, 4);
    c.scheduler = k;
    Simulation s(c);
    s.run();
    EXPECT_EQ(s.metrics().collisions, 0) << schedulerName(k);
    EXPECT_GT(s.metrics().ordersCompleted, 10) << schedulerName(k);
  }
}
TEST(Scheduler, PriorityCutsHighPriorityLatencyVsNearestUnderOverload) {
  // Compared against the nearest scheduler on identical seeds (low-priority latency is survivorship-biased: only completed orders count).
  auto hiLatency = [](SchedulerKind k) {
    double sum = 0;
    int n = 0;
    for (std::uint64_t seed = 1; seed <= 3; ++seed) {
      SimConfig c = cfg(4, seed);
      c.scheduler = k;
      c.orderProb = 0.15;
      c.ticks = 1200;
      Simulation s(c);
      s.run();
      const auto& m = s.metrics();
      if (m.doneByPriority[2]) {
        sum += double(m.waitSumByPriority[2]) / m.doneByPriority[2];
        ++n;
      }
    }
    return n ? sum / n : 1e9;
  };
  EXPECT_LT(hiLatency(SchedulerKind::Priority), 0.6 * hiLatency(SchedulerKind::Nearest));
}

TEST(Sim, IncrementalReplanCollisionFreeAcrossSeedsAndFleetSizes) {
  for (int robots : {4, 12, 25})
    for (std::uint64_t seed = 1; seed <= 4; ++seed) {
      SimConfig c = cfg(robots, seed);
      c.incrementalReplan = true;
      c.orderProb = 0.01 * robots;
      c.width = 40;
      Simulation s(c);
      s.run();
      EXPECT_EQ(s.metrics().collisions, 0) << robots << " robots seed " << seed;
      EXPECT_GT(s.metrics().ordersCompleted, 0);
      EXPECT_GT(s.metrics().incrementalReplans, 0);
    }
}
TEST(Sim, IncrementalReplanDeterministic) {
  SimConfig c = cfg(10, 3);
  c.incrementalReplan = true;
  Simulation a(c), b(c);
  a.run();
  b.run();
  EXPECT_EQ(a.metrics().totalDistance, b.metrics().totalDistance);
  EXPECT_EQ(a.metrics().ordersCompleted, b.metrics().ordersCompleted);
}

TEST(Saturation, ExclusivePickupPolicyThrottlesLargeFleetsButNotCollisions) {
  // Regression for the diagnosed saturation: 25 robots, 100-order burst, 6 pickup stations.
  auto makespan = [](bool exclusive) {
    SimConfig c;
    c.robots = 25;
    c.seed = 1;
    c.orderProb = 0;
    c.initialOrders = 100;
    c.ticks = 6000;
    c.incrementalReplan = true;
    c.exclusivePickup = exclusive;
    Simulation s(c);
    s.run();
    EXPECT_EQ(s.metrics().ordersCompleted, 100);
    EXPECT_EQ(s.metrics().collisions, 0);
    return s.metrics().lastCompletionTick;
  };
  int on = makespan(true), off = makespan(false);
  EXPECT_LT(off, on * 0.85);
}
TEST(Sim, WaitingWithGoalStaysRareAtLargeFleet) {
  SimConfig c;
  c.robots = 50;
  c.width = 58;
  c.seed = 2;
  c.orderProb = 0.5;
  c.ticks = 600;
  c.incrementalReplan = true;
  Simulation s(c);
  s.run();
  long total = 0;
  for (long t : s.metrics().modeTicks) total += t;
  EXPECT_LT(double(s.metrics().waitingTicks) / total, 0.02);  // measured ~0.1-0.2%
  EXPECT_EQ(s.metrics().collisions, 0);
}

// ---- runtime commands ----
TEST(Commands, SubmitAndCompleteManualOrder) {
  SimConfig c;
  c.robots = 2;
  c.orderProb = 0;
  c.ticks = 400;
  Simulation s(c);
  int id = s.submitOrder({0, 1}, {39, 1}, 2);
  ASSERT_GE(id, 0);
  EXPECT_EQ(s.submitOrder({5, 5}, {39, 1}), -1);  // (5,5) is a rack cell
  s.run();
  EXPECT_GE(s.orders()[id].doneTick, 0);
  EXPECT_EQ(s.metrics().collisions, 0);
}
TEST(Commands, CancelPendingAndInProgressOrders) {
  SimConfig c;
  c.robots = 1;
  c.orderProb = 0;
  c.ticks = 600;
  Simulation s(c);
  int a = s.submitOrder({0, 1}, {39, 1}), b = s.submitOrder({0, 4}, {39, 4});
  EXPECT_TRUE(s.cancelOrder(b));   // still pending
  EXPECT_FALSE(s.cancelOrder(b));  // already cancelled
  for (int i = 0; i < 20; ++i) s.step();
  ASSERT_EQ(s.orders()[a].robot, 0);  // a is in progress
  EXPECT_TRUE(s.cancelOrder(a));
  s.run();
  EXPECT_EQ(s.metrics().ordersCompleted, 0);
  EXPECT_EQ(s.metrics().ordersCancelled, 2);
  EXPECT_NE(s.robots()[0].mode, RobotMode::ToPickup);
  EXPECT_FALSE(s.cancelOrder(99));
}
TEST(Commands, BreakdownReassignsOrderToAnotherRobot) {
  SimConfig c;
  c.robots = 3;
  c.orderProb = 0;
  c.ticks = 1500;
  Simulation s(c);
  int id = s.submitOrder({0, 1}, {39, 1});
  for (int i = 0; i < 10; ++i) s.step();
  int victim = s.orders()[id].robot;
  ASSERT_GE(victim, 0);
  EXPECT_TRUE(s.failRobot(victim));
  EXPECT_FALSE(s.failRobot(victim));
  s.run();
  EXPECT_GE(s.orders()[id].doneTick, 0);
  EXPECT_NE(s.orders()[id].robot, victim);
  EXPECT_EQ(s.metrics().collisions, 0);
  EXPECT_TRUE(s.repairRobot(victim));
}
TEST(Commands, DynamicObstacleIsAvoidedAndRefusedUnderRobot) {
  SimConfig c;
  c.robots = 1;
  c.orderProb = 0;
  c.ticks = 800;
  Simulation s(c);
  EXPECT_FALSE(s.setObstacle(s.robots()[0].pos, true));
  for (int x = 0; x <= 12; ++x) EXPECT_TRUE(s.setObstacle({x, 22}, true) || x == 0);  // wall along the first aisle row
  int id = s.submitOrder({0, 1}, {39, 1});
  s.run();
  EXPECT_GE(s.orders()[id].doneTick, 0);
  EXPECT_EQ(s.metrics().collisions, 0);
  for (int x = 1; x <= 12; ++x) EXPECT_TRUE(s.grid().blocked({x, 22}));
}

// ---- stuck / deadlock detection and recovery ----
TEST(Deadlock, WaitForCycleFinder) {
  EXPECT_TRUE(findWaitCycles({-1, 0, 1}).empty());  // chain, no cycle
  auto c = findWaitCycles({1, 2, 0, -1});           // 3-cycle
  ASSERT_EQ(c.size(), 1u);
  EXPECT_EQ(c[0].size(), 3u);
  auto two = findWaitCycles({1, 0, 3, 2, 0});  // two 2-cycles + a tail robot waiting on one
  EXPECT_EQ(two.size(), 2u);
}
// Corridor world: columns x=3..36 are walled off except row y=9, so all left<->right traffic uses one 1-wide corridor.
static Simulation corridorSim(int robots) {
  SimConfig c;
  c.robots = robots;
  c.orderProb = 0;
  c.ticks = 3000;
  c.incrementalReplan = true;
  c.stuckTicks = 15;
  Simulation s(c);
  for (int x = 3; x <= 36; ++x)
    for (int y = 0; y < 24; ++y)
      if (y != 9) s.setObstacle({x, y}, true);
  return s;
}
TEST(Deadlock, BrokenRobotBlockingCorridorTriggersRecoveryAndOrdersSurvive) {
  Simulation s = corridorSim(3);
  int id = s.submitOrder({0, 1}, {39, 1});
  int victim = -1;
  for (int i = 0; i < 400 && victim < 0; ++i) {  // run until some robot is inside the corridor, then break it
    s.step();
    for (auto& r : s.robots())
      if (r.pos.x > 5 && r.pos.x < 34 && r.pos.y == 9) victim = r.id;
  }
  ASSERT_GE(victim, 0);
  ASSERT_TRUE(s.failRobot(victim));
  for (int i = 0; i < 400; ++i) s.step();
  EXPECT_GT(s.metrics().stuckEvents + s.metrics().recoveries, 0);
  EXPECT_EQ(s.metrics().collisions, 0);
  ASSERT_TRUE(s.repairRobot(victim));
  s.run();
  EXPECT_TRUE(s.orders()[id].doneTick >= 0 || s.orders()[id].cancelled);
  EXPECT_EQ(s.metrics().collisions, 0);
}
TEST(Deadlock, UnreachableOrderIsAbandonedNotLoopedForever) {
  Simulation s = corridorSim(2);
  EXPECT_TRUE(s.setObstacle({20, 9}, true));  // sever the corridor entirely
  int id = s.submitOrder({0, 1}, {39, 1});
  s.run();
  EXPECT_LT(s.orders()[id].doneTick, 0);
  EXPECT_EQ(s.metrics().collisions, 0);
  EXPECT_EQ(s.metrics().ordersCompleted, 0);
}
TEST(Deadlock, NormalWorkloadsHaveNoStuckEvents) {
  SimConfig c;
  c.robots = 25;
  c.seed = 1;
  c.orderProb = 0.25;
  c.ticks = 800;
  c.incrementalReplan = true;
  Simulation s(c);
  s.run();
  EXPECT_EQ(s.metrics().stuckEvents, 0);
  EXPECT_EQ(s.metrics().deadlocks, 0);
}
