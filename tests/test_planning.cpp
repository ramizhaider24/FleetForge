#include <gtest/gtest.h>

#include "ff/planning.hpp"
#include "ff/sim.hpp"
using namespace ff;

static Grid randomGrid(Rng& r, int w, int h, double density) {
  Grid g(w, h);
  for (int i = 0; i < w * h; ++i)
    if (r.uniform() < density) g.setBlocked(g.cell(i));
  return g;
}
static Cell freeCell(Rng& r, const Grid& g) {
  for (;;) {
    Cell c{r.below(g.width()), r.below(g.height())};
    if (!g.blocked(c)) return c;
  }
}

TEST(SinglePath, AStarMatchesDijkstraCostAllHeuristics) {
  Rng rng(7);
  for (int it = 0; it < 300; ++it) {
    Grid g = randomGrid(rng, 20, 15, 0.25);
    Cell s = freeCell(rng, g), t = freeCell(rng, g);
    auto d = dijkstra(g, s, t);
    for (auto h : {Heuristic::Manhattan, Heuristic::Euclidean, Heuristic::Chebyshev}) {
      auto a = astar(g, s, t, h);
      ASSERT_EQ(a.found, d.found);
      if (d.found) {
        EXPECT_EQ(a.cost, d.cost);
        EXPECT_EQ(static_cast<int>(a.path.size()) - 1, a.cost);
      }
    }
    if (d.found) EXPECT_LE(astar(g, s, t).expanded, d.expanded);
  }
}
TEST(SinglePath, UnreachableAndBlockedEndpoints) {
  Grid g(5, 5);
  for (int y = 0; y < 5; ++y) g.setBlocked({2, y});
  EXPECT_FALSE(astar(g, {0, 0}, {4, 4}).found);
  EXPECT_FALSE(dijkstra(g, {0, 0}, {2, 2}).found);
  EXPECT_FALSE(spaceTimeAStar(g, {0, 0}, {4, 4}, Reservations{}).found);
}
TEST(SinglePath, InflationBlocksNarrowGaps) {
  Grid g(7, 3);
  for (int x = 0; x < 7; ++x) {
    g.setBlocked({x, 0});
    g.setBlocked({x, 2});
  }
  EXPECT_TRUE(astar(g, {0, 1}, {6, 1}).found);
  EXPECT_FALSE(astar(g.inflated(1), {0, 1}, {6, 1}).found);
}
TEST(SpaceTime, RespectsVertexAndWaitsForParkedRelease) {
  Grid g(5, 1);
  Reservations r;
  r.addVertex({2, 0}, 2);
  auto p = spaceTimeAStar(g, {0, 0}, {4, 0}, r);
  ASSERT_TRUE(p.found);
  for (int t = 0; t < static_cast<int>(p.path.size()); ++t) EXPECT_FALSE(r.vertexBlocked(p.path[t], t));
  EXPECT_GT(p.path.size(), 5u);  // had to wait
}
TEST(SpaceTime, EdgeSwapForbidden) {
  Grid g(3, 2);
  Reservations r;
  r.addPath({{0, 0}, {1, 0}}, false);             // other robot moves (0,0)->(1,0) at t=0
  auto p = spaceTimeAStar(g, {1, 0}, {0, 0}, r);  // would swap
  ASSERT_TRUE(p.found);
  EXPECT_FALSE((p.path[0] == Cell{1, 0} && p.path[1] == Cell{0, 0}));
}
TEST(Mapf, HeadOnInPlainCorridorIsInfeasibleAndReportedHonestly) {
  Grid g(6, 1);
  std::vector<Cell> hs{{0, 0}, {5, 0}}, ht{{5, 0}, {0, 0}};
  EXPECT_FALSE(prioritizedPlan(g, hs, ht).solved);
  auto c = cbsPlan(g, hs, ht, 500, 500);
  EXPECT_FALSE(c.solved);
}
TEST(Mapf, HeadOnWithPocketSolvedCollisionFree) {
  Grid g(7, 2);
  for (int x = 0; x < 7; ++x)
    if (x != 3) g.setBlocked({x, 1});  // pocket at (3,1)
  std::vector<Cell> s{{0, 0}, {6, 0}}, t{{6, 0}, {0, 0}};
  auto c = cbsPlan(g, s, t);
  ASSERT_TRUE(c.solved);
  EXPECT_EQ(countConflicts(c.paths), 0u);
  EXPECT_EQ(c.paths[0].back(), t[0]);
}
TEST(Mapf, RandomInstancesCollisionFreeAndCbsNeverWorseThanPrioritized) {
  Rng rng(42);
  int both = 0;
  for (int it = 0; it < 60; ++it) {
    Grid g = randomGrid(rng, 8, 8, 0.12);
    int n = 2 + rng.below(4);
    std::vector<Cell> s, t;
    auto distinct = [&](std::vector<Cell>& v) {
      for (;;) {
        Cell c = freeCell(rng, g);
        if (std::find(v.begin(), v.end(), c) == v.end()) return c;
      }
    };
    for (int i = 0; i < n; ++i) {
      s.push_back(distinct(s));
      t.push_back(distinct(t));
    }
    auto p = prioritizedPlan(g, s, t);
    auto c = cbsPlan(g, s, t, 3000, 1500);
    if (p.solved) EXPECT_EQ(countConflicts(p.paths), 0u);
    if (c.solved) {
      EXPECT_EQ(countConflicts(c.paths), 0u);
      if (p.solved) {
        ++both;
        EXPECT_LE(c.sumOfCosts, p.sumOfCosts);
      }
    }
  }
  EXPECT_GT(both, 10);
}
