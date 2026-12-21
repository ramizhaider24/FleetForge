#include <benchmark/benchmark.h>

#include "ff/localization.hpp"
#include "ff/planning.hpp"
#include "ff/sim.hpp"
using namespace ff;

static Grid wh() { return makeWarehouseGrid(64, 32); }
static void BM_Dijkstra(benchmark::State& st) {
  Grid g = wh();
  for (auto _ : st) benchmark::DoNotOptimize(dijkstra(g, {0, 31}, {63, 0}));
}
static void BM_AStarManhattan(benchmark::State& st) {
  Grid g = wh();
  for (auto _ : st) benchmark::DoNotOptimize(astar(g, {0, 31}, {63, 0}));
}
static void BM_SpaceTimeAStar_Empty(benchmark::State& st) {
  Grid g = wh();
  Reservations r;
  for (auto _ : st) benchmark::DoNotOptimize(spaceTimeAStar(g, {0, 31}, {63, 0}, r));
}
static void BM_SpaceTimeAStar_Reserved(benchmark::State& st) {
  Grid g = wh();
  Reservations r;
  for (int i = 0; i < st.range(0); ++i) {
    auto p = astar(g, {i, 31}, {63 - i, 0});
    r.addPath(p.path, true);
  }
  for (auto _ : st) benchmark::DoNotOptimize(spaceTimeAStar(g, {0, 30}, {63, 1}, r));
}
BENCHMARK(BM_Dijkstra);
BENCHMARK(BM_AStarManhattan);
BENCHMARK(BM_SpaceTimeAStar_Empty);
BENCHMARK(BM_SpaceTimeAStar_Reserved)->Arg(5)->Arg(20)->Arg(50);
static void BM_Hungarian(benchmark::State& st) {
  int n = st.range(0);
  Rng rng(1);
  std::vector<std::vector<long>> c(n, std::vector<long>(n));
  for (auto& r : c)
    for (auto& x : r) x = rng.below(1000);
  for (auto _ : st) benchmark::DoNotOptimize(hungarian(c));
}
BENCHMARK(BM_Hungarian)->Arg(10)->Arg(50)->Arg(100);
static void BM_Raycast(benchmark::State& st) {
  Grid g = wh();
  double a = 0;
  for (auto _ : st) {
    benchmark::DoNotOptimize(raycast(g, 1.0, 1.5, 1.5, a, 10));
    a += 0.1;
  }
}
BENCHMARK(BM_Raycast);
static void BM_SimTick(benchmark::State& st) {
  SimConfig c;
  c.robots = st.range(0);
  c.width = std::max(40, c.robots + 8);
  c.orderProb = 0.01 * c.robots;
  c.incrementalReplan = st.range(1);
  c.ticks = 1 << 30;
  Simulation s(c);
  for (int i = 0; i < 200; ++i) s.step();  // warm up to steady state
  for (auto _ : st) s.step();
}
BENCHMARK(BM_SimTick)->Args({10, 0})->Args({10, 1})->Args({25, 0})->Args({25, 1})->Args({50, 1})->Unit(benchmark::kMicrosecond);
BENCHMARK_MAIN();
