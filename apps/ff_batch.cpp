// Batch of independent seeded sims; reports wall time, CPU time (getrusage), peak RSS, and a result checksum.
#include <sys/resource.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "ff/batch.hpp"
static double cpuSec() {
  rusage u;
  getrusage(RUSAGE_SELF, &u);
  return u.ru_utime.tv_sec + u.ru_stime.tv_sec + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) * 1e-6;
}
int main(int argc, char** argv) {
  int sims = 24, robots = 25, ticks = 600;
  std::size_t threads = 1;
  bool incr = false;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string k = argv[i];
    int v = std::atoi(argv[i + 1]);
    if (k == "--sims")
      sims = v;
    else if (k == "--robots")
      robots = v;
    else if (k == "--ticks")
      ticks = v;
    else if (k == "--threads")
      threads = v;
    else if (k == "--incremental")
      incr = v;
    else {
      std::fprintf(stderr, "unknown %s\n", k.c_str());
      return 2;
    }
  }
  std::vector<ff::SimConfig> cfgs;
  for (int s = 1; s <= sims; ++s) {
    ff::SimConfig c;
    c.robots = robots;
    c.seed = s;
    c.ticks = ticks;
    c.orderProb = std::min(0.5, 0.01 * robots);
    c.width = std::max(40, robots + 8);
    c.incrementalReplan = incr;
    cfgs.push_back(c);
  }
  double c0 = cpuSec();
  auto t0 = std::chrono::steady_clock::now();
  auto res = ff::runBatch(cfgs, threads);
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), cpu = cpuSec() - c0;
  rusage u;
  getrusage(RUSAGE_SELF, &u);
  long long chk = 0;
  int coll = 0;
  for (auto& r : res) {
    chk = chk * 1000003 + static_cast<long long>(r.metrics.ordersCompleted) * 31 + r.metrics.totalDistance;
    coll += r.metrics.collisions;
  }
  std::printf(
      "{\"threads\":%zu,\"sims\":%d,\"robots\":%d,\"ticks\":%d,\"incremental\":%d,\"wallSec\":%.3f,\"cpuSec\":%.3f,\"avgCores\":%.2f,\"simsPerSec\":%.3f,"
      "\"maxRssMB\":%.1f,\"checksum\":%lld,\"collisions\":%d}\n",
      threads, sims, robots, ticks, (int)incr, wall, cpu, cpu / wall, sims / wall, u.ru_maxrss / 1e6, chk, coll);
}
