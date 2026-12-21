// Headless scenario runner. Prints one JSON object of measured metrics.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include "ff/sim.hpp"

int main(int argc, char** argv) {
  ff::SimConfig c;
  for (int i = 1; i + 1 < argc; i += 2) {
    std::string k = argv[i], v = argv[i + 1];
    if (k == "--robots") c.robots = std::stoi(v);
    else if (k == "--seed") c.seed = std::stoull(v);
    else if (k == "--ticks") c.ticks = std::stoi(v);
    else if (k == "--rate") c.orderProb = std::stod(v);
    else if (k == "--width") c.width = std::stoi(v);
    else if (k == "--height") c.height = std::stoi(v);
    else if (k == "--scheduler") { for (auto sk : {ff::SchedulerKind::Nearest, ff::SchedulerKind::Priority, ff::SchedulerKind::Deadline, ff::SchedulerKind::Hungarian}) if (v == ff::schedulerName(sk)) c.scheduler = sk; }
    else if (k == "--incremental") c.incrementalReplan = std::stoi(v) != 0;
    else if (k == "--planner") c.planner = v == "cbs" ? ff::PlannerKind::Cbs : ff::PlannerKind::Prioritized;
    else { std::fprintf(stderr, "unknown arg %s\n", k.c_str()); return 2; }
  }
  auto t0 = std::chrono::steady_clock::now();
  ff::Simulation sim(c);
  sim.run();
  double wall = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  const auto& m = sim.metrics();
  std::printf(
      "{\"scheduler\":\"%s\",\"robots\":%d,\"seed\":%llu,\"planner\":\"%s\",\"ticks\":%d,\"ordersReleased\":%d,\"ordersCompleted\":%d,"
      "\"deadlineViolations\":%d,\"collisions\":%d,\"replans\":%d,\"incrementalReplans\":%d,\"planFailures\":%d,\"deadRobots\":%d,"
      "\"totalDistance\":%ld,\"idleRobotTicks\":%ld,\"nodesExpanded\":%lld,\"planningMs\":%.2f,"
      "\"avgCompletionTicks\":%.1f,\"avgLatencyHigh\":%.1f,\"avgLatencyLow\":%.1f,\"wallMs\":%.1f,\"msPerTick\":%.4f}\n",
      ff::schedulerName(c.scheduler), c.robots, (unsigned long long)c.seed, c.planner == ff::PlannerKind::Cbs ? "cbs+prioritized-fallback" : "prioritized",
      m.ticks, m.ordersReleased, m.ordersCompleted, m.deadlineViolations, m.collisions, m.replans, m.incrementalReplans, m.planFailures,
      m.deadRobots, m.totalDistance, m.idleRobotTicks, m.nodesExpanded, m.planningMs, m.avgCompletionTicks, m.doneByPriority[2] ? double(m.waitSumByPriority[2]) / m.doneByPriority[2] : 0.0, m.doneByPriority[0] ? double(m.waitSumByPriority[0]) / m.doneByPriority[0] : 0.0, wall,
      wall / m.ticks);
}
