#include "ff/batch.hpp"

#include <chrono>
#include <future>

#include "ff/threadpool.hpp"

namespace ff {
namespace {
BatchEntry runOne(const SimConfig& cfg) {
  auto t0 = std::chrono::steady_clock::now();
  Simulation sim(cfg);
  sim.run();
  return {cfg, sim.metrics(), std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()};
}
}  // namespace

std::vector<BatchEntry> runBatch(const std::vector<SimConfig>& cfgs, std::size_t threads) {
  std::vector<BatchEntry> out;
  out.reserve(cfgs.size());
  if (threads <= 1) {
    for (const auto& c : cfgs) out.push_back(runOne(c));
    return out;
  }
  ThreadPool pool(threads);
  std::vector<std::future<BatchEntry>> futs;
  futs.reserve(cfgs.size());
  for (const auto& c : cfgs) futs.push_back(pool.submit([c] { return runOne(c); }));
  for (auto& f : futs) out.push_back(f.get());
  return out;
}
}  // namespace ff
