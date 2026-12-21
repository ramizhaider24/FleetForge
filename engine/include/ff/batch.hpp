#pragma once
#include <vector>

#include "ff/sim.hpp"

namespace ff {
struct BatchEntry {
  SimConfig cfg;
  Metrics metrics;
  double wallMs = 0;
};
// Runs independent seeded simulations. threads <= 1 is the single-threaded reference (no pool, run in order).
// Each simulation is self-contained, so results are identical for any thread count; output order == input order.
std::vector<BatchEntry> runBatch(const std::vector<SimConfig>& cfgs, std::size_t threads);
}  // namespace ff
