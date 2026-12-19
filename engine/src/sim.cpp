#include "ff/sim.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>

namespace ff {

Grid makeWarehouseGrid(int w, int h) {
  Grid g(w, h);
  for (int y = 2; y <= h - 3; ++y)
    for (int x = 2; x <= w - 3; ++x)
      if ((x % 4 == 1 || x % 4 == 2) && y % 9 != 0) g.setBlocked({x, y});
  return g;
}

Simulation::Simulation(SimConfig cfg)
    : cfg_(cfg), grid_(makeWarehouseGrid(cfg.width, cfg.height)), rng_(cfg.seed) {
  cfg_.robots = std::min(cfg_.robots, cfg_.width);
  int stations = std::max(2, cfg_.height / 4);
  for (int i = 0; i < stations; ++i) {
    int y = 1 + i * (cfg_.height - 3) / std::max(1, stations - 1);
    pickups_.push_back({0, y});
    dropoffs_.push_back({cfg_.width - 1, y});
  }
  for (int i = 0; i < cfg_.robots; ++i) {
    Robot r;
    r.id = i;
    r.dock = r.pos = {i, cfg_.height - 1};
    r.battery = cfg_.initialBattery;
    r.plan = {r.pos};
    robots_.push_back(r);
  }
}

Cell Simulation::goalOf(const Robot& r) const {
  switch (r.mode) {
    case RobotMode::ToPickup: return orders_[r.order].pickup;
    case RobotMode::ToDropoff: return orders_[r.order].dropoff;
    case RobotMode::ToDock: return r.dock;
    default: return r.pos;
  }
}

void Simulation::releaseOrders() {
  if (rng_.uniform() < cfg_.orderProb) {
    Order o{static_cast<int>(orders_.size()), pickups_[rng_.below(pickups_.size())],
            dropoffs_[rng_.below(dropoffs_.size())], tick_, tick_ + cfg_.deadlineSlack};
    pending_.push_back(o.id);
    orders_.push_back(o);
    ++m_.ordersReleased;
  }
}

void Simulation::assign() {
  // FIFO orders, nearest eligible idle robot by true grid distance (A*).
  for (auto it = pending_.begin(); it != pending_.end();) {
    Order& o = orders_[*it];
    bool pickupBusy = false;
    for (auto& r : robots_)
      if (r.mode != RobotMode::Dead && ((r.mode == RobotMode::ToPickup && goalOf(r) == o.pickup))) pickupBusy = true;
    int best = -1, bestCost = INT_MAX;
    if (!pickupBusy)
      for (auto& r : robots_) {
        bool eligible = (r.mode == RobotMode::Idle || r.mode == RobotMode::ToDock ||
                         (r.mode == RobotMode::Charging && r.battery >= cfg_.resumeBattery)) &&
                        r.battery >= cfg_.lowBattery;
        if (!eligible) continue;
        SearchResult s = astar(grid_, r.pos, o.pickup);
        m_.nodesExpanded += s.expanded;
        if (!s.found || s.cost >= bestCost) continue;
        // Battery-aware: the whole job (to pickup, to dropoff, back to dock) must fit with a reserve.
        SearchResult leg = astar(grid_, o.pickup, o.dropoff);
        SearchResult home = astar(grid_, o.dropoff, r.dock);
        m_.nodesExpanded += leg.expanded + home.expanded;
        if (!leg.found || !home.found) continue;
        if (r.battery - (s.cost + leg.cost + home.cost) * cfg_.moveDrain < cfg_.reserveBattery) continue;
        best = r.id; bestCost = s.cost;
      }
    if (best < 0) { ++it; continue; }
    Robot& r = robots_[best];
    r.mode = RobotMode::ToPickup;
    r.order = o.id;
    o.robot = r.id;
    needReplan_ = true;
    it = pending_.erase(it);
  }
}

void Simulation::replan() {
  auto t0 = std::chrono::steady_clock::now();
  const int n = static_cast<int>(robots_.size());
  std::vector<Cell> starts(n), goals(n);
  for (int i = 0; i < n; ++i) { starts[i] = robots_[i].pos; goals[i] = goalOf(robots_[i]); }
  std::vector<char> transient(n, 0);
  for (int i = 0; i < n; ++i)
    transient[i] = robots_[i].mode == RobotMode::ToPickup || robots_[i].mode == RobotMode::ToDropoff;
  std::vector<int> order(n);
  for (int i = 0; i < n; ++i) order[i] = i;
  // Robots already carrying cargo get higher priority.
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    auto rank = [&](int i) { return robots_[i].mode == RobotMode::Dead ? 2 : robots_[i].mode == RobotMode::ToDropoff ? 1 : 0; };
    return rank(a) > rank(b);  // dead robots are immovable obstacles: they must hold, so plan them first
  });
  MapfResult res;
  bool solved = false;
  if (cfg_.planner == PlannerKind::Cbs) {
    res = cbsPlan(grid_, starts, goals, 2000, 200);
    m_.nodesExpanded += res.expanded;
    solved = res.solved;
  }
  for (int attempt = 0; !solved && attempt < 2 * n + 2; ++attempt) {
    res = prioritizedPlan(grid_, starts, goals, order, transient);
    m_.nodesExpanded += res.expanded;
    if (res.solved) { solved = true; break; }
    int k = res.failedAgent;
    if (getenv("FF_DEBUG")) fprintf(stderr, "t%d attempt %d fail r%d start(%d,%d) goal(%d,%d)\n", tick_, attempt, k, starts[k].x, starts[k].y, goals[k].x, goals[k].y);
    auto pos = std::find(order.begin(), order.end(), k);
    if (pos == order.begin()) {
      if (getenv("FF_DEBUG")) fprintf(stderr, "t%d hold r%d at (%d,%d) goal (%d,%d)\n", tick_, k, starts[k].x, starts[k].y, goals[k].x, goals[k].y);
      goals[k] = starts[k];  // hold: goal currently unreachable under higher-priority plans
      ++m_.planFailures;
    } else {
      order.erase(pos);
      order.insert(order.begin(), k);
    }
  }
  for (int i = 0; i < n; ++i) {
    robots_[i].plan = solved ? res.paths[i] : std::vector<Cell>{robots_[i].pos};
    robots_[i].planTick = tick_;
  }
  if (!solved) ++m_.planFailures;
  ++m_.replans;
  m_.planningMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  needReplan_ = false;
}

void Simulation::step() {
  releaseOrders();
  assign();
  for (auto& r : robots_)
    if (r.mode == RobotMode::Idle && r.pos != r.dock && r.battery > 0) { r.mode = RobotMode::ToDock; needReplan_ = true; }
  // Periodic retry for robots whose plan ended short of their goal.
  if (tick_ % 8 == 0)
    for (auto& r : robots_)
      if (goalOf(r) != r.pos && r.plan.back() != goalOf(r)) needReplan_ = true;
  if (needReplan_) replan();

  std::vector<Cell> before, after;
  for (auto& r : robots_) before.push_back(r.pos);
  for (auto& r : robots_) {
    int k = tick_ + 1 - r.planTick;
    Cell nxt = r.mode == RobotMode::Dead ? r.pos : (k < static_cast<int>(r.plan.size()) ? r.plan[k] : r.plan.back());
    after.push_back(nxt);
  }
  const int n = static_cast<int>(robots_.size());
  for (int a = 0; a < n; ++a)
    for (int b = a + 1; b < n; ++b)
      if (after[a] == after[b] || (after[a] == before[b] && after[b] == before[a] && before[a] != after[a])) ++m_.collisions;

  for (int i = 0; i < n; ++i) {
    Robot& r = robots_[i];
    bool moved = after[i] != r.pos;
    r.pos = after[i];
    if (moved) { ++r.distance; ++m_.totalDistance; }
    r.battery -= moved ? cfg_.moveDrain : cfg_.idleDrain;
    if (r.mode == RobotMode::Charging || (r.mode == RobotMode::Idle && r.pos == r.dock)) {
      if (!moved && r.pos == r.dock) r.battery = std::min(100.0, r.battery + cfg_.chargeRate + cfg_.idleDrain);
    }
    if (r.battery <= 0 && r.mode != RobotMode::Dead) {
      r.battery = 0; r.mode = RobotMode::Dead; ++m_.deadRobots; needReplan_ = true;
      if (r.order >= 0 && orders_[r.order].doneTick < 0) { orders_[r.order].robot = -1; pending_.insert(pending_.begin(), r.order); r.order = -1; }
      continue;
    }
    if (!moved && r.mode != RobotMode::Charging && !(r.mode == RobotMode::Idle && r.pos == r.dock)) { ++r.idleTicks; ++m_.idleRobotTicks; }
    switch (r.mode) {
      case RobotMode::ToPickup:
        if (r.pos == orders_[r.order].pickup) { r.mode = RobotMode::ToDropoff; needReplan_ = true; }
        break;
      case RobotMode::ToDropoff:
        if (r.pos == orders_[r.order].dropoff) {
          Order& o = orders_[r.order];
          o.doneTick = tick_ + 1;
          ++m_.ordersCompleted;
          ++r.ordersDone;
          completionSum_ += o.doneTick - o.released;
          if (o.doneTick > o.deadline) ++m_.deadlineViolations;
          m_.lastCompletionTick = o.doneTick;
          r.order = -1;
          r.mode = RobotMode::Idle;
          needReplan_ = true;
        }
        break;
      case RobotMode::ToDock:
        if (r.pos == r.dock) { r.mode = r.battery < cfg_.resumeBattery ? RobotMode::Charging : RobotMode::Idle; needReplan_ = true; }
        break;
      case RobotMode::Idle:
        if (r.battery < cfg_.lowBattery && r.pos != r.dock) { r.mode = RobotMode::ToDock; needReplan_ = true; }
        break;
      case RobotMode::Charging:
        if (r.battery >= cfg_.resumeBattery) r.mode = RobotMode::Idle;
        break;
      default: break;
    }
  }
  ++tick_;
  m_.ticks = tick_;
  m_.avgCompletionTicks = m_.ordersCompleted ? static_cast<double>(completionSum_) / m_.ordersCompleted : 0;
}

}  // namespace ff
