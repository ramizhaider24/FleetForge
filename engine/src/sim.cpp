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

Simulation::Simulation(SimConfig cfg) : cfg_(cfg), grid_(makeWarehouseGrid(cfg.width, cfg.height)), rng_(cfg.seed) {
  cfg_.robots = std::min(cfg_.robots, cfg_.width);
  int stations = std::min(cfg_.stations > 0 ? cfg_.stations : std::max(2, cfg_.height / 4), cfg_.height - 2);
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
  dirty_.assign(robots_.size(), 0);
}

Cell Simulation::goalOf(const Robot& r) const {
  switch (r.mode) {
    case RobotMode::ToPickup:
      return orders_[r.order].pickup;
    case RobotMode::ToDropoff:
      return orders_[r.order].dropoff;
    case RobotMode::ToDock:
      return r.dock;
    default:
      return r.pos;
  }
}

int Simulation::submitOrder(Cell pickup, Cell dropoff, int priority) {
  if (grid_.blocked(pickup) || grid_.blocked(dropoff)) return -1;
  priority = std::clamp(priority, 0, 2);
  Order o{static_cast<int>(orders_.size()), pickup, dropoff, tick_, tick_ + cfg_.deadlineSlack * (priority == 2 ? 1 : priority == 1 ? 2 : 3) / 2};
  o.priority = priority;
  pending_.push_back(o.id);
  orders_.push_back(o);
  ++m_.ordersReleased;
  emit("order_submitted", -1, o.id);
  return o.id;
}

bool Simulation::cancelOrder(int id) {
  if (id < 0 || id >= static_cast<int>(orders_.size())) return false;
  Order& o = orders_[id];
  if (o.doneTick >= 0 || o.cancelled) return false;
  o.cancelled = true;
  ++m_.ordersCancelled;
  emit("order_cancelled", o.robot, id);
  auto it = std::find(pending_.begin(), pending_.end(), id);
  if (it != pending_.end()) {
    pending_.erase(it);
    return true;
  }
  if (o.robot >= 0) {
    Robot& r = robots_[o.robot];
    if (r.order == id) {
      r.order = -1;
      if (r.mode != RobotMode::Dead) {
        r.mode = RobotMode::Idle;
        markDirty(r.id);
      }
    }
  }
  return true;
}

bool Simulation::failRobot(int id) {
  if (id < 0 || id >= static_cast<int>(robots_.size()) || robots_[id].mode == RobotMode::Dead) return false;
  Robot& r = robots_[id];
  r.mode = RobotMode::Dead;
  ++m_.breakdowns;
  emit("robot_failed", id, r.order);
  if (r.order >= 0 && orders_[r.order].doneTick < 0 && !orders_[r.order].cancelled) {
    orders_[r.order].robot = -1;
    pending_.insert(pending_.begin(), r.order);
  }
  r.order = -1;
  markDirty(id);
  fullReplan_ = true;
  return true;
}

bool Simulation::repairRobot(int id) {
  if (id < 0 || id >= static_cast<int>(robots_.size()) || robots_[id].mode != RobotMode::Dead || robots_[id].battery <= 0) return false;
  robots_[id].mode = RobotMode::Idle;
  emit("robot_repaired", id, -1);
  markDirty(id);
  fullReplan_ = true;
  return true;
}

bool Simulation::setObstacle(Cell c, bool blocked) {
  if (!grid_.inBounds(c)) return false;
  if (blocked)
    for (auto& r : robots_)
      if (r.pos == c) return false;
  grid_.setBlocked(c, blocked);
  ++m_.obstacleChanges;
  emit(blocked ? "obstacle_added" : "obstacle_removed", -1, -1, std::to_string(c.x) + "," + std::to_string(c.y));
  needReplan_ = true;
  fullReplan_ = true;
  for (auto& d : dirty_) d = 1;
  return true;
}

void Simulation::releaseOrders() {
  if (tick_ == 0)
    for (int i = 0; i < cfg_.initialOrders; ++i) {
      Order o{static_cast<int>(orders_.size()), pickups_[rng_.below(pickups_.size())], dropoffs_[rng_.below(dropoffs_.size())], 0, cfg_.deadlineSlack * 3};
      o.priority = 0;
      pending_.push_back(o.id);
      orders_.push_back(o);
      ++m_.ordersReleased;
      emit("order_released", -1, o.id);
    }
  if (rng_.uniform() < cfg_.orderProb) {
    Order o{static_cast<int>(orders_.size()), pickups_[rng_.below(pickups_.size())], dropoffs_[rng_.below(dropoffs_.size())], tick_,
            tick_ + cfg_.deadlineSlack};
    double u = rng_.uniform();
    o.priority = u < cfg_.highPriorityFrac ? 2 : u < cfg_.highPriorityFrac + cfg_.midPriorityFrac ? 1 : 0;
    o.deadline = tick_ + cfg_.deadlineSlack * (o.priority == 2 ? 1 : o.priority == 1 ? 2 : 3) / 2;
    pending_.push_back(o.id);
    orders_.push_back(o);
    ++m_.ordersReleased;
    emit("order_released", -1, o.id);
  }
}

const char* schedulerName(SchedulerKind k) {
  switch (k) {
    case SchedulerKind::Nearest:
      return "nearest";
    case SchedulerKind::Priority:
      return "priority";
    case SchedulerKind::Deadline:
      return "deadline";
    case SchedulerKind::Hungarian:
      return "hungarian";
  }
  return "?";
}

std::vector<int> hungarian(const std::vector<std::vector<long>>& a) {
  const int R = static_cast<int>(a.size());
  if (R == 0) return {};
  const int C = static_cast<int>(a[0].size());
  const bool tr = R > C;  // algorithm needs rows <= cols
  const int n = tr ? C : R, m = tr ? R : C;
  auto cost = [&](int i, int j) { return tr ? a[j][i] : a[i][j]; };
  const long INF = 1L << 60;
  std::vector<long> u(n + 1, 0), v(m + 1, 0);
  std::vector<int> p(m + 1, 0), way(m + 1, 0);
  for (int i = 1; i <= n; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<long> minv(m + 1, INF);
    std::vector<char> used(m + 1, 0);
    do {
      used[j0] = 1;
      int i0 = p[j0], j1 = 0;
      long delta = INF;
      for (int j = 1; j <= m; ++j)
        if (!used[j]) {
          long cur = cost(i0 - 1, j - 1) - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      for (int j = 0; j <= m; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else
          minv[j] -= delta;
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0);
  }
  std::vector<int> res(R, -1);
  for (int j = 1; j <= m; ++j)
    if (p[j]) {
      if (tr)
        res[j - 1] = p[j] - 1;
      else
        res[p[j] - 1] = j - 1;
    }
  return res;
}

void Simulation::assign() {
  if (pending_.empty()) return;
  std::vector<int> el;
  for (auto& r : robots_) {
    bool ok = (r.mode == RobotMode::Idle || r.mode == RobotMode::ToDock || (r.mode == RobotMode::Charging && r.battery >= cfg_.resumeBattery)) &&
              r.battery >= cfg_.lowBattery;
    if (ok) el.push_back(r.id);
  }
  if (el.empty()) return;
  std::vector<int> sorted = pending_;  // FIFO baseline
  if (cfg_.scheduler == SchedulerKind::Priority)
    std::stable_sort(sorted.begin(), sorted.end(), [&](int a, int b) { return orders_[a].priority > orders_[b].priority; });
  else if (cfg_.scheduler == SchedulerKind::Deadline)
    std::stable_sort(sorted.begin(), sorted.end(), [&](int a, int b) { return orders_[a].deadline < orders_[b].deadline; });
  // One order per pickup cell per round; skip pickups another robot is already heading to.
  std::vector<int> cand;
  std::vector<Cell> used;
  for (int id : sorted) {
    Cell pk = orders_[id].pickup;
    bool busy = std::find(used.begin(), used.end(), pk) != used.end();
    for (auto& r : robots_)
      if (r.mode == RobotMode::ToPickup && goalOf(r) == pk) busy = true;
    if (busy && cfg_.exclusivePickup) {
      ++m_.pickupBusySkips;
      continue;
    }
    if (std::find(used.begin(), used.end(), pk) != used.end()) continue;
    used.push_back(pk);
    cand.push_back(id);
    if (cand.size() >= 2 * el.size()) break;
  }
  if (cand.empty()) return;
  const long BIG = 1'000'000;
  std::vector<std::vector<long>> cost(el.size(), std::vector<long>(cand.size(), BIG));
  for (size_t j = 0; j < cand.size(); ++j) {
    const Order& o = orders_[cand[j]];
    SearchResult leg = astar(grid_, o.pickup, o.dropoff);
    m_.nodesExpanded += leg.expanded;
    if (!leg.found) continue;
    for (size_t i = 0; i < el.size(); ++i) {
      const Robot& r = robots_[el[i]];
      SearchResult s = astar(grid_, r.pos, o.pickup);
      m_.nodesExpanded += s.expanded;
      if (!s.found) continue;
      SearchResult home = astar(grid_, o.dropoff, r.dock);
      m_.nodesExpanded += home.expanded;
      if (!home.found) continue;
      // Battery-aware: the whole job (to pickup, to dropoff, back to dock) must fit with a reserve.
      if (r.battery - (s.cost + leg.cost + home.cost) * cfg_.moveDrain < cfg_.reserveBattery) continue;
      cost[i][j] = s.cost;
    }
  }
  std::vector<std::pair<int, int>> pairs;  // (robot id, order id)
  if (cfg_.scheduler == SchedulerKind::Hungarian) {
    auto asg = hungarian(cost);
    for (size_t i = 0; i < el.size(); ++i)
      if (asg[i] >= 0 && cost[i][asg[i]] < BIG) pairs.push_back({el[i], cand[asg[i]]});
  } else {
    std::vector<char> taken(el.size(), 0);
    for (size_t j = 0; j < cand.size(); ++j) {
      int best = -1;
      for (size_t i = 0; i < el.size(); ++i)
        if (!taken[i] && cost[i][j] < BIG && (best < 0 || cost[i][j] < cost[best][j])) best = static_cast<int>(i);
      if (best >= 0) {
        taken[best] = 1;
        pairs.push_back({el[best], cand[j]});
      }
    }
  }
  for (auto [rid, oid] : pairs) {
    Robot& r = robots_[rid];
    r.mode = RobotMode::ToPickup;
    emit("order_assigned", rid, oid);
    r.order = oid;
    orders_[oid].robot = rid;
    pending_.erase(std::find(pending_.begin(), pending_.end(), oid));
    markDirty(rid);
  }
}

bool Simulation::replanIncremental() {
  // Robots that are not dirty keep their remaining plan as fixed higher-priority reservations; only dirty robots are re-planned.
  const int n = static_cast<int>(robots_.size());
  Reservations res;
  std::vector<int> dirty;
  for (int i = 0; i < n; ++i) {
    if (dirty_[i]) {
      dirty.push_back(i);
      continue;
    }
    const Robot& r = robots_[i];
    int k = std::min(tick_ - r.planTick, static_cast<int>(r.plan.size()) - 1);
    std::vector<Cell> suffix(r.plan.begin() + k, r.plan.end());
    bool trans = r.mode == RobotMode::ToPickup || r.mode == RobotMode::ToDropoff;
    res.addPath(suffix, !trans || suffix.size() == 1);
  }
  std::stable_sort(dirty.begin(), dirty.end(),
                   [&](int a, int b) { return (robots_[a].mode == RobotMode::ToDropoff) > (robots_[b].mode == RobotMode::ToDropoff); });
  std::vector<std::vector<Cell>> fresh(n);
  for (int i : dirty) {
    Robot& r = robots_[i];
    Cell goal = goalOf(r);
    bool trans = (r.mode == RobotMode::ToPickup || r.mode == RobotMode::ToDropoff) && goal != r.pos;
    STResult p = spaceTimeAStar(grid_, r.pos, goal, res, -1, 2'000'000, !trans);
    m_.nodesExpanded += p.expanded;
    if (!p.found) return false;
    res.addPath(p.path, !trans);
    fresh[i] = std::move(p.path);
  }
  for (int i : dirty) {
    robots_[i].plan = std::move(fresh[i]);
    robots_[i].planTick = tick_;
  }
  return true;
}

std::vector<std::vector<int>> findWaitCycles(const std::vector<int>& w) {
  const int n = static_cast<int>(w.size());
  std::vector<int> state(n, 0);  // 0 unvisited, 1 on current walk, 2 done
  std::vector<std::vector<int>> cycles;
  for (int s = 0; s < n; ++s) {
    if (state[s]) continue;
    std::vector<int> walk;
    int cur = s;
    while (cur >= 0 && state[cur] == 0) {
      state[cur] = 1;
      walk.push_back(cur);
      cur = w[cur];
    }
    if (cur >= 0 && state[cur] == 1) {
      std::vector<int> cyc;
      for (auto it = std::find(walk.begin(), walk.end(), cur); it != walk.end(); ++it) cyc.push_back(*it);
      cycles.push_back(cyc);
    }
    for (int v : walk) state[v] = 2;
  }
  return cycles;
}

void Simulation::abandonOrder(Robot& r) {
  const int o_id_for_event = r.order;
  if (r.order >= 0) {
    Order& o = orders_[r.order];
    o.robot = -1;
    if (++o.attempts >= cfg_.maxAttempts) {
      o.cancelled = true;
      ++m_.ordersAbandoned;
    } else
      pending_.insert(pending_.begin(), o.id);
    r.order = -1;
  }
  r.mode = r.pos == r.dock ? RobotMode::Idle : RobotMode::ToDock;
  r.stillTicks = 0;
  ++m_.recoveries;
  emit("recovery_abandon_order", r.id, o_id_for_event);
  markDirty(r.id);
  fullReplan_ = true;
}

// Stuck detection (no progress), wait-for-graph deadlock detection, and two-level recovery:
//   level 1 (stuck for stuckTicks): full joint replan with the stuck robots given top priority;
//   level 2 (stuck for 3*stuckTicks): release the robot's order back to the queue (abandoned after maxAttempts) and send the robot to its dock.
void Simulation::detectStuck() {
  const int n = static_cast<int>(robots_.size());
  std::vector<int> stuck;
  for (auto& r : robots_)
    if (r.stillTicks >= cfg_.stuckTicks) stuck.push_back(r.id);
  if (stuck.empty()) return;
  std::vector<int> waits(n, -1);
  for (int i : stuck) {
    SearchResult s = astar(grid_, robots_[i].pos, goalOf(robots_[i]));
    m_.nodesExpanded += s.expanded;
    if (s.found && s.path.size() > 1)
      for (auto& o : robots_)
        if (o.id != i && o.pos == s.path[1]) waits[i] = o.id;
  }
  for (int i : stuck) {
    Robot& r = robots_[i];
    if (r.stillTicks == cfg_.stuckTicks) {
      ++m_.stuckEvents;
      emit("robot_stuck", i, r.order);
      recoveryFront_.push_back(i);
      fullReplan_ = needReplan_ = true;
      for (auto& c : findWaitCycles(waits))
        if (std::find(c.begin(), c.end(), i) != c.end() && *std::min_element(c.begin(), c.end()) == i) {
          ++m_.deadlocks;
          emit("deadlock_detected", i, -1, std::to_string(c.size()) + " robots");
        }
    } else if (r.stillTicks >= 3 * cfg_.stuckTicks) {
      abandonOrder(r);
    }
  }
}

void Simulation::replan() {
  auto t0 = std::chrono::steady_clock::now();
  if (cfg_.incrementalReplan && cfg_.planner == PlannerKind::Prioritized && !fullReplan_ && replanIncremental()) {
    ++m_.replans;
    ++m_.incrementalReplans;
    m_.planningMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::fill(dirty_.begin(), dirty_.end(), 0);
    needReplan_ = false;
    return;
  }
  const int n = static_cast<int>(robots_.size());
  std::vector<Cell> starts(n), goals(n);
  for (int i = 0; i < n; ++i) {
    starts[i] = robots_[i].pos;
    goals[i] = goalOf(robots_[i]);
  }
  // Static reachability pre-check (dead robots and obstacles block; live robots do not). A goal that is sealed off would otherwise make the
  // space-time search exhaust its whole horizon every replan (measured: >1 s per failed search); hold instead and let stuck recovery release the order.
  if (m_.deadRobots > 0 || m_.obstacleChanges > 0) {
    Grid g = grid_;
    for (const auto& r : robots_)
      if (r.mode == RobotMode::Dead) g.setBlocked(r.pos, true);
    for (int i = 0; i < n; ++i) {
      if (starts[i] == goals[i] || robots_[i].mode == RobotMode::Dead) continue;
      if (!astar(g, starts[i], goals[i]).found) {
        goals[i] = starts[i];
        ++m_.planFailures;
      }
    }
  }
  if (static_cast<int>(holdUntil_.size()) != n) {
    holdUntil_.assign(n, 0);
    backoff_.assign(n, 4);
  }
  for (int i = 0; i < n; ++i)
    if (tick_ < holdUntil_[i] && goals[i] != starts[i] && robots_[i].mode != RobotMode::Dead) goals[i] = starts[i];
  std::vector<char> transient(n, 0);
  for (int i = 0; i < n; ++i) transient[i] = robots_[i].mode == RobotMode::ToPickup || robots_[i].mode == RobotMode::ToDropoff;
  std::vector<int> order(n);
  for (int i = 0; i < n; ++i) order[i] = i;
  // Robots already carrying cargo get higher priority.
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
    auto rank = [&](int i) { return robots_[i].mode == RobotMode::Dead ? 2 : robots_[i].mode == RobotMode::ToDropoff ? 1 : 0; };
    return rank(a) > rank(b);  // dead robots are immovable obstacles: they must hold, so plan them first
  });
  if (!recoveryFront_.empty()) {  // stuck robots are re-planned first (priority inversion breaks mutual waiting)
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
      auto key = [&](int i) {
        return robots_[i].mode == RobotMode::Dead ? 2 : std::find(recoveryFront_.begin(), recoveryFront_.end(), i) != recoveryFront_.end() ? 1 : 0;
      };
      return key(a) > key(b);  // dead robots stay first: they are immovable
    });
    recoveryFront_.clear();
  }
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
    if (res.solved) {
      solved = true;
      break;
    }
    int k = res.failedAgent;
    if (getenv("FF_DEBUG"))
      fprintf(stderr, "t%d attempt %d fail r%d start(%d,%d) goal(%d,%d)\n", tick_, attempt, k, starts[k].x, starts[k].y, goals[k].x, goals[k].y);
    auto pos = std::find(order.begin(), order.end(), k);
    // Dead (broken) robots are immovable obstacles: nothing may be planned ahead of them, or their plan could "dodge" a path they cannot execute.
    const auto front = order.begin() + std::count_if(robots_.begin(), robots_.end(), [](const Robot& r) { return r.mode == RobotMode::Dead; });
    if (pos <= front) {
      if (getenv("FF_DEBUG")) fprintf(stderr, "t%d hold r%d at (%d,%d) goal (%d,%d)\n", tick_, k, starts[k].x, starts[k].y, goals[k].x, goals[k].y);
      goals[k] = starts[k];  // hold: goal currently unreachable under higher-priority plans
      holdUntil_[k] = tick_ + backoff_[k];
      backoff_[k] = std::min(backoff_[k] * 2, 32);
      ++m_.planFailures;
    } else {
      order.erase(pos);
      order.insert(front, k);
    }
  }
  for (int i = 0; i < n; ++i) {
    robots_[i].plan = solved ? res.paths[i] : std::vector<Cell>{robots_[i].pos};
    robots_[i].planTick = tick_;
  }
  if (solved)
    for (int i = 0; i < n; ++i)
      if (goals[i] != starts[i]) backoff_[i] = 4;
  if (!solved) ++m_.planFailures;
  ++m_.replans;
  m_.planningMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  needReplan_ = false;
  fullReplan_ = false;
  std::fill(dirty_.begin(), dirty_.end(), 0);
}

void Simulation::step() {
  releaseOrders();
  assign();
  for (auto& r : robots_)
    if (r.mode == RobotMode::Idle && r.pos != r.dock && r.battery > 0) {
      r.mode = RobotMode::ToDock;
      markDirty(r.id);
    }
  // Periodic retry for robots whose plan ended short of their goal.
  if (tick_ % 8 == 0)
    for (auto& r : robots_)
      if (goalOf(r) != r.pos && r.plan.back() != goalOf(r)) markDirty(r.id);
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
    if (moved) {
      ++r.distance;
      ++m_.totalDistance;
    }
    r.battery -= moved ? cfg_.moveDrain : cfg_.idleDrain;
    if (r.mode == RobotMode::Charging || (r.mode == RobotMode::Idle && r.pos == r.dock)) {
      if (!moved && r.pos == r.dock) r.battery = std::min(100.0, r.battery + cfg_.chargeRate + cfg_.idleDrain);
    }
    if (r.battery <= 0 && r.mode != RobotMode::Dead) {
      r.battery = 0;
      r.mode = RobotMode::Dead;
      ++m_.deadRobots;
      emit("battery_depleted", r.id, r.order);
      markDirty(r.id);
      fullReplan_ = true;
      if (r.order >= 0 && orders_[r.order].doneTick < 0) {
        orders_[r.order].robot = -1;
        pending_.insert(pending_.begin(), r.order);
        r.order = -1;
      }
      continue;
    }
    ++m_.modeTicks[static_cast<int>(r.mode)];
    if (!moved && (r.mode == RobotMode::ToPickup || r.mode == RobotMode::ToDropoff || r.mode == RobotMode::ToDock) && goalOf(r) != r.pos)
      ++r.stillTicks;
    else
      r.stillTicks = 0;
    if (!moved && (r.mode == RobotMode::ToPickup || r.mode == RobotMode::ToDropoff || r.mode == RobotMode::ToDock)) ++m_.waitingTicks;
    if (!moved && r.mode != RobotMode::Charging && !(r.mode == RobotMode::Idle && r.pos == r.dock)) {
      ++r.idleTicks;
      ++m_.idleRobotTicks;
    }
    switch (r.mode) {
      case RobotMode::ToPickup:
        if (r.pos == orders_[r.order].pickup) {
          r.mode = RobotMode::ToDropoff;
          markDirty(r.id);
        }
        break;
      case RobotMode::ToDropoff:
        if (r.pos == orders_[r.order].dropoff) {
          Order& o = orders_[r.order];
          o.doneTick = tick_ + 1;
          ++m_.ordersCompleted;
          emit("order_completed", r.id, o.id);
          ++r.ordersDone;
          completionSum_ += o.doneTick - o.released;
          ++m_.doneByPriority[o.priority];
          m_.waitSumByPriority[o.priority] += o.doneTick - o.released;
          if (o.doneTick > o.deadline) ++m_.deadlineViolations;
          m_.lastCompletionTick = o.doneTick;
          r.order = -1;
          r.mode = RobotMode::Idle;
          markDirty(r.id);
        }
        break;
      case RobotMode::ToDock:
        if (r.pos == r.dock) {
          r.mode = r.battery < cfg_.resumeBattery ? RobotMode::Charging : RobotMode::Idle;
          markDirty(r.id);
        }
        break;
      case RobotMode::Idle:
        if (r.battery < cfg_.lowBattery && r.pos != r.dock) {
          r.mode = RobotMode::ToDock;
          markDirty(r.id);
        }
        break;
      case RobotMode::Charging:
        if (r.battery >= cfg_.resumeBattery) r.mode = RobotMode::Idle;
        break;
      default:
        break;
    }
  }
  detectStuck();
  ++tick_;
  m_.ticks = tick_;
  m_.queueSum += static_cast<long>(pending_.size());
  m_.maxQueue = std::max(m_.maxQueue, static_cast<int>(pending_.size()));
  m_.avgCompletionTicks = m_.ordersCompleted ? static_cast<double>(completionSum_) / m_.ordersCompleted : 0;
}

}  // namespace ff
