#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "ff/grid.hpp"
#include "ff/planning.hpp"

namespace ff {

// splitmix64: portable, deterministic across platforms/stdlibs.
class Rng {
 public:
  explicit Rng(std::uint64_t seed) : s_(seed) {}
  std::uint64_t next() {
    std::uint64_t z = (s_ += 0x9e3779b97f4a7c15ull);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
  }
  int below(int n) { return static_cast<int>(next() % static_cast<std::uint64_t>(n)); }
  double uniform() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }

 private:
  std::uint64_t s_;
};

enum class PlannerKind { Prioritized, Cbs };
enum class SchedulerKind { Nearest, Priority, Deadline, Hungarian };
const char* schedulerName(SchedulerKind k);

// Minimum-cost assignment (Hungarian / Kuhn-Munkres, O(n^2 m)). Rows may be fewer or more than cols.
// Returns, per row, the assigned column or -1 (when rows > cols).
std::vector<int> hungarian(const std::vector<std::vector<long>>& cost);

enum class RobotMode { Idle, ToPickup, ToDropoff, ToDock, Charging, Dead };

struct SimConfig {
  int width = 40, height = 24, robots = 5;
  std::uint64_t seed = 1;
  double orderProb = 0.05;  // Bernoulli arrival per tick
  int ticks = 1500;
  PlannerKind planner = PlannerKind::Prioritized;
  SchedulerKind scheduler = SchedulerKind::Nearest;
  double highPriorityFrac = 0.2, midPriorityFrac = 0.3;          // order priority mix (2 = high, 1 = mid, 0 = low)
  double moveDrain = 0.05, idleDrain = 0.005, chargeRate = 0.5;  // battery % per tick
  double reserveBattery = 5, lowBattery = 20, resumeBattery = 80, initialBattery = 100;
  int initialOrders = 0;           // burst of orders released at tick 0 (for makespan / drain experiments)
  int stations = 0;                // pickup (and dropoff) stations; 0 = auto (height/4, min 2)
  bool exclusivePickup = false;    // true = at most one robot may head for a given pickup cell (old policy; throttles large fleets, see docs/SATURATION.md)
  int stuckTicks = 20;             // a robot with a goal that has not moved for this many ticks is 'stuck'
  int maxAttempts = 3;             // an order released back to the queue this many times is abandoned
  bool incrementalReplan = false;  // replan only robots whose goal changed; others keep their plan as fixed reservations
  int deadlineSlack = 300;         // ticks after release
};

struct Order {
  int id;
  Cell pickup, dropoff;
  int released, deadline, priority = 0, doneTick = -1, robot = -1;
  bool cancelled = false;
  int attempts = 0;
};

struct Robot {
  int id;
  Cell pos, dock;
  double battery = 100;
  RobotMode mode = RobotMode::Idle;
  int order = -1;
  std::vector<Cell> plan;
  int planTick = 0;
  int distance = 0, idleTicks = 0, ordersDone = 0;
  int stillTicks = 0;  // consecutive ticks with a goal but no movement
};

struct Event {
  int tick;
  std::string type;
  int robot;
  int order;
  std::string msg;
};

struct Metrics {
  int ticks = 0, ordersReleased = 0, ordersCompleted = 0, deadlineViolations = 0;
  int collisions = 0;  // vertex/edge collisions detected in executed motion
  int replans = 0, planFailures = 0, incrementalReplans = 0;
  int deadRobots = 0, ordersCancelled = 0, breakdowns = 0, obstacleChanges = 0;
  long totalDistance = 0, idleRobotTicks = 0;
  long long nodesExpanded = 0;
  double planningMs = 0, avgCompletionTicks = 0;
  int lastCompletionTick = 0;
  // Diagnostics (robot-ticks by mode; waiting = had a goal but did not move this tick)
  long modeTicks[6] = {0, 0, 0, 0, 0, 0};  // indexed by RobotMode
  long waitingTicks = 0, queueSum = 0, pickupBusySkips = 0;
  int maxQueue = 0;
  int stuckEvents = 0, deadlocks = 0, recoveries = 0, ordersAbandoned = 0;
  int doneByPriority[3] = {0, 0, 0};
  long long waitSumByPriority[3] = {0, 0, 0};  // completion latency (release -> delivered)
};

Grid makeWarehouseGrid(int w, int h);

// Wait-for graph cycle finder: waitsFor[i] = robot that i is blocked by (or -1). Returns each cycle once (members in discovery order).
std::vector<std::vector<int>> findWaitCycles(const std::vector<int>& waitsFor);

class Simulation {
 public:
  explicit Simulation(SimConfig cfg);
  void step();
  void run() {
    while (tick_ < cfg_.ticks) step();
  }
  int tick() const { return tick_; }
  // ---- runtime commands / fault injection (all deterministic; take effect at the next step) ----
  int submitOrder(Cell pickup, Cell dropoff, int priority = 0);  // order id, or -1 if a cell is blocked/out of bounds
  bool cancelOrder(int id);                                      // pending or in progress; false if done/cancelled/unknown
  bool failRobot(int id);                                        // breakdown: robot stops where it is (obstacle), its order is re-queued
  bool repairRobot(int id);
  bool setObstacle(Cell c, bool blocked);  // dynamic obstacle; refused if a robot stands on the cell

  const Metrics& metrics() const { return m_; }
  const std::vector<Robot>& robots() const { return robots_; }
  const std::vector<Order>& orders() const { return orders_; }
  // Event log (order lifecycle, faults, recoveries). Capped; the consumer drains it.
  std::vector<Event> drainEvents() {
    std::vector<Event> e;
    e.swap(events_);
    return e;
  }
  const Grid& grid() const { return grid_; }
  const SimConfig& config() const { return cfg_; }
  const std::vector<Cell>& pickups() const { return pickups_; }
  const std::vector<Cell>& dropoffs() const { return dropoffs_; }
  int pending() const { return static_cast<int>(pending_.size()); }

 private:
  Cell goalOf(const Robot& r) const;
  void assign();
  void replan();
  bool replanIncremental();
  void emit(const char* type, int robot, int order, std::string msg = {}) {
    if (events_.size() < 20000) events_.push_back({tick_, type, robot, order, std::move(msg)});
  }
  void detectStuck();
  void abandonOrder(Robot& r);
  void markDirty(int id) {
    dirty_[id] = 1;
    needReplan_ = true;
  }
  void releaseOrders();

  SimConfig cfg_;
  Grid grid_;
  Rng rng_;
  std::vector<Robot> robots_;
  std::vector<Order> orders_;
  std::vector<int> pending_;
  std::vector<Cell> pickups_, dropoffs_;
  Metrics m_;
  int tick_ = 0;
  bool needReplan_ = false, fullReplan_ = false;
  std::vector<char> dirty_;
  std::vector<int> recoveryFront_;
  std::vector<int> holdUntil_, backoff_;  // per-robot exponential backoff after a failed search (an unreachable goal costs a full-horizon search)
  std::vector<Event> events_;
  long long completionSum_ = 0;
};

}  // namespace ff
