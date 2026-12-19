#pragma once
#include <climits>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ff/grid.hpp"

namespace ff {

enum class Heuristic { Zero, Manhattan, Euclidean, Chebyshev };
double heuristic(Heuristic h, Cell a, Cell b);

struct SearchResult {
  bool found = false;
  std::vector<Cell> path;  // includes start and goal
  int cost = 0;            // unit step cost
  std::size_t expanded = 0;
};

// Single-agent, static grid. Dijkstra == A* with a zero heuristic (separate entry for clarity).
SearchResult dijkstra(const Grid& g, Cell s, Cell t);
SearchResult astar(const Grid& g, Cell s, Cell t, Heuristic h = Heuristic::Manhattan);

// Vertex/edge reservations over discrete time. Used as higher-priority reservations
// (prioritized planning) and as per-agent constraints (CBS).
class Reservations {
 public:
  void addVertex(Cell c, int t);
  void addForbiddenMove(Cell from, Cell to, int t);  // moving from->to during [t, t+1]
  // Reserve every vertex of `path`, forbid the reverse of every move (edge-swap), and
  // optionally keep the final cell occupied forever (robot parks at its goal).
  void addPath(const std::vector<Cell>& path, bool parkAtEnd = true);
  bool vertexBlocked(Cell c, int t) const;
  bool moveBlocked(Cell from, Cell to, int t) const;
  int lastBlockedTime(Cell c) const;  // -1 none, INT_MAX if permanently occupied
  int maxTime() const { return maxT_; }

 private:
  std::unordered_set<std::uint64_t> vertex_, moves_;
  std::unordered_map<std::uint64_t, int> last_;    // cell -> latest reserved time
  std::unordered_map<std::uint64_t, int> parked_;  // cell -> time from which permanently occupied
  int maxT_ = -1;
};

struct STResult {
  bool found = false;
  std::vector<Cell> path;  // path[t] = cell at time t; last entry is arrival at goal
  std::size_t expanded = 0;
};

// Space-time A* (Manhattan heuristic, wait action). Complete only within the time horizon.
STResult spaceTimeAStar(const Grid& g, Cell s, Cell goal, const Reservations& res, int maxT = -1,
                        std::size_t maxExpand = 2'000'000, bool stayAtGoal = true);

struct MapfResult {
  bool solved = false;
  std::vector<std::vector<Cell>> paths;
  std::size_t expanded = 0;    // low-level expansions
  std::size_t hlNodes = 0;     // CBS high-level nodes
  int sumOfCosts = 0;
  int makespan = 0;
  int failedAgent = -1;        // prioritized: first agent without a path
  bool limitHit = false;       // CBS: node/time limit reached
  double ms = 0;
};

// Prioritized planning: agents planned in `order` (default 0..n-1), each against all earlier paths.
// NOT optimal and NOT complete: a bad priority order can make solvable instances fail.
// `transient[i]` = agent i's goal is a pass-through target (it is re-planned on arrival), so its path
// does not park at the goal and the goal only has to be free at arrival time.
MapfResult prioritizedPlan(const Grid& g, const std::vector<Cell>& starts, const std::vector<Cell>& goals,
                           std::vector<int> order = {}, const std::vector<char>& transient = {});

// Conflict-Based Search (Sharon et al. 2015), optimal for sum-of-costs; exponential worst case.
MapfResult cbsPlan(const Grid& g, const std::vector<Cell>& starts, const std::vector<Cell>& goals,
                   std::size_t maxNodes = 5000, double timeLimitMs = 2000);

struct Conflict {
  int a, b, t;
  bool edge;
};
// Paths are padded with their final cell (robots park at goal). First conflict by time, or none.
std::optional<Conflict> firstConflict(const std::vector<std::vector<Cell>>& paths);
std::size_t countConflicts(const std::vector<std::vector<Cell>>& paths);

}  // namespace ff
