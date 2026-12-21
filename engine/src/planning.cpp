#include "ff/planning.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <queue>

namespace ff {
namespace {
constexpr int DX[4] = {1, -1, 0, 0};
constexpr int DY[4] = {0, 0, 1, -1};
constexpr std::uint64_t TMASK = (1ull << 24) - 1;

std::uint64_t cellKey(Cell c) { return (std::uint64_t(c.x) << 10) | std::uint64_t(c.y); }
std::uint64_t vKey(Cell c, int t) { return (cellKey(c) << 24) | (std::uint64_t(t) & TMASK); }
std::uint64_t mKey(Cell a, Cell b, int t) { return (cellKey(a) << 44) | (cellKey(b) << 24) | (std::uint64_t(t) & TMASK); }
double msSince(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }
Cell at(const std::vector<Cell>& p, int t) { return t < static_cast<int>(p.size()) ? p[t] : p.back(); }
}  // namespace

double heuristic(Heuristic h, Cell a, Cell b) {
  double dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y);
  switch (h) {
    case Heuristic::Zero:
      return 0;
    case Heuristic::Manhattan:
      return dx + dy;
    case Heuristic::Euclidean:
      return std::sqrt(dx * dx + dy * dy);
    case Heuristic::Chebyshev:
      return std::max(dx, dy);
  }
  return 0;
}

SearchResult astar(const Grid& g, Cell s, Cell t, Heuristic h) {
  SearchResult r;
  if (g.blocked(s) || g.blocked(t)) return r;
  const int n = g.size();
  std::vector<int> gc(n, INT_MAX), parent(n, -1);
  std::vector<char> closed(n, 0);
  using QE = std::pair<double, int>;
  std::priority_queue<QE, std::vector<QE>, std::greater<>> open;
  int si = g.index(s);
  gc[si] = 0;
  open.push({heuristic(h, s, t), si});
  while (!open.empty()) {
    int i = open.top().second;
    open.pop();
    if (closed[i]) continue;
    closed[i] = 1;
    ++r.expanded;
    Cell c = g.cell(i);
    if (c == t) {
      r.found = true;
      r.cost = gc[i];
      for (int k = i; k != -1; k = parent[k]) r.path.push_back(g.cell(k));
      std::reverse(r.path.begin(), r.path.end());
      return r;
    }
    for (int d = 0; d < 4; ++d) {
      Cell nb{c.x + DX[d], c.y + DY[d]};
      if (g.blocked(nb)) continue;
      int ni = g.index(nb), ng = gc[i] + 1;
      if (ng < gc[ni]) {
        gc[ni] = ng;
        parent[ni] = i;
        open.push({ng + heuristic(h, nb, t), ni});
      }
    }
  }
  return r;
}

SearchResult dijkstra(const Grid& g, Cell s, Cell t) { return astar(g, s, t, Heuristic::Zero); }

void Reservations::addVertex(Cell c, int t) {
  vertex_.insert(vKey(c, t));
  int& l = last_.try_emplace(cellKey(c), -1).first->second;
  l = std::max(l, t);
  maxT_ = std::max(maxT_, t);
}
void Reservations::addForbiddenMove(Cell from, Cell to, int t) {
  moves_.insert(mKey(from, to, t));
  maxT_ = std::max(maxT_, t + 1);
}
void Reservations::addPath(const std::vector<Cell>& p, bool park) {
  for (int t = 0; t < static_cast<int>(p.size()); ++t) {
    addVertex(p[t], t);
    if (t + 1 < static_cast<int>(p.size()) && p[t] != p[t + 1]) addForbiddenMove(p[t + 1], p[t], t);
  }
  if (park && !p.empty()) {
    auto k = cellKey(p.back());
    int T = static_cast<int>(p.size()) - 1;
    auto it = parked_.find(k);
    if (it == parked_.end() || T < it->second) parked_[k] = T;
    maxT_ = std::max(maxT_, T);
  }
}
bool Reservations::vertexBlocked(Cell c, int t) const {
  if (vertex_.contains(vKey(c, t))) return true;
  auto it = parked_.find(cellKey(c));
  return it != parked_.end() && t >= it->second;
}
bool Reservations::moveBlocked(Cell a, Cell b, int t) const { return moves_.contains(mKey(a, b, t)); }
int Reservations::lastBlockedTime(Cell c) const {
  if (parked_.count(cellKey(c))) return INT_MAX;
  auto it = last_.find(cellKey(c));
  return it == last_.end() ? -1 : it->second;
}

STResult spaceTimeAStar(const Grid& g, Cell s, Cell goal, const Reservations& res, int maxT, std::size_t maxExpand, bool stayAtGoal) {
  STResult r;
  if (g.blocked(s) || g.blocked(goal)) return r;
  if (stayAtGoal && res.lastBlockedTime(goal) == INT_MAX) return r;  // goal permanently occupied
  if (maxT < 0) {
    // Bound the horizon by the static shortest path: a feasible space-time path never needs more than ~2x that plus the reservation span
    // in waiting. An unreachable goal then fails after ~O(cells * 2d) nodes instead of exhausting O(cells^2) (measured 1.2 s per failure before).
    const SearchResult stat = astar(g, s, goal);
    if (!stat.found) return r;
    maxT = std::min(g.size() + res.maxTime() + 2, 2 * static_cast<int>(stat.path.size()) + res.maxTime() + 40);
  }
  struct Node {
    Cell c;
    int t;
    int parent;
  };
  struct QE {
    int f, t, idx;
  };
  auto cmp = [](const QE& a, const QE& b) { return a.f != b.f ? a.f > b.f : a.t < b.t; };
  std::priority_queue<QE, std::vector<QE>, decltype(cmp)> open(cmp);
  std::vector<Node> nodes{{s, 0, -1}};
  FlatSet closed(4096);
  open.push({manhattan(s, goal), 0, 0});
  while (!open.empty()) {
    QE e = open.top();
    open.pop();
    Node n = nodes[e.idx];
    if (!closed.insert(vKey(n.c, n.t))) continue;
    if (++r.expanded > maxExpand) return r;
    if (n.c == goal && (!stayAtGoal || n.t > res.lastBlockedTime(goal))) {
      r.found = true;
      for (int k = e.idx; k != -1; k = nodes[k].parent) r.path.push_back(nodes[k].c);
      std::reverse(r.path.begin(), r.path.end());
      return r;
    }
    if (n.t >= maxT) continue;
    for (int d = 0; d < 5; ++d) {
      Cell nc = d < 4 ? Cell{n.c.x + DX[d], n.c.y + DY[d]} : n.c;
      if (d < 4 && g.blocked(nc)) continue;
      if (res.vertexBlocked(nc, n.t + 1)) continue;
      if (d < 4 && res.moveBlocked(n.c, nc, n.t)) continue;
      if (closed.contains(vKey(nc, n.t + 1))) continue;
      nodes.push_back({nc, n.t + 1, e.idx});
      open.push({n.t + 1 + manhattan(nc, goal), n.t + 1, static_cast<int>(nodes.size()) - 1});
    }
  }
  return r;
}

static void finalize(MapfResult& r) {
  r.sumOfCosts = 0;
  r.makespan = 0;
  for (auto& p : r.paths) {
    int c = static_cast<int>(p.size()) - 1;
    r.sumOfCosts += c;
    r.makespan = std::max(r.makespan, c);
  }
}

MapfResult prioritizedPlan(const Grid& g, const std::vector<Cell>& starts, const std::vector<Cell>& goals, std::vector<int> order,
                           const std::vector<char>& transient) {
  auto t0 = std::chrono::steady_clock::now();
  MapfResult r;
  const int n = static_cast<int>(starts.size());
  if (order.empty())
    for (int i = 0; i < n; ++i) order.push_back(i);
  r.paths.assign(n, {});
  Reservations res;
  for (int a : order) {
    bool trans = !transient.empty() && transient[a] && starts[a] != goals[a];
    STResult p = spaceTimeAStar(g, starts[a], goals[a], res, -1, 2'000'000, !trans);
    r.expanded += p.expanded;
    if (!p.found) {
      r.failedAgent = a;
      r.ms = msSince(t0);
      return r;
    }
    res.addPath(p.path, !trans);
    r.paths[a] = std::move(p.path);
  }
  r.solved = true;
  finalize(r);
  r.ms = msSince(t0);
  return r;
}

std::optional<Conflict> firstConflict(const std::vector<std::vector<Cell>>& paths) {
  std::size_t T = 0;
  for (auto& p : paths) T = std::max(T, p.size());
  const int n = static_cast<int>(paths.size());
  for (int t = 0; t < static_cast<int>(T); ++t)
    for (int a = 0; a < n; ++a) {
      if (paths[a].empty()) continue;
      for (int b = a + 1; b < n; ++b) {
        if (paths[b].empty()) continue;
        Cell a0 = at(paths[a], t), b0 = at(paths[b], t);
        if (a0 == b0) return Conflict{a, b, t, false};
        Cell a1 = at(paths[a], t + 1), b1 = at(paths[b], t + 1);
        if (a0 == b1 && a1 == b0) return Conflict{a, b, t, true};
      }
    }
  return std::nullopt;
}

std::size_t countConflicts(const std::vector<std::vector<Cell>>& paths) {
  std::size_t T = 0, cnt = 0;
  for (auto& p : paths) T = std::max(T, p.size());
  const int n = static_cast<int>(paths.size());
  for (int t = 0; t < static_cast<int>(T); ++t)
    for (int a = 0; a < n; ++a)
      for (int b = a + 1; b < n; ++b) {
        if (paths[a].empty() || paths[b].empty()) continue;
        Cell a0 = at(paths[a], t), b0 = at(paths[b], t), a1 = at(paths[a], t + 1), b1 = at(paths[b], t + 1);
        if (a0 == b0 || (a0 == b1 && a1 == b0 && a0 != a1)) ++cnt;
      }
  return cnt;
}

MapfResult cbsPlan(const Grid& g, const std::vector<Cell>& starts, const std::vector<Cell>& goals, std::size_t maxNodes, double timeLimitMs) {
  auto t0 = std::chrono::steady_clock::now();
  MapfResult out;
  const int n = static_cast<int>(starts.size());
  struct Node {
    std::vector<Reservations> cons;
    std::vector<std::vector<Cell>> paths;
    int cost = 0;
  };
  auto costOf = [](const std::vector<std::vector<Cell>>& ps) {
    int c = 0;
    for (auto& p : ps) c += static_cast<int>(p.size()) - 1;
    return c;
  };
  std::vector<Node> nodes(1);
  nodes[0].cons.assign(n, {});
  for (int a = 0; a < n; ++a) {
    STResult p = spaceTimeAStar(g, starts[a], goals[a], nodes[0].cons[a]);
    out.expanded += p.expanded;
    if (!p.found) {
      out.failedAgent = a;
      out.ms = msSince(t0);
      return out;
    }
    nodes[0].paths.push_back(std::move(p.path));
  }
  nodes[0].cost = costOf(nodes[0].paths);
  using QE = std::pair<int, int>;  // cost, node index
  std::priority_queue<QE, std::vector<QE>, std::greater<>> open;
  open.push({nodes[0].cost, 0});
  while (!open.empty()) {
    if (out.hlNodes >= maxNodes || msSince(t0) > timeLimitMs) {
      out.limitHit = true;
      break;
    }
    int idx = open.top().second;
    open.pop();
    ++out.hlNodes;
    auto conf = firstConflict(nodes[idx].paths);
    if (!conf) {
      out.solved = true;
      out.paths = nodes[idx].paths;
      finalize(out);
      out.ms = msSince(t0);
      return out;
    }
    for (int side = 0; side < 2; ++side) {
      int ag = side == 0 ? conf->a : conf->b;
      Node child = nodes[idx];
      const auto& pa = child.paths[conf->a];
      const auto& pb = child.paths[conf->b];
      if (!conf->edge) {
        child.cons[ag].addVertex(at(pa, conf->t), conf->t);
      } else {
        const auto& p = side == 0 ? pa : pb;
        child.cons[ag].addForbiddenMove(at(p, conf->t), at(p, conf->t + 1), conf->t);
      }
      STResult p = spaceTimeAStar(g, starts[ag], goals[ag], child.cons[ag]);
      out.expanded += p.expanded;
      if (!p.found) continue;
      child.paths[ag] = std::move(p.path);
      child.cost = costOf(child.paths);
      nodes.push_back(std::move(child));
      open.push({nodes.back().cost, static_cast<int>(nodes.size()) - 1});
    }
  }
  out.ms = msSince(t0);
  return out;
}

}  // namespace ff
