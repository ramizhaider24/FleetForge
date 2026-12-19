# Algorithms (implemented state)
| Algorithm | File | Optimal | Complete | Complexity |
|---|---|---|---|---|
| Dijkstra | engine/src/planning.cpp `dijkstra` | yes (unit cost) | yes | O(V log V) |
| A* (Manhattan, Euclidean, Chebyshev; all consistent on a 4-connected unit grid) | `astar` | yes | yes | ≤ Dijkstra expansions (tested) |
| Space-time A* | `spaceTimeAStar` | optimal arrival under given reservations | within horizon | O(V·T) states |
| Prioritized planning | `prioritizedPlan` | **no** | **no** (order-dependent) | n × ST-A* |
| CBS | `cbsPlan` | sum-of-costs optimal within caps | within caps | exponential in conflicts |
Conflicts: vertex and edge-swap (following moves are allowed). Robots park at goal after finishing a path unless the goal is
transient (pick/drop targets, replanned on arrival). Verified by property tests against random grids (`tests/test_planning.cpp`).
