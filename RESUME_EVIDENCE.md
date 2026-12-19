# Resume evidence (only verified items)
| Claim | Source | Verification | Status |
|---|---|---|---|
| C++20 grid planners: Dijkstra, A*, space-time A*, prioritized MAPF, CBS | engine/src/planning.cpp | 8 GoogleTest tests incl. 300 random-grid cost-equivalence checks; ASan/UBSan clean | verified |
| Deterministic seeded fleet simulation, zero collisions over tested seeds | engine/src/sim.cpp | tests/test_sim.cpp (6 tests) | verified (small scale: ≤16 robots, 40x24 grid) |
Everything else in the specification is unimplemented as of 2026-12-18; see PROGRESS.md. Developed with AI assistance (Claude).
