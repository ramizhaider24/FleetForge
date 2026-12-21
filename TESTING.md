# Testing (counts measured in this repo)
| Layer | Command | Result |
|---|---|---|
| C++ engine (GoogleTest) | `./ff test` | 53 pass |
| ASan+UBSan / TSan | `./ff asan` / `./ff tsan` | clean (53 tests each) |
| Perception (Docker, OpenCV) | built target `ff_perception_tests` | 7 pass |
| Backend (pytest, real engine process) | `./ff pytest` | 13 pass |
| Frontend unit (vitest) | `./ff web-test` | 4 pass |
| End-to-end (Playwright, Chromium, real backend) | `./ff e2e` | 8 pass |
| ROS 2 integration (Docker, Humble) | `./ff ros2` | 18/18 (results/ros2_integration.txt) |
| Coverage (gcovr, Docker) | `./ff coverage` | engine/ 98.5% lines, 72.6% branches (results/coverage.txt); perception and apps not included |
| clang-tidy (bugprone, performance) | `./ff lint` | 1 warning on 4 core files at last run (vector reserve hint); not run on all files |
Scenario matrix: `python3 scripts/scenario_matrix.py` → results/scenario_matrix.md. Benchmarks: `./ff bench` (timings vary up to ~35% run to run).
Not covered: frontend line coverage (not measured), Python coverage (not measured), GitHub Actions (workflow untested), docker compose stack.
