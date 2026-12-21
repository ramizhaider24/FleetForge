# Testing (counts measured in this repo)
| Layer | Command | Result |
|---|---|---|
| C++ engine (GoogleTest) | `./ff test` | 54 pass (macOS and Linux) |
| ASan+UBSan / TSan | `./ff asan` / `./ff tsan` | clean (54 tests each, macOS; also clean on Linux from a fresh clone) |
| Perception (Docker, OpenCV) | built target `ff_perception_tests` | 7 pass |
| Backend (pytest, real engine process) | `./ff pytest` | 16 pass; line coverage 92% (pytest-cov) |
| Frontend unit + component (vitest, jsdom, mocked WebSocket) | `./ff web-test` | 12 pass; line coverage 90% (v8) |
| End-to-end (Playwright, Chromium, real backend) | `./ff e2e` | 8 pass |
| ROS 2 integration (Docker, Humble) | `./ff ros2` | 18/18 (results/ros2_integration.txt) |
| Coverage (gcovr, Docker) | `./ff coverage` | engine/ 98.5% lines, 72.6% branches (results/coverage.txt); perception and apps not included |
| clang-tidy (bugprone, performance) + clang-format | `./ff lint` | 0 warnings on engine/src and apps; clang-format clean (Linux, clang 14) |
Scenario matrix: `python3 scripts/scenario_matrix.py` → results/scenario_matrix.md. Benchmarks: `./ff bench` (timings vary up to ~35% run to run).
Remote CI: all 6 jobs passed on GitHub Actions (run 50907193359, commit after the ROS retry fix; the first run's ROS job failed on a DDS-discovery timing flake). Not covered: no load/soak testing of the web service; UI visual regression is manual (screenshots reviewed by eye).
Verified from a fresh `git clone`: `./ff setup`, `./ff test`, `./ff pytest`, `./ff web-test`, `./ff e2e`, `./ff start`/`stop`; Linux/Docker: release build, perception tests, ASan+UBSan, TSan, ROS 2 integration (18/18).
Docker: app image built, `docker compose --profile monitoring up` healthy, Prometheus scraping, Grafana dashboard provisioned, API restart and engine-crash recovery tested.
