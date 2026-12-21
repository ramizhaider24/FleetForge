# FleetForge — agent notes
- Read PROGRESS.md first. Never claim a feature not listed as verified there.
- Build/test: `./ff test`, `./ff asan`. C++20, no external deps except GoogleTest (FetchContent).
- Engine is deterministic: all randomness via `ff::Rng(seed)`; keep sim free of wall-clock dependence (planning timers are metrics only).
- No paid services, no publishing/pushing without explicit user authorization. Disclose AI-assisted development.
- Update PROGRESS.md and commit at each milestone.

## Autonomous execution (user instruction, persists across sessions)
- Complete FleetForge autonomously. Do NOT ask which phase/task is next and do not present multiple-choice questions; decide order independently from SPECIFICATION/PROGRESS.md.
- Remaining scope (see PROGRESS.md): ROS2, OpenCV/ArUco, control+EKF integration into the fleet sim, deadlock detection/recovery, FastAPI+React UI, Playwright, Docker, CI/CD, coverage, docs, screenshots/video/static showcase, evidence audit.
- On completing a phase, proceed to the next immediately. Fix bugs independently. If a nonessential feature is infeasible, document it in KNOWN_LIMITATIONS.md and continue.
- Keep cost at $0. Run tests/benchmarks, verify before claiming, commit milestones locally, keep PROGRESS.md current for resumption after context compaction.
- Be terse: no intermediate summaries. Stop only for: an unavoidable blocker needing the user, essential permissions/credentials, a usage limit, or when the whole project is implemented, tested, documented and publication-ready.
- NEVER push/publish to GitHub or elsewhere without explicit user authorization.
