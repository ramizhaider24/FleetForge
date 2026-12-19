# FleetForge — agent notes
- Read PROGRESS.md first. Never claim a feature not listed as verified there.
- Build/test: `./ff test`, `./ff asan`. C++20, no external deps except GoogleTest (FetchContent).
- Engine is deterministic: all randomness via `ff::Rng(seed)`; keep sim free of wall-clock dependence (planning timers are metrics only).
- No paid services, no publishing/pushing without explicit user authorization. Disclose AI-assisted development.
- Update PROGRESS.md and commit at each milestone.
