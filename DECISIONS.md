# Decisions
1. **C++ engine behind a JSON-lines subprocess**, not pybind/protobuf: keeps the engine authoritative and crash-isolated; ~1 ms round trip is irrelevant at ≤200 ticks/s. Protobuf not justified.
2. **Prioritized planning as default, CBS optional**: measured CBS 100-200× slower in-sim for no throughput gain.
3. **Grid sim + separate continuous MotionLayer** instead of physics in the planner: planners stay deterministic and fast; continuous effects (lag, EKF drift) are measured on top.
4. **Known-map EKF, not SLAM**: honest scope for a student project; noise is synthetic.
5. **OpenCV/ROS in Docker only**: Homebrew OpenCV has no bottle for this macOS; ROS 2 Humble needs Ubuntu 22.04. Native builds skip perception.
6. **Heuristic wait-for deadlock detector + two-level recovery** (priority inversion, then order release); chosen over full cycle analysis of the reservation table for simplicity. Documented as heuristic.
7. **Bounded space-time horizon and failure backoff** after profiling showed unreachable goals dominating planning time.
8. **Exclusive-pickup rule off by default** after it was shown to cause the fleet-saturation collapse (docs/SATURATION.md).
9. **Static showcase is a recorded replay** and says so; the live app needs the backend.
10. **Plain-JSON, dependency-light UI** (React + Canvas, no UI framework) to keep builds small and tests simple.
