# ArUco perception (OpenCV)

Code: `engine/src/perception.cpp`, eval `apps/ff_perception_eval.cpp`, results `results/perception_eval.md`. Built only when OpenCV with `aruco` is found (the Docker image has OpenCV 4.5.4; native macOS does not — `brew install opencv` failed on this machine).

All frames are **synthetic**: a rendered `DICT_4X4_50` marker with perspective, lighting, blur and Gaussian noise over a cluttered background. No real camera images were used and no physical-robot validation exists.
Detection uses `cv::aruco::detectMarkers`, pose uses `solvePnP(IPPE_SQUARE)`; a degenerate PnP result or non-finite confidence is rejected (a NaN confidence was found in the first evaluation and fixed; test `Perception.DetectionsAreAlwaysFinite`).
Station mapping: ids 0-9 pickup, 10-19 dropoff, 20-29 dock.

Findings (see results file for tables): recall ≈ 1.0 in most conditions, lower at 75° viewing angle (0.88-0.90) and σ=50 noise (0.85; CLAHE helps at moderate noise); zero false positives on marker-free frames; position error grows with distance (1.9 cm at 1.5 m, 31.6 cm at 6 m — a systematic error, not just noise); p95 rotation error 9-15° (IPPE planar ambiguity). Latency ≈ 2.4 ms/frame on the container CPU.
The "dim light" sweep is a linear gain without added noise — a weak stress test.
