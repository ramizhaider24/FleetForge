#include <cstdio>
#include <cstdlib>

#include "ff/perception.hpp"
int main(int argc, char** argv) {
  int n = argc > 1 ? std::atoi(argv[1]) : 60;
  std::printf("# Synthetic ArUco evaluation (DICT_4X4_50, %d frames/condition, 640x480, f=600px, 20 cm marker). SYNTHETIC IMAGERY ONLY.\n", n);
  for (bool clahe : {false, true}) {
    std::printf(
        "\n## Preprocessing: %s\n\n| condition | recall | precision | station acc. | median pos err (cm) | p95 pos err (cm) | median rot err (deg) | p95 rot "
        "err (deg) | median latency (ms) | p95 latency (ms) | mean conf (true / false) |\n|---|---|---|---|---|---|---|---|---|---|---|\n",
        clahe ? "CLAHE contrast normalization" : "none");
    for (auto& r : ff::perception::evaluate(clahe, n, 7))
      std::printf("| %s | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f / %.2f |\n", r.name.c_str(), r.recall, r.precision,
                  r.stationAccuracy, 100 * r.medPosErrM, 100 * r.p95PosErrM, r.medRotErrDeg, r.p95RotErrDeg, r.medLatencyMs, r.p95LatencyMs, r.meanConfTrue,
                  r.meanConfFalse);
  }
}
