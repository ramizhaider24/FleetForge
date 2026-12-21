// Runs localization experiments; one JSON line per (noise, lidar, seed).
#include <cstdio>
#include <string>

#include "ff/localization.hpp"
int main(int argc, char** argv) {
  int s0 = argc > 1 ? std::atoi(argv[1]) : 1, s1 = argc > 2 ? std::atoi(argv[2]) : 5;
  double infl = argc > 3 ? std::atof(argv[3]) : 2.5;
  bool unmapped = argc > 4 && std::atoi(argv[4]);
  for (const ff::NoiseLevel* nl : {&ff::kNoiseLow, &ff::kNoiseMedium, &ff::kNoiseHigh})
    for (int lidar = 0; lidar < 2; ++lidar)
      for (int s = s0; s <= s1; ++s) {
        ff::LocConfig c;
        c.seed = s;
        c.noise = *nl;
        c.useLidar = lidar;
        c.ekfInflation = infl;
        c.unmappedObstacles = unmapped;
        auto r = ff::runLocalization(c);
        std::printf(
            "{\"noise\":\"%s\",\"lidar\":%d,\"seed\":%d,\"finished\":%d,\"seconds\":%.1f,\"rmseRawPos\":%.4f,\"rmseFusedPos\":%.4f,"
            "\"rmseRawYaw\":%.4f,\"rmseFusedYaw\":%.4f,\"maxRawPos\":%.3f,\"maxFusedPos\":%.3f,\"finalRawPos\":%.3f,\"finalFusedPos\":%.3f,"
            "\"meanNees\":%.2f,\"lidarUpdates\":%d,\"lidarRejected\":%d,\"truthInObstacle\":%d}\n",
            nl->name, lidar, s, r.finished, r.seconds, r.rmseRawPos, r.rmseFusedPos, r.rmseRawYaw, r.rmseFusedYaw, r.maxRawPos, r.maxFusedPos, r.finalRawPos,
            r.finalFusedPos, r.meanNees, r.lidarUpdates, r.lidarRejected, r.truthInObstacle);
      }
}
