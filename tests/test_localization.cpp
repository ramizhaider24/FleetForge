#include <gtest/gtest.h>

#include "ff/localization.hpp"
using namespace ff;

TEST(Mat, InverseTimesOriginalIsIdentity) {
  Rng rng(3);
  for (int it = 0; it < 50; ++it) {
    Mat a(4, 4);
    for (auto& v : a.d) v = rng.uniform() * 2 - 1;
    for (int i = 0; i < 4; ++i) a(i, i) += 3;  // well-conditioned
    bool ok;
    Mat p = a * a.inverse(&ok);
    ASSERT_TRUE(ok);
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) EXPECT_NEAR(p(i, j), i == j, 1e-9);
  }
  Mat sing(2, 2);
  bool ok = true;
  sing.inverse(&ok);
  EXPECT_FALSE(ok);
}
TEST(Raycast, ExactDistancesOnKnownGrid) {
  Grid g(10, 10);
  g.setBlocked({5, 2});
  EXPECT_NEAR(raycast(g, 1.0, 0.5, 2.5, 0, 20), 4.5, 1e-9);         // +x to block face at x=5
  EXPECT_NEAR(raycast(g, 1.0, 3.0, 2.5, M_PI, 20), 3.0, 1e-9);      // -x to map edge
  EXPECT_NEAR(raycast(g, 1.0, 2.5, 2.5, M_PI / 2, 20), 7.5, 1e-9);  // +y to map edge
  EXPECT_NEAR(raycast(g, 1.0, 0.5, 0.5, M_PI / 4, 20), 9.5 * std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(raycast(g, 2.0, 1.0, 1.0, 0, 3.0), 3.0, 1e-9);  // max range clamp (cell 2 m, nothing within 3 m)
}
class LocNoise : public ::testing::TestWithParam<int> {};
static const NoiseLevel& level(int i) { return i == 0 ? kNoiseLow : i == 1 ? kNoiseMedium : kNoiseHigh; }

TEST_P(LocNoise, LidarEkfBeatsRawOdometryByAnOrderOfMagnitude) {
  for (std::uint64_t seed = 1; seed <= 2; ++seed) {
    LocConfig c;
    c.seed = seed;
    c.noise = level(GetParam());
    LocResult r = runLocalization(c);
    ASSERT_TRUE(r.finished);
    EXPECT_FALSE(r.truthInObstacle);
    EXPECT_LT(r.rmseFusedPos, 0.1);
    EXPECT_LT(r.rmseFusedPos * 10, r.rmseRawPos);
    EXPECT_LT(r.rmseFusedYaw, 0.05);
    EXPECT_LT(r.meanNees, 100);  // not a consistency claim: measured NEES is above the ideal 3 (see docs/LOCALIZATION.md)
  }
}
INSTANTIATE_TEST_SUITE_P(Levels, LocNoise, ::testing::Values(0, 1, 2));

TEST(Loc, WithoutLidarFusionIsNotMagic) {
  // Gyro bias is unobservable without an absolute reference; the filter must stay finite but is allowed to be worse than raw odometry.
  LocConfig c;
  c.useLidar = false;
  LocResult r = runLocalization(c);
  EXPECT_TRUE(std::isfinite(r.rmseFusedPos));
  EXPECT_EQ(r.lidarUpdates, 0);
}
TEST(Loc, DeterministicPerSeed) {
  LocConfig c;
  c.seed = 7;
  LocResult a = runLocalization(c), b = runLocalization(c);
  EXPECT_EQ(a.rmseFusedPos, b.rmseFusedPos);
  EXPECT_EQ(a.rmseRawPos, b.rmseRawPos);
  c.seed = 8;
  EXPECT_NE(runLocalization(c).rmseRawPos, a.rmseRawPos);
}
TEST(Loc, UnmappedObstaclesAreGatedNotCatastrophic) {
  LocConfig c;
  c.unmappedObstacles = true;
  c.noise = kNoiseHigh;
  LocResult r = runLocalization(c);
  EXPECT_TRUE(r.finished);
  EXPECT_LT(r.rmseFusedPos, 0.2);
  EXPECT_GT(r.lidarRejected, 0);
}
