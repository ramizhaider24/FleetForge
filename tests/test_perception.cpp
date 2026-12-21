#include <gtest/gtest.h>

#include <opencv2/imgcodecs.hpp>

#include "ff/perception.hpp"
using namespace ff::perception;

TEST(Perception, DetectsRenderedMarkerWithCorrectIdAndAccuratePose) {
  Camera cam;
  SceneParams p;
  p.markerId = 12;
  p.yawDeg = 20;
  p.offsetX = 0.1;
  Frame f = renderFrame(p, cam);
  auto d = detect(f.image, cam, {});
  ASSERT_EQ(d.size(), 1u);
  EXPECT_EQ(d[0].id, 12);
  EXPECT_LT(cv::norm(d[0].pose.tvec - f.truth.tvec), 0.03);
  EXPECT_GT(d[0].confidence, 0.5);
  for (int k = 0; k < 4; ++k) EXPECT_LT(cv::norm(d[0].corners[k] - f.truthCorners[k]), 2.5);
}
TEST(Perception, NoMarkerGivesNoDetections) {
  Camera cam;
  int fp = 0;
  for (std::uint64_t s = 1; s <= 40; ++s) {
    SceneParams p;
    p.hasMarker = false;
    p.seed = s;
    p.noiseSigma = 15;
    fp += detect(renderFrame(p, cam).image, cam, {}).size();
  }
  EXPECT_EQ(fp, 0);
}
TEST(Perception, RenderingIsDeterministicPerSeed) {
  Camera cam;
  SceneParams p;
  p.noiseSigma = 10;
  p.seed = 5;
  cv::Mat a = renderFrame(p, cam).image, b = renderFrame(p, cam).image;
  EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0);
  p.seed = 6;
  EXPECT_GT(cv::norm(a, renderFrame(p, cam).image, cv::NORM_INF), 0);
}
TEST(Perception, StationMapping) {
  EXPECT_EQ(stationFromId(3), StationType::Pickup);
  EXPECT_EQ(stationFromId(15), StationType::Dropoff);
  EXPECT_EQ(stationFromId(25), StationType::Dock);
  EXPECT_EQ(stationFromId(40), StationType::Unknown);
}
TEST(Perception, NominalConditionsHaveHighRecallAndPrecision) {
  auto rs = evaluate(false, 20, 3);
  EXPECT_GE(rs[0].recall, 0.95);
  EXPECT_GE(rs[0].precision, 0.99);
  EXPECT_LT(rs[0].medPosErrM, 0.02);
  EXPECT_LT(rs[0].medRotErrDeg, 5.0);
  EXPECT_EQ(rs.back().falsePositives, 0);  // negative frames
}
TEST(Perception, DimLightIsHandledBetterWithClaheOrAtLeastNotWorse) {
  auto a = evaluate(false, 25, 4), b = evaluate(true, 25, 4);
  for (size_t i = 0; i < a.size(); ++i)
    if (a[i].name.find("dim light gain 0.1") != std::string::npos) EXPECT_GE(b[i].recall + 0.05, a[i].recall);
}

TEST(Perception, DetectionsAreAlwaysFinite) {
  Camera cam;
  for (double dist : {1.5, 3.0, 4.5, 6.0})
    for (std::uint64_t sd = 1; sd <= 8; ++sd) {
      SceneParams p;
      p.distance = dist;
      p.noiseSigma = 25;
      p.seed = sd;
      p.markerId = 3;
      for (auto& d : detect(renderFrame(p, cam).image, cam, {})) {
        EXPECT_TRUE(std::isfinite(d.confidence));
        EXPECT_TRUE(std::isfinite(cv::norm(d.pose.tvec)));
      }
    }
}
