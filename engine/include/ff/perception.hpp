#pragma once
// CPU-only OpenCV ArUco perception: synthetic frame rendering, marker detection, PnP pose, station identification, evaluation.
// All imagery is SYNTHETIC (rendered in this file); results do not describe real-camera performance.
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace ff::perception {

struct Camera {
  double fx = 600, fy = 600, cx = 320, cy = 240;
  int width = 640, height = 480;
  cv::Mat K() const { return cv::Mat((cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1)).clone(); }
};

struct Pose {
  cv::Vec3d rvec, tvec;
};

struct SceneParams {
  int markerId = 0;
  bool hasMarker = true;
  double markerSize = 0.20;                      // metres (black square side)
  double distance = 1.5;                         // metres along camera z
  double offsetX = 0, offsetY = 0;               // metres
  double yawDeg = 0, pitchDeg = 0, rollDeg = 0;  // rotation of the marker (yaw about vertical axis = viewing angle)
  double gain = 1.0, gamma = 1.0;                // lighting: out = 255 * (gain * in/255)^gamma
  double noiseSigma = 0;                         // additive Gaussian noise, grey levels
  double blurSigma = 0;                          // Gaussian blur, pixels
  std::uint64_t seed = 1;
};

struct Frame {
  cv::Mat image;
  bool hasMarker = false;
  int markerId = -1;
  Pose truth;
  std::vector<cv::Point2f> truthCorners;
};

Frame renderFrame(const SceneParams& p, const Camera& cam);

struct DetectorConfig {
  bool clahe = false;
  double markerSize = 0.20;
};

struct Detection {
  int id = -1;
  std::vector<cv::Point2f> corners;
  Pose pose;
  double reprojErrPx = 0, perimeterPx = 0;
  double confidence = 0;  // heuristic score in [0,1] (size and reprojection quality); NOT a calibrated probability
};

std::vector<Detection> detect(const cv::Mat& image, const Camera& cam, const DetectorConfig& cfg);

enum class StationType { Pickup, Dropoff, Dock, Unknown };
// Marker-id convention for the warehouse: 0-9 pickup, 10-19 dropoff, 20-29 dock, others unknown.
StationType stationFromId(int id);
const char* stationName(StationType t);

struct ConditionResult {
  std::string name;
  int frames = 0, detectedCorrect = 0, falsePositives = 0, totalDetections = 0;
  double recall = 0, precision = 0, stationAccuracy = 0;
  double medPosErrM = 0, p95PosErrM = 0, medRotErrDeg = 0, p95RotErrDeg = 0;
  double medLatencyMs = 0, p95LatencyMs = 0, meanConfTrue = 0, meanConfFalse = 0;
};

// Condition sweeps on a seeded synthetic dataset; `clahe` toggles preprocessing.
std::vector<ConditionResult> evaluate(bool clahe, int framesPerCondition, std::uint64_t seed);

}  // namespace ff::perception
