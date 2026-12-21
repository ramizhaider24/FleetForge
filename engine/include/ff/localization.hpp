#pragma once
// Simulated wheel odometry / IMU / LiDAR and an EKF for localization on a KNOWN map (not SLAM).
// Simulation only; synthetic noise models, no real sensor data.
#include <cmath>
#include <vector>

#include "ff/control.hpp"
#include "ff/grid.hpp"
#include "ff/sim.hpp"

namespace ff {

// ---- minimal dense matrix ----
struct Mat {
  int r = 0, c = 0;
  std::vector<double> d;
  Mat() = default;
  Mat(int r_, int c_, double v = 0) : r(r_), c(c_), d(static_cast<size_t>(r_) * c_, v) {}
  static Mat identity(int n) {
    Mat m(n, n);
    for (int i = 0; i < n; ++i) m(i, i) = 1;
    return m;
  }
  double& operator()(int i, int j) { return d[static_cast<size_t>(i) * c + j]; }
  double operator()(int i, int j) const { return d[static_cast<size_t>(i) * c + j]; }
  Mat T() const {
    Mat t(c, r);
    for (int i = 0; i < r; ++i)
      for (int j = 0; j < c; ++j) t(j, i) = (*this)(i, j);
    return t;
  }
  friend Mat operator*(const Mat& a, const Mat& b) {
    Mat o(a.r, b.c);
    for (int i = 0; i < a.r; ++i)
      for (int k = 0; k < a.c; ++k) {
        double v = a(i, k);
        for (int j = 0; j < b.c; ++j) o(i, j) += v * b(k, j);
      }
    return o;
  }
  friend Mat operator+(const Mat& a, const Mat& b) {
    Mat o = a;
    for (size_t i = 0; i < o.d.size(); ++i) o.d[i] += b.d[i];
    return o;
  }
  friend Mat operator-(const Mat& a, const Mat& b) {
    Mat o = a;
    for (size_t i = 0; i < o.d.size(); ++i) o.d[i] -= b.d[i];
    return o;
  }
  // Gauss-Jordan with partial pivoting; returns identity-sized zero matrix if singular.
  Mat inverse(bool* ok = nullptr) const;
};

double gauss(Rng& rng);  // standard normal (Box-Muller)

struct NoiseLevel {
  const char* name;
  double odoSigV, odoSigW, odoScaleErr, odoBiasW;  // wheel odometry: noise, fixed scale error on v, fixed w bias
  double imuSigW, imuBias0, imuBiasWalk;           // gyro: white noise, initial bias, bias random walk (rad/s/sqrt(s))
  double lidarSigR, lidarOutlierProb;              // range noise (m), probability a beam returns garbage
};
extern const NoiseLevel kNoiseLow, kNoiseMedium, kNoiseHigh;

// Exact grid raycast (Amanatides-Woo DDA). Cell size in metres. Out-of-bounds counts as blocked.
double raycast(const Grid& g, double cellSize, double x, double y, double angle, double maxRange);

// EKF state [x, y, theta, gyro bias, odometry scale error]; predict from odometry v + gyro w, update from LiDAR ranges on a known map.
class PoseEkf {
 public:
  static constexpr int NS = 5;
  Mat x{NS, 1}, P{NS, NS};
  double sigV = 0, sigW = 0, sigBias = 0, R = 0;
  PoseEkf(const Pose& init, const NoiseLevel& noise, double inflation, double posSigma = 0.05, double yawSigma = 0.02);
  void predict(double vOdo, double wGyro, double dt);
  // z[b] = measured range of beam b at body angle 2*pi*b/z.size(). Returns the number of beams rejected by the innovation gate.
  int updateLidar(const std::vector<double>& z, const Grid& map, double cellSize, double maxRange);
  Pose pose() const { return Pose{x(0, 0), x(1, 0), x(2, 0), 0, 0}; }
};

struct LocConfig {
  std::uint64_t seed = 1;
  NoiseLevel noise = kNoiseMedium;
  bool useLidar = true;
  double dt = 0.01, lidarPeriod = 0.1, maxRange = 10;
  int beams = 12;
  double cellSize = 1.0;
  double initPosSigma = 0.05, initYawSigma = 0.02;
  bool unmappedObstacles = false;  // world contains obstacles absent from the EKF's map (model mismatch)
  double ekfInflation = 2.5;       // EKF noise = model sigma × inflation (tuned on seeds 100-102; reported on seeds 1-5)
};

struct LocResult {
  bool finished = false;
  double seconds = 0;
  double rmseRawPos = 0, rmseFusedPos = 0, rmseRawYaw = 0, rmseFusedYaw = 0;
  double maxRawPos = 0, maxFusedPos = 0, finalRawPos = 0, finalFusedPos = 0;
  double meanNees = 0;  // average normalized estimation error squared (pose), ideal ≈ 3
  int lidarUpdates = 0, lidarRejected = 0;
  bool truthInObstacle = false;
  std::vector<Pose> truth, raw, fused;  // sampled once per lidar period for visualization
};

std::vector<Point> warehouseLoopRoute(const Grid& g, double cellSize);
LocResult runLocalization(const LocConfig& cfg);

}  // namespace ff
