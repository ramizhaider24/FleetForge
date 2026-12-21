#include "ff/perception.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "ff/sim.hpp"  // Rng

namespace ff::perception {
namespace {
cv::Ptr<cv::aruco::Dictionary> dict() { return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50); }

double gaussian(Rng& r) { return std::sqrt(-2 * std::log(std::max(r.uniform(), 1e-12))) * std::cos(2 * M_PI * r.uniform()); }

cv::Mat rotationFromDeg(double yaw, double pitch, double roll) {
  auto rx = [](double a) -> cv::Mat { return cv::Mat((cv::Mat_<double>(3, 3) << 1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a))).clone(); };
  auto ry = [](double a) -> cv::Mat { return cv::Mat((cv::Mat_<double>(3, 3) << std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a))).clone(); };
  auto rz = [](double a) -> cv::Mat { return cv::Mat((cv::Mat_<double>(3, 3) << std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1)).clone(); };
  const double d = M_PI / 180;
  return ry(yaw * d) * rx(pitch * d) * rz(roll * d);
}

std::vector<cv::Point3f> objectPoints(double L) {  // OpenCV aruco convention, marker frame (y up)
  return {{float(-L / 2), float(L / 2), 0}, {float(L / 2), float(L / 2), 0}, {float(L / 2), float(-L / 2), 0}, {float(-L / 2), float(-L / 2), 0}};
}

cv::Mat background(const Camera& cam, Rng& rng) {
  cv::Mat bg(cam.height, cam.width, CV_8UC1);
  double base = 120 + rng.uniform() * 80;
  for (int y = 0; y < bg.rows; ++y)
    for (int x = 0; x < bg.cols; ++x) bg.at<uchar>(y, x) = cv::saturate_cast<uchar>(base - 30.0 * y / bg.rows + 10.0 * x / bg.cols);
  for (int i = 0; i < 14; ++i) {  // rack-like rectangles (clutter that can produce false candidates)
    cv::Rect r(rng.below(cam.width - 40), rng.below(cam.height - 40), 20 + rng.below(120), 10 + rng.below(80));
    cv::rectangle(bg, r, cv::Scalar(40 + rng.below(160)), rng.uniform() < 0.5 ? cv::FILLED : 2);
  }
  return bg;
}
}  // namespace

Frame renderFrame(const SceneParams& p, const Camera& cam) {
  Rng rng(p.seed);
  Frame f;
  f.hasMarker = p.hasMarker;
  f.markerId = p.hasMarker ? p.markerId : -1;
  cv::Mat img = background(cam, rng);
  if (p.hasMarker) {
    const int N = 200, margin = 50;  // marker image + white quiet zone
    cv::Mat m;
    cv::aruco::drawMarker(dict(), p.markerId, N, m, 1);
    cv::Mat padded(N + 2 * margin, N + 2 * margin, CV_8UC1, cv::Scalar(255));
    m.copyTo(padded(cv::Rect(margin, margin, N, N)));
    cv::Mat R = rotationFromDeg(p.yawDeg, p.pitchDeg, p.rollDeg);
    cv::Mat flip = cv::Mat((cv::Mat_<double>(3, 3) << 1, 0, 0, 0, -1, 0, 0, 0, -1)).clone();  // marker y-up/z-out -> camera y-down/z-forward, un-mirrored
    cv::Mat Rt = R * flip;
    cv::Vec3d rvec;
    cv::Rodrigues(Rt, rvec);
    cv::Vec3d tvec(p.offsetX, p.offsetY, p.distance);
    f.truth = {rvec, tvec};
    double L = p.markerSize, Lq = L * (N + 2 * margin) / N;  // padded square side in metres
    std::vector<cv::Point3f> quad = {
        {float(-Lq / 2), float(Lq / 2), 0}, {float(Lq / 2), float(Lq / 2), 0}, {float(Lq / 2), float(-Lq / 2), 0}, {float(-Lq / 2), float(-Lq / 2), 0}};
    std::vector<cv::Point2f> dst, tc;
    cv::projectPoints(quad, rvec, tvec, cam.K(), cv::noArray(), dst);
    cv::projectPoints(objectPoints(L), rvec, tvec, cam.K(), cv::noArray(), f.truthCorners);
    std::vector<cv::Point2f> src = {{0, 0}, {float(N + 2 * margin), 0}, {float(N + 2 * margin), float(N + 2 * margin)}, {0, float(N + 2 * margin)}};
    cv::Mat H = cv::getPerspectiveTransform(src, dst), warped, mask;
    cv::warpPerspective(padded, warped, H, img.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::warpPerspective(cv::Mat(padded.size(), CV_8UC1, cv::Scalar(255)), mask, H, img.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
    warped.copyTo(img, mask);
  }
  // lighting, blur, noise
  cv::Mat fimg;
  img.convertTo(fimg, CV_32F, 1.0 / 255);
  cv::pow(fimg * p.gain, p.gamma, fimg);
  fimg.convertTo(img, CV_8U, 255);
  if (p.blurSigma > 0) cv::GaussianBlur(img, img, cv::Size(0, 0), p.blurSigma);
  if (p.noiseSigma > 0)
    for (int y = 0; y < img.rows; ++y)
      for (int x = 0; x < img.cols; ++x) img.at<uchar>(y, x) = cv::saturate_cast<uchar>(img.at<uchar>(y, x) + gaussian(rng) * p.noiseSigma);
  f.image = img;
  return f;
}

std::vector<Detection> detect(const cv::Mat& image, const Camera& cam, const DetectorConfig& cfg) {
  cv::Mat g = image;
  if (g.channels() == 3) cv::cvtColor(g, g, cv::COLOR_BGR2GRAY);
  if (cfg.clahe) {
    auto c = cv::createCLAHE(3.0, cv::Size(8, 8));
    cv::Mat o;
    c->apply(g, o);
    g = o;
  }
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(g, dict(), corners, ids, cv::aruco::DetectorParameters::create());
  std::vector<Detection> out;
  for (size_t i = 0; i < ids.size(); ++i) {
    Detection d;
    d.id = ids[i];
    d.corners = corners[i];
    if (!cv::solvePnP(objectPoints(cfg.markerSize), corners[i], cam.K(), cv::noArray(), d.pose.rvec, d.pose.tvec, false, cv::SOLVEPNP_IPPE_SQUARE))
      continue;  // degenerate pose: reject rather than report garbage
    std::vector<cv::Point2f> re;
    cv::projectPoints(objectPoints(cfg.markerSize), d.pose.rvec, d.pose.tvec, cam.K(), cv::noArray(), re);
    double e = 0;
    for (int k = 0; k < 4; ++k) e += cv::norm(re[k] - corners[i][k]);
    d.reprojErrPx = e / 4;
    d.perimeterPx = cv::arcLength(corners[i], true);
    d.confidence = std::min(1.0, d.perimeterPx / 120.0) * std::exp(-d.reprojErrPx / 1.5);
    if (!std::isfinite(d.confidence) || !std::isfinite(cv::norm(d.pose.tvec))) continue;  // never emit NaN poses/confidences
    out.push_back(d);
  }
  return out;
}

StationType stationFromId(int id) {
  if (id >= 0 && id < 10) return StationType::Pickup;
  if (id >= 10 && id < 20) return StationType::Dropoff;
  if (id >= 20 && id < 30) return StationType::Dock;
  return StationType::Unknown;
}
const char* stationName(StationType t) {
  switch (t) {
    case StationType::Pickup:
      return "pickup";
    case StationType::Dropoff:
      return "dropoff";
    case StationType::Dock:
      return "dock";
    default:
      return "unknown";
  }
}

namespace {
double pct(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, size_t(q * v.size()))];
}
double rotErrDeg(const Pose& a, const Pose& b) {
  cv::Mat Ra, Rb;
  cv::Rodrigues(a.rvec, Ra);
  cv::Rodrigues(b.rvec, Rb);
  double tr = cv::trace(Ra * Rb.t())[0];
  return std::acos(std::clamp((tr - 1) / 2, -1.0, 1.0)) * 180 / M_PI;
}
}  // namespace

std::vector<ConditionResult> evaluate(bool clahe, int n, std::uint64_t seed) {
  Camera cam;
  DetectorConfig dc;
  dc.clahe = clahe;
  struct Cond {
    std::string name;
    SceneParams base;
  };
  std::vector<Cond> conds;
  auto add = [&](std::string name, auto mod) {
    SceneParams p;
    mod(p);
    conds.push_back({std::move(name), p});
  };
  add("nominal (1.5 m, frontal, normal light)", [](SceneParams&) {});
  for (double d : {0.8, 3.0, 4.5, 6.0}) add("distance " + std::to_string(d).substr(0, 3) + " m", [d](SceneParams& p) { p.distance = d; });
  for (double y : {30., 60., 75.}) add("viewing angle " + std::to_string(int(y)) + " deg", [y](SceneParams& p) { p.yawDeg = y; });
  for (double g : {0.5, 0.2, 0.1})
    add("dim light gain " + std::to_string(g).substr(0, 3), [g](SceneParams& p) {
      p.gain = g;
      p.gamma = 1.0;
    });
  add("bright washout (gain 2.5)", [](SceneParams& p) { p.gain = 2.5; });
  for (double s : {10., 25., 50.}) add("noise sigma " + std::to_string(int(s)), [s](SceneParams& p) { p.noiseSigma = s; });
  for (double b : {1.5, 3.0}) add("blur sigma " + std::to_string(b).substr(0, 3), [b](SceneParams& p) { p.blurSigma = b; });
  add("no marker (negative frames)", [](SceneParams& p) { p.hasMarker = false; });
  std::vector<ConditionResult> results;
  Rng rng(seed);
  for (auto& c : conds) {
    ConditionResult r;
    r.name = c.name;
    r.frames = n;
    std::vector<double> pos, rot, lat, ct, cf;
    int stationOk = 0, stationN = 0;
    for (int i = 0; i < n; ++i) {
      SceneParams p = c.base;
      p.markerId = rng.below(30);
      p.seed = seed * 100003 + static_cast<std::uint64_t>(rng.next() % 1000000);
      p.offsetX = (rng.uniform() - 0.5) * 0.3;
      p.offsetY = (rng.uniform() - 0.5) * 0.2;
      Frame f = renderFrame(p, cam);
      auto t0 = std::chrono::steady_clock::now();
      auto dets = detect(f.image, cam, dc);
      lat.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      for (auto& d : dets) {
        ++r.totalDetections;
        if (f.hasMarker && d.id == f.markerId) {
          ++r.detectedCorrect;
          pos.push_back(cv::norm(d.pose.tvec - f.truth.tvec));
          rot.push_back(rotErrDeg(d.pose, f.truth));
          ct.push_back(d.confidence);
          ++stationN;
          if (stationFromId(d.id) == stationFromId(f.markerId)) ++stationOk;
        } else {
          ++r.falsePositives;
          cf.push_back(d.confidence);
        }
      }
    }
    int pos_frames = c.base.hasMarker ? n : 0;
    r.recall = pos_frames ? double(r.detectedCorrect) / pos_frames : 0;  // a frame can contribute at most one correct detection
    r.precision = r.totalDetections ? double(r.detectedCorrect) / r.totalDetections : 1.0;
    r.stationAccuracy = stationN ? double(stationOk) / stationN : 0;
    r.medPosErrM = pct(pos, 0.5);
    r.p95PosErrM = pct(pos, 0.95);
    r.medRotErrDeg = pct(rot, 0.5);
    r.p95RotErrDeg = pct(rot, 0.95);
    r.medLatencyMs = pct(lat, 0.5);
    r.p95LatencyMs = pct(lat, 0.95);
    for (double v : ct) r.meanConfTrue += v / ct.size();
    for (double v : cf) r.meanConfFalse += v / cf.size();
    results.push_back(r);
  }
  return results;
}

}  // namespace ff::perception
