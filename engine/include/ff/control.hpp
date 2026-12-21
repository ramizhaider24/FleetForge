#pragma once
// Simulated differential-drive kinematics and PID motion control.
// Simulation only: no hardware, no wheel slip/dynamics (kinematic model with acceleration limits).
#include <algorithm>
#include <cmath>
#include <vector>

namespace ff {

inline double wrapAngle(double a) {
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  return a;
}

struct Pid {
  double kp = 1, ki = 0, kd = 0, outMin = -1e9, outMax = 1e9, iMax = 1e9;
  double integral = 0, prevErr = 0;
  bool first = true;
  double update(double err, double dt) {
    integral = std::clamp(integral + err * dt, -iMax, iMax);
    double d = first ? 0 : (err - prevErr) / dt;
    first = false;
    prevErr = err;
    double u = kp * err + ki * integral + kd * d;
    double sat = std::clamp(u, outMin, outMax);
    if (sat != u && ((u > 0) == (err > 0))) integral -= err * dt;  // anti-windup (conditional integration)
    return sat;
  }
  void reset() {
    integral = prevErr = 0;
    first = true;
  }
};

struct Limits {
  double maxV = 1.5, maxW = 2.5;          // m/s, rad/s
  double maxAccel = 1.0, maxAlpha = 4.0;  // m/s^2, rad/s^2
  double maxBrake = 3.0;                  // emergency deceleration, m/s^2
};

struct Pose {
  double x = 0, y = 0, theta = 0, v = 0, w = 0;
};

// Applies acceleration-limited velocity commands, then integrates unicycle kinematics (midpoint heading).
inline void stepKinematics(Pose& p, double vCmd, double wCmd, const Limits& L, double dt, bool brake = false) {
  double aMax = brake ? L.maxBrake : L.maxAccel, alMax = brake ? L.maxBrake * 4 : L.maxAlpha;
  vCmd = std::clamp(vCmd, -L.maxV, L.maxV);
  wCmd = std::clamp(wCmd, -L.maxW, L.maxW);
  p.v += std::clamp(vCmd - p.v, -aMax * dt, aMax * dt);
  p.w += std::clamp(wCmd - p.w, -alMax * dt, alMax * dt);
  double mid = p.theta + 0.5 * p.w * dt;
  p.x += p.v * std::cos(mid) * dt;
  p.y += p.v * std::sin(mid) * dt;
  p.theta = wrapAngle(p.theta + p.w * dt);
}

struct Point {
  double x, y;
};

struct ControllerConfig {
  Pid linear{1.5, 0.0, 0.0, -1.5, 1.5, 1.0};
  Pid angular{3.0, 0.0, 0.1, -2.5, 2.5, 1.0};
  double waypointTol = 0.15, goalTol = 0.05;
};

// Waypoint follower: heading PID drives w; distance PID drives v scaled by heading alignment.
class WaypointFollower {
 public:
  WaypointFollower(std::vector<Point> path, ControllerConfig cfg, Limits lim) : path_(std::move(path)), cfg_(cfg), lim_(lim) {}
  bool done() const { return done_; }
  void emergencyStop() { estop_ = true; }
  void clearEmergencyStop() { estop_ = false; }
  // Returns (v, w) command; call stepKinematics with it.
  std::pair<double, double> command(const Pose& p, double dt) {
    if (estop_ || done_ || idx_ >= path_.size()) return {0, 0};
    for (;;) {
      double d = std::hypot(path_[idx_].x - p.x, path_[idx_].y - p.y);
      bool last = idx_ + 1 == path_.size();
      if (d < (last ? cfg_.goalTol : cfg_.waypointTol)) {
        if (last) {
          done_ = true;
          return {0, 0};
        }
        ++idx_;
        continue;
      }
      double eth = wrapAngle(std::atan2(path_[idx_].y - p.y, path_[idx_].x - p.x) - p.theta);
      double w = cfg_.angular.update(eth, dt);
      // Speed limited by what braking at maxAccel allows at the final goal (v <= sqrt(2 a d)), and by heading alignment.
      double vCap = last ? std::sqrt(2 * lim_.maxAccel * 0.8 * d) : lim_.maxV;
      double v = std::min(cfg_.linear.update(d, dt), vCap) * std::max(0.0, std::cos(eth));
      return {v, w};
    }
  }

 private:
  std::vector<Point> path_;
  ControllerConfig cfg_;
  Limits lim_;
  std::size_t idx_ = 0;
  bool done_ = false, estop_ = false;
};

struct StepMetrics {
  double overshootPct = 0, settlingTime = -1, steadyStateError = 0;
  bool stable = true;
};

// y sampled every dt, response to a step from y[0] to `target`. Settling = last time outside +-band*|target - y0|.
inline StepMetrics analyzeStep(const std::vector<double>& y, double target, double dt, double band = 0.02) {
  StepMetrics m;
  double y0 = y.front(), span = target - y0, peak = y0;
  for (double v : y) {
    if (!std::isfinite(v)) m.stable = false;
    peak = span >= 0 ? std::max(peak, v) : std::min(peak, v);
  }
  m.overshootPct = std::max(0.0, (peak - target) / span * 100.0);
  int lastOut = -1;
  for (int i = 0; i < static_cast<int>(y.size()); ++i)
    if (std::fabs(y[i] - target) > band * std::fabs(span)) lastOut = i;
  m.settlingTime = lastOut + 1 >= static_cast<int>(y.size()) ? -1 : (lastOut + 1) * dt;
  m.steadyStateError = std::fabs(y.back() - target);
  return m;
}

// Distance from p to the polyline (cross-track error against the planned path).
inline double crossTrack(const std::vector<Point>& poly, double x, double y) {
  double best = 1e18;
  for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
    double ax = poly[i].x, ay = poly[i].y, bx = poly[i + 1].x, by = poly[i + 1].y;
    double dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
    double t = L2 > 0 ? std::clamp(((x - ax) * dx + (y - ay) * dy) / L2, 0.0, 1.0) : 0;
    best = std::min(best, std::hypot(x - (ax + t * dx), y - (ay + t * dy)));
  }
  return best;
}

}  // namespace ff
