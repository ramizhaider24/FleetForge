#pragma once
// Continuous motion layer on top of the grid simulation: each robot is a differential-drive unicycle (acceleration-limited) that tracks the
// grid simulation's reference trajectory with a Kanayama tracking controller, while simulated odometry/gyro/LiDAR feed a per-robot EKF.
// The grid simulation stays authoritative for task/planning state; this layer reports how well a kinematic robot could follow it.
// SIMULATION ONLY. Robot footprint/collision in continuous space is NOT enforced; only measured (min separation, cell violations).
#include <algorithm>
#include <cmath>
#include <vector>

#include "ff/control.hpp"
#include "ff/localization.hpp"
#include "ff/sim.hpp"

namespace ff {

enum class ControllerKind { Kanayama, Pid };

struct MotionConfig {
  ControllerKind controller = ControllerKind::Kanayama;  // Pid: along-track PID (speed) + heading PID with cross-track steering (reuses ff::Pid)
  double secondsPerTick = 1.0, dt = 0.05, cellSize = 1.0;
  Limits lim{1.5, 3.0, 2.5, 8.0, 4.0};
  bool useSensors = true;  // simulated odometry/gyro/LiDAR + EKF; the controller then feeds back the ESTIMATE
  NoiseLevel noise = kNoiseLow;
  double ekfInflation = 2.5, lidarPeriod = 0.2, maxRange = 10;
  int lidarBeams = 12;
  std::uint64_t seed = 1;
  double robotRadius = 0.25;      // for the separation-violation metric only (not enforced)
  std::size_t trailLength = 400;  // samples kept per robot for visualization
};

struct MotionRobot {
  Pose truth;
  Pose raw;  // wheel-odometry dead reckoning
  PoseEkf ekf;
  Pid pidV{2.0, 0.2, 0.0, -3.0, 3.0, 1.0}, pidW{3.0, 0.1, 0.1, -6.0, 6.0, 1.0};
  Cell prevCell, curCell;
  double refTheta = 0, gyroBias = 0;
  double trackSum = 0, trackMax = 0, locSum = 0, locMax = 0, rawSum = 0;
  long samples = 0, blockedSamples = 0;
  std::vector<Point> actualTrail, refTrail;
  MotionRobot(const Pose& p, const NoiseLevel& n, double infl) : truth(p), raw(p), ekf(p, n, infl) {}
};

struct MotionSummary {
  double meanTrackErr = 0, maxTrackErr = 0, meanLocErr = 0, maxLocErr = 0, meanRawOdoErr = 0;
  double minSeparation = 1e9, blockedFraction = 0;
  double separationViolationFraction = 0;  // fraction of substeps where some pair of robot centres was closer than 2*radius
};

class MotionLayer {
 public:
  MotionLayer(const Simulation& sim, MotionConfig cfg) : cfg_(cfg), rng_(cfg.seed) {
    for (const auto& r : sim.robots()) {
      Pose p{center(r.pos).x, center(r.pos).y, 0, 0, 0};
      robots_.emplace_back(p, cfg_.noise, cfg_.ekfInflation);
      robots_.back().prevCell = robots_.back().curCell = r.pos;
      robots_.back().gyroBias = cfg_.noise.imuBias0 * (rng_.uniform() < 0.5 ? -1 : 1);
    }
  }

  // Call once after each Simulation::step(). Integrates one tick of continuous motion.
  void advance(const Simulation& sim) {
    beginTick(sim);
    const int steps = substepsPerTick();
    for (int k = 0; k < steps; ++k) integrate(sim, k);
  }
  // Fine-grained API (used by the ROS bridge to publish between substeps): beginTick() after each Simulation::step(), then integrate(k) for k =
  // 0..substepsPerTick()-1.
  void beginTick(const Simulation& sim) {
    for (size_t i = 0; i < robots_.size(); ++i) {
      robots_[i].prevCell = robots_[i].curCell;
      robots_[i].curCell = sim.robots()[i].pos;
    }
  }
  int substepsPerTick() const { return std::max(1, static_cast<int>(std::lround(cfg_.secondsPerTick / cfg_.dt))); }
  void integrate(const Simulation& sim, int k) {
    double s = double(k + 1) / substepsPerTick();
    for (auto& m : robots_) substep(m, s, sim.grid());
    ++subSteps_;
    sampleSeparation();
  }
  const MotionConfig& config() const { return cfg_; }

  const std::vector<MotionRobot>& robots() const { return robots_; }
  Point center(Cell c) const { return {(c.x + 0.5) * cfg_.cellSize, (c.y + 0.5) * cfg_.cellSize}; }
  MotionSummary summary() const {
    MotionSummary s;
    long n = 0, blocked = 0;
    for (auto& m : robots_) {
      s.meanTrackErr += m.trackSum;
      s.meanLocErr += m.locSum;
      s.meanRawOdoErr += m.rawSum;
      s.maxTrackErr = std::max(s.maxTrackErr, m.trackMax);
      s.maxLocErr = std::max(s.maxLocErr, m.locMax);
      n += m.samples;
      blocked += m.blockedSamples;
    }
    if (n) {
      s.meanTrackErr /= n;
      s.meanLocErr /= n;
      s.meanRawOdoErr /= n;
      s.blockedFraction = double(blocked) / n;
    }
    s.minSeparation = minSep_;
    s.separationViolationFraction = subSteps_ ? double(violations_) / subSteps_ : 0;
    return s;
  }

 private:
  void substep(MotionRobot& m, double s, const Grid& grid) {
    Point a = center(m.prevCell), b = center(m.curCell);
    Point ref{a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s};
    double segLen = std::hypot(b.x - a.x, b.y - a.y), vr = segLen / cfg_.secondsPerTick;
    if (segLen > 1e-9) m.refTheta = std::atan2(b.y - a.y, b.x - a.x);
    Pose est = cfg_.useSensors ? m.ekf.pose() : m.truth;
    double dx = ref.x - est.x, dy = ref.y - est.y;
    double ex = std::cos(est.theta) * dx + std::sin(est.theta) * dy, ey = -std::sin(est.theta) * dx + std::cos(est.theta) * dy;
    double eth = wrapAngle(m.refTheta - est.theta);
    double v, w;
    if (cfg_.controller == ControllerKind::Pid) {
      const double headingErr = wrapAngle(eth + std::atan2(ey, 0.8));
      v = vr * std::max(0.0, std::cos(eth)) + m.pidV.update(ex, cfg_.dt);
      w = m.pidW.update(vr > 1e-9 ? headingErr : 0.0, cfg_.dt);
    } else if (vr > 1e-9) {
      v = vr * std::cos(eth) + 2.0 * ex;
      w = vr * (6.0 * ey + 3.0 * std::sin(eth)) + 2.0 * eth;
    } else {
      v = 2.0 * ex;
      w = 0;
    }  // parked: hold position
    Pose before = m.truth;
    (void)before;
    stepKinematics(m.truth, v, w, cfg_.lim, cfg_.dt);
    if (cfg_.useSensors) {
      const NoiseLevel& N = cfg_.noise;
      double vOdo = m.truth.v * (1 + N.odoScaleErr) + gauss(rng_) * N.odoSigV;
      double wOdo = m.truth.w + N.odoBiasW + gauss(rng_) * N.odoSigW;
      m.gyroBias += gauss(rng_) * N.imuBiasWalk * std::sqrt(cfg_.dt);
      double wImu = m.truth.w + m.gyroBias + gauss(rng_) * N.imuSigW;
      double mid = m.raw.theta + 0.5 * wOdo * cfg_.dt;
      m.raw.x += vOdo * std::cos(mid) * cfg_.dt;
      m.raw.y += vOdo * std::sin(mid) * cfg_.dt;
      m.raw.theta = wrapAngle(m.raw.theta + wOdo * cfg_.dt);
      m.ekf.predict(vOdo, wImu, cfg_.dt);
      if (subSteps_ % std::max(1L, std::lround(cfg_.lidarPeriod / cfg_.dt)) == 0) {
        std::vector<double> z(cfg_.lidarBeams);
        for (int bI = 0; bI < cfg_.lidarBeams; ++bI) {
          z[bI] =
              raycast(grid, cfg_.cellSize, m.truth.x, m.truth.y, m.truth.theta + 2 * M_PI * bI / cfg_.lidarBeams, cfg_.maxRange) + gauss(rng_) * N.lidarSigR;
          if (rng_.uniform() < N.lidarOutlierProb) z[bI] = rng_.uniform() * cfg_.maxRange;
        }
        m.ekf.updateLidar(z, grid, cfg_.cellSize, cfg_.maxRange);
      }
      Pose e = m.ekf.pose();
      double le = std::hypot(e.x - m.truth.x, e.y - m.truth.y);
      m.locSum += le;
      m.locMax = std::max(m.locMax, le);
      m.rawSum += std::hypot(m.raw.x - m.truth.x, m.raw.y - m.truth.y);
    }
    double te = std::hypot(ref.x - m.truth.x, ref.y - m.truth.y);
    m.trackSum += te;
    m.trackMax = std::max(m.trackMax, te);
    ++m.samples;
    if (grid.blocked({static_cast<int>(std::floor(m.truth.x / cfg_.cellSize)), static_cast<int>(std::floor(m.truth.y / cfg_.cellSize))})) ++m.blockedSamples;
    if (subSteps_ % 4 == 0) {
      m.actualTrail.push_back({m.truth.x, m.truth.y});
      m.refTrail.push_back(ref);
      if (m.actualTrail.size() > cfg_.trailLength) {
        m.actualTrail.erase(m.actualTrail.begin());
        m.refTrail.erase(m.refTrail.begin());
      }
    }
  }
  void sampleSeparation() {
    bool viol = false;
    for (size_t i = 0; i < robots_.size(); ++i)
      for (size_t j = i + 1; j < robots_.size(); ++j) {
        double d = std::hypot(robots_[i].truth.x - robots_[j].truth.x, robots_[i].truth.y - robots_[j].truth.y);
        minSep_ = std::min(minSep_, d);
        if (d < 2 * cfg_.robotRadius) viol = true;
      }
    if (viol) ++violations_;
  }
  MotionConfig cfg_;
  Rng rng_;
  std::vector<MotionRobot> robots_;
  long subSteps_ = 0;
  double minSep_ = 1e9;
  long violations_ = 0;
};

}  // namespace ff
