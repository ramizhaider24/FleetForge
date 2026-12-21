#include "ff/localization.hpp"

#include <algorithm>

namespace ff {

const NoiseLevel kNoiseLow{"low", 0.01, 0.01, 0.005, 0.002, 0.005, 0.005, 0.0005, 0.03, 0.01};
const NoiseLevel kNoiseMedium{"medium", 0.03, 0.03, 0.02, 0.01, 0.01, 0.01, 0.002, 0.05, 0.02};
const NoiseLevel kNoiseHigh{"high", 0.06, 0.06, 0.04, 0.02, 0.02, 0.02, 0.005, 0.10, 0.05};

double gauss(Rng& rng) {
  double u1 = std::max(rng.uniform(), 1e-12), u2 = rng.uniform();
  return std::sqrt(-2 * std::log(u1)) * std::cos(2 * M_PI * u2);
}

Mat Mat::inverse(bool* ok) const {
  const int n = r;
  Mat a = *this, inv = identity(n);
  for (int col = 0; col < n; ++col) {
    int piv = col;
    for (int i = col + 1; i < n; ++i)
      if (std::fabs(a(i, col)) > std::fabs(a(piv, col))) piv = i;
    if (std::fabs(a(piv, col)) < 1e-14) {
      if (ok) *ok = false;
      return Mat(n, n);
    }
    for (int j = 0; j < n; ++j) {
      std::swap(a(col, j), a(piv, j));
      std::swap(inv(col, j), inv(piv, j));
    }
    double p = a(col, col);
    for (int j = 0; j < n; ++j) {
      a(col, j) /= p;
      inv(col, j) /= p;
    }
    for (int i = 0; i < n; ++i)
      if (i != col) {
        double f = a(i, col);
        if (f == 0) continue;
        for (int j = 0; j < n; ++j) {
          a(i, j) -= f * a(col, j);
          inv(i, j) -= f * inv(col, j);
        }
      }
  }
  if (ok) *ok = true;
  return inv;
}

double raycast(const Grid& g, double cs, double x, double y, double ang, double maxRange) {
  double dx = std::cos(ang), dy = std::sin(ang);
  int cx = static_cast<int>(std::floor(x / cs)), cy = static_cast<int>(std::floor(y / cs));
  if (g.blocked({cx, cy})) return 0;
  int sx = dx > 0 ? 1 : -1, sy = dy > 0 ? 1 : -1;
  double tDx = std::fabs(dx) < 1e-12 ? 1e18 : cs / std::fabs(dx), tDy = std::fabs(dy) < 1e-12 ? 1e18 : cs / std::fabs(dy);
  double nextX = (dx > 0 ? (cx + 1) * cs : cx * cs), nextY = (dy > 0 ? (cy + 1) * cs : cy * cs);
  double tMx = std::fabs(dx) < 1e-12 ? 1e18 : (nextX - x) / dx, tMy = std::fabs(dy) < 1e-12 ? 1e18 : (nextY - y) / dy;
  for (;;) {
    double t;
    if (tMx < tMy) {
      t = tMx;
      cx += sx;
      tMx += tDx;
    } else {
      t = tMy;
      cy += sy;
      tMy += tDy;
    }
    if (t >= maxRange) return maxRange;
    if (g.blocked({cx, cy})) return t;
  }
}

std::vector<Point> warehouseLoopRoute(const Grid& g, double cs) {
  const int W = g.width() - 1, H = g.height() - 1, mid = 9;
  std::vector<Cell> cells{{0, H}, {W, H}, {W, mid}, {0, mid}, {0, 0}, {W, 0}};
  std::vector<Point> p;
  p.reserve(cells.size());
  for (Cell c : cells) p.push_back({(c.x + 0.5) * cs, (c.y + 0.5) * cs});
  return p;
}

PoseEkf::PoseEkf(const Pose& init, const NoiseLevel& N, double inflation, double posSigma, double yawSigma) {
  x(0, 0) = init.x;
  x(1, 0) = init.y;
  x(2, 0) = init.theta;
  P(0, 0) = P(1, 1) = posSigma * posSigma;
  P(2, 2) = yawSigma * yawSigma;
  P(3, 3) = std::pow(0.03, 2);
  P(4, 4) = std::pow(0.05, 2);
  sigV = N.odoSigV * inflation;
  sigW = N.imuSigW * inflation;
  sigBias = std::max(N.imuBiasWalk * inflation, 1e-4);
  R = std::pow(N.lidarSigR * inflation, 2);
}

void PoseEkf::predict(double v, double wImu, double dt) {
  double w = wImu - x(3, 0), th = x(2, 0), mid = th + 0.5 * w * dt;
  double vEff = v / (1 + x(4, 0)), dvds = -v / std::pow(1 + x(4, 0), 2);
  x(0, 0) += vEff * std::cos(mid) * dt;
  x(1, 0) += vEff * std::sin(mid) * dt;
  x(2, 0) = wrapAngle(th + w * dt);
  Mat F = Mat::identity(NS);
  F(0, 2) = -vEff * std::sin(mid) * dt;
  F(1, 2) = vEff * std::cos(mid) * dt;
  F(2, 3) = -dt;
  F(0, 4) = dvds * std::cos(mid) * dt;
  F(1, 4) = dvds * std::sin(mid) * dt;
  Mat Q(NS, NS);
  Q(0, 0) = Q(1, 1) = std::pow(sigV * dt, 2) + 1e-8;
  Q(2, 2) = std::pow(sigW * dt, 2) + 1e-10;
  Q(3, 3) = sigBias * sigBias * dt + 1e-12;
  Q(4, 4) = 1e-8 * dt;
  P = F * P * F.T() + Q;
}

int PoseEkf::updateLidar(const std::vector<double>& z, const Grid& map, double cs, double maxRange) {
  int rejected = 0;
  const int beams = static_cast<int>(z.size());
  for (int b = 0; b < beams; ++b) {
    double off = 2 * M_PI * b / beams;
    double ex = x(0, 0), ey = x(1, 0), eth = x(2, 0);
    double h = raycast(map, cs, ex, ey, eth + off, maxRange);
    if (h >= maxRange - 1e-9 || h < 1e-6) continue;  // no usable return in the model
    const double e = 0.02;
    Mat H(1, NS);
    H(0, 0) = (raycast(map, cs, ex + e, ey, eth + off, maxRange) - raycast(map, cs, ex - e, ey, eth + off, maxRange)) / (2 * e);
    H(0, 1) = (raycast(map, cs, ex, ey + e, eth + off, maxRange) - raycast(map, cs, ex, ey - e, eth + off, maxRange)) / (2 * e);
    H(0, 2) = (raycast(map, cs, ex, ey, eth + e + off, maxRange) - raycast(map, cs, ex, ey, eth - e + off, maxRange)) / (2 * e);
    double nu = z[b] - h;
    Mat PHt = P * H.T();
    double S = (H * PHt)(0, 0) + R;
    if (nu * nu / S > 9.0) {
      ++rejected;
      continue;
    }  // 3-sigma innovation gate
    Mat K(NS, 1);
    for (int k = 0; k < NS; ++k) K(k, 0) = PHt(k, 0) / S;
    for (int k = 0; k < NS; ++k) x(k, 0) += K(k, 0) * nu;
    x(2, 0) = wrapAngle(x(2, 0));
    Mat IKH = Mat::identity(NS) - K * H;  // Joseph form keeps P symmetric positive semidefinite
    Mat Kt(1, NS);
    for (int k = 0; k < NS; ++k) Kt(0, k) = K(k, 0);
    Mat Rm(1, 1, R);
    P = IKH * P * IKH.T() + K * Rm * Kt;
  }
  return rejected;
}

LocResult runLocalization(const LocConfig& cfg) {
  LocResult res;
  Grid grid = makeWarehouseGrid(32, 16);
  Grid world = grid;
  if (cfg.unmappedObstacles)
    for (Cell c : {Cell{8, 5}, Cell{16, 12}, Cell{24, 6}, Cell{12, 3}, Cell{28, 12}}) world.setBlocked(c);
  auto route = warehouseLoopRoute(grid, cfg.cellSize);
  Rng rng(cfg.seed);
  const NoiseLevel& N = cfg.noise;
  Limits lim;
  Pose truth{route[0].x, route[0].y, 0, 0, 0};
  std::vector<Point> path(route.begin() + 1, route.end());
  WaypointFollower follower(path, {}, lim);

  Pose raw = truth;  // wheel-odometry dead reckoning from the true start
  PoseEkf ekf(truth, N, cfg.ekfInflation, cfg.initPosSigma, cfg.initYawSigma);
  double gyroBias = N.imuBias0 * (rng.uniform() < 0.5 ? -1 : 1);

  const int lidarEvery = std::max(1, static_cast<int>(std::lround(cfg.lidarPeriod / cfg.dt)));
  double sRawP = 0, sFusP = 0, sRawY = 0, sFusY = 0, sNees = 0;
  long n = 0, nNees = 0;
  const long maxSteps = static_cast<long>(300 / cfg.dt);
  for (long i = 0; i < maxSteps && !follower.done(); ++i) {
    // Ground-truth trajectory is driven by the true pose so every estimator sees the identical reproducible motion.
    auto [vc, wc] = follower.command(truth, cfg.dt);
    stepKinematics(truth, vc, wc, lim, cfg.dt);
    if (world.blocked({static_cast<int>(std::floor(truth.x / cfg.cellSize)), static_cast<int>(std::floor(truth.y / cfg.cellSize))})) res.truthInObstacle = true;
    // sensors
    double vOdo = truth.v * (1 + N.odoScaleErr) + gauss(rng) * N.odoSigV;
    double wOdo = truth.w + N.odoBiasW + gauss(rng) * N.odoSigW;
    gyroBias += gauss(rng) * N.imuBiasWalk * std::sqrt(cfg.dt);
    double wImu = truth.w + gyroBias + gauss(rng) * N.imuSigW;
    // raw odometry dead reckoning
    double mid = raw.theta + 0.5 * wOdo * cfg.dt;
    raw.x += vOdo * std::cos(mid) * cfg.dt;
    raw.y += vOdo * std::sin(mid) * cfg.dt;
    raw.theta = wrapAngle(raw.theta + wOdo * cfg.dt);
    // EKF predict
    ekf.predict(vOdo, wImu, cfg.dt);
    if (cfg.useLidar && i % lidarEvery == 0) {
      ++res.lidarUpdates;
      std::vector<double> z(cfg.beams);
      for (int b = 0; b < cfg.beams; ++b) {
        double off = 2 * M_PI * b / cfg.beams;
        z[b] = raycast(world, cfg.cellSize, truth.x, truth.y, truth.theta + off, cfg.maxRange) + gauss(rng) * N.lidarSigR;
        if (rng.uniform() < N.lidarOutlierProb) z[b] = rng.uniform() * cfg.maxRange;
      }
      res.lidarRejected += ekf.updateLidar(z, grid, cfg.cellSize, cfg.maxRange);
    }
    // metrics
    double ep = std::hypot(ekf.x(0, 0) - truth.x, ekf.x(1, 0) - truth.y);
    double er = std::hypot(raw.x - truth.x, raw.y - truth.y);
    double ey = wrapAngle(ekf.x(2, 0) - truth.theta), eyr = wrapAngle(raw.theta - truth.theta);
    sFusP += ep * ep;
    sRawP += er * er;
    sFusY += ey * ey;
    sRawY += eyr * eyr;
    ++n;
    res.maxFusedPos = std::max(res.maxFusedPos, ep);
    res.maxRawPos = std::max(res.maxRawPos, er);
    res.finalFusedPos = ep;
    res.finalRawPos = er;
    if (i % lidarEvery == 0) {
      Mat P3(3, 3);
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) P3(a, b) = ekf.P(a, b);
      bool ok;
      Mat Pi = P3.inverse(&ok);
      Mat e3(3, 1);
      e3(0, 0) = ekf.x(0, 0) - truth.x;
      e3(1, 0) = ekf.x(1, 0) - truth.y;
      e3(2, 0) = ey;
      if (ok) {
        sNees += (e3.T() * Pi * e3)(0, 0);
        ++nNees;
      }
      res.truth.push_back(truth);
      res.raw.push_back(raw);
      res.fused.push_back(Pose{ekf.x(0, 0), ekf.x(1, 0), ekf.x(2, 0), 0, 0});
    }
  }
  res.finished = follower.done();
  res.seconds = n * cfg.dt;
  res.rmseRawPos = std::sqrt(sRawP / n);
  res.rmseFusedPos = std::sqrt(sFusP / n);
  res.rmseRawYaw = std::sqrt(sRawY / n);
  res.rmseFusedYaw = std::sqrt(sFusY / n);
  res.meanNees = nNees ? sNees / nNees : 0;
  return res;
}

}  // namespace ff
