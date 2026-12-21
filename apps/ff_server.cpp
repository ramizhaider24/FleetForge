// FleetForge engine server: line-delimited JSON over stdin/stdout. The C++ engine stays the single source of truth;
// the FastAPI layer (python/fleetforge_api) spawns this process and relays state to the browser.
#include <sys/resource.h>

#include <chrono>
#include <iostream>
#include <memory>
#include <sstream>

#include "ff/motion.hpp"
#include "ff/sim.hpp"
#include "json.hpp"

using namespace ff;

namespace {
struct Timeline {
  int tick;
  fj::Value cmd;
  bool done = false;
};

struct Server {
  std::unique_ptr<Simulation> sim;
  std::unique_ptr<MotionLayer> motion;
  std::vector<Timeline> timeline;
  std::vector<int> watch;
  bool useMotion = true;
  std::string scenarioName;

  static const char* mode(RobotMode m) {
    switch (m) {
      case RobotMode::Idle:
        return "idle";
      case RobotMode::ToPickup:
        return "to_pickup";
      case RobotMode::ToDropoff:
        return "to_dropoff";
      case RobotMode::ToDock:
        return "to_dock";
      case RobotMode::Charging:
        return "charging";
      default:
        return "dead";
    }
  }
  static std::string cell(Cell c) { return "[" + std::to_string(c.x) + "," + std::to_string(c.y) + "]"; }

  std::string ack(bool ok, const std::string& extra = "") { return std::string("{\"type\":\"ack\",\"ok\":") + (ok ? "true" : "false") + extra + "}"; }
  std::string err(const std::string& m) { return "{\"type\":\"error\",\"message\":" + fj::esc(m) + "}"; }

  std::string configure(const fj::Value& req) {
    const fj::Value& c = req.at("config");
    SimConfig cfg;
    cfg.width = c.at("width").integer(40);
    cfg.height = c.at("height").integer(24);
    cfg.robots = c.at("robots").integer(5);
    cfg.seed = static_cast<std::uint64_t>(c.at("seed").num(1));
    cfg.orderProb = c.at("order_rate").num(0.05);
    cfg.ticks = 1 << 30;
    cfg.stations = c.at("stations").integer(0);
    cfg.initialOrders = c.at("burst_orders").integer(0);
    cfg.incrementalReplan = c.at("incremental_replan").boolean(true);
    cfg.planner = c.at("planner").str("prioritized") == "cbs" ? PlannerKind::Cbs : PlannerKind::Prioritized;
    std::string sch = c.at("scheduler").str("nearest");
    for (auto k : {SchedulerKind::Nearest, SchedulerKind::Priority, SchedulerKind::Deadline, SchedulerKind::Hungarian})
      if (sch == schedulerName(k)) cfg.scheduler = k;
    if (c.has("initial_battery")) cfg.initialBattery = c.at("initial_battery").num(100);
    if (c.has("move_drain")) cfg.moveDrain = c.at("move_drain").num(cfg.moveDrain);
    if (c.has("stuck_ticks")) cfg.stuckTicks = c.at("stuck_ticks").integer(cfg.stuckTicks);
    cfg.width = std::max(cfg.width, 8);
    cfg.height = std::max(cfg.height, 8);
    cfg.width = std::min(cfg.width, 512);
    cfg.height = std::min(cfg.height, 512);
    cfg.robots = std::max(1, std::min(cfg.robots, cfg.width));
    sim = std::make_unique<Simulation>(cfg);
    for (const auto& o : req.at("obstacles").a)
      if (o.a.size() == 2) sim->setObstacle({o.a[0].integer(), o.a[1].integer()}, true);
    MotionConfig mc;
    useMotion = c.at("continuous_motion").boolean(true);
    mc.useSensors = c.at("sensors").boolean(cfg.robots <= 25);
    std::string nl = c.at("noise_level").str("low");
    mc.noise = nl == "high" ? kNoiseHigh : nl == "medium" ? kNoiseMedium : kNoiseLow;
    mc.seed = cfg.seed;
    if (c.at("controller").str("kanayama") == "pid") mc.controller = ControllerKind::Pid;
    motion = std::make_unique<MotionLayer>(*sim, mc);
    timeline.clear();
    for (const auto& t : req.at("timeline").a) timeline.push_back({t.at("tick").integer(), t});
    watch.clear();
    scenarioName = req.at("name").str("custom");
    std::ostringstream o;
    o << "{\"type\":\"configured\",\"name\":" << fj::esc(scenarioName) << ",\"width\":" << cfg.width << ",\"height\":" << cfg.height
      << ",\"robots\":" << cfg.robots << ",\"seed\":" << cfg.seed << ",\"planner\":\"" << (cfg.planner == PlannerKind::Cbs ? "cbs" : "prioritized")
      << "\",\"scheduler\":\"" << schedulerName(cfg.scheduler) << "\",\"blocked\":[";
    bool first = true;
    for (int y = 0; y < cfg.height; ++y)
      for (int x = 0; x < cfg.width; ++x)
        if (sim->grid().blocked({x, y})) {
          o << (first ? "" : ",") << "[" << x << "," << y << "]";
          first = false;
        }
    o << "],\"pickups\":[";
    for (size_t i = 0; i < sim->pickups().size(); ++i) o << (i ? "," : "") << cell(sim->pickups()[i]);
    o << "],\"dropoffs\":[";
    for (size_t i = 0; i < sim->dropoffs().size(); ++i) o << (i ? "," : "") << cell(sim->dropoffs()[i]);
    o << "],\"docks\":[";
    for (size_t i = 0; i < sim->robots().size(); ++i) o << (i ? "," : "") << cell(sim->robots()[i].dock);
    o << "],\"sensors\":" << (mc.useSensors ? "true" : "false") << ",\"timeline\":" << timeline.size() << "}";
    return o.str();
  }

  std::string command(const fj::Value& c) {
    std::string cmd = c.at("cmd").str();
    if (cmd == "submit_order") {
      int id = sim->submitOrder({c.at("pickup").a.at(0).integer(), c.at("pickup").a.at(1).integer()},
                                {c.at("dropoff").a.at(0).integer(), c.at("dropoff").a.at(1).integer()}, c.at("priority").integer());
      return ack(id >= 0, ",\"order_id\":" + std::to_string(id));
    }
    if (cmd == "cancel_order") return ack(sim->cancelOrder(c.at("order_id").integer(-1)));
    if (cmd == "fail_robot") return ack(sim->failRobot(c.at("robot").integer(-1)));
    if (cmd == "repair_robot") return ack(sim->repairRobot(c.at("robot").integer(-1)));
    if (cmd == "set_obstacle") return ack(sim->setObstacle({c.at("cell").a.at(0).integer(), c.at("cell").a.at(1).integer()}, c.at("blocked").boolean(true)));
    if (cmd == "watch") {
      watch.clear();
      for (auto& r : c.at("robots").a) watch.push_back(r.integer());
      return ack(true);
    }
    return "";
  }

  void runTimeline() {
    for (auto& t : timeline)
      if (!t.done && sim->tick() >= t.tick) {
        t.done = true;
        std::string r = command(t.cmd);
        if (t.cmd.at("cmd").str() == "burst_orders") {
          for (int i = 0; i < t.cmd.at("count").integer(10); ++i) {
            const auto& pk = sim->pickups();
            const auto& dp = sim->dropoffs();
            sim->submitOrder(pk[static_cast<size_t>((sim->tick() * 7 + i * 13) % pk.size())], dp[static_cast<size_t>((sim->tick() * 3 + i * 5) % dp.size())],
                             t.cmd.at("priority").integer(0));
          }
        }
      }
  }

  std::string snapshot() {
    const auto& m = sim->metrics();
    std::ostringstream o;
    o << "{\"type\":\"snapshot\",\"tick\":" << sim->tick() << ",\"metrics\":{"
      << "\"released\":" << m.ordersReleased << ",\"completed\":" << m.ordersCompleted << ",\"cancelled\":" << m.ordersCancelled
      << ",\"abandoned\":" << m.ordersAbandoned << ",\"pending\":" << sim->pending() << ",\"deadline_violations\":" << m.deadlineViolations
      << ",\"collisions\":" << m.collisions << ",\"replans\":" << m.replans << ",\"plan_failures\":" << m.planFailures << ",\"stuck_events\":" << m.stuckEvents
      << ",\"deadlocks\":" << m.deadlocks << ",\"recoveries\":" << m.recoveries << ",\"breakdowns\":" << m.breakdowns
      << ",\"total_distance\":" << m.totalDistance << ",\"planning_ms\":" << fj::num(m.planningMs, 2) << ",\"nodes_expanded\":" << m.nodesExpanded
      << ",\"avg_completion_ticks\":" << fj::num(m.avgCompletionTicks, 1) << ",\"last_completion\":" << m.lastCompletionTick
      << ",\"idle_robot_ticks\":" << m.idleRobotTicks << ",\"waiting_ticks\":" << m.waitingTicks;
    if (motion) {
      auto s = motion->summary();
      o << ",\"track_err_mean\":" << fj::num(s.meanTrackErr) << ",\"loc_err_mean\":" << fj::num(s.meanLocErr)
        << ",\"raw_odo_err_mean\":" << fj::num(s.meanRawOdoErr) << ",\"min_separation\":" << fj::num(s.minSeparation < 1e8 ? s.minSeparation : -1)
        << ",\"separation_violation_frac\":" << fj::num(s.separationViolationFraction, 4);
    }
    {
      rusage u;
      getrusage(RUSAGE_SELF, &u);
      double cpu = u.ru_utime.tv_sec * 1e3 + u.ru_stime.tv_sec * 1e3 + (u.ru_utime.tv_usec + u.ru_stime.tv_usec) / 1e3;
#ifdef __APPLE__
      double rss = u.ru_maxrss / 1e6;
#else
      double rss = u.ru_maxrss / 1e3;
#endif
      o << ",\"cpu_ms\":" << fj::num(cpu, 1) << ",\"rss_mb\":" << fj::num(rss, 1);
    }
    o << "},\"robots\":[";
    for (size_t i = 0; i < sim->robots().size(); ++i) {
      const auto& r = sim->robots()[i];
      const auto& mr = motion->robots()[i];
      Pose e = motion->config().useSensors ? mr.ekf.pose() : mr.truth;
      o << (i ? "," : "") << "{\"id\":" << r.id << ",\"mode\":\"" << mode(r.mode) << "\",\"battery\":" << fj::num(r.battery, 1) << ",\"cell\":" << cell(r.pos)
        << ",\"x\":" << fj::num(mr.truth.x) << ",\"y\":" << fj::num(mr.truth.y) << ",\"th\":" << fj::num(mr.truth.theta) << ",\"ex\":" << fj::num(e.x)
        << ",\"ey\":" << fj::num(e.y) << ",\"eth\":" << fj::num(e.theta) << ",\"order\":" << r.order << ",\"distance\":" << r.distance
        << ",\"ordersDone\":" << r.ordersDone << ",\"stillTicks\":" << r.stillTicks;
      o << ",\"goal\":";
      if (r.order >= 0 && (r.mode == RobotMode::ToPickup || r.mode == RobotMode::ToDropoff))
        o << cell(r.mode == RobotMode::ToPickup ? sim->orders()[r.order].pickup : sim->orders()[r.order].dropoff);
      else if (r.mode == RobotMode::ToDock)
        o << cell(r.dock);
      else
        o << "null";
      if (std::find(watch.begin(), watch.end(), r.id) != watch.end()) {
        int k = std::min(sim->tick() - r.planTick, static_cast<int>(r.plan.size()) - 1);
        o << ",\"plan\":[";
        for (int j = std::max(0, k); j < static_cast<int>(r.plan.size()) && j < k + 80; ++j) o << (j > std::max(0, k) ? "," : "") << cell(r.plan[j]);
        o << "],\"trail\":[";
        for (size_t j = 0; j < mr.actualTrail.size(); ++j)
          o << (j ? "," : "") << "[" << fj::num(mr.actualTrail[j].x, 2) << "," << fj::num(mr.actualTrail[j].y, 2) << "]";
        o << "],\"refTrail\":[";
        for (size_t j = 0; j < mr.refTrail.size(); ++j)
          o << (j ? "," : "") << "[" << fj::num(mr.refTrail[j].x, 2) << "," << fj::num(mr.refTrail[j].y, 2) << "]";
        o << "]";
      }
      o << "}";
    }
    o << "],\"pending\":[";
    int shown = 0;
    for (const auto& ord : sim->orders())
      if (ord.doneTick < 0 && !ord.cancelled && ord.robot < 0 && shown < 60) {
        o << (shown++ ? "," : "") << "{\"id\":" << ord.id << ",\"pickup\":" << cell(ord.pickup) << ",\"dropoff\":" << cell(ord.dropoff)
          << ",\"priority\":" << ord.priority << ",\"deadline\":" << ord.deadline << "}";
      }
    o << "],\"events\":[";
    auto ev = sim->drainEvents();
    for (size_t i = 0; i < ev.size() && i < 200; ++i)
      o << (i ? "," : "") << "{\"tick\":" << ev[i].tick << ",\"type\":\"" << ev[i].type << "\",\"robot\":" << ev[i].robot << ",\"order\":" << ev[i].order
        << ",\"msg\":" << fj::esc(ev[i].msg) << "}";
    o << "]}";
    return o.str();
  }

  void step(int n) {
    for (int i = 0; i < n; ++i) {
      runTimeline();
      sim->step();
      if (useMotion) motion->advance(*sim);
    }
  }
};
}  // namespace

int main() {
  std::ios::sync_with_stdio(false);
  Server S;
  std::string line;
  auto out = [](const std::string& s) {
    std::cout << s << "\n";
    std::cout.flush();
  };
  while (std::getline(std::cin, line)) {
    if (line.empty()) continue;
    try {
      fj::Value req = fj::Parser(line).parse();
      std::string cmd = req.at("cmd").str();
      if (cmd == "shutdown") {
        out("{\"type\":\"bye\"}");
        return 0;
      }
      if (cmd == "configure") {
        out(S.configure(req));
        continue;
      }
      if (!S.sim) {
        out(S.err("not configured"));
        continue;
      }
      if (cmd == "step") {
        auto t0 = std::chrono::steady_clock::now();
        S.step(std::max(1, req.at("n").integer(1)));
        (void)t0;
        out(S.snapshot());
      } else if (cmd == "snapshot")
        out(S.snapshot());
      else {
        std::string r = S.command(req);
        out(r.empty() ? S.err("unknown command: " + cmd) : r);
      }
    } catch (const std::exception& e) {
      out(S.err(e.what()));
    }
  }
}
