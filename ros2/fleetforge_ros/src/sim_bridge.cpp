// ROS 2 bridge: runs the headless FleetForge C++ engine (authoritative state) and exposes it through standard ROS interfaces.
// Single-threaded executor: all callbacks (timer, services, actions) run serially, so the simulation needs no locking.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ff/motion.hpp"
#include "ff/perception.hpp"
#include "ff/sim.hpp"
#include "fleetforge_interfaces/action/deliver_order.hpp"
#include "fleetforge_interfaces/msg/fleet_status.hpp"
#include "fleetforge_interfaces/srv/cancel_order.hpp"
#include "fleetforge_interfaces/srv/set_robot_fault.hpp"
#include "fleetforge_interfaces/srv/submit_order.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace fleetforge_interfaces;
using DeliverOrder = action::DeliverOrder;
using GoalHandle = rclcpp_action::ServerGoalHandle<DeliverOrder>;

static const char* modeName(ff::RobotMode m) {
  switch (m) {
    case ff::RobotMode::Idle: return "idle";
    case ff::RobotMode::ToPickup: return "to_pickup";
    case ff::RobotMode::ToDropoff: return "to_dropoff";
    case ff::RobotMode::ToDock: return "to_dock";
    case ff::RobotMode::Charging: return "charging";
    default: return "dead";
  }
}

class SimBridge : public rclcpp::Node {
 public:
  SimBridge() : Node("sim_bridge") {
    int robots = declare_parameter("robots", 5);
    seed_ = declare_parameter("seed", 1);
    speed_ = declare_parameter("speed", 1.0);  // simulated seconds per wall second
    double orderRate = declare_parameter("order_rate", 0.05);
    bool incremental = declare_parameter("incremental_replan", true);
    bool useSensors = declare_parameter("use_sensors", true);
    std::string noise = declare_parameter("noise_level", std::string("low"));
    scanBeams_ = declare_parameter("scan_beams", 72);
    cameraRobot_ = declare_parameter("camera_robot", 0);
    int width = declare_parameter("map_width", 40);

    ff::SimConfig c;
    c.robots = robots; c.seed = static_cast<std::uint64_t>(seed_); c.orderProb = orderRate; c.incrementalReplan = incremental;
    c.width = std::max(width, robots + 8); c.ticks = 1 << 30;
    sim_ = std::make_unique<ff::Simulation>(c);
    ff::MotionConfig mc;
    mc.useSensors = useSensors; mc.seed = static_cast<std::uint64_t>(seed_);
    mc.noise = noise == "high" ? ff::kNoiseHigh : noise == "medium" ? ff::kNoiseMedium : ff::kNoiseLow;
    motion_ = std::make_unique<ff::MotionLayer>(*sim_, mc);
    useSensors_ = useSensors;
    scanEvery_ = std::max(1L, std::lround(mc.lidarPeriod / mc.dt));
    camEvery_ = 20;

    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    for (int i = 0; i < robots; ++i) {
      odomPubs_.push_back(create_publisher<nav_msgs::msg::Odometry>("robot_" + std::to_string(i) + "/odom", 10));
      scanPubs_.push_back(create_publisher<sensor_msgs::msg::LaserScan>("robot_" + std::to_string(i) + "/scan", 10));
    }
    statusPub_ = create_publisher<msg::FleetStatus>("fleet/status", 10);
    imagePub_ = create_publisher<sensor_msgs::msg::Image>("robot_" + std::to_string(cameraRobot_) + "/camera/image_raw", 5);

    submitSrv_ = create_service<srv::SubmitOrder>("fleet/submit_order", [this](const std::shared_ptr<srv::SubmitOrder::Request> r, std::shared_ptr<srv::SubmitOrder::Response> s) {
      int id = sim_->submitOrder({r->pickup_x, r->pickup_y}, {r->dropoff_x, r->dropoff_y}, r->priority);
      s->accepted = id >= 0; s->order_id = id; s->message = id >= 0 ? "queued" : "pickup or dropoff is blocked or out of bounds";
    });
    cancelSrv_ = create_service<srv::CancelOrder>("fleet/cancel_order", [this](const std::shared_ptr<srv::CancelOrder::Request> r, std::shared_ptr<srv::CancelOrder::Response> s) { s->cancelled = sim_->cancelOrder(r->order_id); });
    faultSrv_ = create_service<srv::SetRobotFault>("fleet/set_robot_fault", [this](const std::shared_ptr<srv::SetRobotFault::Request> r, std::shared_ptr<srv::SetRobotFault::Response> s) { s->ok = r->fail ? sim_->failRobot(r->robot_id) : sim_->repairRobot(r->robot_id); });

    actionSrv_ = rclcpp_action::create_server<DeliverOrder>(
        this, "fleet/deliver_order",
        [](const rclcpp_action::GoalUUID&, std::shared_ptr<const DeliverOrder::Goal>) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
        [this](const std::shared_ptr<GoalHandle> gh) {
          for (auto& a : active_) if (a.gh == gh) sim_->cancelOrder(a.orderId);
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<GoalHandle> gh) {
          auto g = gh->get_goal();
          int id = sim_->submitOrder({g->pickup_x, g->pickup_y}, {g->dropoff_x, g->dropoff_y}, g->priority);
          if (id < 0) { auto r = std::make_shared<DeliverOrder::Result>(); r->success = false; r->order_id = -1; r->message = "pickup or dropoff is blocked or out of bounds"; gh->abort(r); return; }
          active_.push_back({gh, id});
        });

    const auto period = std::chrono::duration<double>(motion_->config().dt / speed_);
    timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period), [this] { onTimer(); });
    RCLCPP_INFO(get_logger(), "FleetForge bridge: %d robots, speed %.1fx, sensors=%d, noise=%s", robots, speed_, useSensors, noise.c_str());
  }

 private:
  struct Active { std::shared_ptr<GoalHandle> gh; int orderId; };

  static geometry_msgs::msg::Quaternion yawQuat(double y) { geometry_msgs::msg::Quaternion q; q.z = std::sin(y / 2); q.w = std::cos(y / 2); return q; }

  void onTimer() {
    bool newTick = (sub_ == 0);
    if (newTick) { sim_->step(); motion_->beginTick(*sim_); }
    motion_->integrate(*sim_, sub_);
    ++sub_; ++substeps_;
    if (sub_ >= motion_->substepsPerTick()) sub_ = 0;
    const auto stamp = now();
    publishPoses(stamp);
    if (substeps_ % scanEvery_ == 0) publishScans(stamp);
    if (substeps_ % camEvery_ == 0) publishCamera(stamp);
    if (newTick) { publishStatus(stamp); updateGoals(); }
  }

  void publishPoses(const rclcpp::Time& stamp) {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    const auto& rs = motion_->robots();
    for (size_t i = 0; i < rs.size(); ++i) {
      const auto& m = rs[i];
      ff::Pose est = useSensors_ ? m.ekf.pose() : m.truth, raw = useSensors_ ? m.raw : m.truth;
      const std::string id = "robot_" + std::to_string(i);
      auto mk = [&](const std::string& parent, const std::string& child, double x, double y, double th) {
        geometry_msgs::msg::TransformStamped t; t.header.stamp = stamp; t.header.frame_id = parent; t.child_frame_id = child;
        t.transform.translation.x = x; t.transform.translation.y = y; t.transform.rotation = yawQuat(th); return t;
      };
      // REP-105 style: map->odom is the EKF correction, odom->base_link is drifting wheel-odometry dead reckoning.
      double thm = est.theta - raw.theta, c = std::cos(thm), s = std::sin(thm);
      tfs.push_back(mk("map", id + "/odom", est.x - (c * raw.x - s * raw.y), est.y - (s * raw.x + c * raw.y), thm));
      tfs.push_back(mk(id + "/odom", id + "/base_link", raw.x, raw.y, raw.theta));
      tfs.push_back(mk("map", id + "/base_link_truth", m.truth.x, m.truth.y, m.truth.theta));
      nav_msgs::msg::Odometry o;
      o.header.stamp = stamp; o.header.frame_id = id + "/odom"; o.child_frame_id = id + "/base_link";
      o.pose.pose.position.x = raw.x; o.pose.pose.position.y = raw.y; o.pose.pose.orientation = yawQuat(raw.theta);
      o.twist.twist.linear.x = m.truth.v; o.twist.twist.angular.z = m.truth.w;
      odomPubs_[i]->publish(o);
    }
    tf_->sendTransform(tfs);
  }

  void publishScans(const rclcpp::Time& stamp) {
    const auto& rs = motion_->robots();
    const double inc = 2 * M_PI / scanBeams_;
    for (size_t i = 0; i < rs.size(); ++i) {
      sensor_msgs::msg::LaserScan sc;
      sc.header.stamp = stamp; sc.header.frame_id = "robot_" + std::to_string(i) + "/laser_link";
      sc.angle_min = 0; sc.angle_max = 2 * M_PI - inc; sc.angle_increment = inc; sc.range_min = 0.05f; sc.range_max = 10.0f;
      sc.scan_time = 0.2f; sc.time_increment = 0;
      sc.ranges.resize(scanBeams_);
      for (int b = 0; b < scanBeams_; ++b) {
        double r = ff::raycast(sim_->grid(), 1.0, rs[i].truth.x, rs[i].truth.y, rs[i].truth.theta + b * inc, 10.0);
        sc.ranges[b] = r >= 10.0 ? std::numeric_limits<float>::infinity() : static_cast<float>(r);
      }
      scanPubs_[i]->publish(sc);
    }
  }

  void publishCamera(const rclcpp::Time& stamp) {
    if (cameraRobot_ < 0 || cameraRobot_ >= static_cast<int>(motion_->robots().size())) return;
    const auto& r = sim_->robots()[cameraRobot_];
    const auto& tr = motion_->robots()[cameraRobot_].truth;
    // Camera looks at the nearest station marker (ids: pickup i -> i, dropoff i -> 10+i, own dock -> 20+robot%10). Synthetic rendering.
    int bestId = 20 + cameraRobot_ % 10; ff::Cell bestCell = r.dock; double best = 1e9;
    auto consider = [&](int id, ff::Cell c) { double d = std::hypot(c.x + 0.5 - tr.x, c.y + 0.5 - tr.y); if (d < best) { best = d; bestId = id; bestCell = c; } };
    for (size_t i = 0; i < sim_->pickups().size(); ++i) consider(static_cast<int>(i), sim_->pickups()[i]);
    for (size_t i = 0; i < sim_->dropoffs().size(); ++i) consider(10 + static_cast<int>(i), sim_->dropoffs()[i]);
    consider(20 + cameraRobot_ % 10, r.dock);
    (void)bestCell;
    ff::perception::SceneParams p; p.markerId = bestId; p.distance = std::clamp(best, 0.8, 6.0); p.noiseSigma = 3; p.seed = static_cast<std::uint64_t>(sim_->tick()) + 1;
    ff::perception::Frame f = ff::perception::renderFrame(p, ff::perception::Camera{});
    sensor_msgs::msg::Image im;
    im.header.stamp = stamp; im.header.frame_id = "robot_" + std::to_string(cameraRobot_) + "/camera_link";
    im.height = f.image.rows; im.width = f.image.cols; im.encoding = "mono8"; im.step = f.image.cols;
    im.data.assign(f.image.data, f.image.data + f.image.total());
    imagePub_->publish(im);
  }

  void publishStatus(const rclcpp::Time& stamp) {
    msg::FleetStatus st;
    const auto& m = sim_->metrics();
    st.header.stamp = stamp; st.header.frame_id = "map"; st.tick = sim_->tick();
    st.orders_released = m.ordersReleased; st.orders_completed = m.ordersCompleted; st.orders_cancelled = m.ordersCancelled;
    st.orders_pending = sim_->pending(); st.collisions = m.collisions; st.replans = m.replans; st.planning_ms_total = static_cast<float>(m.planningMs);
    for (size_t i = 0; i < sim_->robots().size(); ++i) {
      const auto& r = sim_->robots()[i]; const auto& mr = motion_->robots()[i];
      msg::RobotState rs;
      rs.id = static_cast<int>(i); rs.mode = modeName(r.mode); rs.battery = static_cast<float>(r.battery);
      ff::Pose e = useSensors_ ? mr.ekf.pose() : mr.truth;
      rs.pose_estimate.x = e.x; rs.pose_estimate.y = e.y; rs.pose_estimate.theta = e.theta;
      rs.pose_truth.x = mr.truth.x; rs.pose_truth.y = mr.truth.y; rs.pose_truth.theta = mr.truth.theta;
      rs.order_id = r.order; rs.distance_cells = r.distance;
      rs.tracking_error_mean_m = mr.samples ? static_cast<float>(mr.trackSum / mr.samples) : 0.f;
      rs.localization_error_mean_m = mr.samples ? static_cast<float>(mr.locSum / mr.samples) : 0.f;
      st.robots.push_back(rs);
    }
    statusPub_->publish(st);
  }

  void updateGoals() {
    for (auto it = active_.begin(); it != active_.end();) {
      const auto& o = sim_->orders()[it->orderId];
      auto res = std::make_shared<DeliverOrder::Result>();
      res->order_id = it->orderId;
      if (o.cancelled) { res->success = false; res->message = "cancelled"; it->gh->canceled(res); it = active_.erase(it); continue; }
      if (o.doneTick >= 0) { res->success = true; res->completed_tick = o.doneTick; res->message = "delivered"; it->gh->succeed(res); it = active_.erase(it); continue; }
      auto fb = std::make_shared<DeliverOrder::Feedback>();
      fb->order_id = it->orderId; fb->robot_id = o.robot;
      fb->state = o.robot < 0 ? "pending" : (sim_->robots()[o.robot].mode == ff::RobotMode::ToPickup ? "to_pickup" : "to_dropoff");
      it->gh->publish_feedback(fb);
      ++it;
    }
  }

  std::unique_ptr<ff::Simulation> sim_;
  std::unique_ptr<ff::MotionLayer> motion_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  std::vector<rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr> odomPubs_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr> scanPubs_;
  rclcpp::Publisher<msg::FleetStatus>::SharedPtr statusPub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr imagePub_;
  rclcpp::Service<srv::SubmitOrder>::SharedPtr submitSrv_;
  rclcpp::Service<srv::CancelOrder>::SharedPtr cancelSrv_;
  rclcpp::Service<srv::SetRobotFault>::SharedPtr faultSrv_;
  rclcpp_action::Server<DeliverOrder>::SharedPtr actionSrv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<Active> active_;
  int sub_ = 0, scanBeams_ = 72, cameraRobot_ = 0;
  long substeps_ = 0, scanEvery_ = 4, camEvery_ = 20;
  int seed_ = 1;
  double speed_ = 1.0;
  bool useSensors_ = true;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimBridge>());
  rclcpp::shutdown();
}
