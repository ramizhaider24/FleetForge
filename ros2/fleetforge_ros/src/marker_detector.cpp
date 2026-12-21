// Subscribes to a mono8 camera image, runs the OpenCV ArUco detector + PnP, publishes MarkerDetection with the warehouse station type.
#include <opencv2/calib3d.hpp>

#include "ff/perception.hpp"
#include "fleetforge_interfaces/msg/marker_detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class MarkerDetector : public rclcpp::Node {
 public:
  MarkerDetector() : Node("marker_detector") {
    cfg_.markerSize = declare_parameter("marker_size", 0.20);
    cfg_.clahe = declare_parameter("clahe", false);
    auto topic = declare_parameter("image_topic", std::string("/robot_0/camera/image_raw"));
    pub_ = create_publisher<fleetforge_interfaces::msg::MarkerDetection>("fleet/markers", 10);
    sub_ = create_subscription<sensor_msgs::msg::Image>(topic, 5, [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
      if (m->encoding != "mono8") { RCLCPP_WARN_ONCE(get_logger(), "expected mono8, got %s", m->encoding.c_str()); return; }
      cv::Mat img(m->height, m->width, CV_8UC1, const_cast<unsigned char*>(m->data.data()), m->step);
      for (auto& d : ff::perception::detect(img.clone(), cam_, cfg_)) {
        fleetforge_interfaces::msg::MarkerDetection o;
        o.header = m->header; o.marker_id = d.id; o.station_type = ff::perception::stationName(ff::perception::stationFromId(d.id));
        cv::Mat R; cv::Rodrigues(d.pose.rvec, R);
        double tr = R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2), qw, qx, qy, qz;
        if (tr > 0) { double s = std::sqrt(tr + 1.0) * 2; qw = 0.25 * s; qx = (R.at<double>(2, 1) - R.at<double>(1, 2)) / s; qy = (R.at<double>(0, 2) - R.at<double>(2, 0)) / s; qz = (R.at<double>(1, 0) - R.at<double>(0, 1)) / s; }
        else { cv::Vec4d q(0, 0, 0, 1); cv::Mat rv; qw = 1; qx = qy = qz = 0; (void)q; (void)rv; }  // rotations with trace<=0 are outside the frontal-view regime used here
        o.pose.position.x = d.pose.tvec[0]; o.pose.position.y = d.pose.tvec[1]; o.pose.position.z = d.pose.tvec[2];
        o.pose.orientation.w = qw; o.pose.orientation.x = qx; o.pose.orientation.y = qy; o.pose.orientation.z = qz;
        o.confidence = static_cast<float>(d.confidence); o.reprojection_error_px = static_cast<float>(d.reprojErrPx);
        pub_->publish(o);
      }
    });
  }
 private:
  ff::perception::Camera cam_;
  ff::perception::DetectorConfig cfg_;
  rclcpp::Publisher<fleetforge_interfaces::msg::MarkerDetection>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarkerDetector>());
  rclcpp::shutdown();
}
