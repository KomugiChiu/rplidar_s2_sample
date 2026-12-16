#include "rotation.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

using Scan = sensor_msgs::msg::LaserScan;
using Imu = sensor_msgs::msg::Imu;
class Deskew : public rclcpp::Node {
  std::deque<deskew::Rate> rates;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub;
  rclcpp::Publisher<Scan>::SharedPtr odom, mapping;
  bool reverse;
  double gate, deadband, offset;
public:
  Deskew() : Node("scan_deskew") {
    reverse = declare_parameter("reverse_order", true);
    gate = declare_parameter("gate_deg_s", 120.)*deskew::rad;
    deadband = declare_parameter("deadband_deg_s", 2.)*deskew::rad;
    offset = declare_parameter("gyro_offset_s", 0.);
    odom = create_publisher<Scan>("/scan_deskew", 3);
    mapping = create_publisher<Scan>("/scan_mapping", 3);
    imu_sub = create_subscription<Imu>("/camera/camera/gyro/sample", rclcpp::SensorDataQoS().keep_last(100),
      [this](Imu::ConstSharedPtr m) {
        // D456 front-facing, optical Y down. Laser Z is chassis Z.
        if (m->header.frame_id != "camera_gyro_optical_frame") return;
        double t = rclcpp::Time(m->header.stamp).seconds()+offset;
        if (!rates.empty() && t <= rates.back().t) {
          if (t > rates.back().t-1.) return;
          rates.clear();
        }
        rates.push_back({t, -m->angular_velocity.y});
        while (rates.size()>600) rates.pop_front();
      });
    scan_sub = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
      [this](Scan::UniquePtr m) { process(*m); });
  }

  void process(Scan& m) {
    const auto n = m.ranges.size();
    std::vector<double> yaw(n);
    double peak;
    const auto start = rclcpp::Time(m.header.stamp);
    if (m.header.frame_id!="laser" || !(m.angle_increment > 0) ||
        (!m.intensities.empty() && m.intensities.size()!=n) ||
        !deskew::integrate(rates,start.seconds(),m.time_increment,yaw,peak)) {
      odom->publish(m);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Missing gyro coverage or invalid scan. RF2O raw, mapping paused");
      return;
    }
    if (peak>deadband)
      deskew::rebin(m.ranges,m.intensities,yaw,m.angle_increment,reverse);
    m.header.stamp = start + rclcpp::Duration::from_seconds(0.5*(n-1)*m.time_increment);
    m.time_increment = 0;
    odom->publish(m);
    if (peak <= gate) mapping->publish(m);
    else RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "Mapping paused at %.1f deg/s",peak/deskew::rad);
  }
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Deskew>());
  rclcpp::shutdown();
}
