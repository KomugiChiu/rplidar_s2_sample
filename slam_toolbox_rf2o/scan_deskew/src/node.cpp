#include "timing.hpp"
#include "people.hpp"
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
  rclcpp::Publisher<Imu>::SharedPtr corrected_gyro;
  using Clock = std::chrono::steady_clock;
  struct Pending { Scan::UniquePtr scan; double end; Clock::time_point expiry; };
  std::deque<Pending> pending;
  rclcpp::TimerBase::SharedPtr timer;
  deskew::Bias bias;
  deskew::ScanClock timing{0.1};
  bool reverse, auto_bias;
  int wait_ms;
  unsigned repaired=0, fallback=0, total=0, deferred=0;
  double last_start=-1;
  double gate, deadband, offset;
  double gyro_stddev;
  using PoseMsg = deskew::PoseMsg;
  rclcpp::Subscription<PoseMsg>::SharedPtr pose_sub;
  rclcpp::Publisher<PoseMsg>::SharedPtr pose_pub;
  rclcpp::Publisher<Scan>::SharedPtr static_scan;
  std::unique_ptr<deskew::People> people;
  deskew::Mask mask;
  double radius = 0;
  unsigned masked=0, removed=0, rejected=0;
  double limit(const char* name,double initial,double upper) {
    double value=declare_parameter(name,initial);
    if (!(value>0 && value<=upper)) throw std::invalid_argument(name);
    return value;
  }
  void publish_static(Scan& scan) {
    if (!static_scan) return;
    if (scan.time_increment==0) {
      try {
        const int count=mask.apply(scan,people->centers(rclcpp::Time(scan.header.stamp).nanoseconds()),radius);
        if (count>0) {++masked; removed+=count;}
        if (count<0) ++rejected;
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"No person TF: %s",e.what());
      }
    }
    static_scan->publish(scan);
    if (total%100==0) RCLCPP_INFO(get_logger(),"masked=%u points_removed=%u over_limit=%u",masked,removed,rejected);
  }
public:
  Deskew() : Node("scan_deskew") {
    reverse = declare_parameter("reverse_order", true);
    gate = declare_parameter("gate_deg_s", 120.)*deskew::rad;
    deadband = declare_parameter("deadband_deg_s", 2.)*deskew::rad;
    offset = declare_parameter("gyro_offset_s", 0.);
    auto_bias = declare_parameter("auto_bias", true);
    const bool publish_gyro = declare_parameter("publish_corrected_gyro", false);
    gyro_stddev = declare_parameter("gyro_stddev_rad_s", 0.010);
    if (publish_gyro) {
      if (!auto_bias || !(gyro_stddev > 0 && gyro_stddev < 1) || !std::isfinite(offset))
        throw std::invalid_argument("Corrected gyro requires auto_bias, finite offset and valid noise");
      const double xy=limit("rf2o_xy_std_m",.02,1.);
      const double yaw=limit("rf2o_yaw_std_rad",.05,1.);
      pose_pub=create_publisher<PoseMsg>("/odom_rf2o_cov",10);
      pose_sub=create_subscription<PoseMsg>("/odom_rf2o",10,[this,xy,yaw](PoseMsg::UniquePtr msg){
        if (deskew::condition_pose(*msg,xy,yaw)) pose_pub->publish(std::move(msg));
        else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Invalid RF2O pose or frame");
      });
      corrected_gyro = create_publisher<Imu>("/gyro_corrected", rclcpp::SensorDataQoS());
    }
    if (declare_parameter("person_mask",false)) {
      radius=limit("person_radius_m",.30,.50);
      people=std::make_unique<deskew::People>(*this,limit("min_confidence",.50,1.),
                                             limit("person_max_age_s",.10,.20));
      static_scan=create_publisher<Scan>("/scan_static",3);
    }
    wait_ms = declare_parameter("max_gyro_wait_ms", 30);
    timing.nominal = declare_parameter("nominal_scan_s", 0.1);
    if (!(timing.nominal>0 && timing.nominal<0.4) || wait_ms<0 || wait_ms>100)
      throw std::invalid_argument("Invalid scan duration or gyro wait");
    odom = create_publisher<Scan>("/scan_deskew", 3);
    mapping = create_publisher<Scan>("/scan_mapping", 3);
    imu_sub = create_subscription<Imu>("/camera/camera/gyro/sample", rclcpp::SensorDataQoS().keep_last(300),
      [this](Imu::ConstSharedPtr m) {
        // D456 front-facing, optical Y down. Laser Z is chassis Z.
        if (m->header.frame_id != "camera_gyro_optical_frame") return;
        double t = rclcpp::Time(m->header.stamp).seconds()+offset;
        if (!rates.empty() && t <= rates.back().t) {
          if (t > rates.back().t-1.) return;
          rates.clear();
          pending.clear();
          if (people) people->clear();
          bias = {};
          timing.history.clear();
          last_start=-1;
        }
        if (!std::isfinite(m->angular_velocity.y)) return;
        if (corrected_gyro) {
          if (!std::isfinite(m->angular_velocity.x) || !std::isfinite(m->angular_velocity.z) ||
              m->angular_velocity_covariance[0] == -1 ||
              !std::all_of(m->angular_velocity_covariance.begin(), m->angular_velocity_covariance.end(),
                           [](double v){ return std::isfinite(v); })) return;
          // A camera restart may change the bias. Short gaps only break the window.
          if (!rates.empty() && t-rates.back().t > 1.) bias = {};
          if (rates.empty() || t-rates.back().t > .025 || std::abs(m->angular_velocity.y) > .03)
            bias.restart_window(t);
        }
        rates.push_back({t, -m->angular_velocity.y});
        while (rates.size()>800) rates.pop_front();
        if (!pending.empty()) flush();
        if (corrected_gyro && bias.learned) {
          // Keep the optical frame. The learned bias is in chassis yaw (-Y).
          // robot_localization transforms the selected optical Y through TF.
          Imu out = *m;
          out.header.stamp = rclcpp::Time(m->header.stamp) + rclcpp::Duration::from_seconds(offset);
          out.angular_velocity.y += bias.value;
          // D456 stationary sigma was 0.0036-0.0039 rad/s. Use an explicit
          // noise model for the calibrated axis, independent of the other two.
          auto& cov = out.angular_velocity_covariance;
          cov[1] = cov[3] = cov[5] = cov[7] = 0;
          cov[4] = gyro_stddev*gyro_stddev;
          corrected_gyro->publish(out);
        }
      });
    scan_sub = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
      [this](Scan::UniquePtr m) { enqueue(std::move(m)); });
    timer = create_wall_timer(std::chrono::milliseconds(5), [this] { flush(); });
  }

  void enqueue(Scan::UniquePtr m) {
    const auto n=m->ranges.size();
    double start=rclcpp::Time(m->header.stamp).seconds();
    if (n<2 || m->header.frame_id!="laser" || !(m->angle_increment>0) ||
        (!m->intensities.empty() && m->intensities.size()!=n) || start<=last_start) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,"Malformed or out-of-order scan");
      return;
    }
    last_start=start;
    bool fixed=false;
    const double duration=timing.duration(double(m->time_increment)*(n-1), fixed);
    if (fixed) {
      ++repaired;
      m->time_increment=duration/(n-1);
      m->scan_time=duration;
    }
    if (rates.empty() || rates.back().t<start+duration) ++deferred;
    pending.push_back({std::move(m),start+duration,Clock::now()+std::chrono::milliseconds(wait_ms)});
    flush();
  }

  void flush() {
    while (!pending.empty()) {
      auto& p=pending.front();
      if (pending.size()<3 && Clock::now()<p.expiry &&
          (rates.empty() || rates.back().t<p.end)) return;
      process(*p.scan);
      pending.pop_front();
    }
  }

  void process(Scan& m) {
    const auto n=m.ranges.size();
    const auto start=rclcpp::Time(m.header.stamp);
    if (auto_bias && bias.update(start.seconds(),m.ranges,rates))
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,"Stationary bias %.6f rad/s",bias.value);
    if (++total%100==0)
      RCLCPP_INFO(get_logger(),"scans=%u waited=%u duration_fixed=%u raw_before_current=%u bias=%.6f",
                  total,deferred,repaired,fallback,bias.value);
    std::vector<double> yaw(n);
    double peak;
    // Keep RF2O's scan reference time consistent even when the ranges stay raw.
    m.header.stamp = start + rclcpp::Duration::from_seconds(0.5*(n-1)*m.time_increment);
    if (!deskew::integrate(rates,start.seconds(),m.time_increment,yaw,peak,bias.value)) {
      ++fallback;
      odom->publish(m);
      publish_static(m);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Gyro coverage incomplete. Raw on /scan_deskew, /scan_mapping paused");
      return;
    }
    if (peak>deadband)
      deskew::rebin(m.ranges,m.intensities,yaw,m.angle_increment,reverse);
    m.time_increment = 0;
    odom->publish(m);
    if (peak <= gate) mapping->publish(m);
    else RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "Mapping paused at %.1f deg/s",peak/deskew::rad);
    // Only edit the last output, after publishing both unmasked streams.
    publish_static(m);
  }
};

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Deskew>());
  rclcpp::shutdown();
}
