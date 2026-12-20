#pragma once
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

namespace deskew {
using PoseMsg = nav_msgs::msg::Odometry;
inline bool condition_pose(PoseMsg& msg, double xy, double yaw) {
  const auto& p = msg.pose.pose.position;
  const auto& q = msg.pose.pose.orientation;
  auto& cov = msg.pose.covariance;
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  const auto& t = msg.header.stamp;
  if (msg.header.frame_id != "odom" || msg.child_frame_id != "base_footprint" ||
      t.sec < 0 || (!t.sec && !t.nanosec) || !std::isfinite(p.x) || !std::isfinite(p.y) ||
      !std::isfinite(p.z) || !(norm > .99 && norm < 1.01) ||
      !std::all_of(cov.begin(), cov.end(), [](double v){return std::isfinite(v);})) return false;
  for (int i : {0,7}) cov[i] = std::max(cov[i],xy*xy);
  cov[35] = std::max(cov[35],yaw*yaw);
  return true;
}

// Keep a single angular grid and defer edits until enough background remains.
class Mask {
  using Scan = sensor_msgs::msg::LaserScan;
  float start = 0, step = 0;
  std::vector<std::pair<double,double>> rays;
  std::vector<size_t> hits;
public:
  int apply(Scan& scan, const std::vector<tf2::Vector3>& centers, double radius) {
    if (centers.empty() || scan.time_increment != 0 || !std::isfinite(scan.angle_min) ||
        !(scan.angle_increment > 0 && scan.angle_increment < 3.141592654)) return 0;
    if (rays.size()!=scan.ranges.size() || start!=scan.angle_min || step!=scan.angle_increment) {
      start=scan.angle_min;
      step=scan.angle_increment;
      rays.resize(scan.ranges.size());
      for (size_t i=0;i<rays.size();++i) {
        double angle=start+double(i)*step;
        rays[i]={std::cos(angle),std::sin(angle)};
      }
    }
    hits.clear();
    size_t valid=0;
    for (size_t i=0;i<rays.size();++i) {
      const double r=scan.ranges[i];
      if (!(r>0 && r>=scan.range_min && r<=scan.range_max && std::isfinite(r))) continue;
      ++valid;
      for (const auto& point : centers) {
        double x=r*rays[i].first-point.x(), y=r*rays[i].second-point.y();
        if (x*x+y*y<=radius*radius) {hits.push_back(i); break;}
      }
    }
    if (hits.size()*4>valid || valid-hits.size()<80) return -1;
    for (auto i:hits) {
      scan.ranges[i]=std::numeric_limits<float>::infinity();
      if (!scan.intensities.empty()) scan.intensities[i]=0;
    }
    return int(hits.size());
  }
};
}
