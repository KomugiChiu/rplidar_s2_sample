#pragma once
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
#include "odometry.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <deque>

namespace deskew {
namespace ti = rosidl_typesupport_introspection_cpp;

// Resolve the vendor message at run time so mapping and no-AI launches need
// neither the vendor headers at build time nor its libraries at startup.
class People {
  using Member = ti::MessageMember;
  using Members = ti::MessageMembers;
  static const Member& field(const Members& type, const std::string& name, int id,
                             bool array=false, const std::string& nested="") {
    for (unsigned i=0;i<type.member_count_;++i) {
      const auto& f=type.members_[i];
      if (name!=f.name_ || id!=f.type_id_ || f.is_array_!=array) continue;
      if (array && (!f.size_function || !f.get_const_function)) break;
      if (!nested.empty() && (!f.members_ || nested!=subtype(f).message_name_)) break;
      return f;
    }
    throw std::runtime_error("Incompatible PersonInfoArray field: "+name);
  }
  static const Members& subtype(const Member& f) {
    return *static_cast<const Members*>(f.members_->data);
  }
  template<class T> static const T& get(const void* object,const Member& field) {
    return *reinterpret_cast<const T*>(static_cast<const uint8_t*>(object)+field.offset_);
  }
  const std::string type="ai_human_detection/msg/PersonInfoArray";
  std::shared_ptr<rcpputils::SharedLibrary> lib=rclcpp::get_typesupport_library(type,"rosidl_typesupport_cpp");
  std::shared_ptr<rcpputils::SharedLibrary> introspection=rclcpp::get_typesupport_library(type,"rosidl_typesupport_introspection_cpp");
  rclcpp::SerializationBase decoder{rclcpp::get_message_typesupport_handle(type,"rosidl_typesupport_cpp",*lib)};
  const Members& schema=*static_cast<const Members*>(rclcpp::get_message_typesupport_handle(
      type,"rosidl_typesupport_introspection_cpp",*introspection)->data);
  const Member& header=field(schema,"header",ti::ROS_TYPE_MESSAGE,false,"Header");
  const Member& persons=field(schema,"persons",ti::ROS_TYPE_MESSAGE,true,"PersonInfo");
  const Member& position=field(subtype(persons),"position",ti::ROS_TYPE_MESSAGE,false,"Point");
  const Member& tracked=field(subtype(persons),"is_tracked",ti::ROS_TYPE_BOOLEAN);
  const Member& confidence=field(subtype(persons),"confidence",ti::ROS_TYPE_FLOAT);
  std::unique_ptr<uint8_t[]> data{new uint8_t[schema.size_of_]};
  struct Frame { int64_t stamp; std::vector<tf2::Vector3> points; };
  std::deque<Frame> frames;
  tf2::BufferCore tf;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr transforms;
  rclcpp::GenericSubscription::SharedPtr subscription;
  double min_conf;
  int64_t max_age;
public:
  People(rclcpp::Node& node,double confidence_limit,double age)
      : min_conf(confidence_limit), max_age(std::llround(age*1e9)) {
    transforms=node.create_subscription<tf2_msgs::msg::TFMessage>("/tf_static",
      rclcpp::QoS(100).transient_local(),[this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg){
        for (const auto& t:msg->transforms) tf.setTransform(t,"static",true);
      });
    subscription=node.create_generic_subscription("/person_infos",type,rclcpp::SensorDataQoS(),
      [this,&node](std::shared_ptr<rclcpp::SerializedMessage> msg){
        try { read(*msg); }
        catch (const std::exception& e) {
          frames.clear();
          RCLCPP_WARN_THROTTLE(node.get_logger(),*node.get_clock(),5000,"PersonInfo: %s",e.what());
        }
      });
    schema.init_function(data.get(),rosidl_runtime_cpp::MessageInitialization::ALL);
  }
  ~People(){schema.fini_function(data.get());}
  void clear(){frames.clear();}
  void read(const rclcpp::SerializedMessage& msg) {
    decoder.deserialize_message(&msg,data.get());
    const auto& h=get<std_msgs::msg::Header>(data.get(),header);
    frames.push_back({rclcpp::Time(h.stamp).nanoseconds(),{}});
    if (frames.size()>6) frames.pop_front();
    if (h.frame_id!="ai_human_detection") return;
    const auto* seq=data.get()+persons.offset_;
    for (size_t i=0;i<persons.size_function(seq);++i) {
      const auto* person=persons.get_const_function(seq,i);
      const auto& p=get<geometry_msgs::msg::Point>(person,position);
      const auto score=get<float>(person,confidence);
      if (get<bool>(person,tracked) && score>=min_conf && score<=1 &&
          p.z>=.35 && p.z<=5 && std::isfinite(p.x) && std::isfinite(p.y))
        frames.back().points.emplace_back(p.x,p.y,p.z);
    }
  }
  std::vector<tf2::Vector3> centers(int64_t stamp) {
    if (frames.empty() || stamp<=0) return {};
    const auto& f=*std::min_element(frames.begin(),frames.end(),[stamp](const Frame& a,const Frame& b){
      return std::abs(a.stamp-stamp)<std::abs(b.stamp-stamp);
    });
    if (f.stamp<=0 || std::abs(f.stamp-stamp)>max_age || f.points.empty()) return {};
    auto t=tf.lookupTransform("laser","ai_human_detection",tf2::TimePointZero).transform;
    const auto& q=t.rotation;
    const auto& v=t.translation;
    tf2::Transform transform(tf2::Quaternion(q.x,q.y,q.z,q.w),tf2::Vector3(v.x,v.y,v.z));
    auto result=f.points;
    for (auto& point:result) point=transform*point;
    return result;
  }
};
}
