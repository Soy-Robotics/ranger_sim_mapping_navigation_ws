// Livox Mid-360 for Gazebo Fortress. See scan_mode/LICENSE for Livox data.
// A scan spans 100 ms in the simulated world. Rays use the sensor and obstacle
// poses at their physics step, not one frozen snapshot of the end of the scan.
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Sphere.hh>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <fstream>
#include <random>
#include <algorithm>

namespace soyai {
namespace gz = ignition::gazebo;
namespace c = gz::components;
using V = ignition::math::Vector3d;
using Pose = ignition::math::Pose3d;
using Msg = livox_ros_driver2::msg::CustomMsg;
constexpr int64_t period=100000000, step=5000; // ns, 200000 rays/s

struct Target {
  gz::Entity id;
  sdf::GeometryType kind;
  V half;
  double radius=0;
  Pose relative;
  // Intersect a normalized ray with the solid in its own coordinates.
  double hit(const V &dir, double limit) const {
    const auto &o=relative.Pos();
    auto d=relative.Rot().RotateVector(dir);
    double near=0, far=limit;
    if (kind==sdf::GeometryType::BOX) {
      for (int i=0;i<3;++i) {
        if (std::abs(d[i])<1e-10) {
          if (std::abs(o[i])>half[i]) return limit;
          continue;
        }
        double lo=(-half[i]-o[i])/d[i], hi=(half[i]-o[i])/d[i];
        if (lo>hi) std::swap(lo,hi);
        near=std::max(near,lo);
        far=std::min(far,hi);
        if (near>far) return limit;
      }
    } else {
      const bool cyl=kind==sdf::GeometryType::CYLINDER;
      if (cyl) {
        if (std::abs(d.Z())<1e-10) {
          if (std::abs(o.Z())>half.Z()) return limit;
        } else {
          double a=(-half.Z()-o.Z())/d.Z(), b=(half.Z()-o.Z())/d.Z();
          if (a>b) std::swap(a,b);
          near=std::max(near,a); far=std::min(far,b);
          if (near>far) return limit;
        }
      }
      double a=cyl?d.X()*d.X()+d.Y()*d.Y():1;
      double b=cyl?o.X()*d.X()+o.Y()*d.Y():o.Dot(d);
      double k=(cyl?o.X()*o.X()+o.Y()*o.Y():o.Dot(o))-radius*radius;
      double disc=b*b-a*k;
      if (a<1e-12) { if (k>0) return limit; }
      else {
        if (disc<0) return limit;
        double root=std::sqrt(disc);
        near=std::max(near,(-b-root)/a);
        far=std::min(far,(-b+root)/a);
      }
    }
    return near<=far && near>0 ? near : limit;
  }
};

class Mid360 final: public gz::System, public gz::ISystemConfigure, public gz::ISystemPostUpdate {
  gz::Entity owner{}, link{};
  std::string body, frame;
  Pose mount;
  double maxRange=40;
  std::vector<V> pattern;
  std::vector<Target> targets;
  std::mt19937 gen{360};
  std::normal_distribution<double> noise{0,0.01};
  int64_t start=-1, last=-1, next=0;
  size_t cursor=0;
  Msg packet;
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<Msg>::SharedPtr pub;

  void discover(const gz::EntityComponentManager &ecm) {
    targets.clear();
    ecm.Each<c::Collision,c::Geometry>([&](const gz::Entity &id, const c::Collision *,const c::Geometry *geometry) {
      for (auto p=id;p!=gz::kNullEntity;p=ecm.ParentEntity(p))
        if (p==owner) return true;
      const auto &g=geometry->Data();
      Target target{id,g.Type(),V::Zero};
      if (g.BoxShape()) target.half=g.BoxShape()->Size()*0.5;
      else if (g.CylinderShape()) {
        target.radius=g.CylinderShape()->Radius();
        target.half.Z(g.CylinderShape()->Length()*0.5);
      } else if (g.SphereShape()) target.radius=g.SphereShape()->Radius();
      else {
        RCLCPP_WARN_ONCE(node->get_logger(),"Unsupported collision shape; use boxes, cylinders or spheres");
        return true;
      }
      targets.push_back(target);
      return true;
    });
  }
 public:
  void Configure(const gz::Entity &id, const std::shared_ptr<const sdf::Element> &cfg,
                 gz::EntityComponentManager &,gz::EventManager &) override {
    owner=id;
    body=cfg->Get<std::string>("body_name");
    frame=cfg->Get<std::string>("frame_id");
    mount=cfg->Get<Pose>("scan_pose");
    maxRange=cfg->Get<double>("max_range");
    auto csv=ament_index_cpp::get_package_share_directory("livox_mid360_sim")+"/scan_mode/mid360.csv";
    std::ifstream in(csv);
    std::string row;
    std::getline(in,row);
    pattern.reserve(800000);
    while(std::getline(in,row)) {
      unsigned i; double az,ze;
      if (std::sscanf(row.c_str(),"%u,%lf,%lf",&i,&az,&ze)!=3 || i!=pattern.size()+1)
        throw std::runtime_error("Invalid Mid-360 trajectory: "+csv);
      az*=M_PI/180; ze*=M_PI/180;
      pattern.emplace_back(std::sin(ze)*std::cos(az),std::sin(ze)*std::sin(az),std::cos(ze));
    }
    if (pattern.size()!=800000) throw std::runtime_error("Incomplete Mid-360 trajectory: "+csv);
    context=std::make_shared<rclcpp::Context>();
    context->init(0,nullptr);
    rclcpp::NodeOptions opts;
    opts.context(context).use_global_arguments(false).start_parameter_services(false).start_parameter_event_publisher(false);
    node=std::make_shared<rclcpp::Node>("sim_"+frame,opts);
    pub=node->create_publisher<Msg>(cfg->Get<std::string>("topic"),rclcpp::QoS(5).reliable());
    packet.header.frame_id=frame;
    packet.points.reserve(period/step);
    RCLCPP_INFO(node->get_logger(),"MID360 ready: %zu Livox directions, CustomMsg on %s",pattern.size(),pub->get_topic_name());
  }
  void PostUpdate(const gz::UpdateInfo &info,const gz::EntityComponentManager &ecm) override {
    if (info.paused || !pub) return;
    auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (!link) link=gz::Model(owner).LinkByName(ecm,body);
    if (!link) {
      RCLCPP_ERROR_ONCE(node->get_logger(),"Missing sensor body: %s",body.c_str());
      return;
    }
    if (start<0 || now<last || now-last>period) {
      start=next=now; cursor=0; packet.points.clear();
      discover(ecm);
      RCLCPP_INFO(node->get_logger(),"Ray casting against %zu external collision objects",targets.size());
    }
    if (now==last) return;
    last=now;
    auto pose=gz::worldPose(link,ecm)*mount;
    if (next==start) discover(ecm);
    for (auto &t:targets) {
      if (!ecm.HasEntity(t.id)) {discover(ecm); break;}
    }
    for (auto &t:targets) t.relative=gz::worldPose(t.id,ecm).Inverse()*pose;
    while (next<now) {
      const auto &ray=pattern[cursor];
      double range=maxRange;
      for (const auto &obj:targets) range=obj.hit(ray,range);
      if (range>0.1 && range<maxRange) {
        auto point=ray*std::clamp(range+noise(gen),0.1,maxRange);
        auto &p=packet.points.emplace_back();
        p.offset_time=static_cast<uint32_t>(next-start);
        p.x=point.X(); p.y=point.Y(); p.z=point.Z();
        p.tag=0x10; p.line=cursor%4;
        p.reflectivity=90;
      }
      cursor=(cursor+1)%pattern.size();
      next+=step;
      if (next-start==period) {
        packet.timebase=start;
        packet.header.stamp=rclcpp::Time(start,RCL_ROS_TIME);
        packet.point_num=packet.points.size();
        pub->publish(packet);
        packet.points.clear();
        start=next;
      }
    }
  }
};
}
IGNITION_ADD_PLUGIN(soyai::Mid360, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure,ignition::gazebo::ISystemPostUpdate)
