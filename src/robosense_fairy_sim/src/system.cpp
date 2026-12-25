// RoboSense Fairy rotating single-return lidar for Gazebo Fortress.
// Nominal elevation spacing; device-specific DIFOP corrections are not available.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/imu.pb.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cstring>
#include <limits>
#include <array>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Box.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Sphere.hh>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <stdexcept>
#include <random>
#include <algorithm>

namespace soyai {
namespace gz = ignition::gazebo;
namespace c = gz::components;
using V = ignition::math::Vector3d;
using Pose = ignition::math::Pose3d;
using Msg=sensor_msgs::msg::PointCloud2;
using Field=sensor_msgs::msg::PointField;
using Imu=sensor_msgs::msg::Imu;
constexpr int64_t period=100000000;

constexpr unsigned columns=1440;
struct Beam {
  V origin, direction;
  int64_t offset;
};
// Packed ROS XYZIRT (26 bytes); avoid unaligned loads on ARM.
template<class T> void store(uint8_t *dst, const T &value) {
  std::memcpy(dst,&value,sizeof(T));
}
struct Target {
  gz::Entity id;
  sdf::GeometryType kind;
  V half;
  double radius=0;
  Pose relative;
  // Intersect a normalized ray with the solid in its own coordinates.
  double hit(const V &o, const V &dir, double limit) const {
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


class Fairy final: public gz::System, public gz::ISystemConfigure, public gz::ISystemPostUpdate {
  gz::Entity owner{},link{};
  std::string body,frame,imuFrame;
  Pose mount;
  std::vector<Target> targets;
  std::vector<Beam> beams;
  std::mt19937 gen{96};
  std::normal_distribution<double> noise{0,0.005};
  int64_t start=-1,last=-1;
  unsigned rows=96,index=0,count=0;
  double minRange=.2, maxRange=150.;
  Msg raw, filtered;
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<Msg>::SharedPtr rawPub,pointsPub;
  rclcpp::Publisher<Imu>::SharedPtr imuRawPub,imuPub;
  ignition::transport::Node transport;

  void imuSample(const ignition::msgs::IMU &src) {
    if (!src.header().has_stamp()) return;
    Imu m;
    m.header.frame_id=imuFrame;
    m.header.stamp.sec=src.header().stamp().sec();
    m.header.stamp.nanosec=src.header().stamp().nsec();
    m.orientation.w=1;
    m.orientation_covariance.fill(-1);
    const auto &a=src.linear_acceleration();
    const auto &w=src.angular_velocity();
    m.linear_acceleration.x=a.x(); m.linear_acceleration.y=a.y(); m.linear_acceleration.z=a.z();
    m.angular_velocity.x=w.x(); m.angular_velocity.y=w.y(); m.angular_velocity.z=w.z();
    for (int i: {0,4,8}) {
      m.linear_acceleration_covariance[i]=0.01;
      m.angular_velocity_covariance[i]=0.0006;
    }
    imuPub->publish(m);
    m.header.frame_id=frame;  // SDK uses the configured ROS frame for both raw messages.
    imuRawPub->publish(m);
  }


  void prepareBeams() {
    // Firing groups in ns from the RSFAIRY decoder. Each sweep is locked to 10 Hz.
    constexpr int delays48[]={0,5280,14080,28160,42240,51040};
    const double lens=std::hypot(.01952,.00950);
    beams.reserve(columns*rows);
    for (unsigned col=0; col<columns; ++col) {
      for (unsigned ring=0; ring<rows; ++ring) {
        const int dt=rows==48 ? delays48[ring/8] :
          (ring<32 ? 0 : ring<48 ? 8160 : ring<64 ? 31008 : 53856);
        const int64_t t=col*period/columns+dt;
        const double az=-2*M_PI*t/period;
        const double alt=(-16.+32.*ring/(rows-1))*M_PI/180.;
        const double ca=std::cos(az),sa=std::sin(az),ce=std::cos(alt);
        beams.push_back({V(lens*ca,lens*sa,.045),V(ce*ca,ce*sa,std::sin(alt)),t});
      }
    }
  }

  void makeCloud(Msg &m,bool sdk) {
    auto field=[&](const char *name,unsigned offset,uint8_t kind) {
      Field f; f.name=name; f.offset=offset; f.datatype=kind; f.count=1;
      m.fields.push_back(f);
    };
    field("x",0,Field::FLOAT32); field("y",4,Field::FLOAT32); field("z",8,Field::FLOAT32);
    field("intensity",12,Field::FLOAT32); field("ring",16,Field::UINT16);
    if (sdk) field("timestamp",18,Field::FLOAT64);
    else field("time",20,Field::FLOAT32);
    m.header.frame_id=frame;
    m.width=sdk ? rows : 0;
    m.height=sdk ? columns : 1;
    m.is_dense=!sdk;
    m.point_step=sdk ? 26 : 24;
    m.row_step=m.width*m.point_step;
    m.data.resize(beams.size()*m.point_step);
  }

  void sample(const Beam &b) {
    double distance=maxRange;
    for (const auto &target:targets) {
      const auto &tf=target.relative;
      const V origin=tf.Pos()+tf.Rot().RotateVector(b.origin);
      distance=target.hit(origin,b.direction,distance);
    }
    const bool valid=distance>=minRange && distance<maxRange;
    const float nan=std::numeric_limits<float>::quiet_NaN();
    float x=nan,y=nan,z=nan,intensity=0;
    if (valid) {
      const double range=.005*std::round(std::clamp(distance+noise(gen),minRange,maxRange)*200.);
      const auto point=b.origin+b.direction*range;
      x=point.X(); y=point.Y(); z=point.Z();
      intensity=std::round(std::clamp(320./(1.+distance*distance),3.,255.));
    }
    const uint16_t ring=index%rows;
    auto dst=raw.data.data()+index*raw.point_step;
    store(dst,x); store(dst+4,y); store(dst+8,z); store(dst+12,intensity); store(dst+16,ring);
    store(dst+18,(start+b.offset)*1e-9);
    // FAST-LIO accepts sorted finite XYZI + ring + relative time in seconds.
    if (valid && distance>=.5) {
      auto q=filtered.data.data()+count++*filtered.point_step;
      std::memcpy(q,dst,18);
      store(q+20,static_cast<float>(b.offset*1e-9));
    }
  }

  void publish() {
    raw.header.stamp=rclcpp::Time(start,RCL_ROS_TIME);
    if (rawPub->get_subscription_count()) rawPub->publish(raw);
    if (count && pointsPub->get_subscription_count()) {
      filtered.header.stamp=raw.header.stamp;
      filtered.width=count;
      filtered.row_step=count*filtered.point_step;
      filtered.data.resize(filtered.row_step);
      pointsPub->publish(filtered);
      filtered.data.resize(beams.size()*filtered.point_step);
    }
    start+=period;
    count=index=0;
  }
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
    auto base=cfg->Get<std::string>("topic");
    imuFrame=cfg->Get<std::string>("imu_frame");

    rows=cfg->Get<unsigned>("channels");
    minRange=cfg->Get<double>("min_range");
    maxRange=cfg->Get<double>("max_range");
    if ((rows!=96 && rows!=48) || !(minRange>=.1 && maxRange>minRange && maxRange<=150.))
      throw std::runtime_error("Fairy requires 48 or 96 beams and a valid 0.1-150 m window");
    prepareBeams();
    makeCloud(raw,true);
    makeCloud(filtered,false);
    context=std::make_shared<rclcpp::Context>();
    context->init(0,nullptr);
    rclcpp::NodeOptions opts;
    opts.context(context).use_global_arguments(false).start_parameter_services(false).start_parameter_event_publisher(false);
    node=std::make_shared<rclcpp::Node>("sim_"+frame,opts);

    const auto qos=rclcpp::QoS(3).reliable();
    rawPub=node->create_publisher<Msg>(base+"/points_raw",qos);
    pointsPub=node->create_publisher<Msg>(base+"/points",qos);
    imuRawPub=node->create_publisher<Imu>(base+"/imu_raw",100);
    imuPub=node->create_publisher<Imu>(base+"/imu",100);
    if (!transport.Subscribe(base+"/imu_raw",&Fairy::imuSample,this))
      throw std::runtime_error("Fairy IMU subscription failed");
    RCLCPP_INFO(node->get_logger(),"Fairy %u beams, %u columns at 10 Hz, range %.2f to %.2f m",
                rows,columns,minRange,maxRange);
  }
  void PostUpdate(const gz::UpdateInfo &info,const gz::EntityComponentManager &ecm) override {
    if (info.paused || !rawPub) return;
    const int64_t now=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (!link) link=gz::Model(owner).LinkByName(ecm,body);
    if (!link) {
      RCLCPP_ERROR_ONCE(node->get_logger(),"Missing Fairy link: %s",body.c_str());
      return;
    }
    if (now==last) return;
    if (start<0 || now<last || now-last>period) {
      start=now; index=count=0;
      discover(ecm);
    } else if (now-start>=period || std::any_of(targets.begin(),targets.end(),
               [&](const Target &t){return !ecm.HasEntity(t.id);})) discover(ecm);
    last=now;
    const auto pose=gz::worldPose(link,ecm)*mount;
    for (auto &t:targets) t.relative=gz::worldPose(t.id,ecm).Inverse()*pose;
    while (now-start>=beams[index].offset) {
      sample(beams[index]);
      if (++index==beams.size()) publish();
    }
  }
};
}
IGNITION_ADD_PLUGIN(soyai::Fairy, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPostUpdate)
