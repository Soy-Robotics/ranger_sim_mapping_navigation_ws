#pragma once
// Ouster OS1-128, 1024x10 single-return simulation for Gazebo Fortress.
// Geometry follows the Ouster sensor data Cartesian conversion equations.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/imu.pb.h>
#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <cstring>
#include <limits>
#include <array>
#include <vector>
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
using Msg=sensor_msgs::msg::PointCloud2;
using Field=sensor_msgs::msg::PointField;
using Imu=sensor_msgs::msg::Imu;
constexpr int64_t period=100000000;
constexpr unsigned width=1024, height=128;
struct Pixel {
  float x,y,z,pad;
  float intensity;
  uint32_t t;
  uint16_t reflectivity,ring,ambient,reserved;
  uint32_t range,unused[3];
};
static_assert(sizeof(Pixel)==48 && offsetof(Pixel,range)==32 && offsetof(Pixel,ring)==26);
struct Ray { V dir; unsigned pixel; double body=0; };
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

template<bool Rev8> class OS1System: public gz::System, public gz::ISystemConfigure, public gz::ISystemPostUpdate {
  static constexpr double minimum=Rev8 ? .3 : .2;
  static constexpr double maximum=Rev8 ? 250. : 120.;
  // Fortress runs at 1 ms per step. Interpolate its 1 kHz IMU onto the
  // 640 Hz sensor clock, never presenting repeated samples as new readings.
  // Optional Rev8 model fitted to a recording, after 4:1 IMU averaging.
  // Without a seed, retain the original 1 cm range noise and unmodified IMU.
  bool useMeasuredNoise=false;
  // Separate engines because the IMU callback and ray casting run concurrently.
  std::mt19937 imuRng{567};
  std::normal_distribution<double> standard{0.,1.};
  std::array<double,6> bias{.005,-.004,.003,.003025,.003324,-.003710}, coloured{};
  std::array<double,height> beamBias{};
  void measuredNoise(Imu &m) {
    auto &a=m.linear_acceleration; auto &g=m.angular_velocity;
    double *v[]={&a.x,&a.y,&a.z,&g.x,&g.y,&g.z};
    const double sd[]={.0212,.0158,.0210,.000748,.000926,.000745};
    const double white[]={.0051,.0044,.0052,.00028,.00031,.00028};
    for (int k=0;k<6;k++) {
      // First-order correlated vibration plus per-sample white noise and random walk.
      double rho=k<3?.991:.985;
      bias[k]+=(k<3?.00012:.000006)*std::sqrt(1./640)*standard(imuRng);
      coloured[k]=rho*coloured[k]+std::sqrt((1-rho*rho)*(sd[k]*sd[k]-white[k]*white[k]))*standard(imuRng);
      *v[k]+=bias[k]+coloured[k]+white[k]*standard(imuRng);
      (k<3?m.linear_acceleration_covariance:m.angular_velocity_covariance)[(k%3)*4]=sd[k]*sd[k];
    }
  }
  Imu previous;
  int64_t previousNs=-1, nextNs=0;
  gz::Entity owner{},link{};
  std::string body,frame,imuFrame;
  Pose mount;
  std::vector<Target> targets;
  // Broad phase only. The original Target::hit still determines every
  // return, including cylinder caps, rotated shapes and robot self-occlusion.
  struct Bounds {
    std::array<double,3> lo,hi;
    bool intersects(const V &o, const std::array<double,3> &inv, double limit) const {
      double entry=0., exit=limit;
      for (int i=0; i<3; ++i) {
        const double a=(lo[i]-o[i])*inv[i], b=(hi[i]-o[i])*inv[i];
        entry=std::max(entry,std::min(a,b));
        exit=std::min(exit,std::max(a,b));
        if (entry>exit) return false;
      }
      return true;
    }
  };
  static Bounds boundsOf(const Target &t, const Pose &obj) {
    // Rotate the three half-axes of an enclosing local box. In particular
    // a cylinder has radius in X and Y, half length in Z.
    V half=t.half;
    if (t.kind==sdf::GeometryType::CYLINDER)
      half=V(t.radius,t.radius,t.half.Z());
    else if (t.kind==sdf::GeometryType::SPHERE)
      half=V(t.radius,t.radius,t.radius);
    const V x=obj.Rot().RotateVector(V(half.X(),0,0));
    const V y=obj.Rot().RotateVector(V(0,half.Y(),0));
    const V z=obj.Rot().RotateVector(V(0,0,half.Z()));
    Bounds b;
    for (int i=0; i<3; ++i) {
      // Conservative padding also covers Target::hit's near-axial
      // cylinder threshold (1e-6 * 250 m). Never pad the actual surface.
      const double r=std::abs(x[i])+std::abs(y[i])+std::abs(z[i])+.001;
      b.lo[i]=obj.Pos()[i]-r;
      b.hi[i]=obj.Pos()[i]+r;
    }
    return b;
  }
  struct Branch {
    Bounds bounds;
    size_t next;  // first node after this subtree, stored in preorder
    size_t index; // leaf target or targets.size() for a branch
  };
  std::vector<Bounds> bounds;
  std::vector<size_t> order;
  std::vector<Branch> tree;
  void buildTree(size_t begin, size_t end) {
    const size_t here=tree.size();
    Bounds group=bounds[order[begin]];
    for (size_t k=begin+1; k<end; ++k) {
      const auto &b=bounds[order[k]];
      for (int a=0; a<3; ++a) {
        group.lo[a]=std::min(group.lo[a],b.lo[a]);
        group.hi[a]=std::max(group.hi[a],b.hi[a]);
      }
    }
    if (end-begin==1) {
      tree.push_back({group,here+1,order[begin]});
      return;
    }
    int axis=0;
    for (int a=1; a<3; ++a)
      if (group.hi[a]-group.lo[a]>group.hi[axis]-group.lo[axis]) axis=a;
    const size_t mid=begin+(end-begin)/2;
    std::nth_element(order.begin()+begin,order.begin()+mid,order.begin()+end,
      [this,axis](size_t a,size_t b) {
        return bounds[a].lo[axis]+bounds[a].hi[axis] <
               bounds[b].lo[axis]+bounds[b].hi[axis];
      });
    tree.push_back({group,0,targets.size()});
    buildTree(begin,mid);
    buildTree(mid,end);
    tree[here].next=tree.size();
  }
  bool verified=false;
  uint64_t compared=0;
  std::vector<Ray> rays;
  std::array<V,width> origins;
  std::vector<V> localOrigins;
  std::mt19937 gen{128};
  std::normal_distribution<double> noise{0,0.01};
  int64_t start=-1,last=-1;
  unsigned column=0;
  double offset=0;
  Msg packet;
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<Msg>::SharedPtr pub;
  rclcpp::Publisher<Imu>::SharedPtr imuPub;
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
    if constexpr (!Rev8) {
      imuPub->publish(m);
      return;
    }
    constexpr int64_t step=1562500;
    const int64_t now=int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;
    if (previousNs<0 || now<previousNs || now-previousNs>4000000) {
      nextNs=((now+step-1)/step)*step;
      previous=m;
      previousNs=now;
    }
    while (nextNs<=now) {
      Imu out=m;
      out.header.stamp=rclcpp::Time(nextNs,RCL_ROS_TIME);
      const double u=now==previousNs ? 1. : double(nextNs-previousNs)/(now-previousNs);
      auto mix=[u](auto &to,const auto &from) {
        to.x=from.x+u*(to.x-from.x);
        to.y=from.y+u*(to.y-from.y);
        to.z=from.z+u*(to.z-from.z);
      };
      mix(out.angular_velocity,previous.angular_velocity);
      mix(out.linear_acceleration,previous.linear_acceleration);
      if (useMeasuredNoise) measuredNoise(out);
      imuPub->publish(out);
      nextNs+=step;
    }
    previous=m;
    previousNs=now;
  }

  void calibration(bool mask) {
    auto path=ament_index_cpp::get_package_share_directory("ouster_os1_sim")+"/config/";
    std::ifstream in(path+(Rev8 ? "rev8_128.csv" : "os1_128.csv"));
    std::string row;
    std::getline(in,row);
    rays.resize(width*height);
    for (unsigned i=0;i<height;++i) {
      unsigned id; double alt,az,x,z; int shift;
      if (!std::getline(in,row) ||
          std::sscanf(row.c_str(),"%u,%lf,%lf,%d,%lf,%lf",&id,&alt,&az,&shift,&x,&z)!=6 ||
          id!=i || std::abs(shift)>=int(width) || (i && std::hypot(x,z)*.001!=offset))
        throw std::runtime_error("Invalid OS1 calibration row "+std::to_string(i));
      offset=std::hypot(x,z)*.001;
      const double phi=alt*M_PI/180.0;
      for (unsigned j=0;j<width;++j) {
        double encoder=-2*M_PI*j/width;
        double angle=encoder-az*M_PI/180.0;
        if (!i) origins[j]=V(x*std::cos(encoder),x*std::sin(encoder),z)*.001;
        auto &ray=rays[j*height+i];
        ray.dir=V(std::cos(phi)*std::cos(angle),std::cos(phi)*std::sin(angle),std::sin(phi));
        ray.pixel=i*width+(j+width+shift)%width;
      }
    }
    // CAD first hits for the default SoyAI mount, keyed by physical beam.
    if (mask) {
      std::ifstream hits(path+(Rev8 ? "rev8_body.csv" : "soy_body.csv"));
      std::getline(hits,row);
      unsigned n=0;
      while(std::getline(hits,row)) {
        unsigned r,j; double dist;
        if (std::sscanf(row.c_str(),"%u,%u,%lf",&r,&j,&dist)!=3 ||
            r>=height || j>=width || !(dist>0) || rays[j*height+r].body)
          throw std::runtime_error("Invalid OS1 body intersection");
        rays[j*height+r].body=dist;
        ++n;
      }
      if (n!=(Rev8 ? 7003u : 6875u)) throw std::runtime_error("Incomplete OS1 body mask");
    }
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
    if constexpr (Rev8) {
      if (const char *seed=std::getenv("RANGER_NOISE_SEED")) {
        const char *end=seed+std::strlen(seed);
        uint32_t s=0;
        const auto parsed=std::from_chars(seed,end,s);
        if (parsed.ec!=std::errc{} || parsed.ptr!=end)
          throw std::invalid_argument("RANGER_NOISE_SEED must be a decimal uint32");
        useMeasuredNoise=true;
        gen.seed(s);
        imuRng.seed(s+413u);
        // Beam calibration stays constant across mapping and navigation.
        std::mt19937 fixed(218);
        std::normal_distribution<double> calibrationError(0.,.002);
        for (auto &b:beamBias) b=calibrationError(fixed);
        std::cerr<<"RANGER_NOISE seed="<<s<<" range_std=0.00125+0.00016*r"
                 <<" beam_std=0.002 IMU=corr_white_rw_640Hz"<<std::endl;
      }
    }
    imuFrame=cfg->Get<std::string>("imu_frame");
    calibration(cfg->Get<bool>("soy_mask"));
    auto field=[this](std::string name, uint32_t offset, uint8_t type) {
      Field f; f.name=name; f.offset=offset; f.datatype=type; f.count=1;
      packet.fields.push_back(f);
    };
    field("x",0,Field::FLOAT32);field("y",4,Field::FLOAT32);field("z",8,Field::FLOAT32);
    field("intensity",16,Field::FLOAT32);field("t",20,Field::UINT32);
    field("reflectivity",24,Field::UINT16);field("ring",26,Field::UINT16);
    field("ambient",28,Field::UINT16);field("range",32,Field::UINT32);
    packet.width=width; packet.height=height; packet.header.frame_id=frame;
    packet.point_step=sizeof(Pixel); packet.row_step=width*sizeof(Pixel);
    packet.is_dense=false; packet.is_bigendian=false;
    packet.data.resize(packet.row_step*height);
    context=std::make_shared<rclcpp::Context>();
    context->init(0,nullptr);
    rclcpp::NodeOptions opts;
    opts.context(context).use_global_arguments(false).start_parameter_services(false).start_parameter_event_publisher(false);
    node=std::make_shared<rclcpp::Node>("sim_"+frame,opts);
    // Rev8: retain bursts while the reader handles a 6 MiB scan. Reliable
    // writers can still serve best-effort sensor subscribers.
    rclcpp::SensorDataQoS cloudQos, imuQos;
    if constexpr (Rev8) {
      cloudQos.reliable().keep_last(8);
      imuQos.reliable().keep_last(1024);
    }
    pub=node->create_publisher<Msg>(base+"/points",cloudQos);
    imuPub=node->create_publisher<Imu>(base+"/imu",imuQos);
    if (!transport.Subscribe(base+"/imu",&OS1System::imuSample,this))
      throw std::runtime_error("Gazebo OS1 IMU subscription failed");
    RCLCPP_INFO(node->get_logger(),"OS1-128 Rev%d ready: 1024x10, 48 bytes, %s",Rev8 ? 8 : 6,pub->get_topic_name());
  }
  void PostUpdate(const gz::UpdateInfo &info,const gz::EntityComponentManager &ecm) override {
    if (info.paused || !pub) return;
    const int64_t now=std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (!link) link=gz::Model(owner).LinkByName(ecm,body);
    if (!link) {
      RCLCPP_ERROR_ONCE(node->get_logger(),"Missing OS1 body: %s",body.c_str());
      return;
    }
    if (start<0 || now<last || now-last>period) {
      start=now; column=0;
      if (!verified) compared=0;
      discover(ecm);
      RCLCPP_INFO(node->get_logger(),"OS1 ray casting against %zu external objects",targets.size());
    }
    if (now==last) return;
    last=now;
    const auto pose=gz::worldPose(link,ecm)*mount;
    if (!column || std::any_of(targets.begin(),targets.end(),
        [&](const Target &t){return !ecm.HasEntity(t.id);})) discover(ecm);
    // Keep the tree across static frames, but update all relative poses
    // for the current rolling scan and detect changes to the world bounds.
    bool rebuild=bounds.size()!=targets.size();
    bounds.resize(targets.size());
    for (size_t k=0; k<targets.size(); ++k) {
      auto &t=targets[k];
      const auto obj=gz::worldPose(t.id,ecm);
      t.relative=obj.Inverse()*pose;
      const Bounds box=boundsOf(t,obj);
      if (rebuild || bounds[k].lo!=box.lo || bounds[k].hi!=box.hi) {
        bounds[k]=box;
        rebuild=true;
      }
    }
    if (rebuild) {
      order.resize(targets.size());
      for (size_t k=0; k<order.size(); ++k) order[k]=k;
      tree.clear();
      if (!order.empty()) {
        tree.reserve(2*order.size()-1);
        buildTree(0,order.size());
      }
    }
    localOrigins.resize(targets.size());
    // A rotation starts at encoder zero. Columns acquire monotonically;
    // storage uses the driver's per-row destagger operation.
    while (now-start >= (column+1)*period/width) {
      const auto &origin=origins[column];
      for (size_t k=0;k<targets.size();++k) {
        auto &tf=targets[k].relative;
        localOrigins[k]=tf.Pos()+tf.Rot().RotateVector(origin);
      }
      const auto o=pose.Pos()+pose.Rot().RotateVector(origin);
      for (unsigned i=0;i<height;++i) {
        const Ray &ray=rays[column*height+i];
        double distance=ray.body ? ray.body : maximum-offset;
        const auto d=pose.Rot().RotateVector(ray.dir);
        // Near-parallel rays fall back to the original full traversal.
        // This avoids any division by zero in the world-frame slab test.
        if (std::abs(d.X())>=1.e-10 && std::abs(d.Y())>=1.e-10 && std::abs(d.Z())>=1.e-10) {
          const std::array<double,3> inv={1./d.X(),1./d.Y(),1./d.Z()};
          for (size_t j=0; j<tree.size();) {
            const auto &branch=tree[j];
            if (!branch.bounds.intersects(o,inv,distance)) {
              j=branch.next;
              continue;
            }
            const size_t k=branch.index;
            if (k<targets.size())
              distance=targets[k].hit(localOrigins[k],ray.dir,distance);
            ++j;
          }
        } else {
          for (size_t k=0; k<targets.size(); ++k)
            distance=targets[k].hit(localOrigins[k],ray.dir,distance);
        }
        if (!verified) {
          double original=ray.body ? ray.body : maximum-offset;
          for (size_t k=0; k<targets.size(); ++k)
            original=targets[k].hit(localOrigins[k],ray.dir,original);
          if (!std::isfinite(distance) || !std::isfinite(original) ||
              std::abs(original-distance)>1.e-7)
            throw std::runtime_error("OS1 BVH ray mismatch at column "+
              std::to_string(column)+" ring "+std::to_string(i));
          ++compared;
          distance=original;
        }
        Pixel p{};
        p.pad=1;
        p.ring=i;
        p.t=column*period/width;
        p.ambient=450;
        if (distance+offset>=minimum && distance<maximum-offset) {
          const double error=useMeasuredNoise ?
            beamBias[i]+(.125+.016*distance)*noise(gen) : noise(gen);
          p.range=std::lround(std::clamp(distance+offset+error,minimum,maximum)*1000.);
          auto v=origin+ray.dir*(p.range*.001-offset);
          p.x=v.X(); p.y=v.Y(); p.z=v.Z();
          // Geometric signal approximation only. No material model.
          p.reflectivity=(distance==ray.body ? 24 : 40);
          p.intensity=std::round(std::clamp(8.*p.reflectivity/(1.+distance*distance),3.,65535.));
        } else {
          p.x=p.y=p.z=std::numeric_limits<float>::quiet_NaN();
        }
        std::memcpy(packet.data.data()+ray.pixel*sizeof(Pixel),&p,sizeof(Pixel));
      }
      if (++column==width) {
        packet.header.stamp=rclcpp::Time(start,RCL_ROS_TIME);
        if (!verified) {
          if (compared!=width*height)
            throw std::runtime_error("Incomplete first scan verification");
          std::cerr<<"RANGER_BVH nodes="<<tree.size()<<" targets="<<targets.size()<<std::endl;
          std::cerr<<"RANGER_RAYS matched="<<compared<<" first_scan="<<(width*height)<<std::endl;
          verified=true;
        }
        pub->publish(packet);
        column=0; start+=period;
      }
    }
  }
};
}
