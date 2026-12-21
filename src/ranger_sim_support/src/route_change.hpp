#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <nav_msgs/msg/path.hpp>
namespace ranger {
// Compare the remaining route at equal arc lengths, not message stamps,
// waypoint counts, or already travelled sections. Linear time and ordered.
inline bool route_changed(const nav_msgs::msg::Path &old,const nav_msgs::msg::Path &next) {
  if (old.poses.empty() || next.poses.empty() || old.header.frame_id!=next.header.frame_id)
    return true;
  if (old.poses.back().pose!=next.poses.back().pose) return true;
  using P=geometry_msgs::msg::Point;
  auto distance=[](const P &a,const P &b){return std::hypot(a.x-b.x,a.y-b.y);};
  const auto &start=next.poses.front().pose.position;
  size_t first=0;
  double best=distance(start,old.poses[0].pose.position);
  for (size_t i=1;i<old.poses.size();++i) {
    double d=distance(start,old.poses[i].pose.position);
    if (d<best) {first=i;best=d;}
  }
  auto samples=[&](const nav_msgs::msg::Path &path,size_t from) {
    std::vector<P> out;
    P a=path.poses[from].pose.position;
    out.push_back(a);
    double step=.05;
    for (size_t i=from+1;i<path.poses.size();++i) {
      const auto &b=path.poses[i].pose.position;
      double len=distance(a,b);
      while (len>=step) {
        a.x+=(b.x-a.x)*step/len; a.y+=(b.y-a.y)*step/len;
        out.push_back(a);
        len-=step; step=.05;
      }
      step-=len;
      a=b;
    }
    out.push_back(a);
    return out;
  };
  auto a=samples(old,first),b=samples(next,0);
  if (a.size()>b.size()+4 || b.size()>a.size()+4) return true;
  for (size_t i=0;i<std::min(a.size(),b.size());++i)
    if (distance(a[i],b[i])>=.12) return true;
  return false;
}
}
