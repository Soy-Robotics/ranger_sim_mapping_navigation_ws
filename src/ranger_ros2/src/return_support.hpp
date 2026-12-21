#pragma once
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace ranger {
// Compare in odom at the measurement stamps, so a moving robot and AMCL
// corrections do not change the location of a stationary thin obstacle.
struct ReturnPoint { double x, y; std::size_t beam{0}; };
class ReturnSupport
{
  std::vector<ReturnPoint> previous_;
  int64_t previous_ns_{0};
  static bool near(const ReturnPoint &a, const ReturnPoint &b, double r) {
    const double dx=a.x-b.x, dy=a.y-b.y;
    return dx*dx+dy*dy <= r*r;
  }
public:
  void reset() {previous_.clear(); previous_ns_=0;}
  // Call exactly once per distinct aligned LaserScan. Include unconfirmed
  // returns in history so a single beam hitting a pole survives on frame 2.
  std::vector<ReturnPoint> filter(std::vector<ReturnPoint> input, int64_t stamp) {
    std::vector<ReturnPoint> out;
    if (stamp<=previous_ns_) return out;
    if (stamp-previous_ns_>250000000LL) previous_.clear();
    out.reserve(input.size());
    for (const auto &p : input) {
      bool supported=false;
      for (const auto &q : input) {
        if (&p!=&q && near(p,q,0.06)) {supported=true; break;}
      }
      if (!supported) {
        for (const auto &q : previous_) {
          if (near(p,q,0.10)) {supported=true; break;}
        }
      }
      if (supported) out.push_back(p);
    }
    previous_=std::move(input);
    previous_ns_=stamp;
    return out;
  }
};
} // namespace ranger
