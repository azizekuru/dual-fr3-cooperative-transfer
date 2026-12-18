#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <limits>

namespace prism {
// A handoff observation, not permission for simultaneous trajectories.
// Requires distinct, complete samples; a frozen joint stream cannot pass.
class LeftParkEvidence {
public:
  inline static constexpr std::array<double,7> target{0,-.785,0,-2.356,0,1.571,.785};
  void observe(const std::array<double,7> & q, const std::array<double,7> & velocity,
               int64_t stamp, double received) {
    if(stamp<=stamp_) return;
    stamp_=stamp;received_=received;
    bool valid=std::isfinite(received);
    for(size_t i=0;i<q.size();++i)
      valid=valid && std::isfinite(q[i]) && std::isfinite(velocity[i]) &&
        std::abs(q[i]-target[i])<.005 && std::abs(velocity[i])<.01;
    if(!valid) {count_=0;since_=received;return;}
    if(!count_ || received-last_valid_>1.) {since_=received;count_=0;}
    ++count_;last_valid_=received;
  }
  bool ready(double now) const {
    return std::isfinite(now) && count_>=3 && now>=received_ &&
      now-received_<1. && received_-since_>=.5;
  }
private:
  int64_t stamp_=std::numeric_limits<int64_t>::min();
  double received_=-1e9,last_valid_=-1e9,since_=0;
  unsigned count_=0;
};
}
