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
  // Direct transit: the park may end at the next pregrasp instead of ready
  // (ready stays the fallback). A sample is valid at either pose.
  void acceptAlso(const std::array<double,7> & other) {alternative_=other;has_alternative_=true;}
  void observe(const std::array<double,7> & q, const std::array<double,7> & velocity,
               int64_t stamp, double received) {
    if(stamp<=stamp_) return;
    stamp_=stamp;received_=received;
    bool valid=std::isfinite(received),at_ready=true,at_alternative=has_alternative_;
    for(size_t i=0;i<q.size();++i) {
      valid=valid && std::isfinite(q[i]) && std::isfinite(velocity[i]) && std::abs(velocity[i])<.01;
      at_ready=at_ready && std::abs(q[i]-target[i])<.005;
      at_alternative=at_alternative && std::abs(q[i]-alternative_[i])<.005;
    }
    valid=valid && (at_ready || at_alternative);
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
  std::array<double,7> alternative_{};
  bool has_alternative_=false;
};
}
