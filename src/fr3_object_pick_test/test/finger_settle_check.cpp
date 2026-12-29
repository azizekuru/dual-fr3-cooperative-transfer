#include "../src/finger_settle.hpp"
#include <cassert>
#include <limits>

int main() {
  using namespace std::chrono_literals;
  using prism_test::FingerWindow;
  const std::chrono::steady_clock::time_point t{};
  FingerWindow open(t), grasp(t), stuck(t), moving(t), missing(t), invalid(t), stale(t);
  for(int i=1;i<=7;++i) {
    auto now=t+20ms*i;
    assert(open.ready(now,{now,now},{.04,.04},false,.02,.04)==(i==7));
    assert(grasp.ready(now,{now,now},{.02,.02},true,.02,.0195)==(i==7));
    assert(!stuck.ready(now,{now,now},{.04,.03},false,.02,.04));
    assert(!moving.ready(now,{now,now},{.04,.04-i*.00008},false,.02,.04));
    assert(!missing.ready(now,{now,t+20ms},{.04,.04},false,.02,.04));
    assert(!invalid.ready(now,{now,now},{.04,std::numeric_limits<double>::quiet_NaN()},false,.02,.04));
    if(i!=7) assert(!stale.ready(now,{now,now},{.04,.04},false,.02,.04));
  }
  assert(!stale.ready(t+230ms,{t+230ms,t+230ms},{.04,.04},false,.02,.04));
}
