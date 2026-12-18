#include <stdexcept>
#include "../src/left_park_evidence.hpp"
void check(bool value) {if(!value) throw std::runtime_error("Parking evidence check failed");}
int main() {
  using prism::LeftParkEvidence;
  std::array<double,7> still{};
  LeftParkEvidence e;
  check(!e.ready(0));
  e.observe(e.target,still,1,0);e.observe(e.target,still,2,.3);
  check(!e.ready(.3));
  e.observe(e.target,still,3,.6);check(e.ready(.6));check(!e.ready(1.7));
  // Replaying a timestamp cannot refresh a stale stream.
  e.observe(e.target,still,3,1.8);check(!e.ready(1.8));
  auto moving=still;moving[2]=.02;
  e.observe(e.target,moving,4,1.9);check(!e.ready(1.9));
  auto wrong=e.target;wrong[0]+=.01;
  e.observe(wrong,still,5,2.);check(!e.ready(2.));
  e.observe(e.target,still,6,2.1);e.observe(e.target,still,7,2.4);
  e.observe(e.target,still,8,2.7);check(e.ready(2.7));
  auto invalid=e.target;invalid[1]=std::numeric_limits<double>::quiet_NaN();
  e.observe(invalid,still,9,2.8);check(!e.ready(2.8));
  // A gap starts a new settling window.
  e.observe(e.target,still,10,5.);check(!e.ready(5.));
}
