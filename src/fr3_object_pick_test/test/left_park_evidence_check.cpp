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
  // Direct transit: the alternative pose is accepted, other poses are not.
  LeftParkEvidence d;auto pregrasp=e.target;pregrasp[0]=.9;
  d.observe(pregrasp,still,1,0);d.observe(pregrasp,still,2,.3);d.observe(pregrasp,still,3,.6);check(!d.ready(.6));
  d.acceptAlso(pregrasp);
  d.observe(pregrasp,still,4,1.);d.observe(pregrasp,still,5,1.3);d.observe(pregrasp,still,6,1.6);check(d.ready(1.6));
  d.observe(d.target,still,7,1.7);d.observe(d.target,still,8,2.);d.observe(d.target,still,9,2.3);check(d.ready(2.3));
  auto between=pregrasp;between[0]=.45;
  d.observe(between,still,10,2.4);check(!d.ready(2.4));
}
