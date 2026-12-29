#include "../src/table_timing_policy.hpp"
#include <cassert>
#include <limits>

int main() {
  using prism_test::reduceTableTiming;
  assert(reduceTableTiming(.6265,.00009,0.,false));
  assert(!reduceTableTiming(.6265,.0001,0.,false));
  assert(reduceTableTiming(.6265,-.0001,0.,true));
  assert(reduceTableTiming(.6265,.001,0.,true));
  assert(!reduceTableTiming(.6265,-.001001,0.,true));
  assert(!reduceTableTiming(.30,0.,0.,true));
  assert(!reduceTableTiming(.6265,0.,.0001,true));
  assert(!reduceTableTiming(.6265,std::numeric_limits<double>::quiet_NaN(),0.,true));
}
