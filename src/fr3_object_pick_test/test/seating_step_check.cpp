#include "../src/seating_step.hpp"
#include <cassert>

int main() {
  using prism_test::seatingStep;
  assert(seatingStep(.002,true,false,false)==.0005);
  assert(seatingStep(.002,true,true,true)==.0005);
  assert(seatingStep(.002,false,false,true)==.0005);
  assert(seatingStep(.0011,true,false,true)==.0005);
  assert(seatingStep(.0026,true,false,true)==.0005);
  assert(seatingStep(.0025,true,false,true)==.0015);
  for(int um=1101;um<=2500;++um) {
    const double gap=um*1e-6, step=seatingStep(gap,true,false,true);
    assert(step>.0005 && step<=.0015 && gap-step>=.00055-1e-12);
  }
  assert(seatingStep(.0001,true,false,true)==.0002);
  for (double gap : {.0019310,.0019522,.0019950,.0020006,.0019879,.0019806}) {
    const auto step=seatingStep(gap,true,false,true,true);
    assert(std::abs(gap-step-.00038)<1e-12 && step<=.00165);
    // Include 20 micrometres of residual travel error from the previous run.
    const auto remaining=gap-step+.00002;
    const auto fine=seatingStep(remaining,false,false,true,true);
    assert(fine<=.0005 && fine>remaining);
  }
  for (double gap : {.001799,.002031,.00035,.0025})
    assert(seatingStep(gap,true,false,true,true)==seatingStep(gap,true,false,true));
  assert(seatingStep(.002,false,false,true,true)==.0005);
  assert(seatingStep(.002,true,true,true,true)==.0005);
  assert(seatingStep(.002,true,false,false,true)==.0005);
}
