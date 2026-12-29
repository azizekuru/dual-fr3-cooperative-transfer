#pragma once
#include <algorithm>
#include <cmath>

namespace prism_test {
inline double seatingStep(double gap, bool first, bool supported, bool adaptive,
                          bool two_step=false) {
  // Only combine free travel after grip relaxation. Keep the final approach unchanged.
  if (adaptive && two_step && first && !supported && gap >= .0018 && gap <= .00203)
    return std::min(.00165, gap - .00038);
  if (adaptive && first && !supported && gap > .0011 && gap <= .0025)
    return std::min(.0015, gap - .00055);
  return std::min(.0005, std::max(.00005, gap + .0001));
}
}
