#pragma once
#include <cmath>

namespace prism_test {
// Eligibility only. The Cartesian validation still uses the actual 3D displacement.
inline bool reduceTableTiming(double distance, double dz, double angle, bool adaptive_across) {
  return std::isfinite(distance) && distance>.30 && std::abs(angle)<.0001 &&
    (std::abs(dz)<.0001 || (adaptive_across && std::abs(dz)<=.001));
}
}
