#pragma once

#include <cmath>

namespace indoor {
// IRLS square-root Huber weight shared by the residual and its Jacobian.
inline double scan_sqrt_weight(double error_m, double delta_m) {
  const double a = std::abs(error_m);
  return delta_m > 0. && a > delta_m ? std::sqrt(delta_m / a) : 1.;
}
}  // namespace indoor
