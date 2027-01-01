#pragma once
#include <cmath>

namespace indoor {
// A single empty 10 Hz window can occur in an otherwise continuous stream.
// Never extrapolate, chain synthetic intervals or reuse this for interval IMUs.
inline double gapFraction(double left, double previous_end, double end, double right)
{
    constexpr double max_gap_s = 0.150;
    if (!(std::isfinite(left) && std::isfinite(previous_end) &&
          std::isfinite(end) && std::isfinite(right) &&
          left <= previous_end && previous_end < end && end < right &&
          right - left <= max_gap_s))
        return -1.;
    return (end - left) / (right - left);
}
}  // namespace indoor
