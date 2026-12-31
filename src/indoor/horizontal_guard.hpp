#pragma once

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

namespace indoor {

// Veto a gross scan jump only while a short, continuous IMU prediction
// contradicts it. Use the existing EKF prediction, never a second IMU factor.
class HorizontalGuard {
 public:
  explicit HorizontalGuard(double max_speed_mps = 0.) : speed_(max_speed_mps) {
    if (!std::isfinite(speed_) || speed_ < 0.)
      throw std::invalid_argument("mapping.horizontal_speed_limit_mps must be finite and nonnegative");
  }

  bool enabled() const { return speed_ > 0.; }

  // The timestamps must cover [previous scan end, current scan end].
  // Include the IMU sample bracketing the end of an interval scan.
  void begin(double stamp) {
    start_ = stamp;
    last_sample_ = stamp;
    continuous_ = true;
  }

  void sample(double stamp) {
    // The bracketing sample is reused at the next scan after a veto.
    if (stamp == last_sample_) return;
    if (!(stamp > last_sample_) || stamp - last_sample_ > .0250001)
      continuous_ = false;
    last_sample_ = stamp;
  }

  bool reject(double stamp, const Eigen::Vector3d &prediction,
              const Eigen::Vector3d &updated, const Eigen::Vector3d &gravity) const {
    const double dt = stamp - start_;
    if (!enabled() || !continuous_ || !(dt > 0. && dt <= .25) ||
        last_sample_ < stamp || !prediction.allFinite() || !updated.allFinite() ||
        !gravity.allFinite() || gravity.squaredNorm() < 1.) return false;
    const Eigen::Vector3d vertical = gravity.normalized();
    const auto horizontal = [&](const Eigen::Vector3d &delta) {
      return (delta - vertical * vertical.dot(delta)).norm();
    };
    const double limit = speed_ * dt;
    // Require a large innovation as well as an implausible speed. A small
    // correction across the speed boundary is not an outlier.
    return horizontal(prediction) < limit && horizontal(updated) > limit &&
           horizontal(updated - prediction) > limit;
  }

 private:
  double speed_, start_ = 0., last_sample_ = 0.;
  bool continuous_ = false;
};
}  // namespace indoor
