#pragma once

#include <Eigen/Core>

namespace indoor {
using PoseCovariance = Eigen::Matrix<double, 6, 6>;

// IKFoM stores world position followed by a right-multiplicative SO(3)
// error. ROS pose covariance uses position and fixed-axis rotation errors
// in the parent frame. Rotate the cross terms together with the angles.
inline PoseCovariance parent_pose_covariance(const PoseCovariance &pose,
                                            const Eigen::Matrix3d &rotation) {
  PoseCovariance basis = PoseCovariance::Identity();
  basis.bottomRightCorner<3, 3>() = rotation;
  return basis * pose * basis.transpose();
}
}  // namespace indoor
