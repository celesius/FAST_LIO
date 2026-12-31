#pragma once

#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace indoor {
// Both adapters run on a single executor. The scan is corrected in place
// after its original contents have been published in camera_init.
class Outputs {
 public:
  virtual ~Outputs() = default;
  virtual void imu(const sensor_msgs::msg::Imu &imu) = 0;
  virtual void scan(const nav_msgs::msg::Odometry &odom, sensor_msgs::msg::PointCloud2 &cloud) = 0;
};

std::unique_ptr<Outputs> make_outputs(rclcpp::Node &node);
}  // namespace indoor
