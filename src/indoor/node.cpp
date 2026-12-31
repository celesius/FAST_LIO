#include "outputs.hpp"
#include <cstdint>
#include <map>

namespace indoor {
using Time = std::int64_t;
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::PointCloud2;

class IndoorNode : public rclcpp::Node {
  struct Pair {
    Odom::ConstSharedPtr odom;
    Scan::SharedPtr scan;
  };
  std::map<Time, Pair> pending_;
  std::unique_ptr<Outputs> outputs_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Scan>::SharedPtr scan_;

 public:
  IndoorNode() : Node("indoor_lio"), outputs_(make_outputs(*this)) {
    const auto topic = declare_parameter<std::string>("common.imu_topic", "/imu/data");
    imu_ = create_subscription<Imu>(topic, rclcpp::SensorDataQoS().keep_last(200),
        [this](Imu::ConstSharedPtr msg) { outputs_->imu(*msg); });
    odom_ = create_subscription<Odom>("Odometry", 20, [this](Odom::ConstSharedPtr msg) {
      const Time t = rclcpp::Time(msg->header.stamp).nanoseconds();
      pending_[t].odom = msg;
      pair(t);
    });
    scan_ = create_subscription<Scan>("cloud_registered", 10, [this](Scan::SharedPtr msg) {
      const Time t = rclcpp::Time(msg->header.stamp).nanoseconds();
      pending_[t].scan = msg;
      pair(t);
    });
  }

 private:
  void pair(Time t) {
    // Single-threaded callbacks. Never pair merely adjacent timestamps.
    while (pending_.size() > 16) pending_.erase(pending_.begin());
    const auto it = pending_.find(t);
    if (it == pending_.end() || !it->second.odom || !it->second.scan) return;
    Pair input = std::move(it->second);
    pending_.erase(it);
    outputs_->scan(*input.odom, *input.scan);
  }
};
}  // namespace indoor

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<indoor::IndoorNode>());
  rclcpp::shutdown();
  return 0;
}
