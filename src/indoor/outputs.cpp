#include "outputs.hpp"
#include "refiner.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>

#include <array>
#include <cstring>
#include <memory>
#include <stdexcept>

namespace indoor {
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::PointCloud2;

// FAST-LIO publishes native, little-endian FLOAT32 XYZ. Keep intensity,
// padding, field offsets and organized layout when correcting the cloud.
class XYZ {
  Scan &msg_;
  std::array<size_t, 3> offset_{};
 public:
  explicit XYZ(Scan &msg) : msg_(msg) {
    if (msg.is_bigendian || !msg.width || !msg.height ||
        size_t(msg.point_step) * msg.width > msg.row_step ||
        size_t(msg.row_step) * msg.height > msg.data.size())
      throw std::invalid_argument("Invalid registered cloud layout");
    for (size_t i = 0; i < 3; ++i) {
      const auto it = std::find_if(msg.fields.begin(), msg.fields.end(),
          [i](const auto &f) { return f.name == std::string(1, "xyz"[i]); });
      if (it == msg.fields.end() || it->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          it->count != 1 || size_t(it->offset) + sizeof(float) > msg.point_step)
        throw std::invalid_argument("Expected FLOAT32 x, y and z");
      offset_[i] = it->offset;
    }
  }

  template<typename Callback>
  void each(Callback callback) {
    for (size_t row = 0; row < msg_.height; ++row) {
      for (size_t col = 0; col < msg_.width; ++col) {
        auto ptr = msg_.data.data() + row * msg_.row_step + col * msg_.point_step;
        Vec p;
        for (size_t j = 0; j < 3; ++j) {
          float v;
          std::memcpy(&v, ptr + offset_[j], sizeof(v));
          p[j] = v;
        }
        if (!p.allFinite()) continue;
        if (callback(p)) {
          for (size_t j = 0; j < 3; ++j) {
            const float v = static_cast<float>(p[j]);
            std::memcpy(ptr + offset_[j], &v, sizeof(v));
          }
        }
      }
    }
  }
};

class IndoorOutputs final : public Outputs {
  rclcpp::Node &node_;
  std::unique_ptr<Refiner> refiner_;
  Quat initial_ = Quat::Identity();
  std::string frame_;
  rclcpp::Publisher<Odom>::SharedPtr corrected_, prediction_;
  rclcpp::Publisher<Scan>::SharedPtr cloud_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr matches_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr condition_;
 public:
  explicit IndoorOutputs(rclcpp::Node &node) : node_(node) {
    Options options;
    options.preserve_raw_xy_yaw = node.declare_parameter("preserve_raw_xy_yaw", false);
    condition_ = node.create_publisher<std_msgs::msg::Float64>("lio/conditioning", 10);
    options.imu_prior = node.declare_parameter("use_imu_prior", false);
    options.ground = node.declare_parameter("use_ground", false);
    options.level_ground_tilt = node.declare_parameter("level_ground_tilt", true);
    options.sensor_height = node.declare_parameter("imu_height", 0.41);
    if (!(options.sensor_height > 0 && options.sensor_height < 5))
      throw std::invalid_argument("imu_height must be in metres");
    frame_ = node.declare_parameter<std::string>("output_frame", "lio_local");
    if (node.declare_parameter("level_from_lidar", false)) {
      const auto r = node.has_parameter("mapping.extrinsic_R")
          ? node.get_parameter("mapping.extrinsic_R").as_double_array()
          : node.declare_parameter<std::vector<double>>(
              "mapping.extrinsic_R", {1., 0., 0., 0., 1., 0., 0., 0., 1.});
      if (r.size() != 9) throw std::invalid_argument("Expected 9 extrinsic_R elements");
      const Eigen::Matrix3d m = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(r.data());
      if (!m.allFinite() || !m.isUnitary(1e-4) || m.determinant() < 0)
        throw std::invalid_argument("Invalid lidar-to-IMU rotation");
      initial_ = Quat(m.transpose()).normalized();
    }
    if (options.imu_prior && options.preserve_raw_xy_yaw)
      RCLCPP_WARN(node.get_logger(), "preserve_raw_xy_yaw disables the horizontal IMU prior");
    refiner_.reset(new Refiner(options));
    corrected_ = node.create_publisher<Odom>("planar/odometry", 10);
    cloud_ = node.create_publisher<Scan>("planar/cloud", 5);
    prediction_ = node.create_publisher<Odom>("lio/imu_prediction", 20);
    matches_ = node.create_publisher<std_msgs::msg::Int32>("lio/matches", 10);
  }

 private:
  Odom message(const State &state, const std::string &child) const {
    Odom msg;
    msg.header.stamp = rclcpp::Time(state.stamp);
    msg.header.frame_id = frame_;
    msg.child_frame_id = child;
    auto &p = msg.pose.pose.position;
    auto &q = msg.pose.pose.orientation;
    p.x = state.p.x();
    p.y = state.p.y();
    p.z = state.p.z();
    q.x = state.q.x();
    q.y = state.q.y();
    q.z = state.q.z();
    q.w = state.q.w();
    auto &v = msg.twist.twist.linear;
    const Vec local = state.q.conjugate() * state.v;
    v.x = local.x();
    v.y = local.y();
    v.z = local.z();
    return msg;
  }

  void imu(const Imu &imu) override {
    const auto &a = imu.linear_acceleration;
    const auto &w = imu.angular_velocity;
    Sample s{rclcpp::Time(imu.header.stamp).nanoseconds(), Vec(a.x,a.y,a.z), Vec(w.x,w.y,w.z)};
    State predicted;
    if (refiner_->imu(s) && refiner_->prediction(predicted)) {
      auto msg = message(predicted, "imu_prediction");
      msg.twist.twist.angular = w;
      prediction_->publish(msg);
    }
  }

  void scan(const Odom &odom, Scan &scan) override {
    const Time t = rclcpp::Time(odom.header.stamp).nanoseconds();
    if (t != rclcpp::Time(scan.header.stamp).nanoseconds()) return;
    if (odom.header.frame_id != scan.header.frame_id) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "Ignoring inconsistent input frames");
      return;
    }
    const auto &p = odom.pose.pose.position;
    const auto &q = odom.pose.pose.orientation;
    State raw;
    raw.stamp = t;
    raw.p = initial_ * Vec(p.x,p.y,p.z);
    raw.q = initial_ * Quat(q.w,q.x,q.y,q.z);
    if (!raw.p.allFinite() || !raw.q.coeffs().allFinite() || raw.q.norm() < 1e-8) return;
    raw.q.normalize();
    try {
      XYZ xyz(scan);
      Cloud points;
      points.reserve(size_t(scan.width) * scan.height);
      xyz.each([&](Vec &point) {
        points.push_back(initial_ * point);
        return false;
      });
      if (points.empty()) return;
      State result;
      std_msgs::msg::Int32 count;
      count.data = refiner_->correct(raw, points, result);
      if (count.data < 0) return;
      size_t i = 0;
      xyz.each([&](Vec &point) {
        point = points[i++];
        return true;
      });
      scan.header.frame_id = frame_;
      corrected_->publish(message(result, "planar_body"));
      cloud_->publish(scan);
      matches_->publish(count);
      std_msgs::msg::Float64 quality;
      quality.data = count.data >= 35 ? refiner_->conditioning() : -1.;
      condition_->publish(quality);
    } catch (const std::invalid_argument &error) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", error.what());
    }
  }
};

std::unique_ptr<Outputs> make_outputs(rclcpp::Node &node) {
  return std::make_unique<IndoorOutputs>(node);
}
}  // namespace indoor
