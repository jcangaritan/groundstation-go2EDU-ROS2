// livox_custom_to_pc2.cpp
// Converts livox_ros_driver2/msg/CustomMsg into sensor_msgs/msg/PointCloud2 with the
// fields EllipseLIO reads for lidar.type = 1 (LivoxPoint):
//   x, y, z (float32), intensity (float32), tag (uint8), line (uint8), timestamp (float64)
// timestamp is the absolute time of each point in nanoseconds (timebase + offset_time),
// which is how livox_ros_driver2 fills it in its PointCloud2 output and how EllipseLIO
// interprets it (rclcpp::Time(timestamp)).
//
// Parameters:
//   input_topic  (default /livox/lidar)      CustomMsg
//   output_topic (default /livox/lidar_pc2)  PointCloud2
//   min_range    (default 0.0 m)             drop points closer than this (0 = keep all)
//   drop_tag_noise (default false)           drop points whose tag marks them as noise
//   imu_input_topic  (default "", off)       if set, republish this Imu with the acceleration
//   imu_output_topic (default /livox/imu_ms2)  multiplied by imu_accel_scale: the MID-360 IMU
//   imu_accel_scale  (default 9.80665)       gives g, RKO-LIO expects m/s^2

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace {

struct PackedPoint {  // 32-byte layout, timestamp 8-byte aligned
  float x, y, z, intensity;  // offsets 0, 4, 8, 12
  uint8_t tag, line;         // offsets 16, 17
  uint8_t pad[6];            // offsets 18..23
  double timestamp;          // offset 24
};
static_assert(sizeof(PackedPoint) == 32, "unexpected point size");

sensor_msgs::msg::PointField Field(const std::string& name, uint32_t offset, uint8_t type) {
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = type;
  f.count = 1;
  return f;
}

}  // namespace

class LivoxCustomToPc2 : public rclcpp::Node {
 public:
  LivoxCustomToPc2() : Node("livox_custom_to_pc2") {
    const auto in = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const auto out = declare_parameter<std::string>("output_topic", "/livox/lidar_pc2");
    min_range_ = declare_parameter<double>("min_range", 0.0);
    drop_noise_ = declare_parameter<bool>("drop_tag_noise", false);

    using sensor_msgs::msg::PointField;
    fields_ = {Field("x", 0, PointField::FLOAT32),        Field("y", 4, PointField::FLOAT32),
               Field("z", 8, PointField::FLOAT32),        Field("intensity", 12, PointField::FLOAT32),
               Field("tag", 16, PointField::UINT8),       Field("line", 17, PointField::UINT8),
               Field("timestamp", 24, PointField::FLOAT64)};

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(out, rclcpp::QoS(100));
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        in, rclcpp::QoS(100),
        [this](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr m) { OnMsg(*m); });
    RCLCPP_INFO(get_logger(), "converting %s (CustomMsg) -> %s (PointCloud2)", in.c_str(), out.c_str());

    const auto imu_in = declare_parameter<std::string>("imu_input_topic", "");
    const auto imu_out = declare_parameter<std::string>("imu_output_topic", "/livox/imu_ms2");
    acc_scale_ = declare_parameter<double>("imu_accel_scale", 9.80665);
    if (!imu_in.empty()) {
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_out, rclcpp::QoS(2000));
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          imu_in, rclcpp::QoS(2000), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
            sensor_msgs::msg::Imu o = *m;
            o.linear_acceleration.x *= acc_scale_;
            o.linear_acceleration.y *= acc_scale_;
            o.linear_acceleration.z *= acc_scale_;
            imu_pub_->publish(std::move(o));
          });
      RCLCPP_INFO(get_logger(), "republishing %s -> %s with acceleration x %.5f", imu_in.c_str(), imu_out.c_str(), acc_scale_);
    }
  }

 private:
  void OnMsg(const livox_ros_driver2::msg::CustomMsg& m) {
    sensor_msgs::msg::PointCloud2 pc;
    pc.header = m.header;
    pc.height = 1;
    pc.fields = fields_;
    pc.is_bigendian = false;
    pc.point_step = sizeof(PackedPoint);
    pc.is_dense = true;
    pc.data.resize(m.points.size() * sizeof(PackedPoint));

    const double r2min = min_range_ * min_range_;
    size_t n = 0;
    for (const auto& p : m.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      if (r2min > 0.0 && (p.x * p.x + p.y * p.y + p.z * p.z) < r2min) continue;
      // Livox tag bits 0-1 / 2-3 / 4-5: 00 = normal; others flag noise (spatial, intensity, other)
      if (drop_noise_ && (p.tag & 0x3F) != 0) continue;
      PackedPoint q{};
      q.x = p.x; q.y = p.y; q.z = p.z;
      q.intensity = static_cast<float>(p.reflectivity);
      q.tag = p.tag; q.line = p.line;
      q.timestamp = static_cast<double>(m.timebase) + static_cast<double>(p.offset_time);
      std::memcpy(&pc.data[n * sizeof(PackedPoint)], &q, sizeof(PackedPoint));
      ++n;
    }
    pc.width = static_cast<uint32_t>(n);
    pc.data.resize(n * sizeof(PackedPoint));
    pc.row_step = pc.width * pc.point_step;
    pub_->publish(std::move(pc));
  }

  double min_range_{0.0};
  double acc_scale_{9.80665};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  bool drop_noise_{false};
  std::vector<sensor_msgs::msg::PointField> fields_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxCustomToPc2>());
  rclcpp::shutdown();
  return 0;
}
