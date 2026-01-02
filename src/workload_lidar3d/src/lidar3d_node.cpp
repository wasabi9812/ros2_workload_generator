#include <algorithm>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{
constexpr std::size_t kPointStepBytes = 16;  // x, y, z, intensity as float32

sensor_msgs::msg::PointField makeField(const std::string & name, uint32_t offset)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  return field;
}
}  // namespace

class Lidar3DPublisherNode : public rclcpp::Node
{
public:
  Lidar3DPublisherNode()
  : Node("workload_lidar3d")
  {
    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "/lidar3d");
    topic_count_ = declare_parameter<int>("topic_count", 8);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 10.0);
    target_bps_ = declare_parameter<int64_t>("target_bps", 0);
    msg_bytes_param_ = declare_parameter<int>("msg_bytes", 200000);
    overhead_bytes_ = declare_parameter<int>("overhead_bytes", 0);
    frame_id_ = declare_parameter<std::string>("frame_id", "lidar");

    compute_payload_bytes();
    init_publishers();

    if (publish_rate_hz_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(),
        "publish_rate_hz (%.2f) must be > 0. Timer not started.", publish_rate_hz_);
      return;
    }

    using namespace std::chrono_literals;
    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(period, [this]() { publish_once(); });
  }

private:
  struct TopicBundle
  {
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher;
    sensor_msgs::msg::PointCloud2 message;
  };

  void compute_payload_bytes()
  {
    if (topic_count_ <= 0) {
      RCLCPP_WARN(get_logger(), "topic_count must be > 0. Forcing to 1.");
      topic_count_ = 1;
    }
    if (publish_rate_hz_ <= 0.0) {
      publish_rate_hz_ = 10.0;
      RCLCPP_WARN(get_logger(), "publish_rate_hz must be > 0. Defaulting to %.2f", publish_rate_hz_);
    }

    if (target_bps_ > 0) {
      const double bytes_per_sec_total = static_cast<double>(target_bps_) / 8.0;
      const double bytes_per_sec_per_topic = bytes_per_sec_total / static_cast<double>(topic_count_);
      const double bytes_per_msg = bytes_per_sec_per_topic / publish_rate_hz_;
      payload_bytes_ = std::max<int>(1, static_cast<int>(bytes_per_msg) - overhead_bytes_);
    } else {
      payload_bytes_ = std::max(1, msg_bytes_param_ - overhead_bytes_);
    }

    RCLCPP_INFO(
      get_logger(),
      "Configured payload: topic_prefix=%s topics=%d rate=%.2fHz target_bps=%ld "
      "payload_bytes_per_msg=%d (overhead=%d)",
      topic_prefix_.c_str(), topic_count_, publish_rate_hz_, static_cast<long>(target_bps_),
      payload_bytes_, overhead_bytes_);
  }

  void init_publishers()
  {
    topics_.resize(static_cast<std::size_t>(topic_count_));
    for (int i = 0; i < topic_count_; ++i) {
      const std::string topic_name = topic_prefix_ + "/t" + std::to_string(i);
      topics_[static_cast<std::size_t>(i)].publisher =
        create_publisher<sensor_msgs::msg::PointCloud2>(topic_name, rclcpp::QoS{10});
      topics_[static_cast<std::size_t>(i)].message = make_pointcloud_message(i);
    }
  }

  sensor_msgs::msg::PointCloud2 make_pointcloud_message(int index) const
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame_id_ + "_" + std::to_string(index);
    msg.height = 1;

    const int width = std::max<int>(
      1, (payload_bytes_ + static_cast<int>(kPointStepBytes) - 1) /
           static_cast<int>(kPointStepBytes));
    const int actual_point_step = static_cast<int>(kPointStepBytes);
    msg.width = static_cast<uint32_t>(width);
    msg.point_step = static_cast<uint32_t>(actual_point_step);
    msg.row_step = msg.point_step * msg.width;

    msg.fields = {
      makeField("x", 0),
      makeField("y", 4),
      makeField("z", 8),
      makeField("intensity", 12)};

    const auto payload_size = static_cast<std::size_t>(msg.row_step * msg.height);
    msg.data.resize(payload_size);
    std::generate(msg.data.begin(), msg.data.end(), [n = 0]() mutable { return static_cast<uint8_t>(n++); });
    msg.is_bigendian = false;
    msg.is_dense = true;

    return msg;
  }

  void publish_once()
  {
    const auto stamp = this->now();
    for (std::size_t i = 0; i < topics_.size(); ++i) {
      auto & bundle = topics_[i];
      bundle.message.header.stamp = stamp;
      bundle.message.header.frame_id = frame_id_ + "_" + std::to_string(i);
      bundle.publisher->publish(bundle.message);
    }
  }

  std::string topic_prefix_;
  int topic_count_{0};
  double publish_rate_hz_{10.0};
  int64_t target_bps_{0};
  int msg_bytes_param_{0};
  int overhead_bytes_{0};
  int payload_bytes_{1};
  std::string frame_id_;

  std::vector<TopicBundle> topics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Lidar3DPublisherNode>());
  rclcpp::shutdown();
  return 0;
}
