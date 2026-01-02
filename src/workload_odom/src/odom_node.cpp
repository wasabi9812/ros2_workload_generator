#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"

class OdomWorkloadNode : public rclcpp::Node
{
public:
  OdomWorkloadNode()
  : Node("workload_odom")
  {
    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "/odom");
    topic_count_ = declare_parameter<int>("topic_count", 4);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);
    target_bps_ = declare_parameter<int64_t>("target_bps", 0);
    msg_bytes_param_ = declare_parameter<int>("msg_bytes", 0);
    overhead_bytes_ = declare_parameter<int>("overhead_bytes", 0);
    frame_id_prefix_ = declare_parameter<std::string>("frame_id_prefix", "odom");
    child_frame_id_prefix_ = declare_parameter<std::string>("child_frame_id_prefix", "base_link");
    publish_payload_ = declare_parameter<bool>("publish_payload", true);
    payload_topic_suffix_ = declare_parameter<std::string>("payload_topic_suffix", "payload");

    compute_payload_bytes();
    init_publishers();

    if (publish_rate_hz_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(), "publish_rate_hz (%.2f) must be > 0. Timer not started.", publish_rate_hz_);
      return;
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(period, [this]() { publish_once(); });
  }

private:
  struct TopicBundle
  {
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    nav_msgs::msg::Odometry odom_msg;

    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr payload_pub;
    std_msgs::msg::UInt8MultiArray payload_msg;
    bool has_payload{false};
  };

  void compute_payload_bytes()
  {
    if (topic_count_ <= 0) {
      RCLCPP_WARN(get_logger(), "topic_count must be > 0. Forcing to 1.");
      topic_count_ = 1;
    }
    if (publish_rate_hz_ <= 0.0) {
      publish_rate_hz_ = 50.0;
      RCLCPP_WARN(get_logger(), "publish_rate_hz must be > 0. Defaulting to %.2f", publish_rate_hz_);
    }

    if (!publish_payload_) {
      payload_bytes_ = 0;
      RCLCPP_INFO(get_logger(), "publish_payload=false, odometry payload generator disabled.");
      return;
    }

    if (target_bps_ > 0) {
      const double bytes_per_sec_total = static_cast<double>(target_bps_) / 8.0;
      const double bytes_per_sec_per_topic = bytes_per_sec_total / static_cast<double>(topic_count_);
      const double bytes_per_msg = bytes_per_sec_per_topic / publish_rate_hz_;
      payload_bytes_ = std::max<int>(1, static_cast<int>(bytes_per_msg) - overhead_bytes_);
    } else {
      payload_bytes_ = std::max(0, msg_bytes_param_ - overhead_bytes_);
    }

    RCLCPP_INFO(
      get_logger(),
      "Odom payload config: topic_prefix=%s topics=%d rate=%.2fHz target_bps=%ld "
      "payload_bytes_per_msg=%d (overhead=%d, publish_payload=%s)",
      topic_prefix_.c_str(), topic_count_, publish_rate_hz_, static_cast<long>(target_bps_),
      payload_bytes_, overhead_bytes_, publish_payload_ ? "true" : "false");
  }

  void init_publishers()
  {
    topics_.resize(static_cast<std::size_t>(topic_count_));

    for (int i = 0; i < topic_count_; ++i) {
      const std::string topic_name = topic_prefix_ + "/t" + std::to_string(i);
      topics_[static_cast<std::size_t>(i)].odom_pub =
        create_publisher<nav_msgs::msg::Odometry>(topic_name, rclcpp::QoS{50});
      topics_[static_cast<std::size_t>(i)].odom_msg.header.frame_id =
        frame_id_prefix_ + "_" + std::to_string(i);
      topics_[static_cast<std::size_t>(i)].odom_msg.child_frame_id =
        child_frame_id_prefix_ + "_" + std::to_string(i);

      if (publish_payload_ && payload_bytes_ > 0) {
        const std::string payload_topic = topic_name + "/" + payload_topic_suffix_;
        topics_[static_cast<std::size_t>(i)].payload_pub =
          create_publisher<std_msgs::msg::UInt8MultiArray>(payload_topic, rclcpp::QoS{50});
        topics_[static_cast<std::size_t>(i)].payload_msg.data.resize(
          static_cast<std::size_t>(payload_bytes_), 0);
        topics_[static_cast<std::size_t>(i)].payload_msg.layout.dim.resize(1);
        topics_[static_cast<std::size_t>(i)].payload_msg.layout.dim[0].label = "payload";
        topics_[static_cast<std::size_t>(i)].payload_msg.layout.dim[0].size = payload_bytes_;
        topics_[static_cast<std::size_t>(i)].payload_msg.layout.dim[0].stride = payload_bytes_;
        topics_[static_cast<std::size_t>(i)].has_payload = true;
      }
    }
  }

  void publish_once()
  {
    const auto stamp = this->now();
    for (std::size_t i = 0; i < topics_.size(); ++i) {
      auto & bundle = topics_[i];
      bundle.odom_msg.header.stamp = stamp;
      bundle.odom_msg.header.frame_id = frame_id_prefix_ + "_" + std::to_string(i);
      bundle.odom_msg.child_frame_id = child_frame_id_prefix_ + "_" + std::to_string(i);
      bundle.odom_pub->publish(bundle.odom_msg);

      if (bundle.has_payload && bundle.payload_pub) {
        bundle.payload_pub->publish(bundle.payload_msg);
      }
    }
  }

  std::string topic_prefix_;
  int topic_count_{0};
  double publish_rate_hz_{0.0};
  int64_t target_bps_{0};
  int msg_bytes_param_{0};
  int overhead_bytes_{0};
  int payload_bytes_{0};
  std::string frame_id_prefix_;
  std::string child_frame_id_prefix_;
  bool publish_payload_{true};
  std::string payload_topic_suffix_;

  std::vector<TopicBundle> topics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomWorkloadNode>());
  rclcpp::shutdown();
  return 0;
}
