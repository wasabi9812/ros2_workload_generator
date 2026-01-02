#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace
{
int bytesPerPixel(const std::string & encoding, rclcpp::Logger logger)
{
  if (encoding == "rgb8" || encoding == "bgr8") {
    return 3;
  }
  if (encoding == "rgba8" || encoding == "bgra8") {
    return 4;
  }
  if (encoding == "mono8") {
    return 1;
  }
  if (encoding == "mono16" || encoding == "16UC1" || encoding == "16SC1") {
    return 2;
  }
  if (encoding == "32FC1") {
    return 4;
  }

  RCLCPP_WARN(logger, "Unsupported encoding '%s', defaulting to mono8 (1 byte/pixel)", encoding.c_str());
  return 1;
}
}  // namespace

class RgbdCamNode : public rclcpp::Node
{
public:
  RgbdCamNode()
  : Node("workload_rgbd_cam")
  {
    topic_prefix_ = declare_parameter<std::string>("topic_prefix", "/rgbd_cam");
    topic_count_ = declare_parameter<int>("topic_count", 2);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 30.0);
    target_bps_ = declare_parameter<int64_t>("target_bps", 0);
    msg_bytes_param_ = declare_parameter<int>("msg_bytes", 150000);
    overhead_bytes_ = declare_parameter<int>("overhead_bytes", 0);
    width_pixels_ = declare_parameter<int>("width", 640);
    color_encoding_ = declare_parameter<std::string>("color_encoding", "rgb8");
    depth_encoding_ = declare_parameter<std::string>("depth_encoding", "16UC1");
    frame_id_prefix_ = declare_parameter<std::string>("frame_id_prefix", "camera");

    compute_payload_bytes();
    init_publishers();

    if (publish_rate_hz_ <= 0.0) {
      RCLCPP_WARN(
        get_logger(), "publish_rate_hz (%.2f) must be > 0. Timer not started.", publish_rate_hz_);
      return;
    }

    using namespace std::chrono_literals;
    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(period, [this]() { publish_once(); });
  }

private:
  struct StreamBundle
  {
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher;
    sensor_msgs::msg::Image message;
  };

  struct CameraBundle
  {
    StreamBundle color;
    StreamBundle depth;
  };

  void compute_payload_bytes()
  {
    if (topic_count_ <= 0) {
      RCLCPP_WARN(get_logger(), "topic_count must be > 0. Forcing to 1.");
      topic_count_ = 1;
    }
    if (publish_rate_hz_ <= 0.0) {
      publish_rate_hz_ = 30.0;
      RCLCPP_WARN(get_logger(), "publish_rate_hz must be > 0. Defaulting to %.2f", publish_rate_hz_);
    }

    const int streams_per_camera = 2;  // color + depth
    const int total_streams = topic_count_ * streams_per_camera;

    if (target_bps_ > 0) {
      const double bytes_per_sec_total = static_cast<double>(target_bps_) / 8.0;
      const double bytes_per_sec_per_stream =
        bytes_per_sec_total / static_cast<double>(total_streams);
      const double bytes_per_msg = bytes_per_sec_per_stream / publish_rate_hz_;
      payload_bytes_ = std::max<int>(1, static_cast<int>(bytes_per_msg) - overhead_bytes_);
    } else {
      payload_bytes_ = std::max(1, msg_bytes_param_ - overhead_bytes_);
    }

    RCLCPP_INFO(
      get_logger(),
      "Configured payload: topic_prefix=%s camera_pairs=%d rate=%.2fHz target_bps=%ld "
      "payload_bytes_per_stream=%d (overhead=%d)",
      topic_prefix_.c_str(), topic_count_, publish_rate_hz_, static_cast<long>(target_bps_),
      payload_bytes_, overhead_bytes_);
  }

  sensor_msgs::msg::Image make_image(
    const std::string & encoding, int camera_index, const std::string & stream_name) const
  {
    sensor_msgs::msg::Image msg;
    msg.encoding = encoding;
    msg.is_bigendian = false;
    msg.width = static_cast<uint32_t>(std::max(1, width_pixels_));

    const int bpp = bytesPerPixel(encoding, get_logger());
    const int bytes_per_row = static_cast<int>(msg.width) * bpp;
    int height = std::max<int>(
      1, (payload_bytes_ + std::max(1, bytes_per_row) - 1) / std::max(1, bytes_per_row));
    msg.height = static_cast<uint32_t>(height);
    msg.step = static_cast<uint32_t>(bytes_per_row);

    const auto data_bytes = static_cast<std::size_t>(msg.height * msg.step);
    msg.data.resize(data_bytes);
    std::generate(msg.data.begin(), msg.data.end(), [n = 0]() mutable { return static_cast<uint8_t>(n++); });

    msg.header.frame_id = frame_id_prefix_ + "_" + std::to_string(camera_index) + "_" + stream_name;
    return msg;
  }

  void init_publishers()
  {
    cameras_.resize(static_cast<std::size_t>(topic_count_));
    for (int i = 0; i < topic_count_; ++i) {
      const std::string base = topic_prefix_ + "/cam" + std::to_string(i);

      cameras_[static_cast<std::size_t>(i)].color.publisher =
        create_publisher<sensor_msgs::msg::Image>(base + "/color", rclcpp::QoS{10});
      cameras_[static_cast<std::size_t>(i)].color.message = make_image(color_encoding_, i, "color");

      cameras_[static_cast<std::size_t>(i)].depth.publisher =
        create_publisher<sensor_msgs::msg::Image>(base + "/depth", rclcpp::QoS{10});
      cameras_[static_cast<std::size_t>(i)].depth.message = make_image(depth_encoding_, i, "depth");
    }
  }

  void publish_once()
  {
    const auto stamp = this->now();
    for (std::size_t i = 0; i < cameras_.size(); ++i) {
      auto & camera = cameras_[i];
      camera.color.message.header.stamp = stamp;
      camera.depth.message.header.stamp = stamp;

      camera.color.message.header.frame_id =
        frame_id_prefix_ + "_" + std::to_string(i) + "_color";
      camera.depth.message.header.frame_id =
        frame_id_prefix_ + "_" + std::to_string(i) + "_depth";

      camera.color.publisher->publish(camera.color.message);
      camera.depth.publisher->publish(camera.depth.message);
    }
  }

  std::string topic_prefix_;
  int topic_count_{0};
  double publish_rate_hz_{0.0};
  int64_t target_bps_{0};
  int msg_bytes_param_{0};
  int overhead_bytes_{0};
  int payload_bytes_{1};
  int width_pixels_{640};
  std::string color_encoding_;
  std::string depth_encoding_;
  std::string frame_id_prefix_;

  std::vector<CameraBundle> cameras_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RgbdCamNode>());
  rclcpp::shutdown();
  return 0;
}
