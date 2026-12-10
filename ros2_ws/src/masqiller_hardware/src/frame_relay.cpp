// frame_relay: republish sensor-driver topics under the simulation's topic names with the URDF frame_id.
//
// Some drivers (realsense2_camera) cannot be told which frame_id to stamp, and their own TF tree would clash with
// the URDF (both have a "camera_link"). This node keeps the real robot identical to the sim: same topics, same
// frames, same encodings. Each list entry is "input_topic>output_topic".
//
// Parameters
//   frame_id       frame written into every relayed message (e.g. camera_optical_frame)
//   images         sensor_msgs/Image pairs, passed through
//   depth_images   sensor_msgs/Image pairs; 16UC1 millimetres are converted to 32FC1 metres (0 -> NaN), like the
//                  Gazebo depth camera
//   camera_infos   sensor_msgs/CameraInfo pairs
//   clouds         sensor_msgs/PointCloud2 pairs
//   imus           sensor_msgs/Imu pairs
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

class FrameRelay : public rclcpp::Node
{
public:
  FrameRelay()
  : Node("frame_relay")
  {
    frame_ = declare_parameter<std::string>("frame_id", "");
    const auto none = std::vector<std::string>{};
    relay<sensor_msgs::msg::Image>(declare_parameter("images", none), false);
    relay<sensor_msgs::msg::Image>(declare_parameter("depth_images", none), true);
    relay<sensor_msgs::msg::CameraInfo>(declare_parameter("camera_infos", none), false);
    relay<sensor_msgs::msg::PointCloud2>(declare_parameter("clouds", none), false);
    relay<sensor_msgs::msg::Imu>(declare_parameter("imus", none), false);
    if (subs_.empty()) {RCLCPP_WARN(get_logger(), "nothing to relay");}
  }

private:
  std::string frame_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::vector<rclcpp::PublisherBase::SharedPtr> pubs_;

  static void to_metres(sensor_msgs::msg::Image & m)
  {
    if (m.encoding != "16UC1" && m.encoding != "mono16") {return;}
    std::vector<uint8_t> out(static_cast<size_t>(m.width) * m.height * 4);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (uint32_t r = 0; r < m.height; ++r) {
      for (uint32_t c = 0; c < m.width; ++c) {
        uint16_t mm;
        std::memcpy(&mm, &m.data[r * m.step + c * 2], 2);
        if (m.is_bigendian) {mm = static_cast<uint16_t>((mm >> 8) | (mm << 8));}
        const float v = mm ? mm * 1e-3f : nan;
        std::memcpy(&out[(static_cast<size_t>(r) * m.width + c) * 4], &v, 4);
      }
    }
    m.data = std::move(out);
    m.encoding = "32FC1";
    m.is_bigendian = false;
    m.step = m.width * 4;
  }

  template<typename MsgT>
  void relay(const std::vector<std::string> & pairs, bool depth)
  {
    for (const auto & p : pairs) {
      const auto k = p.find('>');
      if (k == std::string::npos) {
        RCLCPP_ERROR(get_logger(), "bad pair '%s' (want in>out)", p.c_str());
        continue;
      }
      const std::string in = p.substr(0, k), out = p.substr(k + 1);
      auto pub = create_publisher<MsgT>(out, rclcpp::SensorDataQoS());
      auto sub = create_subscription<MsgT>(
        in, rclcpp::SensorDataQoS(),
        [this, pub, depth](typename MsgT::UniquePtr m) {
          if (!frame_.empty()) {m->header.frame_id = frame_;}
          if constexpr (std::is_same_v<MsgT, sensor_msgs::msg::Image>) {
            if (depth) {to_metres(*m);}
          }
          pub->publish(std::move(m));
        });
      pubs_.push_back(pub);
      subs_.push_back(sub);
      RCLCPP_INFO(get_logger(), "%s -> %s (frame_id %s)%s", in.c_str(), out.c_str(),
        frame_.empty() ? "unchanged" : frame_.c_str(), depth ? " [mm -> m]" : "");
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FrameRelay>());
  rclcpp::shutdown();
  return 0;
}
