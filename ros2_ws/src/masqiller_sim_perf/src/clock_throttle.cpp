// clock_throttle: gz /clock -> ROS /clock, decimated (opt-in replacement for
//   ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock).
// gz-sim publishes /clock every physics step (1000 msgs per sim second at 1 ms). Every rclpy node with
// use_sim_time handles each one in Python (~0.3-0.6 ms of CPU each), which made the clock the largest single
// CPU cost of the masqiller stack. This node forwards one message per `rate` Hz of SIM time instead.
// Period = 1/rate, rounded to a whole number of physics steps (steps are detected from the stream), so the ROS
// clock ticks regularly: 1 ms steps, rate 200 -> every 5th step; 2 ms steps, rate 200 -> every 2nd step (250 Hz).
// Sim-time timers are unaffected as long as their period is a multiple of the clock period (all masqiller
// timers are 10 ms or longer); now() inside a callback has the clock period as resolution.
// Parameters: rate (Hz of sim time, default 200; <= 0: forward every message), topic (gz, default /clock).
#include <atomic>
#include <cmath>
#include <memory>
#include <string>
#include <gz/msgs/clock.pb.h>
#include <gz/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node {
public:
  ClockThrottle() : Node("clock_throttle") {
    rcl_interfaces::msg::ParameterDescriptor any;
    any.dynamic_typing = true;                           // rate:=200 (int) and rate:=200.0 both accepted
    const auto r = declare_parameter("rate", rclcpp::ParameterValue(200.0), any);
    rate_ = r.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(r.get<int64_t>()) : r.get<double>();
    const auto topic = declare_parameter<std::string>("topic", "/clock");
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::QoS(10));
    if (!gz_.Subscribe(topic, &ClockThrottle::OnClock, this))
      RCLCPP_ERROR(get_logger(), "cannot subscribe to gz %s", topic.c_str());
    RCLCPP_INFO(get_logger(), "gz %s -> /clock at %.0f Hz sim (every step if <= 0)", topic.c_str(), rate_);
  }

private:
  void OnClock(const gz::msgs::Clock &m) {
    const int64_t t = int64_t(m.sim().sec()) * 1000000000LL + m.sim().nsec();
    if (last_seen_ >= 0 && t > last_seen_) {
      const int64_t d = t - last_seen_;
      if (step_ <= 0 || d < step_) step_ = d;            // smallest increment seen = the physics step
    }
    last_seen_ = t;
    bool send = rate_ <= 0.0 || last_pub_ < 0 || t < last_pub_ || step_ <= 0;
    if (!send) {
      const double steps = std::max(1.0, std::round(1e9 / rate_ / double(step_)));
      send = t - last_pub_ >= int64_t(steps * double(step_)) - step_ / 2;
    }
    if (!send) return;
    last_pub_ = t;
    rosgraph_msgs::msg::Clock out;
    out.clock.sec = int32_t(t / 1000000000LL);
    out.clock.nanosec = uint32_t(t % 1000000000LL);
    pub_->publish(out);
  }
  double rate_;
  int64_t last_seen_{-1}, last_pub_{-1}, step_{0};
  gz::transport::Node gz_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
  return 0;
}
