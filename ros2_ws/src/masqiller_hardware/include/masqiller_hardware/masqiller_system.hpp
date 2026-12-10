// ros2_control SystemInterface for the real masqiller rover (and a mock of it).
//
// Joints and interfaces are those of the gz_ros2_control block in masqiller_description/urdf/masqiller_gazebo.xacro,
// so the controllers in masqiller_description/config/ros2_controllers.yaml run unchanged on either.
// See README.md of this package for the parameters, the wire protocol and the safety behaviour.
#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "masqiller_hardware/protocol.hpp"
#include "masqiller_hardware/transport.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace masqiller_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class MasqillerSystem : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Clock = std::chrono::steady_clock;
  enum class Homing { NONE, SWITCH, ABSOLUTE };

  struct Axis
  {
    std::string name;            // first joint mapped to it (or "width" for the shared belt motor)
    int board = -1;
    uint8_t id = 0;
    bool velocity_mode = false;  // true: drive wheel (velocity), false: position axis
    double scale = 1.0;          // device counts per joint unit
    double offset = 0.0;         // joint = counts / scale + offset
    double min = -1e9, max = 1e9;  // soft limits (joint units), inside the mechanical ones
    double max_vel = 1e9;        // joint units / s
    double max_acc = 1e9;        // joint units / s^2
    double effort_scale = 0.0;   // joint effort per device effort unit (mA); 0 = unknown -> 0
    Homing homing = Homing::NONE;
    std::string group;           // homing phase this axis belongs to
    double mock_tau = 0.05, mock_initial = 0.0;
    std::vector<size_t> joints;  // joints driven by this axis (both width joints share one)
    // runtime
    double pos = 0.0, vel = 0.0, eff = 0.0;
    float raw_eff = 0.f;         // device effort as sent by the board (mA for DC motors)
    uint8_t flags = 0;
    bool seen = false;
    double target = 0.0;         // slewed position target actually sent (joint units)
  };

  struct Joint
  {
    std::string name;
    int axis = -1;               // -1: passive (mimic or unmeasured)
    int mimic_of = -1;
    double mult = 1.0, moff = 0.0;
    double pos = 0.0, vel = 0.0, eff = 0.0;
    hardware_interface::StateInterface::SharedPtr s_pos, s_vel, s_eff;
    hardware_interface::CommandInterface::SharedPtr c_pos, c_vel;
  };

  struct Board
  {
    std::string port;
    std::unique_ptr<Transport> link;
    MockTransport * mock = nullptr;
    protocol::Parser parser;
    protocol::StateMsg state;
    bool have_state = false;
    Clock::time_point last_rx{};
    uint32_t rx_states = 0;      // STATE frames received (heartbeat counter)
    uint8_t seq = 0;
    std::vector<int> axes;       // indices into axes_
    uint8_t version = 1;         // protocol version from PONG (mock: VERSION)
    // board clock -> host (system) clock, v2 boards: unwrapped u32 us + min-filtered offset with drift creep
    bool clk_init = false;
    uint32_t clk_last32 = 0;
    int64_t clk_t64 = 0;         // us, unwrapped
    int64_t clk_off_ns = 0;      // host_ns = t_us * 1000 + off
    int64_t clk_upd_ns = 0;      // host time of the last offset update
    int64_t board_to_host_ns(uint32_t t_us);
    void clock_sample(uint32_t t_us, int64_t rx_ns);
  };

  // parameters
  bool mock_ = false;
  int baud_ = 921600;
  double cmd_timeout_ = 0.5;
  double link_timeout_ = 0.25, link_error_timeout_ = 1.0;
  int mcu_watchdog_ms_ = 500;
  bool home_on_activate_ = true;
  double homing_timeout_ = 30.0;
  std::vector<std::string> homing_order_;
  std::string watchdog_topic_, estop_topic_;
  std::string heartbeat_topic_, fault_reset_topic_;
  std::atomic<int> clear_faults_{0};   // CMD frames still to carry CLEAR_FAULTS
  double rearm_threshold_ = 0.05;   // rad/s: wheels re-arm after an E-stop only once commanded ~0
  std::string imu_prefix_ = "/imu", battery_topic_ = "/battery_state", calib_topic_ = "/hardware/calib_zero";
  int battery_cells_ = 3;

  std::vector<Joint> joints_;
  std::vector<Axis> axes_;
  std::vector<Board> boards_;

  // safety / homing state
  std::atomic<int64_t> last_wheel_msg_ns_{0};
  std::atomic<bool> sw_estop_{false};
  bool wheels_armed_ = false;
  Clock::time_point last_write_{};
  bool have_written_ = false;
  size_t homing_phase_ = 0;
  bool homing_sent_ = false;
  uint64_t homing_rx0_ = 0;     // STATE frames received when HOME was sent (decide on fresh states only)
  Clock::time_point homing_t0_{};
  bool homing_done_ = true;
  bool estop_prev_ = false;
  std::string last_fault_;

  // diagnostics snapshot (written with try_lock from the control loop, read by a 2 Hz timer)
  struct Snapshot
  {
    bool hw_estop = false, sw_estop = false, wheel_watchdog = false, link_lost = false, homing = false;
    std::string homing_group;
    std::vector<uint16_t> vbat_mv;
    std::vector<bool> link_ok;
    uint32_t crc_errors = 0;
    std::string fault;
    // heartbeat (fresh STATE data, published at 50 Hz while frames arrive)
    uint32_t rx_states = 0;
    uint8_t status_or = 0;
    uint16_t vbat_min_mv = 0;
    std::vector<std::string> axis_names;
    std::vector<uint8_t> axis_flags;
    std::vector<float> axis_raw_eff;
    // v2 boards
    std::vector<uint8_t> fsm;
    std::vector<uint32_t> faults;
    std::vector<int16_t> ibat_10ma;
    std::vector<bool> v2;
    bool latched = false;
  };
  std::mutex snap_mtx_;
  Snapshot snap_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wd_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr hb_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr hb_timer_;
  uint32_t hb_last_rx_ = 0;
  // v2: IMU frames -> sensor_msgs/Imu (queued by read(), published by a timer on the component node's executor)
  struct ImuOut
  {
    int64_t stamp_ns;
    protocol::ImuSample s;
  };
  std::mutex imu_mtx_;
  std::vector<ImuOut> imu_q_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_[3];
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr bat_pub_;
  rclcpp::TimerBase::SharedPtr imu_timer_;
  uint32_t imu_timer_ticks_ = 0;
  uint64_t imu_rx_ = 0, imu_dropped_ = 0;
  // v2: CALIB requests (topic thread) -> sent by write()
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr calib_sub_;
  std::mutex calib_mtx_;
  std::vector<uint16_t> calib_req_;

  bool parse_parameters();
  bool open_links();
  void send_config();
  void poll_links(double dt);
  bool axis_ready(const Axis & a) const;
  bool homing_step(Clock::time_point now);
  void send_stop_all(bool enable);
  void publish_diagnostics();
  void publish_heartbeat();
  void publish_imu_battery();
  void on_calib(const std::string & what);
  static int64_t now_ns();
};

}  // namespace masqiller_hardware
