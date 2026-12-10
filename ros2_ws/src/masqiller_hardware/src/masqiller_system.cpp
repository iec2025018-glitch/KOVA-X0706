#include "masqiller_hardware/masqiller_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>
#include <unordered_map>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace masqiller_hardware
{
namespace
{
constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

std::string param(
  const std::unordered_map<std::string, std::string> & m, const std::string & k, const std::string & def)
{
  auto it = m.find(k);
  return it == m.end() ? def : it->second;
}
double paramd(const std::unordered_map<std::string, std::string> & m, const std::string & k, double def)
{
  auto it = m.find(k);
  return it == m.end() || it->second.empty() ? def : std::stod(it->second);
}
bool paramb(const std::unordered_map<std::string, std::string> & m, const std::string & k, bool def)
{
  auto it = m.find(k);
  if (it == m.end()) {return def;}
  std::string v = it->second;
  std::transform(v.begin(), v.end(), v.begin(), ::tolower);
  return v == "true" || v == "1" || v == "yes" || v == "on";
}
std::vector<std::string> split(const std::string & s, char sep = ',')
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, sep)) {
    item.erase(0, item.find_first_not_of(" \t"));
    item.erase(item.find_last_not_of(" \t") + 1);
    if (!item.empty()) {out.push_back(item);}
  }
  return out;
}
}  // namespace

int64_t MasqillerSystem::now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

// Board clock (u32 us, wraps every 71.6 min) -> host system clock. The offset is the MINIMUM of
// (host receive time - board stamp) over the frames: the frame with the least transport + polling delay wins.
// It may only creep upwards slowly (50 us/s, i.e. crystal drift of 50 ppm) so one late frame never shifts it.
// A board reboot (time jumps back > 1 s) restarts the mapping.
void MasqillerSystem::Board::clock_sample(uint32_t t_us, int64_t rx_ns)
{
  if (!clk_init) {
    clk_init = true;
    clk_last32 = t_us;
    clk_t64 = t_us;
    clk_off_ns = rx_ns - clk_t64 * 1000;
    clk_upd_ns = rx_ns;
    return;
  }
  const int32_t d = static_cast<int32_t>(t_us - clk_last32);
  if (d < -1000000) {clk_init = false; clock_sample(t_us, rx_ns); return;}   // board rebooted
  if (d > 0) {clk_t64 += d; clk_last32 = t_us;}
  const int64_t t64 = clk_t64 + (d < 0 ? d : 0);
  const int64_t off = rx_ns - t64 * 1000;
  const int64_t creep = (rx_ns - clk_upd_ns) / 20000;   // 50 us per s
  clk_upd_ns = rx_ns;
  clk_off_ns = std::min(off, clk_off_ns + std::max<int64_t>(creep, 0));
}

int64_t MasqillerSystem::Board::board_to_host_ns(uint32_t t_us)
{
  const int32_t d = static_cast<int32_t>(t_us - clk_last32);
  return (clk_t64 + d) * 1000 + clk_off_ns;
}

// ------------------------------------------------------------------------------------------------ init
CallbackReturn MasqillerSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  try {
    if (!parse_parameters()) {return CallbackReturn::ERROR;}
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Bad masqiller_hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool MasqillerSystem::parse_parameters()
{
  const auto & hp = info_.hardware_parameters;
  mock_ = paramb(hp, "mock", false);
  baud_ = static_cast<int>(paramd(hp, "baud", 921600));
  cmd_timeout_ = paramd(hp, "cmd_timeout", 0.5);
  link_timeout_ = paramd(hp, "link_timeout", 0.25);
  link_error_timeout_ = paramd(hp, "link_error_timeout", 1.0);
  mcu_watchdog_ms_ = static_cast<int>(paramd(hp, "mcu_watchdog_ms", 500));
  home_on_activate_ = paramb(hp, "home_on_activate", true);
  homing_timeout_ = paramd(hp, "homing_timeout", 30.0);
  homing_order_ = split(param(hp, "homing_order", "lift,steer,width"));
  watchdog_topic_ = param(hp, "watchdog_topic", "/wheel_controller/commands");
  estop_topic_ = param(hp, "estop_topic", "/estop");
  heartbeat_topic_ = param(hp, "heartbeat_topic", "/hardware/heartbeat");
  fault_reset_topic_ = param(hp, "fault_reset_topic", "/safety/hw_reset");
  rearm_threshold_ = paramd(hp, "rearm_threshold", 0.05);
  imu_prefix_ = param(hp, "imu_topic_prefix", "/imu");
  battery_topic_ = param(hp, "battery_topic", "/battery_state");
  calib_topic_ = param(hp, "calib_topic", "/hardware/calib_zero");
  battery_cells_ = static_cast<int>(paramd(hp, "battery_cells", 3));
  const auto ports = split(param(hp, "ports", ""));

  joints_.clear();
  axes_.clear();
  std::map<std::pair<int, int>, int> axis_of;   // (board, axis id) -> index in axes_
  for (size_t j = 0; j < info_.joints.size(); ++j) {
    const auto & ji = info_.joints[j];
    Joint jt;
    jt.name = ji.name;
    const auto & p = ji.parameters;
    const bool has_cmd = !ji.command_interfaces.empty();
    if (p.count("board") && p.count("axis")) {
      const int b = static_cast<int>(paramd(p, "board", -1));
      const int id = static_cast<int>(paramd(p, "axis", -1));
      if (b < 0 || id < 0 || id > 15) {
        RCLCPP_FATAL(get_logger(), "Joint '%s': board/axis out of range", ji.name.c_str());
        return false;
      }
      if (!has_cmd) {
        RCLCPP_FATAL(get_logger(), "Joint '%s' has board/axis but no command interface", ji.name.c_str());
        return false;
      }
      const std::string ci = ji.command_interfaces.front().name;
      const bool vel = ci == hardware_interface::HW_IF_VELOCITY;
      if (!vel && ci != hardware_interface::HW_IF_POSITION) {
        RCLCPP_FATAL(get_logger(), "Joint '%s': only position or velocity commands", ji.name.c_str());
        return false;
      }
      auto key = std::make_pair(b, id);
      int ax_idx;
      if (axis_of.count(key)) {
        // a second joint on the same physical axis (width_left/right on the one belt motor)
        ax_idx = axis_of[key];
        if (axes_[ax_idx].velocity_mode != vel) {
          RCLCPP_FATAL(get_logger(), "Joint '%s' shares an axis with a joint of another command type",
            ji.name.c_str());
          return false;
        }
      } else {
        Axis a;
        a.name = param(p, "axis_name", ji.name);
        a.board = b;
        a.id = static_cast<uint8_t>(id);
        a.velocity_mode = vel;
        a.scale = paramd(p, "scale", 1.0);
        if (a.scale == 0.0) {RCLCPP_FATAL(get_logger(), "Joint '%s': scale 0", ji.name.c_str()); return false;}
        a.offset = paramd(p, "offset", 0.0);
        // soft limits: explicit min/max, else the URDF limits moved inwards by limit_margin
        const double margin = paramd(p, "limit_margin", 0.0);
        double urdf_lo = -1e9, urdf_hi = 1e9, urdf_v = 1e9;
        auto lim = info_.limits.find(ji.name);
        if (lim != info_.limits.end()) {
          if (lim->second.has_position_limits) {urdf_lo = lim->second.min_position; urdf_hi = lim->second.max_position;}
          if (lim->second.has_velocity_limits) {urdf_v = lim->second.max_velocity;}
        }
        // mechanical limits: mech_min/mech_max (needed when <limits enable="false"/> hides the URDF ones)
        urdf_lo = paramd(p, "mech_min", urdf_lo);
        urdf_hi = paramd(p, "mech_max", urdf_hi);
        a.min = paramd(p, "min", urdf_lo + margin);
        a.max = paramd(p, "max", urdf_hi - margin);
        if (!vel && (a.min < -1e8 || a.max > 1e8)) {
          RCLCPP_FATAL(get_logger(), "Position joint '%s' has no position limits (give mech_min/mech_max or min/max)",
            ji.name.c_str());
          return false;
        }
        if (!vel && a.min >= a.max) {
          RCLCPP_FATAL(get_logger(), "Joint '%s': soft limits empty (%g .. %g)", ji.name.c_str(), a.min, a.max);
          return false;
        }
        a.max_vel = paramd(p, "max_velocity", urdf_v);
        a.max_acc = paramd(p, "max_acceleration", 10.0 * a.max_vel);
        a.effort_scale = paramd(p, "effort_scale", 0.0);
        const std::string h = param(p, "homing", "none");
        a.homing = h == "switch" ? Homing::SWITCH : h == "absolute" ? Homing::ABSOLUTE : Homing::NONE;
        if (h != "none" && h != "switch" && h != "absolute") {
          RCLCPP_FATAL(get_logger(), "Joint '%s': homing must be none|switch|absolute", ji.name.c_str());
          return false;
        }
        a.group = param(p, "homing_group", "");
        a.mock_tau = paramd(p, "mock_tau", vel ? 0.10 : 0.05);
        a.mock_initial = paramd(p, "mock_initial", 0.0);
        ax_idx = static_cast<int>(axes_.size());
        axis_of[key] = ax_idx;
        axes_.push_back(a);
      }
      axes_[ax_idx].joints.push_back(j);
      jt.axis = ax_idx;
    } else if (has_cmd) {
      RCLCPP_FATAL(get_logger(), "Joint '%s' has a command interface but no board/axis parameters",
        ji.name.c_str());
      return false;
    }
    joints_.push_back(jt);
  }
  for (const auto & m : info_.mimic_joints) {
    joints_[m.joint_index].mimic_of = static_cast<int>(m.mimicked_joint_index);
    joints_[m.joint_index].mult = m.multiplier;
    joints_[m.joint_index].moff = m.offset;
  }

  // boards
  int n_boards = 0;
  for (const auto & a : axes_) {n_boards = std::max(n_boards, a.board + 1);}
  if (!mock_ && static_cast<int>(ports.size()) < n_boards) {
    RCLCPP_FATAL(get_logger(), "%d boards are referenced by the joints but only %zu ports given (param 'ports')",
      n_boards, ports.size());
    return false;
  }
  boards_.clear();
  boards_.resize(n_boards);
  for (int b = 0; b < n_boards; ++b) {
    boards_[b].port = b < static_cast<int>(ports.size()) ? ports[b] : "board" + std::to_string(b);
  }
  for (size_t i = 0; i < axes_.size(); ++i) {boards_[axes_[i].board].axes.push_back(static_cast<int>(i));}

  std::ostringstream os;
  os << (mock_ ? "MOCK" : "REAL") << " mode, " << axes_.size() << " actuated axes on " << n_boards
     << " boards, " << joints_.size() << " joints, " << info_.mimic_joints.size() << " mimic joints";
  RCLCPP_INFO(get_logger(), "%s", os.str().c_str());
  for (const auto & a : axes_) {
    std::string js;
    for (auto j : a.joints) {js += joints_[j].name + " ";}
    RCLCPP_INFO(get_logger(), "  board %d axis %d [%s] %s scale %.6g limits %.4g..%.4g vmax %.4g homing %s/%s -> %s",
      a.board, a.id, a.velocity_mode ? "vel" : "pos", a.name.c_str(), a.scale, a.min, a.max, a.max_vel,
      a.homing == Homing::NONE ? "none" : a.homing == Homing::SWITCH ? "switch" : "absolute",
      a.group.c_str(), js.c_str());
  }
  return true;
}

// ------------------------------------------------------------------------------------------------ links
bool MasqillerSystem::open_links()
{
  for (size_t b = 0; b < boards_.size(); ++b) {
    auto & bd = boards_[b];
    if (mock_) {
      auto m = std::make_unique<MockTransport>(bd.port);
      for (int ai : bd.axes) {
        const auto & a = axes_[ai];
        MockAxisParams mp;
        mp.tau = a.mock_tau;
        mp.initial = (a.mock_initial - a.offset) * a.scale;
        mp.needs_homing = a.homing != Homing::NONE && home_on_activate_;
        m->add_axis(a.id, mp);
      }
      m->set_imu(&bd == &boards_.front());   // the IMUs are on board 0 (the Teensy)
      bd.mock = m.get();
      bd.version = protocol::VERSION;
      bd.link = std::move(m);
    } else {
      bd.link = std::make_unique<SerialTransport>(bd.port, baud_);
    }
    if (!bd.link->open()) {
      RCLCPP_ERROR(get_logger(), "Cannot open board %zu link %s", b, bd.link->describe().c_str());
      return false;
    }
    RCLCPP_INFO(get_logger(), "Board %zu: %s", b, bd.link->describe().c_str());
  }
  return true;
}

void MasqillerSystem::send_config()
{
  for (auto & bd : boards_) {
    std::vector<protocol::AxisConfig> cfg;
    for (int ai : bd.axes) {
      const auto & a = axes_[ai];
      cfg.push_back({a.id, static_cast<float>(std::abs(a.max_vel * a.scale)),
          static_cast<float>(std::abs(a.max_acc * a.scale))});
    }
    bd.link->write(protocol::encode_config(bd.seq++, static_cast<uint16_t>(mcu_watchdog_ms_), cfg));
  }
}

void MasqillerSystem::poll_links(double dt)
{
  std::vector<uint8_t> bytes;
  std::vector<protocol::ImuSample> imu;
  std::vector<ImuOut> imu_out;
  for (auto & bd : boards_) {
    if (!bd.link) {continue;}
    bd.link->advance(dt);
    bytes.clear();
    if (!bd.link->read(bytes)) {continue;}
    const int64_t rx_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    bd.parser.feed(bytes.data(), bytes.size());
    while (auto f = bd.parser.pop()) {
      if (f->type == protocol::STATE || f->type == protocol::STATE2) {
        protocol::StateMsg s;
        const bool ok = f->type == protocol::STATE ? protocol::decode_state(*f, s) : protocol::decode_state2(*f, s);
        if (ok) {
          bd.state = s;
          bd.have_state = true;
          bd.last_rx = Clock::now();
          ++bd.rx_states;
          if (s.v2) {bd.clock_sample(s.t_us, rx_ns);}
        }
      } else if (f->type == protocol::IMU) {
        if (protocol::decode_imu(*f, imu)) {
          for (const auto & smp : imu) {bd.clock_sample(smp.t_us, rx_ns);}
          for (const auto & smp : imu) {imu_out.push_back({bd.board_to_host_ns(smp.t_us), smp});}
        }
      } else if (f->type == protocol::ACK && f->payload.size() == 2 && f->payload[1] != 0) {
        RCLCPP_WARN(get_logger(), "Board %s NACK for message 0x%02x, code %d", bd.port.c_str(), f->payload[0],
          f->payload[1]);
      } else if (f->type == protocol::ACK && f->payload.size() == 2 && f->payload[0] == protocol::CALIB) {
        RCLCPP_INFO(get_logger(), "Board %s: CALIB stored (encoder zero = current pose)", bd.port.c_str());
      }
    }
  }
  if (!imu_out.empty() && imu_pub_[0]) {
    std::lock_guard<std::mutex> lk(imu_mtx_);
    imu_rx_ += imu_out.size();
    if (imu_q_.size() < 4000) {
      imu_q_.insert(imu_q_.end(), imu_out.begin(), imu_out.end());
    } else {
      imu_dropped_ += imu_out.size();   // publisher not running: never grow without bound
    }
  }
}

void MasqillerSystem::send_stop_all(bool enable)
{
  for (auto & bd : boards_) {
    if (!bd.link) {continue;}
    std::vector<protocol::AxisCommand> cmds;
    for (int ai : bd.axes) {cmds.push_back({axes_[ai].id, protocol::MODE_STOP, 0.f});}
    bd.link->write(protocol::encode_cmd(bd.seq++, enable ? protocol::CMD_ENABLE : 0, cmds));
  }
}

// ------------------------------------------------------------------------------------------------ lifecycle
CallbackReturn MasqillerSystem::on_configure(const rclcpp_lifecycle::State &)
{
  // cache the interface handles
  for (size_t j = 0; j < joints_.size(); ++j) {
    auto & jt = joints_[j];
    for (const auto & si : info_.joints[j].state_interfaces) {
      auto & h = get_state_interface_handle(jt.name + "/" + si.name);
      if (si.name == hardware_interface::HW_IF_POSITION) {jt.s_pos = h;}
      if (si.name == hardware_interface::HW_IF_VELOCITY) {jt.s_vel = h;}
      if (si.name == hardware_interface::HW_IF_EFFORT) {jt.s_eff = h;}
    }
    for (const auto & ci : info_.joints[j].command_interfaces) {
      auto & h = get_command_interface_handle(jt.name + "/" + ci.name);
      if (ci.name == hardware_interface::HW_IF_POSITION) {jt.c_pos = h;}
      if (ci.name == hardware_interface::HW_IF_VELOCITY) {jt.c_vel = h;}
    }
  }
  if (!open_links()) {return CallbackReturn::ERROR;}

  // check that every board answers (PING -> PONG), real hardware only
  if (!mock_) {
    for (auto & bd : boards_) {
      bd.link->write(protocol::encode_ping(bd.seq++));
      bool ok = false;
      const auto t0 = Clock::now();
      std::vector<uint8_t> bytes;
      while (!ok && Clock::now() - t0 < std::chrono::milliseconds(1000)) {
        bytes.clear();
        bd.link->read(bytes);
        bd.parser.feed(bytes.data(), bytes.size());
        while (auto f = bd.parser.pop()) {
          if (f->type == protocol::PONG && f->payload.size() >= 4) {
            ok = true;
            RCLCPP_INFO(get_logger(), "Board %s: protocol v%d firmware %d.%d, %d axes", bd.port.c_str(),
              f->payload[0], f->payload[1], f->payload[2], f->payload[3]);
            if (f->payload[0] < protocol::MIN_VERSION || f->payload[0] > protocol::VERSION) {
              RCLCPP_ERROR(get_logger(), "Board %s speaks protocol v%d, host v%d..v%d", bd.port.c_str(),
                f->payload[0], protocol::MIN_VERSION, protocol::VERSION);
              return CallbackReturn::ERROR;
            }
            bd.version = f->payload[0];
          }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if (!ok) {
        RCLCPP_ERROR(get_logger(), "Board %s does not answer PING", bd.port.c_str());
        return CallbackReturn::ERROR;
      }
    }
  }
  send_config();

  // ROS side: wheel-command watchdog, software E-stop, diagnostics (on the component's own node, spun by the
  // controller manager's executor, never in the control loop)
  auto node = get_node();
  if (node) {
    if (!watchdog_topic_.empty()) {
      wd_sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
        watchdog_topic_, rclcpp::SystemDefaultsQoS(),
        [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr) {last_wheel_msg_ns_ = now_ns();});
    }
    if (!estop_topic_.empty()) {
      estop_sub_ = node->create_subscription<std_msgs::msg::Bool>(
        estop_topic_, rclcpp::QoS(10).reliable(),   // volatile: matches plain and latched publishers
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          if (m->data != sw_estop_.load()) {
            RCLCPP_WARN(get_logger(), "Software E-stop %s", m->data ? "ENGAGED" : "released");
          }
          sw_estop_ = m->data;
        });
    }
    diag_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    diag_timer_ = node->create_wall_timer(std::chrono::milliseconds(500), [this]() {publish_diagnostics();});
    // Board heartbeat for masqiller_safety: one DiagnosticStatus per 20 ms while fresh STATE frames arrive (silent
    // when the boards are), with the board status bits, battery and per-axis flags / raw current.
    if (!heartbeat_topic_.empty()) {
      hb_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(heartbeat_topic_, 10);
      hb_timer_ = node->create_wall_timer(std::chrono::milliseconds(20), [this]() {publish_heartbeat();});
    }
    // Latched board faults (E-stop, VNH DIAG, over-current, battery) are released only by CLEAR_FAULTS, sent in a
    // few CMD frames after a message on fault_reset_topic (masqiller_safety publishes it on an accepted reset).
    if (!fault_reset_topic_.empty()) {
      reset_sub_ = node->create_subscription<std_msgs::msg::Empty>(
        fault_reset_topic_, rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::Empty::ConstSharedPtr) {
          RCLCPP_WARN(get_logger(), "Fault reset requested: CLEAR_FAULTS to the boards");
          clear_faults_ = 5;
        });
    }
    // v2 boards (Teensy): BMI088 x3 -> <imu_topic_prefix>/{a,b,c}/data in imu_{a,b,c}_link (the sim's names),
    // battery -> BatteryState, encoder zero calibration (CALIB) on request
    static const char * const IMU_NAMES[3] = {"a", "b", "c"};
    for (int i = 0; i < 3; ++i) {
      imu_pub_[i] = node->create_publisher<sensor_msgs::msg::Imu>(
        imu_prefix_ + "/" + IMU_NAMES[i] + "/data", rclcpp::SensorDataQoS());
    }
    if (!battery_topic_.empty()) {
      bat_pub_ = node->create_publisher<sensor_msgs::msg::BatteryState>(battery_topic_, 10);
    }
    imu_timer_ = node->create_wall_timer(std::chrono::milliseconds(5), [this]() {publish_imu_battery();});
    if (!calib_topic_.empty()) {
      calib_sub_ = node->create_subscription<std_msgs::msg::String>(
        calib_topic_, rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {on_calib(m->data);});
    }
  } else {
    RCLCPP_WARN(get_logger(), "No component node: topic watchdog, %s and diagnostics are disabled "
      "(the board watchdog and the write-gap watchdog still work)", estop_topic_.c_str());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn MasqillerSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // one STOP round trip so the first states are real measurements
  send_stop_all(false);
  for (int i = 0; i < 50; ++i) {
    poll_links(0.01);
    bool all = std::all_of(boards_.begin(), boards_.end(), [](const Board & b) {return b.have_state;});
    if (all) {break;}
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    send_stop_all(false);
  }
  for (const auto & bd : boards_) {
    if (!bd.have_state) {
      RCLCPP_ERROR(get_logger(), "No STATE from board %s", bd.port.c_str());
      return CallbackReturn::ERROR;
    }
  }
  return_type r = read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration::from_seconds(0.0));
  if (r != return_type::OK) {return CallbackReturn::ERROR;}
  for (auto & a : axes_) {a.target = a.pos;}
  // commands start as "hold here": NaN position commands mean hold, NaN wheel commands mean 0
  for (auto & jt : joints_) {
    if (jt.c_pos) {set_command(jt.c_pos, NaN, true);}
    if (jt.c_vel) {set_command(jt.c_vel, NaN, true);}
  }
  homing_phase_ = 0;
  homing_sent_ = false;
  homing_done_ = !home_on_activate_;
  wheels_armed_ = false;
  have_written_ = false;
  last_wheel_msg_ns_ = 0;
  RCLCPP_INFO(get_logger(), "Activated (%s)%s", mock_ ? "mock" : "real",
    home_on_activate_ ? ", homing sequence starts now" : ", homing skipped (home_on_activate=false)");
  return CallbackReturn::SUCCESS;
}

CallbackReturn MasqillerSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  send_stop_all(false);
  return CallbackReturn::SUCCESS;
}

CallbackReturn MasqillerSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  diag_timer_.reset();
  diag_pub_.reset();
  wd_sub_.reset();
  estop_sub_.reset();
  reset_sub_.reset();
  hb_timer_.reset();
  hb_pub_.reset();
  imu_timer_.reset();
  for (auto & p : imu_pub_) {p.reset();}
  bat_pub_.reset();
  calib_sub_.reset();
  for (auto & bd : boards_) {
    if (bd.link) {bd.link->close(); bd.link.reset(); bd.mock = nullptr;}
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn MasqillerSystem::on_shutdown(const rclcpp_lifecycle::State & s)
{
  send_stop_all(false);
  return on_cleanup(s);
}

// ------------------------------------------------------------------------------------------------ read
return_type MasqillerSystem::read(const rclcpp::Time &, const rclcpp::Duration & period)
{
  poll_links(period.seconds());
  const auto now = Clock::now();

  for (auto & a : axes_) {a.seen = false;}
  for (auto & bd : boards_) {
    if (!bd.have_state) {continue;}
    if (now - bd.last_rx > std::chrono::duration<double>(link_error_timeout_) && have_written_) {
      RCLCPP_ERROR(get_logger(), "Board %s silent for > %.2f s: stopping (hardware -> ERROR)", bd.port.c_str(),
        link_error_timeout_);
      return return_type::ERROR;
    }
    for (const auto & st : bd.state.axes) {
      for (int ai : bd.axes) {
        auto & a = axes_[ai];
        if (a.id != st.axis) {continue;}
        a.pos = st.pos / a.scale + a.offset;
        a.vel = st.vel / a.scale;
        a.eff = st.effort * a.effort_scale;
        a.raw_eff = st.effort;
        a.flags = st.flags;
        a.seen = true;
      }
    }
  }
  // joints: actuated ones copy their axis (both width joints get the one belt measurement), then mimic joints
  for (auto & jt : joints_) {
    if (jt.axis >= 0) {
      const auto & a = axes_[jt.axis];
      jt.pos = a.pos;
      jt.vel = a.vel;
      jt.eff = a.eff;
    }
  }
  for (auto & jt : joints_) {
    if (jt.mimic_of >= 0) {
      const auto & m = joints_[jt.mimic_of];
      jt.pos = jt.moff + jt.mult * m.pos;
      jt.vel = jt.mult * m.vel;
    }
  }
  for (auto & jt : joints_) {
    if (jt.s_pos) {set_state(jt.s_pos, jt.pos, true);}
    if (jt.s_vel) {set_state(jt.s_vel, jt.vel, true);}
    if (jt.s_eff) {set_state(jt.s_eff, jt.eff, true);}
  }
  return return_type::OK;
}

// ------------------------------------------------------------------------------------------------ write
bool MasqillerSystem::axis_ready(const Axis & a) const
{
  if (a.homing == Homing::NONE || !home_on_activate_) {return true;}
  return (a.flags & protocol::AX_HOMED) && !(a.flags & protocol::AX_HOMING);
}

// Returns false on homing timeout.
bool MasqillerSystem::homing_step(Clock::time_point now)
{
  if (homing_done_) {
    // an axis that lost its reference (board reset, brown-out) forces a new homing sequence
    for (const auto & a : axes_) {
      if (a.homing != Homing::NONE && home_on_activate_ && a.seen && !(a.flags & protocol::AX_HOMED)) {
        RCLCPP_WARN(get_logger(), "Axis %s lost its home reference: homing again", a.name.c_str());
        homing_done_ = false;
        homing_phase_ = 0;
        homing_sent_ = false;
        break;
      }
    }
    if (homing_done_) {return true;}
  }
  while (homing_phase_ < homing_order_.size()) {
    const auto & group = homing_order_[homing_phase_];
    std::vector<uint16_t> masks(boards_.size(), 0);
    bool any = false, all_homed = true;
    for (const auto & a : axes_) {
      if (a.group != group || a.homing == Homing::NONE) {continue;}
      any = true;
      masks[a.board] |= static_cast<uint16_t>(1u << a.id);
      if (!axis_ready(a)) {all_homed = false;}
    }
    if (!any) {++homing_phase_; homing_sent_ = false; continue;}
    if (!homing_sent_) {
      for (size_t b = 0; b < boards_.size(); ++b) {
        if (masks[b]) {boards_[b].link->write(protocol::encode_home(boards_[b].seq++, masks[b]));}
      }
      homing_sent_ = true;
      homing_t0_ = now;
      homing_rx0_ = 0;
      for (const auto & bd : boards_) {homing_rx0_ += bd.rx_states;}
      RCLCPP_INFO(get_logger(), "Homing phase %zu: %s", homing_phase_ + 1, group.c_str());
      return true;
    }
    // the boards answer HOME within one CMD cycle: judge only STATE frames that left the board after it (an
    // absolute-encoder axis is homed at once, so a stale "HOMED" must not end the phase before HOME acted)
    uint64_t rx = 0;
    for (const auto & bd : boards_) {rx += bd.rx_states;}
    if (all_homed && rx >= homing_rx0_ + 2 * boards_.size()) {
      RCLCPP_INFO(get_logger(), "Homing phase %s done", group.c_str());
      for (auto & a : axes_) {
        if (a.group == group) {a.target = a.pos;}
      }
      ++homing_phase_;
      homing_sent_ = false;
      continue;
    }
    if (now - homing_t0_ > std::chrono::duration<double>(homing_timeout_)) {
      RCLCPP_ERROR(get_logger(), "Homing phase %s timed out after %.0f s", group.c_str(), homing_timeout_);
      last_fault_ = "homing timeout: " + group;
      return false;
    }
    return true;
  }
  if (!homing_done_) {
    RCLCPP_INFO(get_logger(), "Homing complete");
    for (auto & a : axes_) {a.target = a.pos;}
  }
  homing_done_ = true;
  return true;
}

return_type MasqillerSystem::write(const rclcpp::Time &, const rclcpp::Duration & period)
{
  const auto now = Clock::now();
  const double dt = std::clamp(period.seconds(), 0.0, 0.1);

  // ---- safety state
  bool hw_estop = false, link_lost = false;
  for (const auto & bd : boards_) {
    if (bd.have_state && (bd.state.status & protocol::STATUS_HW_ESTOP)) {hw_estop = true;}
    if (!bd.have_state || now - bd.last_rx > std::chrono::duration<double>(link_timeout_)) {link_lost = true;}
  }
  const bool sw_estop = sw_estop_.load();
  const bool estop = hw_estop || sw_estop;
  // a board holding a latched fault (E-stop, driver/over-current/battery, polarity) has its outputs off until
  // CLEAR_FAULTS: treat it like an E-stop here (wheels disarm, position axes hold) so nothing jumps on release
  bool latched = false;
  for (const auto & bd : boards_) {
    if (bd.have_state && (bd.state.status & protocol::STATUS_LATCHED)) {latched = true;}
  }
  // wheel watchdog: no wheel-command message for cmd_timeout, or the control loop itself stalled
  const double since_msg = (now_ns() - last_wheel_msg_ns_.load()) * 1e-9;
  const bool topic_stale = !watchdog_topic_.empty() && since_msg > cmd_timeout_;
  const bool loop_gap = have_written_ &&
    std::chrono::duration<double>(now - last_write_).count() > cmd_timeout_;
  if (loop_gap) {
    RCLCPP_WARN(get_logger(), "Control loop gap %.3f s > %.2f s: wheels stopped this cycle",
      std::chrono::duration<double>(now - last_write_).count(), cmd_timeout_);
  }

  // ---- homing (non-blocking state machine; the axes are held until their phase is done)
  if (estop && !estop_prev_ && !homing_done_) {homing_sent_ = false;}   // re-send HOME after the E-stop
  estop_prev_ = estop;
  if (!estop && !link_lost && !homing_step(now)) {
    send_stop_all(false);
    return return_type::ERROR;
  }

  // ---- wheel arming: after an E-stop / watchdog the wheels only restart from a ~zero command
  auto wheel_cmd = [&](const Axis & a) {
      double s = 0.0;
      int n = 0;
      for (auto j : a.joints) {
        double c = NaN;
        if (joints_[j].c_vel) {get_command(joints_[j].c_vel, c, true);}
        if (std::isfinite(c)) {s += c; ++n;}
      }
      return n ? s / n : 0.0;
    };
  // Disarm on E-stop / link loss / homing: restart only from a ~0 command (no lurch on release).
  // The watchdogs (no fresh wheel command, loop stall) only zero the output while they last: fresh commands
  // after an idle period are new intent and drive immediately.
  if (estop || latched || link_lost || !homing_done_) {
    wheels_armed_ = false;
  } else if (!wheels_armed_) {
    bool all_zero = true;
    for (const auto & a : axes_) {
      if (a.velocity_mode && std::abs(wheel_cmd(a)) > rearm_threshold_) {all_zero = false;}
    }
    if (all_zero) {wheels_armed_ = true;}
  }

  // ---- per-axis commands
  std::vector<std::vector<protocol::AxisCommand>> cmds(boards_.size());
  for (auto & a : axes_) {
    protocol::AxisCommand c{a.id, protocol::MODE_STOP, 0.f};
    if (a.velocity_mode) {
      if (wheels_armed_ && !topic_stale && !loop_gap) {
        const double v = std::clamp(wheel_cmd(a), -a.max_vel, a.max_vel);
        c.mode = protocol::MODE_VELOCITY;
        c.value = static_cast<float>(v * a.scale);
      }
    } else if (estop || latched || link_lost || !axis_ready(a) || (!homing_done_ && a.homing != Homing::NONE)) {
      a.target = a.pos;   // hold where it is; resume from here without a jump
    } else {
      // the mean of the joints on this axis (width: one belt motor for width_left and width_right)
      double s = 0.0;
      int n = 0;
      for (auto j : a.joints) {
        double v = NaN;
        if (joints_[j].c_pos) {get_command(joints_[j].c_pos, v, true);}
        if (std::isfinite(v)) {s += v; ++n;}
      }
      const double goal = std::clamp(n ? s / n : a.target, a.min, a.max);
      const double step = a.max_vel * dt;   // slew at the actuator's real speed (lead screw 12 mm/s, ...)
      a.target += std::clamp(goal - a.target, -step, step);
      c.mode = protocol::MODE_POSITION;
      c.value = static_cast<float>((a.target - a.offset) * a.scale);
    }
    cmds[a.board].push_back(c);
  }
  uint8_t flags = estop ? 0 : protocol::CMD_ENABLE;
  if (clear_faults_.load() > 0) {flags |= protocol::CMD_CLEAR_FAULTS; --clear_faults_;}
  if (sw_estop) {flags |= protocol::CMD_SW_ESTOP;}
  for (size_t b = 0; b < boards_.size(); ++b) {
    if (!boards_[b].link->write(protocol::encode_cmd(boards_[b].seq++, flags, cmds[b]))) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Write to board %s failed",
        boards_[b].port.c_str());
    }
  }
  // encoder zero calibration requests (calib_topic)
  {
    std::unique_lock<std::mutex> lk(calib_mtx_, std::try_to_lock);
    if (lk.owns_lock() && !calib_req_.empty()) {
      for (size_t b = 0; b < boards_.size() && b < calib_req_.size(); ++b) {
        if (calib_req_[b]) {boards_[b].link->write(protocol::encode_calib(boards_[b].seq++, calib_req_[b]));}
      }
      calib_req_.clear();
    }
  }
  last_write_ = now;
  have_written_ = true;

  // ---- diagnostics snapshot (never blocks the control loop)
  std::unique_lock<std::mutex> lk(snap_mtx_, std::try_to_lock);
  if (lk.owns_lock()) {
    snap_.hw_estop = hw_estop;
    snap_.sw_estop = sw_estop;
    snap_.wheel_watchdog = topic_stale || loop_gap;
    snap_.link_lost = link_lost;
    snap_.homing = !homing_done_;
    snap_.homing_group = homing_phase_ < homing_order_.size() ? homing_order_[homing_phase_] : "";
    snap_.vbat_mv.resize(boards_.size());
    snap_.link_ok.resize(boards_.size());
    snap_.crc_errors = 0;
    for (size_t b = 0; b < boards_.size(); ++b) {
      snap_.vbat_mv[b] = boards_[b].state.vbat_mv;
      snap_.link_ok[b] = boards_[b].have_state && now - boards_[b].last_rx <
        std::chrono::duration<double>(link_timeout_);
      snap_.crc_errors += boards_[b].parser.crc_errors();
    }
    snap_.fault = last_fault_;
    snap_.rx_states = 0;
    snap_.status_or = 0;
    snap_.vbat_min_mv = 0;
    for (const auto & bd : boards_) {
      snap_.rx_states += bd.rx_states;
      if (bd.have_state) {
        snap_.status_or |= bd.state.status;
        if (bd.state.vbat_mv > 0 && (snap_.vbat_min_mv == 0 || bd.state.vbat_mv < snap_.vbat_min_mv)) {
          snap_.vbat_min_mv = bd.state.vbat_mv;
        }
      }
    }
    snap_.latched = latched;
    snap_.fsm.resize(boards_.size());
    snap_.faults.resize(boards_.size());
    snap_.ibat_10ma.resize(boards_.size());
    snap_.v2.resize(boards_.size());
    for (size_t b = 0; b < boards_.size(); ++b) {
      snap_.v2[b] = boards_[b].state.v2;
      snap_.fsm[b] = boards_[b].state.fsm;
      snap_.faults[b] = boards_[b].state.faults;
      snap_.ibat_10ma[b] = boards_[b].state.ibat_10ma;
    }
    snap_.axis_names.resize(axes_.size());
    snap_.axis_flags.resize(axes_.size());
    snap_.axis_raw_eff.resize(axes_.size());
    for (size_t i = 0; i < axes_.size(); ++i) {
      snap_.axis_names[i] = axes_[i].name;
      snap_.axis_flags[i] = axes_[i].flags;
      snap_.axis_raw_eff[i] = axes_[i].raw_eff;
    }
  }
  return return_type::OK;
}

void MasqillerSystem::publish_heartbeat()
{
  if (!hb_pub_) {return;}
  Snapshot s;
  {
    std::lock_guard<std::mutex> lk(snap_mtx_);
    s = snap_;
  }
  if (s.rx_states == hb_last_rx_) {return;}   // no new STATE from any board: stay silent (that IS the alarm)
  hb_last_rx_ = s.rx_states;
  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = "masqiller_hardware: heartbeat";
  st.hardware_id = mock_ ? "mock" : "masqiller";
  st.level = (s.status_or & (protocol::STATUS_HW_ESTOP | protocol::STATUS_FAULT)) ?
    diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::OK;
  st.message = "rx " + std::to_string(s.rx_states);
  auto kv = [&](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue p;
      p.key = k;
      p.value = v;
      st.values.push_back(p);
    };
  kv("rx_states", std::to_string(s.rx_states));
  kv("status", std::to_string(s.status_or));
  kv("vbat_mV", std::to_string(s.vbat_min_mv));
  for (size_t i = 0; i < s.axis_names.size(); ++i) {
    kv(s.axis_names[i] + ".flags", std::to_string(s.axis_flags[i]));
    kv(s.axis_names[i] + ".effort_raw", std::to_string(s.axis_raw_eff[i]));
  }
  hb_pub_->publish(st);
}

void MasqillerSystem::publish_diagnostics()
{
  if (!diag_pub_) {return;}
  Snapshot s;
  {
    std::lock_guard<std::mutex> lk(snap_mtx_);
    s = snap_;
  }
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = get_node()->now();
  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = "masqiller_hardware: " + info_.name;
  st.hardware_id = mock_ ? "mock" : "masqiller";
  auto kv = [&](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue p;
      p.key = k;
      p.value = v;
      st.values.push_back(p);
    };
  kv("mode", mock_ ? "mock" : "real");
  kv("hw_estop", s.hw_estop ? "true" : "false");
  kv("sw_estop", s.sw_estop ? "true" : "false");
  kv("wheel_watchdog_tripped", s.wheel_watchdog ? "true" : "false");
  kv("homing", s.homing ? "in progress: " + s.homing_group : "done");
  kv("crc_errors", std::to_string(s.crc_errors));
  for (size_t b = 0; b < s.link_ok.size(); ++b) {
    kv("board" + std::to_string(b) + "_link", s.link_ok[b] ? "ok" : "LOST");
    kv("board" + std::to_string(b) + "_vbat_mV", std::to_string(s.vbat_mv[b]));
    if (b < s.v2.size() && s.v2[b]) {
      kv("board" + std::to_string(b) + "_fsm", protocol::fsm_name(s.fsm[b]));
      kv("board" + std::to_string(b) + "_faults", s.faults[b] ? protocol::fault_names(s.faults[b]) : "none");
      kv("board" + std::to_string(b) + "_ibat_A", std::to_string(s.ibat_10ma[b] * 0.01));
    }
  }
  kv("latched", s.latched ? "true (outputs off until /safety/reset -> CLEAR_FAULTS)" : "false");
  if (!s.fault.empty()) {kv("fault", s.fault);}
  const bool link_ok = std::all_of(s.link_ok.begin(), s.link_ok.end(), [](bool b) {return b;});
  if (!s.fault.empty() || !link_ok) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    st.message = !s.fault.empty() ? s.fault : "board link lost";
  } else if (s.hw_estop || s.sw_estop) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    st.message = "E-stop engaged";
  } else if (s.latched) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    st.message = "board fault latched";
  } else if (s.homing) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    st.message = "homing";
  } else if (s.wheel_watchdog) {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = "idle (no wheel commands: wheels held at 0)";
  } else {
    st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = "running";
  }
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

void MasqillerSystem::publish_imu_battery()
{
  std::vector<ImuOut> q;
  {
    std::lock_guard<std::mutex> lk(imu_mtx_);
    q.swap(imu_q_);
  }
  static const char * const FRAMES[3] = {"imu_a_link", "imu_b_link", "imu_c_link"};
  for (const auto & o : q) {
    if (o.s.imu > 2 || !imu_pub_[o.s.imu] || !(o.s.flags & protocol::IMU_OK) || (o.s.flags & protocol::IMU_FAIL)) {
      continue;
    }
    sensor_msgs::msg::Imu m;
    m.header.stamp = rclcpp::Time(o.stamp_ns, RCL_SYSTEM_TIME);
    m.header.frame_id = FRAMES[o.s.imu];
    m.orientation_covariance[0] = -1.0;   // no orientation estimate
    m.angular_velocity.x = o.s.gyr[0];
    m.angular_velocity.y = o.s.gyr[1];
    m.angular_velocity.z = o.s.gyr[2];
    m.linear_acceleration.x = o.s.acc[0];
    m.linear_acceleration.y = o.s.acc[1];
    m.linear_acceleration.z = o.s.acc[2];
    // BMI088 datasheet noise densities at the configured bandwidths (gyro 47 Hz, accel ~145 Hz)
    for (int i = 0; i < 3; ++i) {
      m.angular_velocity_covariance[i * 4] = 4.4e-6;      // (0.0021 rad/s)^2
      m.linear_acceleration_covariance[i * 4] = 6.7e-4;   // (0.026 m/s^2)^2
    }
    imu_pub_[o.s.imu]->publish(m);
  }
  // battery at 10 Hz
  if (!bat_pub_ || ++imu_timer_ticks_ % 20 != 0) {return;}
  Snapshot s;
  {
    std::lock_guard<std::mutex> lk(snap_mtx_);
    s = snap_;
  }
  if (s.vbat_min_mv == 0) {return;}
  sensor_msgs::msg::BatteryState b;
  b.header.stamp = get_node()->now();
  b.voltage = s.vbat_min_mv * 1e-3f;
  b.current = std::numeric_limits<float>::quiet_NaN();
  for (size_t i = 0; i < s.v2.size(); ++i) {
    if (s.v2[i]) {b.current = -0.01f * s.ibat_10ma[i];}   // ROS: negative while discharging
  }
  b.charge = b.capacity = b.design_capacity = std::numeric_limits<float>::quiet_NaN();
  // LiPo, loaded cell voltage -> rough state of charge (3.3 V = 0 %, 4.2 V = 100 %, piecewise linear)
  const float vc = b.voltage / std::max(battery_cells_, 1);
  static const float V[] = {3.30f, 3.50f, 3.68f, 3.74f, 3.80f, 3.87f, 3.95f, 4.05f, 4.20f};
  static const float P[] = {0.00f, 0.05f, 0.15f, 0.25f, 0.40f, 0.55f, 0.70f, 0.85f, 1.00f};
  float pct = vc <= V[0] ? 0.f : 1.f;
  for (int i = 1; i < 9; ++i) {
    if (vc <= V[i]) {pct = P[i - 1] + (P[i] - P[i - 1]) * (vc - V[i - 1]) / (V[i] - V[i - 1]); break;}
  }
  b.percentage = pct;
  b.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  b.power_supply_health = (s.status_or & protocol::STATUS_UNDERVOLT) ?
    sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_DEAD : sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
  b.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
  b.present = true;
  b.cell_voltage.assign(static_cast<size_t>(std::max(battery_cells_, 1)), vc);
  b.location = "masqiller";
  bat_pub_->publish(b);
}

// "steer", "lift", "all", or a comma list of axis / joint names: store the current absolute-encoder reading of those
// axes as their zero (board EEPROM). The joint must physically BE at zero (alignment jig) when this is sent.
void MasqillerSystem::on_calib(const std::string & what)
{
  std::vector<uint16_t> req(boards_.size(), 0);
  const auto items = split(what);
  for (const auto & a : axes_) {
    if (a.homing != Homing::ABSOLUTE) {continue;}
    bool hit = false;
    for (const auto & it : items) {
      if (it == "all" || it == a.group || it == a.name) {hit = true;}
      for (auto j : a.joints) {if (joints_[j].name == it) {hit = true;}}
    }
    if (hit) {req[a.board] |= static_cast<uint16_t>(1u << a.id);}
  }
  bool any = false;
  for (size_t b = 0; b < req.size(); ++b) {
    if (req[b]) {
      any = true;
      RCLCPP_WARN(get_logger(), "CALIB board %zu axes mask 0x%04x: current pose stored as joint zero", b, req[b]);
    }
  }
  if (!any) {
    RCLCPP_WARN(get_logger(), "CALIB '%s': no absolute-encoder axis matches (use steer, lift, all or axis/joint "
      "names)", what.c_str());
    return;
  }
  std::lock_guard<std::mutex> lk(calib_mtx_);
  calib_req_ = req;
}

}  // namespace masqiller_hardware

PLUGINLIB_EXPORT_CLASS(masqiller_hardware::MasqillerSystem, hardware_interface::SystemInterface)
