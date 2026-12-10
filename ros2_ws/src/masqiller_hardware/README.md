# masqiller_hardware

`ros2_control` hardware plugin **`masqiller_hardware/MasqillerSystem`** for the real masqiller rover, plus a mock
mode that runs the whole stack without any boards. Swapping `gz_ros2_control/GazeboSimSystem` for this plugin
changes nothing else: same joints, same command interfaces, same controllers
(`masqiller_description/config/ros2_controllers.yaml`), same topics.

Also here: `frame_relay` (sensor topics -> sim names and URDF frames), the motor-board and sensor-board firmware
outlines (`firmware/`), and the ros2_control xacro macro (`urdf/masqiller_hardware.ros2_control.xacro`).

## Joints

| Joint(s) | Command | States | Real actuator |
|---|---|---|---|
| `width_left_joint`, `width_right_joint` | position | position, velocity, effort | **one** belt motor: the plugin commands the **mean** of the two commands and reports the one measurement on both |
| `*_lift_joint` (4) | position | position, velocity, effort | NEMA17 + T8x2 lead screw (2 mm/rev), bottom switch |
| `*_steer_joint` (4) | position | position, velocity, effort | NEMA17 through 3:1, zero switch or absolute encoder |
| `*_wheel_joint` (4) | velocity | position, velocity, effort | JGB37-520 12 V + hall encoder |
| `*_suspension_joint` (4) | - | position, velocity | no sensor: reported 0 (static ride position) |
| `*_width_stage{1,2,3,5,6}_joint` (10), `*_{upper,lower}_arm_joint` (8) | - | position | URDF mimic joints, computed from their master |

`masqiller_bringup/tools/check_interfaces.py` verifies the block against the gz one (result: compatible; the real
block adds `effort` states).

`position_controllers` / `velocity_controllers` are not packaged for Lyrical. Like the sim's compatibility layer,
`masqiller_bringup` loads the same controllers as `forward_command_controller/ForwardCommandController` with
`interface_name` (same names, joints, `/<name>/commands` topics). With `keep_controller_types:=true` the yaml types
are used verbatim (once those packages exist).

## Parameters

Hardware level (`masqiller_bringup/config/hardware.yaml`, passed through the xacro):

| Param | Default | Meaning |
|---|---|---|
| `mock` | false | loopback boards (firmware emulator, first-order lag), no serial ports |
| `ports` | | comma list, one serial port per board index |
| `baud` | 921600 | |
| `cmd_timeout` | 0.5 s | wheel watchdog (from `masqiller_shared.yaml`) |
| `watchdog_topic` | `/wheel_controller/commands` | silence on this topic for `cmd_timeout` zeroes the wheels (`''` = off) |
| `estop_topic` | `/estop` | `std_msgs/Bool` (reliable): `true` engages (latched in the plugin), `false` releases |
| `mcu_watchdog_ms` | 500 | sent to the boards (CONFIG) |
| `link_timeout` / `link_error_timeout` | 0.25 / 1.0 s | no STATE: hold / hardware ERROR |
| `home_on_activate`, `homing_order`, `homing_timeout` | true, `lift,steer,width`, 30 s | homing sequence |
| `rearm_threshold` | 0.05 rad/s | after an E-stop the wheels restart only from a ~0 command |
| `heartbeat_topic` | `/hardware/heartbeat` | `diagnostic_msgs/DiagnosticStatus` at 50 Hz while fresh STATE frames arrive (silent when the boards are): board status bits, vbat, per-axis flags and raw current (mA); read by masqiller_safety (`''` = off) |
| `fault_reset_topic` | `/safety/hw_reset` | `std_msgs/Empty`: the next 5 CMD frames carry `CLEAR_FAULTS` (latched board faults; Teensy firmware `firmware/teensy_drive`, `firmware/masqiller_teensy`) |

Per joint: `board`, `axis`, `scale` (device counts per joint unit, sign included), `offset`, `mech_min`/`mech_max`
(or the URDF limits), `limit_margin` (soft limits = mechanical -/+ margin), `max_velocity` (position axes are slewed
at this speed: lift 12 mm/s, steer 3 rad/s, width 50 mm/s), `max_acceleration`, `effort_scale`, `homing`
(`none|switch|absolute`), `homing_group`, `mock_tau`, `mock_initial`.

## Safety behaviour

* **E-stop (hardware):** the mushroom cuts motor power. Each board senses the loop and sets `HW_ESTOP` in every STATE;
  the plugin then sends STOP to every axis, holds all position targets at the measured positions and disarms the
  wheels. **Software E-stop:** `ros2 topic pub -w 1 --once /estop std_msgs/msg/Bool "{data: true}"` (reliable, volatile
  subscription: plain and transient-local publishers both match) - same effect, plus `SW_ESTOP` to the boards.
  After release: position axes continue from where they are (slewed, no jump); wheels stay at 0 until the wheel
  command has been ~0 once (no lurch when the joystick is still deflected).
* **Wheel watchdog (`/cmd_vel` timeout equivalent):** wheels are commanded 0 while (a) no message on
  `watchdog_topic` for `cmd_timeout` (0.5 s), or (b) the control loop stalled for more than 0.5 s between two
  `write()` calls. swerve_driver additionally zeroes its output 0.5 s after the last `/cmd_vel`, and each board
  stops its motors after `mcu_watchdog_ms` without a CMD frame (covers a crashed computer / unplugged USB).
* **Joint limits:** position commands are clamped to the soft limits (lift 1-79 mm, steer +/-88.5 deg, width
  -117..+105 mm) and slewed at the actuator speed; wheel speed clamped to 15 rad/s. The boards also refuse to drive
  past a limit switch. ros2_control's own saturation limiter stays on for the wheels and is disabled
  (`<limits enable="false"/>`) for the position axes, where it would duplicate the plugin and log an error on every
  step command.
* **Homing:** on activation the plugin runs `lift` (all four down onto the bottom switches, back off, zero),
  then `steer` (zero switch / absolute encoder), then `width` (none by default). Axes are held until their phase
  is done; wheels stay at 0 until homing is complete. A board that loses `HOMED` (reset, brown-out) triggers a new
  homing sequence. Timeout -> hardware ERROR.
* **Link loss:** no STATE for 0.25 s -> wheels 0, positions held; for 1 s -> `read()` returns ERROR and the
  controller manager deactivates the hardware.

Status: `/diagnostics` (2 Hz, `masqiller_hardware: MasqillerReal`): mode, E-stops, watchdog, homing, links,
battery voltage per board, CRC errors.

## Wire protocol (v1)

Binary, little-endian; full spec in `include/masqiller_hardware/protocol.hpp`:

```
| 0xA5 | 0x5A | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC16 (lo, hi) |      CRC-16/CCITT-FALSE over LEN..PAYLOAD
host -> board  0x01 CMD    u8 flags(ENABLE, SW_ESTOP) u8 n {u8 axis, u8 mode(0 stop,1 pos,2 vel), f32 value}xn
               0x02 HOME   u16 axis_mask
               0x03 CONFIG u16 watchdog_ms u8 n {u8 axis, f32 max_vel, f32 max_acc}xn
               0x04 PING
board -> host  0x81 STATE  u8 status(HW_ESTOP,WATCHDOG,UNDERVOLT,FAULT) u16 vbat_mV u8 n
                           {u8 axis, u8 flags(HOMED,HOMING,LIM_LO,LIM_HI,FAULT,STALL), f32 pos, f32 vel, f32 effort}xn
               0x82 ACK    u8 type u8 code      0x84 PONG  u8 proto, u8 fw_major, u8 fw_minor, u8 n_axes
```

Values are device units (encoder counts, microsteps; /s), so firmware needs no gear ratios. One CMD per control
cycle (100 Hz) per board; the board answers each CMD with a STATE. A 4-axis CMD is 33 bytes, a STATE 67 bytes:
~10 kB/s per board at 100 Hz, 11 % of a 921600 baud link. Unit tests: `test/test_protocol.cpp`.

micro-ROS instead of the serial protocol: the plugin only needs a transport that moves these frames; a micro-ROS
board could carry the same frames, but a direct serial link keeps the control loop free of DDS latency, so the
motor boards use plain serial and only the sensor board uses micro-ROS.

## Board layout (default `hardware.yaml`)

| Board | Port (udev symlink) | Axes |
|---|---|---|
| 0 drive | `/dev/masq_drive` | 0-3 wheels FL FR RL RR (velocity) |
| 1 steer | `/dev/masq_steer` | 0-3 steering FL FR RL RR, 4 width belt |
| 2 lift | `/dev/masq_lift` | 0-3 lifts FL FR RL RR |

udev rule (`/etc/udev/rules.d/99-masqiller.rules`; serials from `udevadm info -a /dev/ttyUSB0 | grep serial`):

```
SUBSYSTEM=="tty", ATTRS{serial}=="<drive-serial>", SYMLINK+="masq_drive", MODE="0666"
SUBSYSTEM=="tty", ATTRS{serial}=="<steer-serial>", SYMLINK+="masq_steer", MODE="0666"
SUBSYSTEM=="tty", ATTRS{serial}=="<lift-serial>",  SYMLINK+="masq_lift",  MODE="0666"
SUBSYSTEM=="tty", ATTRS{serial}=="<sensor-serial>", SYMLINK+="masq_sensors", MODE="0666"
```

## Mock mode

`mock: true` replaces each serial port with a firmware emulator that parses the real frames: position axes follow
with a first-order lag (`mock_tau`) at most `max_velocity`, wheels follow their speed command with a lag, homing
runs from `mock_initial` to 0, the board watchdog and E-stop behave as specified. So the codec, scaling, homing,
watchdogs and limits are exercised without hardware:

```
ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=true sensors:=false [driver:=false]
python3 $(ros2 pkg prefix masqiller_bringup)/share/masqiller_bringup/tools/mock_selftest.py
```
