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
| `mcu_watchdog_ms` | 500 | sent to the boards (CONFIG); the Teensy firmware caps it at 100 ms (hardware.yaml: 100) |
| `link_timeout` / `link_error_timeout` | 0.25 / 1.0 s | no STATE: hold / hardware ERROR |
| `home_on_activate`, `homing_order`, `homing_timeout` | true, `lift,steer,width`, 30 s | homing sequence |
| `rearm_threshold` | 0.05 rad/s | after an E-stop the wheels restart only from a ~0 command |
| `heartbeat_topic` | `/hardware/heartbeat` | `diagnostic_msgs/DiagnosticStatus` at 50 Hz while fresh STATE frames arrive (silent when the boards are): board status bits, vbat, per-axis flags and raw current (mA); read by masqiller_safety (`''` = off) |
| `imu_topic_prefix` | `/imu` | v2 boards: BMI088 x3 -> `<prefix>/{a,b,c}/data` (`sensor_msgs/Imu`, SensorDataQoS, frames `imu_{a,b,c}_link` = the sim's), 400 Hz, stamped with the board clock mapped to the host clock (min-filter offset, 50 ppm creep, u32 wrap unwrapped) |
| `battery_topic` / `battery_cells` | `/battery_state` / 3 | `sensor_msgs/BatteryState` at 10 Hz (INA226 pack voltage and current from STATE2, LiPo SoC estimate) |
| `calib_topic` | `/hardware/calib_zero` | `std_msgs/String` `steer`, `lift`, `all` or axis/joint names: the board stores the current absolute-encoder readings as joint zero (CALIB, EEPROM). Put the joints at zero (jig) first |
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

## Wire protocol (v2; v1 boards still accepted)

Binary, little-endian; full spec in `include/masqiller_hardware/protocol.hpp`:

```
| 0xA5 | 0x5A | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC16 (lo, hi) |      CRC-16/CCITT-FALSE over LEN..PAYLOAD
host -> board  0x01 CMD    u8 flags(ENABLE, SW_ESTOP) u8 n {u8 axis, u8 mode(0 stop,1 pos,2 vel), f32 value}xn
               0x02 HOME   u16 axis_mask
               0x03 CONFIG u16 watchdog_ms u8 n {u8 axis, f32 max_vel, f32 max_acc}xn
               0x04 PING
board -> host  0x81 STATE  u8 status(HW_ESTOP,WATCHDOG,UNDERVOLT,FAULT) u16 vbat_mV u8 n
                           {u8 axis, u8 flags(HOMED,HOMING,LIM_LO,LIM_HI,FAULT,STALL), f32 pos, f32 vel, f32 effort}xn
               0x82 ACK    u8 type u8 code      0x84 PONG  u8 proto, u8 fw_major, u8 fw_minor, u8 n_axes (v2: +u32 t_us)
v2 (Teensy, firmware/masqiller_teensy):
host -> board  0x01 CMD    flag bit2 CLEAR_FAULTS; mode 3 DUTY (bring-up, -1..1)
               0x05 CALIB  u16 axis_mask: current absolute-encoder reading = joint zero (EEPROM), ACK
board -> host  0x86 STATE2 u32 t_us u8 status u8 fsm u32 faults u16 vbat_mV i16 ibat_10mA u8 n {axis as STATE}xn
                           (the reply to every CMD; fsm BOOT UNHOMED HOMING READY DRIVING FAULT ESTOP;
                           faults: safety-core bits 0..13 + IMU0-2 ENC INA226 STEP_LOSS HOMING OVERRUN UNCALIBRATED
                           NO_SAVED_POS POLARITY at 16..26; status adds LATCHED OVERCURRENT OVERTEMP LOWBATT)
               0x83 IMU    u8 n {u32 t_us, u8 imu, u8 flags, f32 acc[3], f32 gyr[3]}xn, unsolicited at 400 Hz
```

STATE2 for 13 axes is 204 bytes, IMU (3 samples) 98 bytes: 100 x 204 + 400 x 98 = 60 kB/s on full-speed USB
(the Teensy's USB serial ignores the baud rate). A latched board (`STATUS_LATCHED`) is treated like an E-stop by
the plugin: wheels disarm, position axes hold, release only via `/safety/reset` -> `fault_reset_topic`.

Values are device units (encoder counts, microsteps; /s), so firmware needs no gear ratios. One CMD per control
cycle (100 Hz) per board; the board answers each CMD with a STATE. A 4-axis CMD is 33 bytes, a STATE 67 bytes:
~10 kB/s per board at 100 Hz, 11 % of a 921600 baud link. Unit tests: `test/test_protocol.cpp`.

Why not micro-ROS for the Teensy: read()/write() of ros2_control map 1:1 onto CMD/STATE2 frames with ~1 ms round
trip; there is no agent / DDS session to lose or re-establish (the firmware heartbeat is simply "a valid CMD within
100 ms"); no heap or executor on the MCU; CRC + resync on every frame; and micro-ROS is not packaged for Lyrical.

## Board layout (default `hardware.yaml`, Stage F: one Teensy 4.1)

| Board | Port (udev symlink) | Axes |
|---|---|---|
| 0 Teensy 4.1 | `/dev/masq_teensy` | 0-3 wheels FL FR RL RR (velocity), 4-7 steering (absolute AS5600), 8-11 lifts (AS5600 + EEPROM / bottom-stop seek), 12 width belt (EEPROM) |

udev rule (`/etc/udev/rules.d/99-masq-teensy.rules`); wiring, flashing and bring-up: `firmware/masqiller_teensy/BRINGUP.md`:

```
SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{idProduct}=="0483", SYMLINK+="masq_teensy", MODE="0666"
```

The plugin still supports several boards (one port each); the previous ESP32 3-board layout used
`/dev/masq_drive`, `/dev/masq_steer`, `/dev/masq_lift`.

**Software-in-the-loop** (the firmware logic on a pty, no hardware): `firmware/masqiller_teensy/test/host/sil/sil_run.sh OUTDIR safety:=true`
starts `fw_sil`, the bring-up with `hardware_params` pointing at the pty, and `sil_demo.py` (homing, square, SW and
HW E-stop, cmd_vel timeout, firmware heartbeat).

## Mock mode

`mock: true` replaces each serial port with a firmware emulator (protocol v2: STATE2, PONG v2, CALIB, and on board 0
IMU frames at 400 Hz) that parses the real frames: position axes follow
with a first-order lag (`mock_tau`) at most `max_velocity`, wheels follow their speed command with a lag, homing
runs from `mock_initial` to 0, the board watchdog and E-stop behave as specified. So the codec, scaling, homing,
watchdogs and limits are exercised without hardware:

```
ros2 launch masqiller_bringup bringup.launch.py sim:=false mock:=true sensors:=false [driver:=false]
python3 $(ros2 pkg prefix masqiller_bringup)/share/masqiller_bringup/tools/mock_selftest.py
```
