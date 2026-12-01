# Operating the UGV ground station

## Desktop installation

The desktop and Orange Pi target Ubuntu 24.04 with ROS 2 Jazzy. Install the Jazzy apt repository and ROS base as described in the main README. From the repository root on the desktop run:

```bash
sudo apt install python3-venv python3-colcon-common-extensions ros-jazzy-rosidl-default-generators \
  ros-jazzy-rclpy ros-jazzy-sensor-msgs libegl1 libgl1 libxkbcommon-x11-0 \
  libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-xinerama0 xdg-user-dirs
bash scripts/install_ground_station.sh
./launch_ground_station.sh
```

The installer builds the interfaces and Python entry point, installs PySide6, PyQtGraph and Matplotlib into the project virtual environment, and registers the icon, application menu entry and desktop shortcut for the current user. Some desktops require selecting **Allow Launching** on the shortcut. Keep the checkout in place. Run the installer again after moving it. The supported desktop launchers use Linux. Windows can serve as a PlatformIO firmware build host.

Set the ROS domain and discovery environment in `~/.config/ugv-ground-station/environment`. The file is sourced by Bash. Select another file with `UGV_STATION_CONFIG` or a different base installation with `UGV_ROS_SETUP`. For native ROS launch:

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source ugv_ros2_ws/install/local_setup.bash
ros2 run ugv_ground_station ground_station
```

Select **Telemetry** or **Teleoperation** in the launcher. Reopening a tool restores its window. Recording continues when telemetry closes. Both the launcher and telemetry window can stop the session. Exiting the launcher finalizes the CSV, metadata and figures. Use `--refresh-hz` and `--log-dir` as before. The ROS parameter `command_hz` defaults to 50.

## Onboard installation

Set up the micro-ROS Agent overlay and serial permissions as described in the main README. Synchronize the laptop and SBC clocks with NTP/chrony. Command age checks use stamped system time, the MCU synchronizes to the Agent, and watchdog expiry uses local monotonic time. Keep simulation time off on the physical vehicle. The desktop and controller must share the MCU's configured ROS domain. Use a trusted control network with one onboard controller and one Agent per rover. The source ID arbitrates cooperating stations. It provides no DDS authentication.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ugv_agent_ws/install/local_setup.bash
cd ugv_ros2_ws
colcon build --packages-up-to ugv_bringup
source install/local_setup.bash
ros2 launch ugv_bringup rover.launch.py device:=/dev/ttyACM0
```

`ugv_control/config/teleoperation.yaml` configures forward/reverse/steering caps, slew rates in normalized units per second, the forwarding rate, and the Orange Pi timeout. Edit the source and rebuild. A neutral enabled command acquires the operator lease. Loss of valid commands expires it after 200 ms by default. Stopping bypasses slew limits. Stop requests from any station override the lease.

## STM32 image and calibration

On a Linux build host install Docker, Git, Python and PlatformIO Core. With Docker running, generate micro-ROS type support and build from the repository root:

```bash
bash scripts/build_actuator_interfaces.sh
pio run -d ugv_firmware -e rover
```

The builder mounts the native `ugv_interfaces` package into the Jazzy static library generator and selects its hard-float Cortex-M7 target. The resulting headers and archive are cached under `ugv_firmware/.pio/telemetry-deps/actuator-microros`. Regenerate after interface changes. The original telemetry and probe targets retain their release archive. [Upstream library generation](https://github.com/micro-ROS/micro_ros_arduino/tree/jazzy#how-to-build-the-precompiled-library)

The rover build starts with propulsion locked. TIM4 produces neutral ESC on PB7 and centered steering on PB6. Repository values are 1500 µs ESC neutral and 1150/1400/1650 µs steering endpoints/center. Confirm neutral, power-loss behavior and left/right direction on the installed hardware. The legacy firmware's accepted ESC input range alone does not establish safe endpoints.

Commission `ugv_firmware/include/actuator_config.h` for the specific vehicle. Supply measured `ESC_MAX_FORWARD_PWM_US`, `ESC_MAX_REVERSE_PWM_US`, a verified neutral arming interval `ESC_ARM_MS`, and the required neutral dwell `ESC_DIRECTION_HOLD_MS` before setting `ACTUATOR_CALIBRATED=1`. Forward corresponds to increasing pulse width. Reverse defaults to zero at both layers. For a forward-only ESC set the reverse endpoint to neutral. Enable reverse only for an ESC configured to accept reverse after the implemented neutral dwell. A brake-pulse or other multi-stage engagement sequence requires a matching driver implementation before reverse can be enabled. Confirm the configured steering failsafe and MCU slew/travel limits. Start with the wheels lifted and conservative limits. Flash the appropriate build through ST-Link only when ready for the bench procedure:

```bash
pio run -d ugv_firmware -e rover -t upload
```

## Driving and feedback

With fresh calibrated MCU status, select **Enable teleoperation**, release movement keys, hold **Space**, then press **W/S** for forward/reverse and **A/D** for left/right. Opposing keys cancel. A neutral enable handshake precedes motion. Releasing Space, switching away, minimizing, closing or disabling the tool sends neutral and disabled. After focus loss, enable again. The two sliders cap normalized operator demand within the onboard limits.

**Esc** or the red stop button latches a stop request. Wait for **STOP latched** in MCU feedback. Release the controls, select **Reset stop**, wait for disarmed feedback, then explicitly enable and hold Space again. The MCU latch survives Agent disconnects. Power-up starts disarmed. A software stop requires communication and functioning electronics. Provide an independent physical motor power cutoff.

The display distinguishes published demand from the MCU's applied normalized command and timer pulse widths. It has no wheel-speed or steering-position sensor. The MCU reports its own watchdog and calibration state at 10 Hz. Missing or old feedback inhibits desktop control. Commands use volatile best-effort, keep-last depth one. The MCU's independent 100 Hz task applies its 200 ms deadline even while the Agent reconnects.

## Verification

Run `bash scripts/test_actuator_task.sh` on Linux with a C compiler to exercise the production MCU task with simulated ticks and PWM registers. The test builds both the calibration-locked and synthetic-calibration cases. To test the installed menu entry, source Jazzy and run `python3 scripts/test_desktop_entry.py ~/.local/share/applications/ugv-ground-station.desktop`. This starts an offscreen window and checks its ROS node on domain 43.

Build the desktop and control packages before running `bash scripts/test_ground_station.sh`. The tests use an isolated ROS domain and offscreen Qt. A DDS fixture supplies simulated MCU status. For the installed rover, inspect all three topics in separate sourced shells:

```bash
ros2 topic echo /teleop/cmd --qos-reliability best_effort
ros2 topic echo /actuators/cmd --qos-reliability best_effort
ros2 topic echo /actuators/status --qos-reliability best_effort
ros2 topic hz /imu/data_raw
```

With wheels lifted and a physical cutoff accessible, measure both PWM outputs independently. Record neutral, center, direction, limits and slew at low demand. Record IMU data while both windows operate. Release Space, switch windows, minimize and close teleoperation, then repeat with Wi-Fi disconnected, controller terminated and MCU serial unplugged. Verify neutral/center on the pins within the applicable watchdog plus task and PWM scheduling intervals. Confirm motion requires fresh enable after recovery. Test stop during motion, keep inputs pressed during attempted reset, and verify neutral rearm after controls are released. Verify the physical cutoff independently before any unrestricted test. Record observed timings and vehicle configuration.
