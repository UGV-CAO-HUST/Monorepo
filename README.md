# UGV Ground Station

The ground station opens keyboard teleoperation at startup. Open telemetry or reopen teleoperation from the launcher. Driving requires fresh actuator feedback, explicit enable and the Space dead-man key. On Ubuntu 24.04 with ROS 2 Jazzy, run `bash scripts/install_ground_station.sh` after installing the prerequisites, then use `./launch_ground_station.sh` or the application menu. See the [installation, calibration and operating guide](docs/teleoperation.md).

The rover reads a physical BMI088 over SPI1. A FreeRTOS task on the STM32H750 acquires and corrects the six channels at 200 Hz. A separate task publishes the latest sample at 50 Hz. The Linux SBC runs the micro-ROS Agent on USB CDC serial. The remote PySide6 application subscribes directly over ROS 2 Jazzy DDS and draws at 30 Hz.

```text
BMI088 → SPI1 → STM32H750 → USB-C CDC / framed XRCE → SBC Agent → wireless DDS → rclpy / PyQtGraph
```

## Portable ground station (Windows and Linux, no ROS 2 or Python install)

A ROS-free build of the desktop application speaks DDS directly through Cyclone DDS using the ROS 2 topic and type names (`ugv_ground_station/dds/`), so it interoperates with the Jazzy graph on the SBC (Fast DDS or Cyclone DDS). It ships with its own Python runtime:

| Platform | Package | Build |
| --- | --- | --- |
| Windows 10/11 x64 | `UGV_Ground_Station_win64.zip` → `UGV Ground Station.exe` | `bash packaging/windows/build_portable.sh` (cross-built on Linux/WSL) |
| Linux x86_64, glibc ≥ 2.34 | `UGV_Ground_Station-x86_64.AppImage` | `bash packaging/linux/build_appimage.sh` |

Settings (domain, network interface, unicast peers, gamepad) live in `ground_station.ini`: beside the `.exe` on Windows, and beside the AppImage or in `~/.config/ugv-ground-station/` on Linux. The `Portable ground station` GitHub workflow runs the tests, builds both packages and self-tests the zip on a clean Windows runner. Any change to `ugv_interfaces/msg` must be mirrored in `ugv_ground_station/dds/ros_types.py`. See `packaging/portable/HUONG_DAN.txt`.

Both the ROS and portable builds accept a game controller in the Teleoperation window: XInput controllers on Windows, and Linux evdev gamepads (Xbox, PlayStation and most others). See [the operating guide](docs/teleoperation.md#gamepad).

## Hardware and project layout

| Location | Function |
| --- | --- |
| `ugv_firmware/` | Existing STM32Cube, PlatformIO, BMI088 driver, startup calibration and FreeRTOS scheduler |
| `ugv_firmware/src/telemetry/` | TinyUSB CDC device, micro-ROS transport, session management and IMU publisher |
| `ugv_ros2_ws/src/ugv_bringup/` | Serial Agent launch and optional robot state publisher |
| `ugv_ros2_ws/src/ugv_description/` | Fixed IMU mount parameterized by measurements |
| `ugv_ros2_ws/src/ugv_ground_station/` | ROS subscriber, bounded telemetry buffer, panel, plots and automated tests |
| `scripts/synthetic_imu.py` | Explicit development source on a separate test topic |
| `docs/` | Modular LaTeX technical design |

The Hshop STM32H750VBT6 schematic routes USB D− and D+ to PA11 and PA12. Connect its USB-C data port to the SBC with a data cable. The firmware uses the STM32 full-speed USB peripheral and exposes a Linux CDC ACM device. Flash through the existing ST-Link/SWD interface. Match the PCB to the seller's schematic before flashing. The SPI wiring is PA5 SCK, PA6 MISO, PA7 MOSI, PB0 accelerometer CS and PB1 gyro CS with 3.3 V logic. [Board listing](https://hshop.vn/mach-phat-trien-vi-dieu-khien-stm32h750vbt6-arm-cortex-m7) · [Board schematic](https://drive.google.com/file/d/10cgodbRE0we6ewl2Sz5iMV8d52kBWPxm/view) · [Repository wiring](wiring.md)

Keep the IMU still with its **sensor +Z upward during startup calibration**. The existing algorithm averages 500 samples at roughly 2 ms intervals and preserves +9.80665 m/s² along Z in this pose. The production telemetry image initializes only the sensor and communication components. The actuator firmware has its own PlatformIO environment.

## Build and flash

Install Git, Python 3 and PlatformIO Core (`python -m pip install platformio` in a Python environment). From the repository root run the following. Use `python` or `python3` according to your environment.

```bash
cd ugv_firmware
python fetch_dependencies.py
pio run -e imu_link_probe -e imu_telemetry
pio run -e imu_link_probe -t upload
```

The dependency fetch checks out TinyUSB 0.18.0 and the Jazzy v2.0.8 micro-ROS C headers and hard-float Cortex-M7 archive into the ignored `.pio/telemetry-deps/` directory. PlatformIO builds the USB class and STM32 driver from source. The probe brings up the same node, publisher and clock synchronization with acquisition disabled. Use the graph checks below with the probe first. A discovered publisher with zero samples is its expected result. Then flash the acquisition image with the sensor in its calibration pose.

```bash
pio run -e imu_telemetry -t upload
```

Build-time rates are in `include/telemetry_config.h`. Set overrides with `-DIMU_ACQUISITION_HZ=...` and `-DIMU_PUBLISH_HZ=...` in the telemetry environment. Supported rates divide the 1 kHz tick. The default project environment still builds the pre-existing firmware. Always specify the telemetry environment for this phase.

## Install the SBC

Use Ubuntu 24.04 with ROS 2 Jazzy on the SBC and desktop. Install the Jazzy apt repository and ROS base following the official installation instructions. In a Bash shell on each machine, start at the repository root and set `UGV_ROOT` to its absolute path. [ROS 2 Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
export UGV_ROOT="$PWD"
source /opt/ros/jazzy/setup.bash
sudo apt install git python3-colcon-common-extensions python3-rosdep ros-jazzy-sensor-msgs ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-default-plugins
```

On the SBC, install the Agent in its own overlay. Initialize rosdep once per machine with `sudo rosdep init` if it has not been initialized.

```bash
sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher
rosdep update
mkdir -p ~/ugv_agent_ws/src
cd ~/ugv_agent_ws
git clone --depth 1 -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep install --from-paths src --ignore-src -y
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
cd "$UGV_ROOT/ugv_ros2_ws"
colcon build --packages-up-to ugv_bringup
source install/local_setup.bash
```

Give the SBC user serial access with `sudo usermod -aG dialout "$USER"` and log in again if necessary. Identify the board with `ls -l /dev/serial/by-id/`. A stable by-id path handles ACM device renumbering. Close serial monitors before launching the Agent.

## Network and onboard launch

Use the same trusted LAN and domain on the SBC and desktop. Apply these settings to every ROS shell, including CLI and bag processes.

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
```

The MCU creates the DDS participant in its build-time domain (`UGV_ROS_DOMAIN_ID` in `platformio.ini`). Rebuild and flash after changing that value. Prefer the same DDS implementation on both Linux hosts. Allow peer UDP multicast discovery and unicast DDS traffic in the trusted interface's firewall zone. For domain 0, standard RTPS discovery and data ports start at UDP 7400 and increase with participant index. Disable Wi-Fi client isolation for the test LAN. Check the selected interface when VPNs or multiple NICs are active. `ros2 multicast receive` on one host and `ros2 multicast send` on the other test the multicast path. Where multicast is restricted, configure DDS peers on both hosts for the selected middleware and retest endpoint discovery. [Jazzy discovery settings](https://docs.ros.org/en/jazzy/Tutorials/Advanced/Improved-Dynamic-Discovery.html)

For teleoperation at every Orange Pi boot, enable the [onboard rover service](docs/teleoperation.md#onboard-installation) once. It runs the existing Agent and teleop controller together. For a manual launch with the service stopped, use the same rover launch file.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ugv_agent_ws/install/local_setup.bash
source "$UGV_ROOT/ugv_ros2_ws/install/local_setup.bash"
ros2 launch ugv_bringup rover.launch.py device:=/dev/ttyACM0 baud:=921600 verbosity:=4
```

The serial baud argument sets CDC line coding. USB schedules the actual transfers at full speed. Jazzy serializes an Imu with the frame `imu_link` to 324 bytes. At 50 Hz the payload is 16,200 B/s. Budgeting 400 B per framed message and a further factor of two for worst-case byte escaping gives 40,000 B/s. A physical 921600-baud 8N1 line would carry 92,160 B/s, while 115200 carries only 11,520 B/s. The 512-byte XRCE MTU accommodates one unescaped sample. Confirm sustained reception on the actual board and cable.

With the existing teleop-capable `rover` firmware connected and the desktop app running, the desktop publishes `/teleop/cmd`, the SBC controller publishes `/actuators/cmd`, and the STM32 publishes `/actuators/status` and `/imu/data_raw`. The desktop ROS connections stay active when you close a tool window. Check publisher and subscriber counts with `ros2 topic info <topic>`.

Body axes are X forward, Y left and Z up. Samples retain the physical right-handed sensor axes in `imu_link`. To enable the fixed transform, additionally pass `imu_xyz:="$IMU_XYZ" imu_rpy:="$IMU_RPY"` to launch. Set those variables to the three **measured** translation components in metres and fixed-axis roll, pitch, yaw in radians respectively, describing the sensor frame in `base_link`.

## Install and run the desktop

Use a virtual environment based on Ubuntu's system Python so it can import the Jazzy binary modules. Build with that interpreter so the installed executable uses the same PySide6 and PyQtGraph libraries.

```bash
cd "$UGV_ROOT"
source /opt/ros/jazzy/setup.bash
sudo apt install python3-venv libegl1 libgl1 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 libxcb-keysyms1 libxcb-shape0 libxcb-xinerama0
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install 'PySide6>=6.5,<7' 'pyqtgraph>=0.13,<0.15' 'matplotlib>=3.6,<4'
cd ugv_ros2_ws
python -m colcon build --packages-up-to ugv_ground_station
source install/local_setup.bash
ros2 run ugv_ground_station ground_station
```

For subsequent runs, source the Jazzy base, `$UGV_ROOT/.venv/bin/activate` and the desktop workspace's `install/local_setup.bash`. Use `--refresh-hz 30` to select the redraw rate. Select a history window from 1 to 60 seconds. Pause freezes numbers and traces while reception and diagnostics continue. Clear removes plotted history and preserves the session count.

RX rate and jitter use monotonic arrival times. After 0.5 s of silence the display marks the stream stale. After 2 s it shows disconnected. These states describe observed traffic. End-to-end age requires synchronized SBC and remote system clocks. Check NTP/chrony on both (for example `chronyc tracking` and `chronyc sources -v`), then opt in with `ros2 run ugv_ground_station ground_station --ros-args -p clocks_synchronized:=true`. The desktop cannot infer host clock alignment from an Imu message. During bag replay use the default age setting. A dash means unavailable.

## Record an IMU session

Click **Start Recording** before or during IMU reception. The red indicator shows elapsed time and the number of messages received. **Stop Recording** closes the CSV and exports three figures. The live telemetry panel continues to update while the status reads **Saving**. When it reads **Saved**, use **Open log directory** to inspect the session. Closing the telemetry window keeps recording in the background. Closing the launcher or sending SIGINT/SIGTERM finalizes the recording. Allow the process to finish exporting before powering down.

Sessions are saved under `~/ugv_ground_station/logs/YYYY-MM-DD_HH-MM-SS/` using local start time. Same-second sessions receive suffixes such as `_01`. Use `--log-dir` to select a different persistent parent directory.

```bash
ros2 run ugv_ground_station ground_station --log-dir "$HOME/experiments/imu/logs"
```

| Session file | Contents |
| --- | --- |
| `imu_data.csv` | One row per received message, starting at index 1. Includes elapsed seconds, the original ROS header timestamp and desktop wall-clock reception timestamp in integer nanoseconds, then the six sensor-frame SI measurements. Import nanosecond columns as integers or text in tools that round long numbers. |
| `metadata.txt` | Local start/end times with UTC offsets, monotonic duration, received and flushed counts, topic after remapping, message type, frame changes, units and timing statistics. Average frequency is the reciprocal of the mean interval between receptions. Population standard deviation includes gaps. |
| `accelerometer`, `gyroscope`, `imu_combined` | Three figures, each in 300 DPI PNG and vector PDF. All use elapsed seconds from Start through Stop. A dot marks each measurement. A reception gap of at least 0.5 s breaks the trace. |

The subscriber timestamps each reception on the desktop. Recording continues through display pause, history clears and periods of silence. The metadata lists silence of at least 0.5 s, including at the beginning or end of a session. Empty sessions contain a CSV header and labeled empty plots. Timing statistics that require more samples read `unavailable`.

The disk worker drains a bounded queue of 8,192 messages. At 50 Hz that queue can absorb roughly 164 seconds of writer delay. If storage fails or the queue fills, recording stops with **Incomplete** and reports the error. Compare received and confirmed-flushed counts before using a partial CSV. Graph export reads the finalized CSV in chunks in a separate process. A renderer failure leaves the CSV and session metadata available.

## Test and record

Run these on the SBC and repeat on the wireless desktop. With the probe image check graph discovery and QoS. With the production image check all five commands.

```bash
ros2 node list
ros2 topic list
ros2 topic info /imu/data_raw --verbose
ros2 topic echo /imu/data_raw --qos-reliability best_effort
ros2 topic hz /imu/data_raw
```

Expect node `/ugv_imu`, type `sensor_msgs/msg/Imu`, best-effort and volatile endpoints, and about 50 Hz. Inspect advancing acquisition stamps, `frame_id: imu_link`, orientation covariance beginning with −1, and zero acceleration and rate covariance matrices. The subscriber runs on the remote host without serial access.

For development, run these in separate sourced desktop terminals. The synthetic source always labels its frame `imu_test_link`. The panel displays **SYNTHETIC TEST**. Stop the publisher and wait for both timeout states, then restart it.

```bash
python "$UGV_ROOT/scripts/synthetic_imu.py"
ros2 run ugv_ground_station ground_station --ros-args -r /imu/data_raw:=/test/imu/data_raw
```

Run the automated tests on Linux with the desktop environment active. Use a dedicated test domain.

```bash
cd "$UGV_ROOT"
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=41 python -m unittest discover -v -s ugv_ros2_ws/src/ugv_ground_station/test
```

Record from either host. Stop recording with Ctrl+C. Stop the live publisher or use a separate playback domain before running a bag on the production topic. Start the ground station normally in the playback domain.

```bash
ros2 bag record /imu/data_raw
ros2 bag info <bag_directory>
ros2 bag play <bag_directory>
```

### Physical acceptance procedure

1. Power up in the calibration pose. After calibration, log a stationary interval. Check that acceleration magnitude is near 9.81 m/s², sensor Z is positive, X/Y are near zero and all three angular rates approach zero. Record observed means and spread.
2. Slowly rotate about each marked positive sensor axis using the right-hand rule. Verify the corresponding red X, green Y or blue Z gyro trace is positive during positive rotation, and changes sign on reversal. Repeat with each accelerometer axis pointing upward and downward. Expect approximately +g and −g on that axis.
3. Use measured mount geometry to verify signs against the robot body frame. Startup calibration in a tilted pose biases accelerometer measurements. Reboot in the specified pose before repeating.
4. On the wireless desktop, record at least 600 s while monitoring the plot, `ros2 topic hz`, acquisition stamps, RX rate, jitter and memory. At 50 Hz expect approximately 30,000 samples in 10 minutes. Inspect duration, count and timestamp gaps. A rate deviation alone does not identify where a sample was missed.
5. Stop and restart the Agent, then separately unplug/replug USB and interrupt/rejoin Wi-Fi. Check stale and disconnected states and resumption with advancing stamps. If USB also powers the MCU, restore the calibration pose before reconnecting. Replay the bag and compare the six traces.

## Troubleshooting

| Observation | Check |
| --- | --- |
| No ACM device | Check the data cable, USB-C port, flashed environment and kernel messages (`dmesg -w`). The STM32 ROM bootloader enumerates differently. |
| Agent cannot open the port | Inspect the by-id path, dialout membership and other serial processes. Increase `verbosity:=6`. |
| Agent starts but MCU node is absent | Verify the probe image, domain, USB enumeration and XRCE port ownership. Check the Agent log for session creation. |
| Publisher visible but silent | The probe intentionally publishes no measurements. On production check power, chip selects, SPI wiring and calibration. Publication waits for a successful Agent clock sync and fresh acquisition. |
| Only SBC sees the topic | Compare domain, middleware and discovery settings. Test multicast in both directions, AP isolation and firewall rules. Restart `ros2 daemon` after environment changes. |
| Bad gravity or signs | Check pose at boot, BMI088 axis markings and both measured mount arguments. The GUI displays sensor-frame channels. |
| Slow or erratic reception | Check the SBC rate first, then the remote rate. Inspect USB and wireless conditions. Reduce `IMU_PUBLISH_HZ` and rebuild if the measured link requires it. |
| Qt or rclpy import error | Rebuild with system-Python venv active using `python -m colcon`. Verify `python -c "import rclpy, PySide6, pyqtgraph"` in that shell. |

## Verification status and design

The telemetry, probe and existing PlatformIO targets compiled. All three ROS packages built in a Jazzy Linux container. The real Agent opened a pseudo-terminal, and a test mount produced the requested fixed transform. Automated tests exercised real DDS delivery, six plot channels and numeric values, bounded concurrent buffering, interruption and recovery, shutdown, and recording and replay of a synthetic rosbag.

Physical IMU acquisition, board enumeration, calibration accuracy, vehicle mounting geometry, wireless discovery on the target LAN and the ten-minute run require bench validation. The repository contains no measured transform or physical-run results.

On Ubuntu install `texlive-latex-base texlive-latex-recommended lmodern` for the design document. From the repository root run `cd docs && pdflatex main.tex && pdflatex main.tex`. The editable chapters are under [docs/chapters](docs/chapters).
