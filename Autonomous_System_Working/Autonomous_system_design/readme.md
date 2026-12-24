# Autonomous Shell Car System

ROS 2 **Jazzy** autonomous navigation and hardware control stack for a differential-drive shell car. It supports two environments:
1. **Simulation (Gazebo Sim):** Full 3D physics world with simulated camera, IMU, ToF, and 3× ultrasonic sensors bridged via `ros_gz_bridge`.
2. **Physical Hardware (Raspberry Pi 4 + ESP32-S3):** `ros2_control` C++ hardware interface (`DiffDriveHardware`), USB camera (`v4l2_camera_node` on Logitech C920), and `ROSArduinoBridge` ESP32-S3 firmware driving two JGB37-520 geared motors through a ZK-5AD dual H-bridge.

---

## 1. Repository & Package Structure

| Package | Role | Key Files |
| :--- | :--- | :--- |
| `autonomous_description` | URDF/Xacro robot model, meshes, worlds, RViz config | `urdf/shellcarlaunch.urdf.xacro`, `urdf/shellcar.xacro`, `urdf/shellcar_physical.urdf.xacro`, `urdf/shellcar_control.xacro`, `urdf/camera.xacro`, `urdf/lidar.xacro`, `urdf/gazebo.xacro`, `worlds/model.sdf`, `worlds/model2.sdf`, `rviz/urdf.rviz`, `meshes/*.STL` |
| `autonomous_hardware` | C++ `ros2_control` plugin for ESP32-S3 serial drive | `src/diffdrive_hardware.cpp`, `src/motor_driver.cpp`, `src/wheel.cpp`, `include/autonomous_hardware/diffdrive_hardware.hpp`, `config/controller.yaml` |
| `autonomous_nav` | Perception, sensor fusion, lane following, and twist bridge | `autonomous_nav/lane_follower.py` (`lane_follower` executable), `autonomous_nav/twist_to_stamped.py` (`twist_to_stamped` executable) |
| `autonomous_bringup` | Launch files, configs, and Tkinter dashboard UI | `launch/navigation.launch.py`, `launch/physical_camera.launch.py`, `launch/shellcar_gazebo_task1.launch.py`, `launch/shellcar_gazebo_task2.launch.py`, `config/config.yaml`, `config/gazebo.yaml`, `autonomous_bringup/autonomous_ui.py` |
| `ROSArduinoBridge` | ESP32-S3 firmware (flashed via Arduino IDE / `arduino-cli`) | `ROSArduinoBridge.ino`, `commands.h`, `motor_driver.h`, `encoder_driver.h`, `diff_controller.h`, `sensors.h` |

---

## 2. System Nodes

| Node | Package | Environment | Function |
| :--- | :--- | :--- | :--- |
| `robot_state_publisher` | `robot_state_publisher` | Sim & HW | Publishes `/robot_description` and TF transforms from Xacro URDF. |
| `ros2_control_node` | `controller_manager` | HW | Loads `autonomous_hardware/DiffDriveHardware`, runs 50 Hz control loop, talks to ESP32-S3 over `/dev/ttyACM0` at `115200` baud. |
| `spawner` (`joint_state_broadcaster`) | `controller_manager` | HW | Spawns `joint_state_broadcaster` to publish `/joint_states`. |
| `spawner` (`diff_controller`) | `controller_manager` | HW | Spawns `diff_drive_controller/DiffDriveController` (remaps `/diff_controller/odom` to `/odom`). |
| `twist_to_stamped` | `autonomous_nav` | HW | Converts unstamped `Twist` on `/cmd_vel` to `TwistStamped` on `/diff_controller/cmd_vel` (`frame_id: base_footprint`). |
| `v4l2_camera_node` | `v4l2_camera` | HW | Publishes Logitech C920 frames on `/camera/image_raw` (`640×480`). |
| `rviz2` | `rviz2` | Sim & HW | Visualizes URDF, TF, sensors, and debug images (can be skipped on headless SSH). |
| `gz_sim` (`Gazebo Sim`) | `ros_gz_sim` | Sim | Simulates physics, track world (`model.sdf` / `model2.sdf`), and sensors. |
| `create` | `ros_gz_sim` | Sim | Spawns `shell_car` from `/robot_description` at `x = -4.5, z = 0.1`. |
| `parameter_bridge` | `ros_gz_bridge` | Sim | Bridges `/clock`, `/camera/image_raw`, `/odom`, `/imu`, `/tof/scan`, `/ultrasound/*`, `/tf`, `/joint_states`, and `/cmd_vel` between Gazebo and ROS 2. |
| `camera_perception_node` | `autonomous_nav` | Sim & HW | Detects the lane and visual obstacles and measures lane offset in pixels. |
| `range_fusion_node` | `autonomous_nav` | Sim & HW | Combines three ultrasonic scans and the ToF scan to estimate obstacle distance and check side clearance. |
| `localization_node` | `autonomous_nav` | Sim & HW | Estimates relative position and heading from odometry and IMU data and reports IMU freshness. |
| `motion_controller_node` | `autonomous_nav` | Sim & HW | Uses lane, obstacle and pose estimates to select a maneuver and command linear and angular velocity. |
| `lane_follower_node` | `autonomous_nav` | Sim & HW | Runs the original all-in-one navigation algorithm on the same raw inputs for comparison. |
| `autonomous_ui` | `autonomous_bringup` | Sim (Desktop) | Tkinter dashboard showing live camera/debug feed, fused range plot, odometry path, distance chart, topic rates, and task launcher/killer. |

---

## 3. Topics & Interfaces

| Topic | Message Type | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Sensor → Nav / UI | Raw RGB/BGR image from C920 or Gazebo camera. |
| `/camera/lane_debug` | `sensor_msgs/msg/Image` | Nav → UI / RViz | Annotated image showing lane masks, centroids, and ROI. |
| `/ultrasound/front_left` | `sensor_msgs/msg/LaserScan` | Sensor → Nav / UI | Left ultrasonic range (`ult1_Link`). |
| `/ultrasound/front` | `sensor_msgs/msg/LaserScan` | Sensor → Nav / UI | Center ultrasonic range (`ult2_Link`). |
| `/ultrasound/front_right` | `sensor_msgs/msg/LaserScan` | Sensor → Nav / UI | Right ultrasonic range (`ult3_Link`). |
| `/tof/scan` | `sensor_msgs/msg/LaserScan` | Sensor → Nav / UI | VL53L0X Time-of-Flight range (`TOF_Link`). |
| `/imu` | `sensor_msgs/msg/Imu` | Sensor → Nav / UI | Yaw orientation and angular velocity (`gz`). |
| `/odom` | `nav_msgs/msg/Odometry` | Controller / Sim → Nav | Wheel odometry (remapped from `/diff_controller/odom` on HW). |
| `/joint_states` | `sensor_msgs/msg/JointState` | Controller / Sim → RSP | Left/right wheel positions and velocities. |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav → Bridge / Sim | Unstamped velocity command (`linear.x`, `angular.z`). |
| `/diff_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `twist_to_stamped` → Controller | Stamped velocity command for ROS 2 Jazzy `diff_drive_controller`. |
| `/lane_follower/state` | `std_msgs/msg/String` | Nav → UI | State machine status (`LANE_FOLLOW`, `SWITCH_LEFT`, `SWITCH_RIGHT`, `WAIT_SETTLE`, `FINISHED`). |
| `/robot_description` | `std_msgs/msg/String` | Internal | Expanded URDF XML from Xacro. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → ROS | Simulation time (when `use_sim_time: true`). |

---

### Navigation data flow

`navigation.launch.py` loads `config/config.yaml` and starts all five navigation nodes together. Only `motion_controller_node` publishes to `/cmd_vel`. The launch file overrides the legacy command and debug topics and remaps its state topic so you can compare both algorithms without sending competing commands.

```text
USB camera → v4l2_camera ─┐
                          ├─ /camera/image_raw → camera_perception ─┐
Gazebo camera → bridge ───┘                                         │
Ultrasonics + ToF → range_fusion ───────────────────────────────────┼→ motion_controller → /cmd_vel
Odometry + IMU → localization ──────────────────────────────────────┘

Same raw images, scans, odometry and IMU → lane_follower → /legacy/cmd_vel
```

Use one image source at a time. The table lists application topics with the default launch settings.

| Node | Subscribes to | Publishes |
|---|---|---|
| `v4l2_camera` (physical camera launch) | Reads the USB device directly | `/camera/image_raw`, `/camera/camera_info` |
| `camera_perception_node` | `/camera/image_raw` | `/lane/error_px`, `/lane/detected`, `/vision/obstacle_detected`, `/camera/lane_debug` |
| `range_fusion_node` | `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right`, `/tof/scan` | `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked` |
| `localization_node` | `/odom`, `/imu` | `/pose_rel`, `/imu_ok` |
| `motion_controller_node` | `/lane/detected`, `/lane/error_px`, `/vision/obstacle_detected`, `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked`, `/pose_rel` | `/cmd_vel`, `/lane_follower/state` |
| `lane_follower_node` | `/camera/image_raw`, `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right`, `/tof/scan`, `/odom`, `/imu` | `/legacy/cmd_vel`, `/legacy/camera/lane_debug`, `/legacy/lane_follower/state` |

## 4. Hardware Pinout & Serial Protocol (ESP32-S3)

* **Motors (ZK-5AD Dual H-Bridge):** `M1` (Right) = GPIO `15`, `16` | `M2` (Left) = GPIO `18`, `17`
* **I2C Bus (MPU6050 `0x68`, VL53L0X `0x29`, Hiwonder `0x34`):** `SDA` = GPIO `12`, `SCL` = GPIO `13`
* **3× Ultrasonic Sensors:** Sonic 1 (`TRIG=6, ECHO=7`), Sonic 2 (`TRIG=4, ECHO=5`), Sonic 3 (`TRIG=10, ECHO=11`)
* **Robot Geometry (`shellcar.xacro` / `controller.yaml`):** `wheel_radius = 0.033 m`, `wheel_separation = 0.13694 m`, `enc_ticks_per_rev = 2464` (verify against single-channel vs quadrature counting in uploaded ESP32 firmware)
* **ROSArduinoBridge Serial Commands (`115200` baud, `\r` terminator):**
  * `b` → replies `115200` (handshake)
  * `e` → replies `<left_ticks> <right_ticks>`
  * `m <left> <right>` → sets target ticks per 20 ms frame (50 Hz), replies `OK`
  * `u <kp>:<kd>:<ki>:<ko>` → updates PID gains, replies `OK`
  * `r` → resets encoders to `0`, replies `OK`
  * `s` → replies `<yaw_rad> <gz_rads> <tof_m> <us1_m> <us2_m> <us3_m>`

---

## 5. Installation & Build

### 5.1 System & ROS 2 Jazzy Dependencies
```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager \
  ros-jazzy-diff-drive-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-hardware-interface \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-rviz2 \
  ros-jazzy-v4l2-camera \
  ros-jazzy-robot-localization \
  libserial-dev \
  python3-serial \
  v4l-utils
```

### 5.2 Serial Permissions (One-Time)
```bash
sudo usermod -aG dialout,video $USER
# Log out and back in for group changes to apply
```

### 5.3 Build the Workspace
```bash
cd ~/Autonomous_system/Autonomous_System_Working
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

For single-package rebuilds after editing launch/config files:
```bash
colcon build --symlink-install --packages-select autonomous_bringup
source install/setup.bash
```

### 5.4 Flash ESP32-S3 Firmware (from Ubuntu Laptop)
```bash
# Install arduino-cli (one-time)
curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | sudo BINDIR=/usr/local/bin sh
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32
arduino-cli lib install "VL53L0X"

# Detect port, compile, and upload (replace /dev/ttyACM0 if different)
arduino-cli board list
arduino-cli compile --fqbn esp32:esp32:esp32s3 ~/Desktop/ROSArduinoBridge
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32s3 ~/Desktop/ROSArduinoBridge
```

---

## 6. Running the System

### 6.1 Simulation (Gazebo + Navigation + UI)
```bash
cd ~/Autonomous_system/Autonomous_System_Working
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Task 1: Lane following only
ros2 launch autonomous_bringup shellcar_gazebo_task1.launch.py

# Task 2: Lane following + obstacle avoidance
ros2 launch autonomous_bringup shellcar_gazebo_task2.launch.py

# Optional GUI Dashboard
ros2 run autonomous_bringup autonomous_ui
```

Both Gazebo launches include navigation and bridge the simulated camera to `/camera/image_raw`. Skip the physical camera and standalone navigation launches when using Gazebo.

### 6.2 USB camera and standalone navigation

Run the following setup in each terminal after building the workspace. Adjust the workspace path if you built elsewhere.

```bash
cd ~/Autonomous_system/Autonomous_System_Working
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

**Terminal 1 — Start the camera**

```bash
v4l2-ctl --list-devices
ls /dev/video*
```

Choose the capture device for your camera. Replace `/dev/video0` below with its path. The launch defaults to `/dev/video4` at 640 × 480.

```bash
ros2 launch autonomous_bringup physical_camera.launch.py video_device:=/dev/video0
```

For a raw camera test, go straight to Terminal 3. Leave the camera process running.

**Terminal 2 — Start navigation**

```bash
ros2 launch autonomous_bringup navigation.launch.py
```

The defaults are `task:=2` (lane following with obstacle avoidance) and `use_sim_time:=false`. Append `task:=1` for lane following only. Navigation publishes velocity commands. Keep the wheels lifted for bench testing. Full hardware operation also requires separate drivers for the range sensors, odometry, IMU and motor controller.

**Terminal 3 — Check the frame rate and view images**

```bash
ros2 topic hz /camera/image_raw
# Press Ctrl+C after a few samples, then open the viewer.
ros2 run rqt_image_view rqt_image_view
```

On a desktop with access to the ROS graph, select `/camera/image_raw` for the original feed, `/camera/lane_debug` for modular lane detection or `/legacy/camera/lane_debug` for the original algorithm. The debug feeds require navigation.

To inspect live connections, run these commands in a sourced terminal.

```bash
ros2 node info /motion_controller_node
rqt_graph
```

### 6.2.1 Raspberry Pi robot with navigation on the laptop

Use the same `ROS_DOMAIN_ID` on both machines. Start the Pi first.

```bash
# Raspberry Pi, in the Autonomous_hardware/Autonomous_system_design workspace
ros2 launch autonomous_bringup physical_robot.launch.py debug_camera:=true
# Laptop, in the Autonomous_System_Working workspace
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true task:=2
```

`real_robot:=true` applies `config/robot.yaml`. It decodes the Pi's JPEG stream to
`/camera/image_decoded`, takes the heading from `/odometry/filtered` and keeps speeds
within the motor limit. Navigation stops when odometry or camera data is lost.
The dashboard needs a remap to show the decoded camera.

```bash
ros2 run autonomous_bringup autonomous_ui --ros-args -r /camera/image_raw:=/camera/image_decoded
```

### 6.3 Hardware checks with separate drivers running

To check device usage before starting drivers and optionally disable continuous autofocus on a Logitech C920, adjust the device paths and run the following.

```bash
fuser -v /dev/video0 /dev/ttyACM0
v4l2-ctl -d /dev/video0 -c focus_automatic_continuous=0
```

Once the drivers are running, check controller status and feedback.

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /odom --once
```

**Manual motion test** — Stop navigation first and keep the wheels lifted.
```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}"
```
Press `Ctrl + C` to stop.

---

## 7. Key Testing & Troubleshooting Commands

| Task | Command |
| :--- | :--- |
| Check ESP32-S3 serial symlink | `ls -l /dev/serial/by-id/* /dev/ttyACM* /dev/ttyUSB*` |
| Check camera device path | `ls -l /dev/v4l/by-id/` |
| Test ESP32 handshake (`115200`) | `python3 -c "import serial, time; s=serial.Serial('/dev/ttyACM0', 115200, timeout=1); time.sleep(2); s.reset_input_buffer(); s.write(b'b\r'); print('Reply:', repr(s.readline().decode(errors='ignore')))"` |
| Check leftover background processes | `fuser -v /dev/ttyACM0 /dev/video0` |
| Kill stuck control/camera processes | `pkill -f ros2_control_node && pkill -f v4l2_camera_node` |
| List active nodes & topics | `ros2 node list` / `ros2 topic list` |
| Check `lane_follower_node` params | `ros2 param list /lane_follower_node` |
| Validate URDF/Xacro | `ros2 run xacro xacro src/autonomous_description/urdf/shellcarlaunch.urdf.xacro -o /tmp/shellcar.urdf && check_urdf /tmp/shellcar.urdf` |
| Safe Raspberry Pi shutdown | `sudo shutdown -h now` |

---

## 8. Key Configuration Parameters (`config/config.yaml`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `task` | `2` | `1`: lane following only; `2`: obstacle avoidance. |
| `start_lane` | `right` | Starting lane (`right` or `left`). |
| `linear_speed` / `slow_speed` / `lane_change_speed` | `0.35` / `0.22` / `0.26` | Forward speeds (m/s). Start around `0.20` on physical hardware. |
| `kp_px` / `kd_px` / `k_yaw_stab` | `0.0045` / `0.0008` / `0.55` | Lane-following PD and heading stabilization gains. |
| `roi_top_ratio` / `roi_bottom_ratio` | `0.32` / `0.44` | Vertical scan band for black lane tape detection. |
| `black_gray_thresh` | `65` | Grayscale threshold for black tape pixels. |
| `obstacle_trigger_dist` / `obstacle_slow_dist` | `0.65` / `1.25` | Bumper clearance (m) to switch lanes / slow down. |
| `require_vision_confirm` | `false` | `false`: range fusion triggers reliably even for dark obstacles. |
| `track_length_m` | `8.60` | Stop distance (m). Set to `9.70` for the 10 m physical track. |