# Autonomous Shell Car: laptop navigation and simulation

A small differential-drive car that follows a lane marked with black tape and changes lane to
avoid obstacles. This workspace holds the navigation nodes, dashboard and Gazebo simulation.
The Raspberry Pi code is in the `Autonomous_hardware` repository.

## Stack identification

### Computers

| Machine | Role | Repository and workspace |
|---|---|---|
| Raspberry Pi 4 | Sensors, camera, motor control, odometry filter | `Autonomous_hardware`, `Autonomous_system_design` |
| Laptop | Lane detection, obstacle fusion, driving decisions, dashboard, simulation | `Autonomous_system`, `Autonomous_System_Working` |

Both use the branch `real-robot-integration` and the same `ROS_DOMAIN_ID` (42 in the examples).

### Hardware

| Part | Model | Connection | Settings |
|---|---|---|---|
| Motor driver | Hiwonder encoder motor driver | I2C `/dev/i2c-1`, address `0x34` | Motor type 3 (JGB37), left on M1, right on M2 |
| Motors | JGB37 geared motors with encoders | M1 and M2 | 896 ticks per wheel turn, gearbox included |
| IMU | MPU6050 | I2C `0x68` | Yaw-rate bias 0.05236 rad/s (3 deg/s) |
| Front distance | VL53L0X time of flight | I2C `0x29` | Bias 80 mm, range 0.05 to 2.0 m |
| Ultrasonic, 3 | Trigger and echo type | BCM trigger/echo: left 17/27, center 22/23, right 24/25 | Bias 0.01 m, range 0.05 to 4.0 m |
| Camera | USB webcam | `/dev/video0` | 640x480 YUYV at 15 fps, sent as JPEG |

I2C uses BCM 2 (SDA) and BCM 3 (SCL). Pi pins accept 3.3 V only, so level-shift 5 V echo
and I2C signals. Each bias is subtracted from the raw reading.

### Robot geometry

| Item | Value |
|---|---|
| Wheel radius | 0.03425 m |
| Wheel separation | 0.173 m |
| Travel per encoder tick | 0.24 mm |
| Motor limit | 46 ticks per 10 ms, 1.10 m/s per wheel |
| Side ultrasonic angle | 30 degrees outward |

### Software

| Layer | Used |
|---|---|
| Operating system | Ubuntu 24.04 |
| Middleware | ROS 2 Jazzy, Python 3.12, C++ for the motor driver |
| Motor control | `ros2_control`, `diff_drive_controller`, `autonomous_hardware/DiffDriveHardware` |
| Odometry | `robot_localization` EKF combining wheel odometry and IMU yaw rate |
| Vision | OpenCV, `cv_bridge`, `image_transport` with JPEG compression |
| Sensor drivers | Adafruit CircuitPython MPU6050 and VL53L0X, GPIO Zero |
| Simulation | Gazebo Sim with `ros_gz_bridge` |
| Tools | RViz, Tkinter dashboard |

### Data flow

```text
RASPBERRY PI 4                                          LAPTOP
USB camera -> v4l2_camera -- /camera/image_raw/compressed --> camera_decoder
                                                              | /camera/image_decoded
                                                              v
                                                       camera_perception --+
3x ultrasonic + ToF ---- /ultrasound/*, /tof/scan --------> range_fusion --+-> motion_controller
Wheel odometry + IMU -> EKF -- /odometry/filtered --------> localization --+          |
                                                                                      |
Motors <- Hiwonder <- diff_controller <- twist_to_stamped <-------- /cmd_vel ---------+
```

### Nodes

| Node | Runs on | Publishes |
|---|---|---|
| `v4l2_camera` | Pi | `/camera/image_raw/compressed` |
| `mpu6050` | Pi | `/imu` (100 Hz) |
| `vl53l0x` | Pi | `/tof/scan` (10 Hz) |
| `ultrasonic` | Pi | `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right` (5 Hz) |
| `controller_manager`, `joint_state_broadcaster`, `diff_controller` | Pi | `/joint_states`, `/odom` (50 Hz) |
| `ekf_filter_node` | Pi | `/odometry/filtered`, `odom` to `base_footprint` transform (50 Hz) |
| `twist_to_stamped` | Pi | `/diff_controller/cmd_vel` from `/cmd_vel` |
| `robot_state_publisher` | Pi | `/robot_description`, robot transforms |
| `camera_decoder` | Laptop | `/camera/image_decoded` |
| `camera_perception_node` | Laptop | `/lane/detected`, `/lane/error_px`, `/vision/obstacle_detected`, `/camera/lane_debug` |
| `range_fusion_node` | Laptop | `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked` (20 Hz) |
| `localization_node` | Laptop | `/pose_rel`, `/imu_ok` |
| `motion_controller_node` | Laptop | `/cmd_vel`, `/lane_follower/state` (30 Hz) |
| `lane_follower_node` | Laptop | Older algorithm for comparison, publishes only under `/legacy` |

### Message types

| Topic | Type |
|---|---|
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` |
| `/camera/image_decoded`, `/camera/lane_debug` | `sensor_msgs/Image` |
| `/ultrasound/*`, `/tof/scan` | `sensor_msgs/LaserScan` (one beam on the real robot, `inf` when nothing is in range) |
| `/imu` | `sensor_msgs/Imu` (no orientation from the MPU6050) |
| `/odom`, `/odometry/filtered` | `nav_msgs/Odometry` |
| `/cmd_vel` | `geometry_msgs/Twist` |
| `/diff_controller/cmd_vel` | `geometry_msgs/TwistStamped` |
| `/pose_rel` | `geometry_msgs/Pose2D` |
| `/lane/error_px`, `/obstacle/fused_dist` | `std_msgs/Float32` |
| `/lane/detected`, `/vision/obstacle_detected`, `/obstacle/*_blocked` | `std_msgs/Bool` |

### Safety stops

- Navigation stops after 0.5 s without odometry, and shortly after losing the camera or lane.
- Navigation stops when an obstacle is within 0.14 m.
- `diff_controller` stops after 0.3 s without a command.
- The motor driver code sends a stop after 1 s without a command.
- Software cannot stop the motors after a Pi or I2C failure. Keep a physical power cutoff.

### Status

Builds, tests, topic connections and both Gazebo tasks have been checked in software. The
Pi side has been checked only with mock hardware. Wheel direction, encoder signs, sensor
biases and lane detection still need checking on the robot. A CSI camera is not supported by
`physical_robot.launch.py`.

## Packages in this workspace

| Package | Contents |
|---|---|
| `autonomous_nav` | Navigation nodes and their tests |
| `autonomous_bringup` | Launch files, configuration and dashboard |
| `autonomous_description` | Robot model, meshes, Gazebo worlds and RViz settings |
| `autonomous_hardware` | Older ESP32 serial driver. The robot uses the version in `Autonomous_hardware`. |

## Install and build

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-robot-state-publisher \
  ros-jazzy-xacro ros-jazzy-rviz2 ros-jazzy-ros-gz ros-jazzy-cv-bridge \
  ros-jazzy-image-transport ros-jazzy-compressed-image-transport \
  ros-jazzy-rqt-image-view libserial-dev python3-opencv python3-numpy python3-tk
cd Autonomous_System_Working
source /opt/ros/jazzy/setup.bash
colcon build --cmake-clean-cache
source install/setup.bash
```

`--cmake-clean-cache` is needed after cloning or moving the workspace. Run `colcon build`
again after editing any source or configuration file.

## Run the real robot

Start the Pi first. Keep the wheels lifted on the first run.

```bash
# Raspberry Pi, from Autonomous_hardware/Autonomous_system_design
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup physical_robot.launch.py debug_camera:=true
```

```bash
# Laptop, from Autonomous_System_Working. The robot starts driving.
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true task:=2
```

Use `task:=1` for lane following only. `real_robot:=true` applies `config/robot.yaml`.
Without it the simulation speeds are used, which are too fast for the motors to steer.

## Drive with the keyboard

Install once on the laptop: `sudo apt install ros-jazzy-teleop-twist-keyboard`.
Start the Pi launch first and leave `navigation.launch.py` off, because both publish
`/cmd_vel`. Lift the wheels on the first run.

```bash
export ROS_DOMAIN_ID=42
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.28
```

Hold a key to keep moving: `i` forward, `,` backward, `u`/`o` forward left/right,
`j`/`l` turn on the spot, `k` stop. `w`/`x` change the forward speed and `e`/`c` the turning
speed. Teleop does not stop for obstacles.

### Motor speed limit

`max_ticks_per_frame` in `shellcar_control.xacro` in the `Autonomous_hardware` repository caps each wheel. It
is 46 (1.10 m/s), which allows 1 m/s with a little room to steer. The model's wheel limit is
35 rad/s. The original cap was 6 (0.144 m/s).
**The new cap has not been tested on the real motors, which may top out lower.** To measure
them, lift the wheels, run teleop with `speed:=1.0`, hold `i` and read:

```bash
ros2 topic echo /joint_states --field velocity
```

Multiply the slower wheel's steady value (rad/s) by 0.03425 to get its top speed in m/s. Keep
`speed + 0.0865 * turn` below that, or the robot cannot steer. After changing the cap, rebuild
on the Pi and restart `physical_robot.launch.py`.

## Run the simulation

```bash
ros2 launch autonomous_bringup shellcar_gazebo_task1.launch.py  # lane following
ros2 launch autonomous_bringup shellcar_gazebo_task2.launch.py  # with obstacles
```

These start navigation too. Do not run `navigation.launch.py` at the same time.

## Dashboard and camera view

```bash
# Real robot, with physical_robot.launch.py running on the Raspberry Pi
ROS_DOMAIN_ID=42 ros2 run autonomous_bringup autonomous_ui
# Simulation
ROS_DOMAIN_ID=0 ros2 run autonomous_bringup autonomous_ui
# Detected tape is drawn in green on /camera/lane_debug
ros2 run rqt_image_view rqt_image_view
```

Choose a mode in the window and press Launch. **Real robot - watch only** starts every
sensing node and shows each node's live value and rate, without sending drive commands.
**Real robot - DRIVE** asks first. Simulations are refused while the real robot is online.

## Main settings

`config/config.yaml` holds the shared and simulation values. `config/robot.yaml` overrides
them for the real robot.

| Setting | Simulation | Real robot | Meaning |
|---|---|---|---|
| `linear_speed` | 0.35 | 0.12 | Normal speed, m/s |
| `slow_speed` | 0.22 | 0.08 | Speed near an obstacle, m/s |
| `lane_change_speed` | 0.25 | 0.10 | Speed while changing lane, m/s |
| `max_angular` | 1.2 | 0.28 | Turning limit, rad/s |
| `switch_timeout` | 4.5 | 25.0 | Longest lane change, s |
| `track_length_m` | 8.60 | 8.60 | Stop distance. Set it to the real track. |
| `lane_width_m` | 0.40 | 0.40 | Sideways distance of a lane change |
| `obstacle_trigger_dist` | 0.85 | 0.85 | Distance that starts a lane change, m |
| `obstacle_slow_dist` | 1.35 | 1.35 | Distance that slows the robot, m |
| `require_vision_confirm` | true | true | Camera must also see a colored obstacle |
| `roi_top_ratio`, `roi_bottom_ratio` | 0.32, 0.44 | 0.32, 0.44 | Image band searched for tape |

On the real robot keep `linear_speed + 0.0865 * max_angular` at or below about 1.10, or the measured motor maximum if lower.
Above that both wheels reach their limit and the robot cannot steer.

## Test

```bash
colcon test --return-code-on-test-failure
colcon test-result --verbose
```

## Troubleshooting

| Problem | Check |
|---|---|
| Laptop sees no Pi topics | Same network and same `ROS_DOMAIN_ID` on both machines |
| `No odometry, stopping` | The Pi launch is running and `/odometry/filtered` is publishing |
| `No range sensor data` | `ros2 topic hz /tof/scan` and `/ultrasound/front` |
| Robot does not move | `/lane/detected` is true and `/camera/lane_debug` shows both tapes |
| Robot runs wide | Set `linear_speed` 0.10 and `max_angular` 0.5 in `robot.yaml` |
| CMake reports a different source directory | Build with `--cmake-clean-cache` |
