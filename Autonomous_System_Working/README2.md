# Autonomous Shell Car: complete stack reference

A two-wheel-drive robot that follows a lane marked with black tape (task 1) and changes lane
around obstacles (task 2). This file describes the code as of 25 December 2026, on the branch
`real-robot-integration`: laptop commit `0a89bda`, Raspberry Pi commit `020e0c9`.
See [README.md](README.md) for installation.

## Contents

1. [Computers and software](#1-computers-and-software)
2. [Hardware](#2-hardware)
3. [Data flow](#3-data-flow)
4. [Nodes](#4-nodes)
5. [How each part works](#5-how-each-part-works)
6. [How the car decides](#6-how-the-car-decides)
7. [Safety stops](#7-safety-stops)
8. [Packages and settings](#8-packages-and-settings)
9. [Tools](#9-tools)
10. [Run](#10-run)
11. [Known problems](#11-known-problems)
12. [Change history](#12-change-history)

## 1. Computers and software

| | Raspberry Pi 4 | Laptop |
|---|---|---|
| Job | Sensors, camera, motors, odometry | Vision, decisions, dashboard, simulation |
| Repository | `Autonomous_hardware` | `Autonomous_system` |
| Workspace | `Autonomous_system_design` | `Autonomous_System_Working` |

- Both run Ubuntu 24.04 and ROS 2 Jazzy, and talk over Wi-Fi.
- The real car uses `ROS_DOMAIN_ID=42`. Set it in every terminal on both machines.
- The nodes are Python. The motor driver is C++.
- Main libraries: `ros2_control`, `robot_localization`, OpenCV, `camera_ros`, `lgpio`, Adafruit
  sensor drivers, Gazebo, RViz and Tkinter.

## 2. Hardware

| Part | Connection | Settings |
|---|---|---|
| Hiwonder motor driver | I2C `0x34` on `/dev/i2c-1` | Motor type 3 (JGB37), left M1, right M2 |
| 2 JGB37 motors with encoders | M1, M2 | 896 ticks per wheel turn, both encoder signs +1 (not verified) |
| MPU6050 IMU | I2C `0x68` | 100 Hz, yaw bias 0.0716 rad/s |
| VL53L0X ToF | I2C `0x29` | 10 Hz, 0.05 to 2 m, bias 80 mm |
| Left ultrasonic | GPIO 17 trigger, 27 echo | 5 Hz, 0.05 to 4 m, bias 1 cm, angled 30 degrees left |
| Center ultrasonic | GPIO 22 trigger, 23 echo | Same, facing forward |
| Right ultrasonic | GPIO 24 trigger, 25 echo | Same, angled 30 degrees right |
| OV5647 ribbon camera | CSI | 640x480, 15 fps, sent as JPEG |
| HW-221 level shifter | Between 5 V and 3.3 V signals | Pi pins accept 3.3 V only |

GPIO numbers are BCM. I2C uses GPIO 2 (SDA) and GPIO 3 (SCL).

| Geometry | Value |
|---|---|
| Body | 0.20 x 0.145 x 0.182 m, about 0.6 kg in the model |
| Wheel radius | 0.03425 m |
| Wheel separation | 0.173 m |
| Travel per encoder tick | 0.24 mm |
| ToF, ahead of `base_link` | 0.153 m |
| Camera, ahead of `base_link` | 0.180 m |
| Front of the car used for distances | 0.155 m |

## 3. Data flow

```text
RASPBERRY PI                                    LAPTOP
Camera -- /camera/image_raw/compressed -------> camera_decoder -> camera_perception --+
ToF, ultrasonics -- /tof/scan, /ultrasound/* -> range_fusion -------------------------+
Encoders + IMU -> EKF -- /odometry/filtered --> localization -------------------------+
                                                                                      v
Motors <- Hiwonder <- diff_controller <- twist_to_stamped <-- /cmd_vel -- motion_controller
```

## 4. Nodes

### Raspberry Pi: `physical_robot.launch.py`

| Node | Publishes |
|---|---|
| `camera` (only with `debug_camera:=true`) | `/camera/image_raw/compressed` |
| `mpu6050` | `/imu` |
| `vl53l0x` | `/tof/scan` |
| `ultrasonic` | `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right` |
| `ros2_control_node` with `diff_controller` and `joint_state_broadcaster` | `/odom`, `/joint_states` (50 Hz) |
| `ekf_filter_node` | `/odometry/filtered`, `odom` to `base_footprint` transform (50 Hz) |
| `twist_to_stamped` | `/diff_controller/cmd_vel` |
| `robot_state_publisher` | Robot model and transforms |

### Laptop: `navigation.launch.py`

| Node | Publishes |
|---|---|
| `camera_decoder` (only with `real_robot:=true`) | `/camera/image_decoded` |
| `camera_perception` | `/lane/detected`, `/lane/error_px`, `/vision/obstacle_detected`, `/camera/lane_debug` |
| `range_fusion` | `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked` (20 Hz) |
| `localization` | `/pose_rel`, `/imu_ok` |
| `motion_controller` | `/cmd_vel`, `/lane_follower/state` (30 Hz) |
| `lane_follower` | Old all-in-one version. Its drive commands go only to `/legacy/cmd_vel` |

`drive:=false` leaves out `motion_controller` and `lane_follower`, so nothing drives the car.

## 5. How each part works

### Lane detection

1. Take the image band from 32% to 44% of the height.
2. Mark pixels with brightness (V) of 60 or less as black, then remove noise.
3. Keep strips 12 to 120 px wide and pick the nearest one on each side of the image center.
4. With two tapes 220 to 540 px apart, use their midpoint. With one tape, estimate the center
   from the lane width, which starts at 380 px and adapts.
5. Error = image center - lane center.

### Camera obstacle

At least 150 strongly colored pixels in the middle half of the image. It detects any strong
color, not a specific object.

### Range fusion

- **Front distance:** counts readings within 0.14 m either side of the center line. If the ToF
  and ultrasonics agree within 0.25 m, it uses 60% ToF and 40% ultrasonic. Otherwise it uses
  the nearer one.
- **Side blocked:** an object 0.20 to 0.55 m to the side and up to 0.50 m ahead.

### Position

The EKF combines wheel odometry with the IMU turn rate. `localization` then sets x, y and heading
to zero after 2 s. The MPU6050 gives no absolute heading, so `/imu_ok` is false (`IMU=NO` in the
`lane_follower` log) on the real car. The turn rate is still used through the EKF.

### Ultrasonics

Fired one at a time, so echoes never mix. After 15 failures in a row a sensor is tried only
every 5 s, because pings from a badly wired sensor disturbed the IMU.

### Motors

Wheel speed becomes ticks per 10 ms, capped at 46 (1.10 m/s). The Hiwonder board runs the speed
loop. If an encoder read fails, the motors are stopped.

## 6. How the car decides

`motion_controller` is a state machine that runs 30 times a second.

| State | Action | Ends when |
|---|---|---|
| `WAIT_SETTLE` | Stands still | 2 s pass |
| `LANE_FOLLOW` | Follows the lane | Obstacle confirmed, or 8.60 m reached |
| `SWITCH_LEFT`, `SWITCH_RIGHT` | Moves 0.40 m sideways | Within 4 cm and 0.08 rad, or after 25 s |
| `FINISHED` | Stops | Never |

**Steering:** `0.0045 * error + 0.0008 * error rate - 0.60 * heading`, limited to 0.28 rad/s. The
heading term pulls the car back to its starting direction, so this suits a straight track.

**Obstacles, task 2 only, starting in the right lane:**

1. At 1.35 m or less, slow down.
2. At 0.85 m or less, change lane if the camera agrees for 3 checks and the other side is clear.
3. At most 2 lane changes, at least 1.20 m apart.
4. If it cannot change lane, continue slowly and stop at 0.14 m.

| Setting | Real car | Simulation |
|---|---|---|
| Normal speed | 0.12 m/s | 0.35 m/s |
| Slow speed | 0.08 m/s | 0.22 m/s |
| Lane change speed | 0.10 m/s | 0.25 m/s |
| Turning limit | 0.28 rad/s | 1.2 rad/s |
| Lane change timeout | 25 s | 4.5 s |

## 7. Safety stops

| Trigger | Result |
|---|---|
| Obstacle at 0.14 m or less | Stops, in `LANE_FOLLOW` only |
| No odometry for 0.5 s | Stops |
| All range sensors silent for 0.5 s | Stops |
| Lane lost | Continues slowly for 0.6 s, then stops |
| No command for 0.3 s | `diff_controller` stops |
| No motor write for 1 s | Motor driver code stops |
| Pi crash or I2C failure | **No software stop. Use the power switch.** |

Keyboard driving has no obstacle stop.

## 8. Packages and settings

| Package | Pi repository | Laptop repository |
|---|---|---|
| `autonomous_bringup` | Sensors, launch files, EKF | Launch files, settings, dashboard |
| `autonomous_nav` | `twist_to_stamped` | Navigation nodes |
| `autonomous_hardware` | **The motor driver in use** | Old ESP32 driver, unused |
| `autonomous_description` | Robot model | Robot model and Gazebo worlds |

| To change | Repository | File |
|---|---|---|
| Real car speeds | Laptop | `src/autonomous_bringup/config/robot.yaml` |
| Distances, steering, track length | Laptop | `src/autonomous_bringup/config/config.yaml` |
| Sensor biases and pins | Pi | `src/autonomous_bringup/config/sensors.yaml` |
| Encoder ticks and signs, motor cap | Pi | `src/autonomous_description/urdf/shellcar_control.xacro` |
| Wheel size, command timeout | Pi | `src/autonomous_hardware/config/controller.yaml` |
| Odometry filter | Pi | `src/autonomous_bringup/config/ekf.yaml` |

Run `colcon build` after changing any of these.

## 9. Tools

| Tool | Use |
|---|---|
| `autonomous_ui` (laptop) | Dashboard: watch only, DRIVE (asks first), simulation tasks 1 and 2. Refuses to simulate while the real car is online |
| Gazebo (laptop) | Straight 9 m two-lane track, with two bags as obstacles in task 2 |
| `tools/calibrate.py` (Pi) | Run `wheels`, then `ranges`, then `floor` |
| `mock_hardware:=true` (Pi) | Runs the Pi stack without devices |
| `tools/build_libcamera.sh` (Pi) | Builds the camera library, because the ROS version crashes on the Pi |
| `colcon test` | Sensors, motor protocol, mock stack, navigation safety and code style |

## 10. Run

Lift the wheels on the first run and keep the power switch within reach.

**1. Raspberry Pi**

```bash
cd ~/Autonomous_hardware/Autonomous_system_design
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch autonomous_bringup physical_robot.launch.py debug_camera:=true
```

**2. Laptop: choose one**

```bash
cd ~/auto/Autonomous_system/Autonomous_System_Working
source install/setup.bash
export ROS_DOMAIN_ID=42

# Dashboard. Choose "Real robot - watch only" first.
ros2 run autonomous_bringup autonomous_ui

# Watch only, without the dashboard
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true drive:=false

# THE CAR DRIVES BY ITSELF: lane following only
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true task:=1

# Keyboard: hold i to go, k to stop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.28
```

Never run keyboard and autonomous driving together. Both publish `/cmd_vel`.

**Simulation**, on a separate domain so it cannot reach the car:

```bash
export ROS_DOMAIN_ID=0
ros2 launch autonomous_bringup shellcar_gazebo_task2.launch.py
```

## 11. Known problems

**Do not run task 2 on the real car until problems 1 to 3 are fixed.**

| # | Problem | Effect |
|---|---|---|
| 1 | A failed side ultrasonic counts as "clear" while any other range sensor works. All three were failing in the last full sensor test | The car can change lane without seeing that side |
| 2 | Each side ultrasonic only reports "blocked" for readings of about 0.28 to 0.42 m | Objects nearer or farther on that side are missed |
| 3 | The 0.14 m stop does not work during a lane change | The car can hit an obstacle while changing lane |
| 4 | The car moved about 0.4 m after Ctrl+C in a real run | Keep the power switch within reach |
| 5 | Motor commands move in steps of 0.024 m/s, so at 0.12 m/s turns below about 0.14 rad/s do nothing | Lane errors up to about 31 px are ignored when the car is straight and steady. This may explain a drift to the right (not tested) |
| 6 | `black_gray_thresh` and `tape_max_sat` only affect the old `lane_follower` | To tune tape detection, set `v_max`, which is not in `config.yaml` yet |
| 7 | Calibration, wheel directions and 1 m/s are untested on the real car | Distances and speeds may be wrong |
| 8 | The Pi was offline on 25 December | It may still run the older code |
| 9 | `README.md` still lists a USB camera and the old IMU bias. The Pi hardware notes still give a 6-tick limit | Use the values in this file |

## 12. Change history

### Laptop: `Autonomous_system`

| Commit | Date | Change |
|---|---|---|
| `205dc31` | 24 Dec | `real_robot:=true` mode, EKF odometry, stops when data is lost |
| `4fbcf70` | 24 Dec | Real car speed set to 0.12 m/s |
| `bb1e411` | 24 Dec | New README |
| `c544018` | 25 Dec | Project files moved up a folder, build files no longer tracked |
| `28317b2` | 25 Dec | Stops when every range sensor is silent |
| `ba44229` | 25 Dec | Dashboard watch-only mode and live values from every node |
| `0a89bda` | 25 Dec | Keyboard driving and motor cap documented |

### Raspberry Pi: `Autonomous_hardware`

| Commit | Date | Change |
|---|---|---|
| `21d5b0c` | 24 Dec | Sensor output matched to navigation, biases set |
| `831381d` | 24 Dec | New README |
| `b94397c` | 24 Dec | OV5647 ribbon camera made the default |
| `2d1f961` | 25 Dec | Ultrasonics fired one at a time, camera library fix, measured IMU bias |
| `2071d1a` | 25 Dec | Rests an ultrasonic that keeps failing |
| `020e0c9` | 25 Dec | Motor cap raised from 0.144 to 1.10 m/s, calibration tool added |

The 1.10 m/s cap was checked on mock hardware only. Autonomous driving is still 0.12 m/s.
