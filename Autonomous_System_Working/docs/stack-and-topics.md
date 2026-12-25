# Autonomous Shell Car — system behavior and ROS 2 topic guide

This describes the checked-out laptop code at `Autonomous_system@0a89bda` and Pi code at `Autonomous_hardware@020e0c9`. The change summary covers recent real-robot integration through those revisions. Topic names reflect the standard launch files. Rates are configured targets. The graph is derived from source, without a live robot.

## 1. What changed

| Repository and commit | Effect |
|---|---|
| Laptop `03ee411`, `205dc31` | Added compressed camera integration and connected laptop navigation to Pi data. Real mode decodes camera frames locally and uses filtered odometry. |
| Laptop `4fbcf70` | Set real cruise speed to 0.12 m/s and tuned steering and maneuver timing for the physical car. |
| Laptop `bb1e411`, `c544018` | Consolidated stack documentation and moved project files into Autonomous_System_Working. |
| Laptop `28317b2` | Fusion stops publishing when all range inputs expire. The controller then times out and sends zero velocity. Added regression coverage. |
| Laptop `ba44229` | Added real watch and drive modes, launch gating, live node outputs, camera stream selection, drive confirmation and a simulation guard. |
| Laptop `0a89bda` | Documented keyboard driving and the higher wheel limit. The autonomous cruise setting remains 0.12 m/s. |
| Pi `21d5b0c`, `831381d` | Aligned sensor messages and corrections with navigation and documented the hardware stack. |
| Pi `b94397c`, `2d1f961` | Added OV5647 CSI support, made CSI the default camera type, addressed camera and sensor faults, and updated calibration. The launcher can use locally built libcamera. |
| Pi `2071d1a` | After 15 consecutive errors a sonar rests for 5 s before retrying. Other sensors can continue. |
| Pi `020e0c9` | Raised the per-wheel limit to 46 ticks per 10 ms and added tools/calibrate.py for wheel, range and floor calibration. |

The Pi source supersedes older laptop README values for camera selection and gyro calibration. The physical launcher defaults to camera **off**. With `debug_camera:=true` it requests 640×480 at a nominal 15 fps. The standalone camera launch defaults to 320×240. This matters because lane widths and area thresholds use pixels.

## 2. Architecture

Both machines run ROS 2 Jazzy and must discover one another in the same ROS domain. They have packages with overlapping names. Source the appropriate workspace on each machine. The physical C++ driver and controller settings come from the Pi workspace.

```text
Pi                                              Laptop
camera ───── compressed JPEG ──────────────────► decoder → perception ─┐
ToF + three sonars ───── LaserScan ───────────► range fusion ─────────┤
encoders → wheel odom ─┐                                              │
                       ├→ EKF → filtered odom ► localization ─────────┤
IMU ───────────────────┘          /imu ───────► localization          ▼
                                                               motion controller
wheels ← I²C ← ros2_control ← stamped adapter ◄────── /cmd_vel ────────┘
```

The dashboard observes these streams. The Pi keeps running independently of the dashboard. The feedback loop uses wheel encoders and gyro data to estimate actual motion. There is no map planner in this launch path. Lane tracking uses camera pixels and lane changes use relative pose.

## 3. Physical robot publishers and subscribers

Read each row from inputs to outputs. Hardware and controller interfaces are identified separately from ROS topics. Standard ROS logging, parameters, services and discovery traffic are omitted.

| Pi node or component | Subscribes to or reads | Publishes or writes |
|---|---|---|
| `camera` via camera_ros, or optional `v4l2_camera` | CSI ribbon camera or USB device | Navigation uses `/camera/image_raw/compressed` (CompressedImage). USB is selected with `camera_type:=usb`. |
| `mpu6050` | I²C acceleration and angular rate | `/imu` (Imu), 100 Hz. Subtracts 0.0716 rad/s from gyro Z. Orientation unavailable. |
| `vl53l0x` | I²C distance in mm | `/tof/scan` (LaserScan), 10 Hz, subtracts 80 mm and converts to metres. |
| `ultrasonic` | BCM trigger/echo pairs 17/27, 22/23, 24/25 | `/ultrasound/front_left`, `/ultrasound/front`, `/ultrasound/front_right` (LaserScan). Staggered polling, about 5 Hz each. Subtracts 0.01 m. |
| `robot_state_publisher` | URDF and `/joint_states` (JointState) | `/robot_description` (String), `/tf` and `/tf_static` (TFMessage) for robot links. |
| `controller_manager` with DiffDriveHardware | Robot description, encoder counts and wheel command interfaces | Runs read/update/write at 50 Hz. Exposes wheel state interfaces and sends targets to the Hiwonder board over I²C. |
| `joint_state_broadcaster` | Joint state interfaces | `/joint_states` for robot transforms and inspection. |
| `twist_to_stamped` | `/cmd_vel` (Twist) via physical launch override | `/diff_controller/cmd_vel` (TwistStamped), adds timestamp and base_footprint frame per command. Standalone input defaults to /cmd_vel_unstamped. |
| `diff_controller` | `/diff_controller/cmd_vel` and encoder position interfaces | Wheel velocity interfaces and `/odom` (Odometry, remapped from /diff_controller/odom), 50 Hz. Odometry TF disabled here. |
| `ekf_filter_node` | `/odom` and `/imu` | `/odometry/filtered` (Odometry) and `/tf` from odom to base_footprint, 50 Hz. Planar filter uses wheel pose and velocity plus gyro yaw rate. |

The controller converts linear speed v and yaw rate ω to left and right wheel speeds v − 0.0865ω and v + 0.0865ω in m/s. Divide by wheel radius 0.03425 m for rad/s. With 896 ticks/revolution the driver cap corresponds to about 1.105 m/s per wheel. At 0.12 m/s and 0.28 rad/s the faster wheel requests about 0.144 m/s. The higher cap leaves substantial headroom.

## 4. Laptop publishers and subscribers

| Node | Subscriptions | Publications |
|---|---|---|
| `camera_decoder` (real mode) | `/camera/image_raw/compressed` | `/camera/image_decoded` (Image) |
| `camera_perception_node` | `/camera/image_decoded` on hardware or `/camera/image_raw` in simulation | `/lane/detected` (Bool), `/lane/error_px` (Float32), `/vision/obstacle_detected` (Bool), `/camera/lane_debug` (Image) |
| `range_fusion_node` | All three ultrasound scans and `/tof/scan` | `/obstacle/fused_dist` (Float32, m), `/obstacle/left_blocked` and `/obstacle/right_blocked` (Bool), 20 Hz when data is fresh |
| `localization_node` | `/odometry/filtered` on hardware or `/odom` in simulation, plus `/imu` | `/pose_rel` (Pose2D, m and radians), `/imu_ok` (Bool), driven by odometry callbacks after initialization |
| `motion_controller_node` | `/lane/detected`, `/lane/error_px`, `/vision/obstacle_detected`, `/obstacle/fused_dist`, `/obstacle/left_blocked`, `/obstacle/right_blocked`, `/pose_rel` | `/cmd_vel` (Twist, linear.x and angular.z) and `/lane_follower/state` (String), 30 Hz |
| `lane_follower_node` | Same camera and odometry inputs as above, IMU and four scans | Comparison algorithm isolated on `/legacy/cmd_vel`, `/legacy/camera/lane_debug`, `/legacy/lane_follower/state` |
| `autonomous_ui` | See section 7 | No drive publisher. Starts and stops local launch processes. |

Message packages are sensor_msgs for images, scans, IMU and JointState, nav_msgs for Odometry, geometry_msgs for Twist, TwistStamped and Pose2D, std_msgs for Bool, String and Float32, and tf2_msgs for TFMessage.

## 5. How measurements become decisions

**Vision.** The camera callback searches a horizontal band from 32% to 44% of image height for dark tape. Configured grayscale and saturation thresholds are 65, with minimum tape width 12 px. Two plausible boundaries 220–540 px apart give a midpoint and update the estimated width using 90% previous estimate and 10% measured span. A single boundary can give a center using half the estimated width, initially 380 px for the full lane. Error equals image center minus lane center. Positive means steer left. A missing lane produces false and zero error, so the Boolean is essential. A separate HSV region flags an obstacle when at least 150 pixels meet saturation ≥80 and value ≥40. This is a color heuristic. The debug view marks tape in green and the obstacle region in red when triggered.

**Distance.** Physical scans contain one beam. The driver clamps short readings to 0.05 m and uses infinity at or beyond maximum range (2 m ToF, 4 m sonar). Fusion transforms valid beams using each sensor mount position and yaw. It subtracts the front offset 0.155 m for points ahead within ±0.14 m of the centerline. Side zones cover x from 0 to 0.50 m and lateral magnitude 0.20–0.55 m. Any fresh hit in a side zone blocks that side.

The nearest forward sonar clearance is compared to ToF. If both are finite and differ by at most 0.25 m, the result is 60% ToF plus 40% sonar. Otherwise the nearer finite value wins. For example, 0.70 m ToF and 0.80 m sonar give 0.74 m. With fresh scans but no valid forward hit, the result is infinity. If all scans expire, fusion publishes nothing.

**Localization.** The first odometry sample establishes an origin. Later increments are projected along the odometry heading and integrated using relative yaw. A fresh IMU orientation is preferred when available. The MPU6050 marks orientation unavailable, so real heading comes from EKF odometry. A false `/imu_ok` can therefore coexist with a working gyro feeding the EKF. The controller consumes relative pose and never subscribes to `/imu_ok`.

## 6. Controller behavior

| Parameter | Physical | Gazebo |
|---|---:|---:|
| Cruise, slow, lane change (m/s) | 0.12, 0.08, 0.10 | 0.35, 0.22, 0.25 |
| Maximum absolute turn rate (rad/s) | 0.28 | 1.2 |
| Lane change timeout (s) | 25 | 4.5 |

1. **WAIT_SETTLE** sends zero for 2 s, then enters **LANE_FOLLOW**. The configured initial lane is right. The default navigation task is 2.
2. After settling, stale pose or fused distance causes zero commands. When relative x reaches 8.60 m, **FINISHED** holds zero. The finish criterion measures forward progress along the starting axis.
3. **LANE_FOLLOW** computes yaw rate as `0.0045 × error + 0.0008 × error_rate − 0.60 × relative_yaw`, clipped to the turn limit. Task 1 follows tape without automatic lane changes. Task 2 slows at or below 1.35 m.
4. Task 2 can switch at or below 0.85 m with vision confirmation by default. The condition must persist for three control iterations, which can reuse one camera frame. The target side must be clear. At most two switches are allowed, with 1.20 m of forward progress after a completed switch before another.
5. **SWITCH_LEFT** targets +0.40 m lateral displacement. **SWITCH_RIGHT** targets −0.40 m. Desired yaw is 2.6 times lateral error, limited to ±0.55 rad. The turn command is three times wrapped heading error, clipped to the platform limit. Completion requires at least 0.6 s, lateral error ≤0.04 m and absolute yaw ≤0.08 rad. Timeout also counts as completion and changes the recorded lane.
6. The controller returns to **LANE_FOLLOW** and resets the previous pixel error. State describes the active algorithm. A zero command due to a timeout can leave the state unchanged.

### Important limits of the stop logic

- The 0.14 m zero-speed check runs only if the controller remains in LANE_FOLLOW after considering a switch. A switch can start first. During a switch there is no equivalent distance stop, continuous side recheck or lane visibility requirement. The pose and fused-message freshness checks still apply.
- Lane detection is fresh for 0.5 s. While following, the controller can then continue slowly with yaw correction for up to 0.6 s from the last accepted detection. Explicit false detections start the hold sooner than a silent camera. The startup and switch transitions also initialize this hold.
- A missing pose stream stops commands after about 0.5 s. Complete range silence can take roughly 1 s plus scheduling delay because fusion first ages out the scans and the controller then ages out the fused output. A single fresh scan can keep fusion alive. Missing side coverage can look clear.
- The controller checks arrival times. A fresh message cannot guarantee a healthy underlying sensor. Vision obstacle confirmation has no separate freshness check.
- The Pi controller times out after 0.3 s without a velocity command. The motor driver watchdog attempts zero after 1 s without driver updates while moving. These cover different failures. Neither guarantees a stop after Pi or bus failure.

## 7. Dashboard and launch modes

`autonomous_ui.py` runs Tkinter and a ROS subscriber node with shared state. It listens to raw wheel `/odom` for the plotted path, `/imu`, all four scans, `/camera/lane_debug`, `/cmd_vel`, `/lane_follower/state`, `/odometry/filtered`, `/pose_rel`, both lane outputs, the vision flag and all three fusion outputs. It computes a local range display from scans as well as showing the fusion node’s reported distance. Commanded speed and measured speed can differ.

Once per second it looks for camera publishers, preferring decoded Image, then compressed JPEG, then raw Image. It uses presence of the compressed publisher to infer that the real robot is online. This can miss a Pi running with its camera off.

| Selection | What starts |
|---|---|
| Real robot – watch only (default UI selection) | Decoder, perception, fusion and localization. Both driving algorithms are omitted by drive:=false. Other publishers can still move the robot. |
| Real robot – DRIVE | Confirmation dialog, then real navigation with both algorithms. Only the modular controller targets /cmd_vel. |
| Task 1 or Task 2 | Corresponding Gazebo world, robot model, state publisher, bridge and navigation with simulation time. The UI blocks launch if it detects the compressed camera publisher. |

The Gazebo bridge sends /clock, /tf, /joint_states, /odom, /imu, raw camera and four scans into ROS. It sends /cmd_vel from ROS into Gazebo. Use a separate ROS domain for simulation because real and simulated commands have the same name. Stopping the UI launch does not shut down remote Pi processes. Keyboard teleoperation also publishes /cmd_vel. Avoid concurrent drive sources because the launch provides no command arbitration.

## 8. Inspect the running system

After sourcing ROS and the correct workspace on each machine, these commands start the physical stack and a monitoring UI. Select watch only and press launch for the laptop processing nodes.

```bash
# Pi
ROS_DOMAIN_ID=42 ros2 launch autonomous_bringup physical_robot.launch.py debug_camera:=true

# Laptop
ROS_DOMAIN_ID=42 ros2 run autonomous_bringup autonomous_ui
```

In a separate sourced laptop terminal, inspect discovery, endpoints, rates and data. The motion controller is absent during watch only.

```bash
export ROS_DOMAIN_ID=42
ros2 node list
ros2 topic list -t
ros2 topic info /cmd_vel --verbose
ros2 topic info /diff_controller/cmd_vel --verbose
ros2 topic hz /camera/image_raw/compressed
ros2 topic hz /odometry/filtered
ros2 topic echo /pose_rel --once
ros2 topic echo /obstacle/fused_dist --once
ros2 topic echo /lane/detected --once
```

For missing video, check the compressed stream first, then decoded image and lane debug. For missing motion, check launch mode, pose and range freshness, lane status, controller state, /cmd_vel, stamped commands and wheel feedback in that order.

## 9. Source map

- Laptop `src/autonomous_bringup/launch/navigation.launch.py` loads `config/config.yaml` and overlays `config/robot.yaml` in real mode. The dashboard lives in `autonomous_bringup/autonomous_ui.py` within that package.
- Laptop `src/autonomous_nav/autonomous_nav/` contains camera_perception.py, range_fusion.py, localization.py, motion_controller.py and the legacy lane_follower.py.
- Pi `Autonomous_system_design/src/autonomous_bringup/` contains the physical launches, sensors.py, sensors.yaml and ekf.yaml. The stamped adapter is in autonomous_nav. Controller configuration and C++ motor code live in autonomous_hardware.
