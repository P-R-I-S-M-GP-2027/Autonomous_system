# Autonomous Shell Car — complete system report

## 01   System overview

**Autonomous Shell Car  /  Engineering report  /  25 December 2026**

The car follows black tape on a straight two-lane track. Task 1 holds the current lane. Task 2 combines a camera cue with distance measurements to decide when to change lanes. Both tasks stop at 8.60 m of estimated forward progress.

**Operating recommendation.** Use watch-only mode for physical inspection and Gazebo for Task 2. The current controller can enter an unobserved lane and continue a switch inside the emergency distance. README2.md also records travel after shutdown. Resolve and test these issues before autonomous obstacle avoidance on hardware.

### Report contents
| Pages | Coverage |
|---|---|
| 02–04 | Architecture, wiring, packages and launch sequence |
| 05–06 | Publisher and subscriber contracts on both computers |
| 07–09 | Camera processing, obstacle geometry and pose estimation |
| 10–12 | Control states, motor interface and failure behavior |
| 13–15 | Dashboard, simulation, deployment and diagnostics |
| 16–17 | Verification, calibration and change history |

### Evidence and scope
This describes the checked-out laptop code at `Autonomous_system@0a89bda` and Pi code at `Autonomous_hardware@020e0c9`. The change summary covers recent real-robot integration through those revisions. Topic names reflect the standard launch files. Rates are configured targets. The graph is derived from source, without a live robot.

The analysis uses both workspaces, README2.md, the launch files, Python nodes, C++ driver, Xacro model and YAML settings. The report distinguishes configured behavior, calculated examples, software tests and field observations recorded by the project team. No new robot run was performed.

## 02   Architecture and feedback loops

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

### How a measurement reaches the wheels
1. The Pi publishes a JPEG image. The laptop decodes it, locates the tape and publishes a signed pixel error. Meanwhile, four distance topics update the obstacle estimate.
2. The controller reads the latest values at 30 Hz. Different sensor rates mean these values can represent different acquisition times. Repeated controller cycles can use the same frame.
3. A Twist carries the requested chassis speed to the Pi. The adapter stamps the command and the differential controller computes two wheel targets.
4. Encoders measure rotation. The EKF combines wheel motion with gyro rate, and localization expresses the result relative to the initial heading. This closes the control loop.

### Timing
At 0.12 m/s the car travels about 4 mm per 30 Hz control cycle, 8 mm between nominal camera frames and 24 mm between readings from one 5 Hz sonar. These are calculated distances at constant speed. Network delay, dropped messages and braking increase the distance before a physical stop.

## 03   Hardware and electrical interfaces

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

GPIO numbers use BCM numbering. The I²C bus uses GPIO 2 for SDA and GPIO 3 for SCL. The project specifies level shifting at the Pi interface. Actual wiring, motor polarity and sensor alignment still require physical verification.

### Mechanical model
| Quantity | Configured value |
|---|---|
| Wheel radius and separation | 34.25 mm radius, 173 mm between wheel centers |
| Encoder scale | 896 ticks per turn, about 0.240 mm per tick |
| Front reference | 155 mm forward of the model origin |
| Side sonar mounts | Left (137.49, 59.015) mm, right (136.62, −58.515) mm |
| Center sonar and ToF | (151.75, −0.15) mm and (153.46, 0) mm |
| Track model | 400 mm lane spacing, initial lane right |

### Sensor acquisition
The sonar driver uses lgpio callbacks to time echoes and fires the sensors in sequence. A stuck-high input or missing rising edge produces an error. A rising edge without a falling edge returns infinity. A fresh infinity can therefore have a different cause from a missing message. The software subtracts sensor biases before publishing.

## 04   Software and startup sequence

Ubuntu 24.04 and ROS 2 Jazzy provide the runtime. Python nodes use rclpy. The physical motor interface uses C++ and ros2_control. OpenCV and cv_bridge process images, robot_localization runs the EKF, and Tkinter displays the operator interface.

| Package | Pi repository | Laptop repository |
|---|---|---|
| `autonomous_bringup` | Sensors, launch files, EKF | Launch files, settings, dashboard |
| `autonomous_nav` | `twist_to_stamped` | Navigation nodes |
| `autonomous_hardware` | **The motor driver in use** | Old ESP32 driver, unused |
| `autonomous_description` | Robot model | Robot model and Gazebo worlds |

### Physical startup
1. physical_robot.launch.py expands the robot Xacro with mock_hardware set from the launch argument. The default selects physical hardware.
2. The robot state publisher supplies the description. The control manager loads the hardware interface and controller settings. The differential drive spawner runs after the joint state broadcaster spawner succeeds.
3. The three sensor executables load sensors.yaml. The EKF, command adapter and optional camera provide the interfaces used by navigation. RViz is optional.

### Laptop startup
navigation.launch.py reads the lane_follower_node parameter block from config.yaml. With real_robot:=true it overlays robot.yaml and starts image_transport republish. Task and time settings are applied at launch. The default task is 2 and drive defaults to true. Explicitly select drive:=false for monitoring.

| To change | Repository | File |
|---|---|---|
| Real car speeds | Laptop | `src/autonomous_bringup/config/robot.yaml` |
| Distances, steering, track length | Laptop | `src/autonomous_bringup/config/config.yaml` |
| Sensor biases and pins | Pi | `src/autonomous_bringup/config/sensors.yaml` |
| Encoder ticks and signs, motor cap | Pi | `src/autonomous_description/urdf/shellcar_control.xacro` |
| Wheel size, command timeout | Pi | `src/autonomous_hardware/config/controller.yaml` |
| Odometry filter | Pi | `src/autonomous_bringup/config/ekf.yaml` |

## 05   Raspberry Pi node interfaces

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

## 06   Laptop node interfaces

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

### How to read the graph
A topic is a named channel. Multiple subscribers can read one publication. A controller interface is a local handoff inside ros2_control. Wheel targets therefore do not need a separate ROS topic for each motor.

The modular image subscription uses best-effort delivery with queue depth one. This favors recent frames. Inspect endpoint quality-of-service settings when publishers appear in discovery but callbacks receive no samples. A listed publisher alone does not prove a stream is healthy.

## 07   Camera and lane detection

The physical launch requests 640 × 480 pixels. The decoder publishes a raw image on the laptop. camera_perception.py converts the frame to BGR through cv_bridge and applies HSV thresholding to the lane strip.

| Processing step | Active behavior |
|---|---|
| Crop | Rows from 32% to 44% of frame height. At 480 px, the Python slice is 153 through 210 inclusive. |
| Black mask | Hue 0–179, saturation up to s_max = 255, brightness up to v_max = 60. |
| Noise filtering | One opening and one closing with a 5 × 5 kernel remove isolated pixels and fill small gaps. |
| Strip extraction | A column qualifies at 30% mask coverage. Accepted strips are 12–120 pixels wide. |
| Two boundaries | A plausible span is 220–540 px. Its midpoint gives the center. Width updates as 90% old estimate plus 10% new span. |
| One boundary | Offset the visible edge by half the estimated width, initially 190 px. |
| No boundary | Publish lane detected false and error zero. The detection flag distinguishes missing tape from perfect alignment. |

### Worked steering input
With edges at 105 and 485 px, the midpoint is 295 px. Image center is 320 px. The error is +25 px, calling for a left correction. With zero heading and steady error, the proportional contribution is +0.1125 rad/s. Page 11 explains why this command can disappear during motor rounding.

### Obstacle cue
The obstacle region spans 25–75% of image width and the top 85% of its height. At least 150 pixels must have saturation ≥80 and brightness ≥40. A colorful background can trigger this test. The debug image highlights tape in green and draws a red box around the region on detection.

**Tuning correction.** The older guide attributed thresholds of 65 to the modular mask. black_gray_thresh and tape_max_sat belong to the legacy algorithm. Tune v_max and s_max for camera_perception_node. Check image size and exposure before changing width limits.

## 08   Range fusion and coverage

**Distance.** Physical scans contain one beam. The driver clamps short readings to 0.05 m and uses infinity at or beyond maximum range (2 m ToF, 4 m sonar). Fusion transforms valid beams using each sensor mount position and yaw. It subtracts the front offset 0.155 m for points ahead within ±0.14 m of the centerline. Side zones cover x from 0 to 0.50 m and lateral magnitude 0.20–0.55 m. Any fresh hit in a side zone blocks that side.

The nearest forward sonar clearance is compared to ToF. If both are finite and differ by at most 0.25 m, the result is 60% ToF plus 40% sonar. Otherwise the nearer finite value wins. For example, 0.70 m ToF and 0.80 m sonar give 0.74 m. With fresh scans but no valid forward hit, the result is infinity. If all scans expire, fusion publishes nothing.

### Projection into the vehicle frame
For sensor position (x₀, y₀), mounting yaw ψ and beam angle α, the hit location is x = x₀ + r cos(ψ + α), y = y₀ + r sin(ψ + α). The front test uses x greater than 0.155 m and |y| ≤ 0.14 m. The reported clearance is x − 0.155 m.

A 0.50 m centerline ToF beam begins at x = 0.15346 m. Its reported clearance is therefore 0.49846 m. The value represents distance from the modeled front of the car.

### Why the side zone is narrow
The left beam starts at y = 0.059015 m and points 30° outward. It crosses y = 0.20 m at about 0.282 m of beam range. It leaves the x ≤ 0.50 m zone at about 0.419 m. The right beam has a similar interval. A physical single beam samples only this short segment of the configured side rectangle.

| Input condition | Result |
|---|---|
| ToF 0.70 m and nearest sonar 0.80 m | 0.74 m fused clearance |
| ToF 0.40 m and nearest sonar 0.90 m | 0.40 m because disagreement exceeds 0.25 m |
| Fresh scans without forward hits | Infinity. No forward hit was reported. |
| One side silent, another sensor fresh | Fusion continues. A missing side can appear free. |
| All four inputs older than 0.5 s | Fusion stops sending distance and side flags. |

The driver rests an ultrasonic channel for five seconds after 15 consecutive failures. This limits repeated faulty pings. The controller has no separate unknown-side state.

## 09   Odometry, transforms and localization

### Reference frames
The physical EKF publishes the odom to base_footprint transform. The differential controller has enable_odom_tf disabled to avoid two owners for that transform. Robot state publisher uses the model and joint positions to supply the remaining link transforms.

| Signal | Interpretation |
|---|---|
| /joint_states | Wheel positions and velocities from hardware state interfaces |
| /odom | Wheel-derived chassis motion, also used for the dashboard path |
| /imu | Acceleration and angular velocity. The orientation covariance marker is −1. |
| /odometry/filtered | EKF estimate combining wheel motion and gyro yaw rate |
| /pose_rel | Position and yaw relative to the settled start, used for control |
| /imu_ok | Availability of a fresh orientation for direct use by localization |

### Filter settings
The EKF runs at 50 Hz in two-dimensional mode with a 0.1 s sensor timeout. It uses wheel x, y, yaw, planar velocities and yaw rate. The IMU contributes yaw rate only. Its Z correction is 0.0716 rad/s. A biased gyro can rotate the estimated heading even when the vehicle is stationary.

### Relative pose calculation
The localization node updates its starting references during a two-second settling window beginning with odometry reception. Subsequent callbacks project raw displacement along the odometry heading to obtain signed travel ds. The node adds ds × cos(relative yaw) to x and ds × sin(relative yaw) to y.

A fresh IMU orientation can supply heading in simulation. The MPU6050 marks orientation unavailable. On hardware the node uses filtered odometry yaw relative to its starting yaw. A false /imu_ok can therefore coexist with a working gyro.

### Interpretation
Forward x determines the finish line and cooldown. Lateral y determines switch completion. Wheel slip and an incorrect wheel radius affect both. There is no absolute position correction in this launch path. The 8.60 m threshold measures projected progress, so it can differ from total wheel travel.

## 10   Motion controller and state transitions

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

### Example decision
Suppose the car is in the right lane with both changes available. At 1.20 m the controller requests slow speed in Task 2. At 0.74 m with a positive camera cue, the counter advances. On the third qualifying cycle a clear left flag permits SWITCH_LEFT. If the flag is blocked, the car remains in lane following. The distance stop applies there at 0.14 m.

A 30 Hz control loop can count three positive cycles from fewer than three distinct images. Confirmation therefore measures repeated decisions using the latest input. The obstacle flag has no independent age check.

## 11   Motor commands and encoder feedback

The controller converts linear speed v and yaw rate ω to left and right wheel speeds v − 0.0865ω and v + 0.0865ω in m/s. Divide by wheel radius 0.03425 m for rad/s. With 896 ticks/revolution the driver cap corresponds to about 1.105 m/s per wheel. At 0.12 m/s and 0.28 rad/s the faster wheel requests about 0.144 m/s. The higher cap leaves substantial headroom.

### From floating-point commands to integer targets
The command adapter adds the current timestamp and base_footprint frame. The controller converts velocity into wheel angular rates. The C++ plugin converts wheel rates to counts per 10 ms frame, clamps each target to ±46 and rounds to an integer. The board receives left and right targets through I²C.

One tick per frame corresponds to 2π × 0.03425 ÷ 896 × 100 ≈ 0.0240 m/s. At 0.12 m/s straight travel, each wheel is near five ticks. A small left steering request may still round both sides to five.

| Requested yaw rate at 0.12 m/s | Approximate wheel speeds and rounded targets |
|---|---|
| 0 rad/s | 0.120 and 0.120 m/s → 5 and 5 |
| +0.1125 rad/s | 0.1103 and 0.1297 m/s → 5 and 5 |
| +0.28 rad/s | 0.0958 and 0.1442 m/s → 4 and 6 |

With steady error and zero heading, the controller may need approximately 31 pixels of error to change a wheel target at cruise. The exact boundary depends on speed and the other control terms. This calculation does not establish the cause of observed drift.

### Encoder feedback and faults
At 50 Hz the hardware read loop converts counter differences to joint positions and rates. Both encoder signs are configured as +1. Feedback is position-based with open_loop disabled. The differential controller smooths velocity with a ten-sample rolling window.

On an encoder read failure, the driver sets measured velocities to zero and attempts a motor stop. Failure to send the stop or repeated read failures can return a hardware error. Testing with real encoders remains necessary to confirm direction, scaling and recovery.

## 12   Failure behavior and field observations

### Important limits of the stop logic

- The 0.14 m zero-speed check runs only if the controller remains in LANE_FOLLOW after considering a switch. A switch can start first. During a switch there is no equivalent distance stop, continuous side recheck or lane visibility requirement. The pose and fused-message freshness checks still apply.
- Lane detection is fresh for 0.5 s. While following, the controller can then continue slowly with yaw correction for up to 0.6 s from the last accepted detection. Explicit false detections start the hold sooner than a silent camera. The startup and switch transitions also initialize this hold.
- A missing pose stream stops commands after about 0.5 s. Complete range silence can take roughly 1 s plus scheduling delay because fusion first ages out the scans and the controller then ages out the fused output. A single fresh scan can keep fusion alive. Missing side coverage can look clear.
- The controller checks arrival times. A fresh message cannot guarantee a healthy underlying sensor. Vision obstacle confirmation has no separate freshness check.
- The Pi controller times out after 0.3 s without a velocity command. The motor driver watchdog attempts zero after 1 s without driver updates while moving. These cover different failures. Neither guarantees a stop after Pi or bus failure.

### Recorded field observations
README2.md reports that all three ultrasonics failed during the last full sensor test, that the car traveled about 0.4 m after Ctrl+C, and that the Pi was offline on 25 December. These are earlier observations. They were not reproduced here. The deployed revision and current wiring remain unknown.

### Recommended changes before physical Task 2
| Priority | Change and acceptance check |
|---|---|
| 1 | Apply a distance stop before any switch decision and during every switch. Inject a close obstacle in each state and confirm both command components become zero. |
| 2 | Track freshness per side. Reject a switch when its target side is unknown. Test by disabling one sonar while keeping the ToF active. |
| 3 | Measure blind areas with the physical mounts. Verify coverage across the intended path before trusting a free-side flag. |
| 4 | Treat switch timeout as a fault. Verify the recorded lane remains unchanged if the lateral target was missed. |
| 5 | Record command, encoder and physical stopping times after shutdown. Verify command ownership and keep a physical power cutoff accessible. |

These are proposed engineering checks. The current runtime has not been modified to implement them.

## 13   Dashboard and simulation

`autonomous_ui.py` runs Tkinter and a ROS subscriber node with shared state. It listens to raw wheel `/odom` for the plotted path, `/imu`, all four scans, `/camera/lane_debug`, `/cmd_vel`, `/lane_follower/state`, `/odometry/filtered`, `/pose_rel`, both lane outputs, the vision flag and all three fusion outputs. It computes a local range display from scans as well as showing the fusion node’s reported distance. Commanded speed and measured speed can differ.

Once per second it looks for camera publishers, preferring decoded Image, then compressed JPEG, then raw Image. It uses presence of the compressed publisher to infer that the real robot is online. This can miss a Pi running with its camera off.

| Selection | What starts |
|---|---|
| Real robot – watch only (default UI selection) | Decoder, perception, fusion and localization. Both driving algorithms are omitted by drive:=false. Other publishers can still move the robot. |
| Real robot – DRIVE | Confirmation dialog, then real navigation with both algorithms. Only the modular controller targets /cmd_vel. |
| Task 1 or Task 2 | Corresponding Gazebo world, robot model, state publisher, bridge and navigation with simulation time. The UI blocks launch if it detects the compressed camera publisher. |

The Gazebo bridge sends /clock, /tf, /joint_states, /odom, /imu, raw camera and four scans into ROS. It sends /cmd_vel from ROS into Gazebo. Use a separate ROS domain for simulation because real and simulated commands have the same name. Stopping the UI launch does not shut down remote Pi processes. Keyboard teleoperation also publishes /cmd_vel. Avoid concurrent drive sources because the launch provides no command arbitration.

### Operator interpretation
The path view uses wheel odometry. The filtered speed card uses the EKF. The motion controller uses relative pose. If the path and lane-change estimate disagree, compare those three streams at the same time. The command card shows requested velocity. Actual movement requires encoder feedback or physical observation.

### Isolated simulation
Run one task at a time in a terminal sourced for the laptop workspace. Use a domain separate from the physical robot. These launch files start navigation with simulated time.

```bash
export ROS_DOMAIN_ID=0
ros2 launch autonomous_bringup shellcar_gazebo_task1.launch.py
# After stopping Task 1
ros2 launch autonomous_bringup shellcar_gazebo_task2.launch.py
```

For Task 1, observe tape tracking, the error sign and the final zero command. For Task 2, record the obstacle cue, distance, side flags, state and lateral displacement at each transition. Gazebo feeds its drive model directly through the bridge. It does not reproduce the Pi motor quantization or actual Wi-Fi conditions.

## 14   Build and watch-only inspection

Use the matching repository on each host. Install the workspace dependencies before building. In each workspace root, run the following in a fresh terminal.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 pkg prefix autonomous_bringup
```

Confirm that the prefix belongs to the intended workspace. Rebuild and source the updated installation after changing launch files, model parameters or configuration. For physical checks, lift the wheels and keep the motor power cutoff accessible.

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

### Monitoring without the UI
Use this instead of starting a second navigation instance from the dashboard.

```bash
ros2 launch autonomous_bringup navigation.launch.py real_robot:=true drive:=false
```

In watch-only mode the laptop should publish lane, pose and obstacle topics. The adapter on the Pi remains subscribed to /cmd_vel. Check for any unexpected publisher before assuming the wheels cannot move.

## 15   Troubleshooting by signal path

Start at the first missing or inconsistent measurement. Check publisher counts, actual rates and values independently. A discovered endpoint can be silent or send unusable measurements.

| Symptom | Diagnostic sequence |
|---|---|
| No remote topics | Compare ROS_DOMAIN_ID, network connectivity and sourced package prefixes. Check the Pi node list locally. |
| Camera missing | Verify debug_camera is enabled and camera_type matches the device. Check the compressed publisher before the decoder. Inspect camera_ros logs for libcamera errors. |
| Raw video but no tape | Check the 640 × 480 resolution, camera alignment, strip height, lighting, v_max, mask coverage and accepted tape widths. |
| False obstacle cue | Inspect the center half of the image for bright saturated background objects. Compare the vision flag with forward clearance. |
| Range reads clear | Compare all four scan rates and individual beams. Distinguish infinity, missing scans and out-of-zone hits. Check side coverage separately. |
| No relative pose | Check joint states, /odom, /odometry/filtered and the settling interval. Inspect the EKF diagnostics and heading while stationary. |
| Unexpected zero speed | Check watch-only mode, state, x progress, detection freshness, range age and pose age. A state label can persist while commands are zero. |
| Commands but no wheel response | Inspect /cmd_vel, stamped command, controller lifecycle and encoder feedback. Compare the request to integer tick resolution. |
| Motion after stop | Isolate motor power. Inspect other publishers, last command timestamps and wheel motion before repeating any test. |

### Useful inspection commands
```bash
ros2 node info /motion_controller_node
ros2 topic info /camera/image_decoded --verbose
ros2 topic hz /ultrasound/front_left
ros2 topic echo /tof/scan --once
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

The controller node is absent in watch-only mode. Use controller inspection commands against the Pi control manager.

## 16   Verification and calibration

### Software results
The two targeted laptop test files passed all 11 collected cases on 25 December 2026. The run used ROS 2 Jazzy, the laptop workspace overlay and a writable temporary ROS log directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ROS_LOG_DIR=/tmp/ros-report python3 -m pytest -q \
  src/autonomous_nav/test/test_real_robot.py \
  src/autonomous_bringup/test/test_navigation_launch.py
```

| Coverage | Evidence and limits |
|---|---|
| Localization and ranging | Checks heading fallback, single-beam projection and loss of all range inputs. |
| Control | Checks steering, stale camera, pose and range streams, and a modeled lane change. The tests do not prove an emergency stop during a switch. |
| Configuration and launch | Checks parameter ownership and types, plus both values of the drive flag. |
| Motor model mismatch | test_real_robot.py still sets MAX_TICKS = 6. Pi shellcar_control.xacro sets 46. Add tests for the current cap and integer rounding across the operating range. |

### Physical validation plan
1. Verify the deployed Git revisions and configuration. Check the sensor topics in watch-only mode. The Pi mock_hardware option can test interfaces without GPIO, but fixed readings cannot establish physical accuracy.
2. Review tools/calibrate.py on the Pi. Its wheels stage measures gyro bias, encoder direction, counts and speed with wheels lifted. Rebuild and restart after saving calibration.
3. The ranges stage uses a target 0.50 m ahead of the center sonar and ToF. Verify both side beams separately at multiple measured positions. The floor stage checks effective wheel radius and separation.
4. Before any autonomous trial, verify the stop path and record actual travel after command loss. Keep the robot in an isolated test area with an accessible power cutoff. Address the failures on page 12 before physical Task 2.

### Outstanding evidence
The targeted tests did not exercise real hardware, the live dashboard, network performance, full Gazebo missions or the physical stopping distance. No measured success rate, top speed or tracking accuracy is claimed.

## 17   Change history and source map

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

### Source map
- Laptop `src/autonomous_bringup/launch/navigation.launch.py` loads `config/config.yaml` and overlays `config/robot.yaml` in real mode. The dashboard lives in `autonomous_bringup/autonomous_ui.py` within that package.
- Laptop `src/autonomous_nav/autonomous_nav/` contains camera_perception.py, range_fusion.py, localization.py, motion_controller.py and the legacy lane_follower.py.
- Pi `Autonomous_system_design/src/autonomous_bringup/` contains the physical launches, sensors.py, sensors.yaml and ekf.yaml. The stamped adapter is in autonomous_nav. Controller configuration and C++ motor code live in autonomous_hardware.
