# Raspberry Pi 4 with OV5647 CSI camera

Use Ubuntu 24.04 arm64 with ROS 2 Jazzy and a working libcamera stack.
From the Autonomous_system_design workspace containing these changes, run

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install ros-jazzy-camera-ros ros-jazzy-cv-bridge python3-opencv python3-numpy
colcon build --symlink-install --packages-select autonomous_nav autonomous_bringup
source install/setup.bash
ros2 launch autonomous_bringup pi4_camera.launch.py
```

This requests 640×480 at 20 FPS and starts only CSI capture and HSV perception.
Check the camera log for the detected sensor and negotiated format. In a second
sourced terminal, run each check separately with the robot stationary.

```bash
ros2 topic hz /camera/image_raw
ros2 topic echo /lane/detected
ros2 topic echo /lane/error_px
```

View /camera/lane_debug to check that both tape edges cross the highlighted
32–44% band. Verify the estimated 380 px lane width at that band before
relying on single-edge tracking. The node reports image center minus lane
center in pixels. A centered lane should give approximately zero with detection true.

Use `start_perception:=false` if navigation.launch.py already runs perception.
Use `start_camera:=false` if another publisher supplies /camera/image_raw.
Skip the USB instructions below for the CSI camera.

---

# USB webcam setup and testing

This guide contains every required command to test whether your camera is connected, pull the latest code, build the workspace, run the **`camera_perception`** ROS 2 node on the **Raspberry Pi**, and verify its output.

---

## 1. Check If the Camera Is Connected (Hardware Test)

Run these commands first to make sure the Raspberry Pi detects the USB camera:

```bash
# 1. Check if the USB camera appears on the USB bus
lsusb

# 2. List all connected /dev/video* devices
ls -l /dev/video*

# 3. Show which /dev/video* path belongs to which camera (install v4l-utils if missing)
sudo apt install -y v4l-utils
v4l2-ctl --list-devices
```

*(Note the **first** `/dev/videoX` path listed under your USB camera — typically `/dev/video0` or `/dev/video4`.)*

### Quick Frame Capture Check (Optional, No ROS Required)
Check supported formats/resolutions (e.g., MJPG `640x480`):

```bash
v4l2-ctl -d /dev/video4 --list-formats-ext
```

*(Replace `/dev/video4` with your actual device path.)*

---

## 2. Pull the Latest Code (`ASD` Branch)

```bash
cd ~/Autonomous_system
git fetch origin
git checkout ASD
git pull origin ASD
```

---

## 3. Build the `autonomous_nav` Package

```bash
cd ~/Autonomous_system/Autonomous_System_Working/Autonomous_system_design
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select autonomous_nav
source install/setup.bash
```

---

## 4. Network & ROS 2 Domain Setup

Ensure the **Raspberry Pi** and **Laptop** are on the same Wi-Fi network and use the exact same `ROS_DOMAIN_ID`:

```bash
export ROS_DOMAIN_ID=0
```

*(Run this in every new terminal you open, or add `export ROS_DOMAIN_ID=0` to `~/.bashrc`.)*

---

## 5. Run the `camera_perception` Node

Choose **one** of the two modes below:

### Mode A — Direct USB Camera (No `v4l2_camera` needed)
Use this when testing the camera directly with `camera_perception.py`:

```bash
cd ~/Autonomous_system/Autonomous_System_Working/Autonomous_system_design
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0

ros2 run autonomous_nav camera_perception --ros-args \
  -p use_direct_camera:=true \
  -p video_device:=/dev/video4 \
  -p show_tuning_ui:=false
```

* Replace `/dev/video4` with the device path found in **Step 1**.
* Set `-p show_tuning_ui:=true` **only** if a display/VNC is connected and you want live OpenCV trackbars (`V`, `S`, `Open`, `Close`). Press **`s`** to print tuned values, or **`q`** to close the window.

### Mode B — Standard ROS 2 Topic Mode (Full Robot Bringup)
Use this when `v4l2_camera` (from `physical_robot.launch.py`) is already publishing `/camera/image_raw`:

```bash
cd ~/Autonomous_system/Autonomous_System_Working/Autonomous_system_design
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0

ros2 run autonomous_nav camera_perception --ros-args \
  -p use_direct_camera:=false \
  -p v_max:=60 \
  -p s_max:=255
```

> **Important:** Do **not** run `use_direct_camera:=true` and `v4l2_camera` / `physical_camera.launch.py` at the same time on the same `/dev/video*` device.

---

## 6. Verify Output Topics

Open a **second terminal** (on either the Pi or the Laptop):

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0

# Check active nodes
ros2 node list

# Check publishing rate of lane error (should print ~15–30 Hz)
ros2 topic hz /lane/error_px
```

Echo individual topics (run **one at a time**, press `Ctrl+C` to stop):

```bash
ros2 topic echo /lane/error_px
ros2 topic echo /lane/detected
ros2 topic echo /vision/obstacle_detected
```

To view the annotated debug image (on a machine with a display):

```bash
ros2 run rqt_image_view rqt_image_view /camera/lane_debug
```

### Published Topics Summary

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/lane/detected` | `std_msgs/Bool` | `True` when at least one valid lane tape is detected |
| `/lane/error_px` | `std_msgs/Float32` | `cx - lane_center_x` pixel error (positive = left, negative = right) |
| `/vision/obstacle_detected` | `std_msgs/Bool` | `True` when colored obstacle area exceeds threshold |
| `/camera/lane_debug` | `sensor_msgs/Image` | Debug overlay showing ROI, green tape mask, center dot, and obstacle box |

---

## 7. Useful Tunable Parameters

| Parameter | Default | Purpose |
| :--- | :--- | :--- |
| `use_direct_camera` | `false` | `true` = open V4L2/MJPG directly, `false` = subscribe to `/camera/image_raw` |
| `video_device` | `/dev/video4` | Camera device path for direct mode |
| `v_max` | `60` | Max HSV Value (brightness) for black tape detection |
| `s_max` | `255` | Max HSV Saturation for black tape detection |
| `open_iter` / `close_iter` | `1` / `1` | Morphology iterations to remove noise / fill gaps |
| `roi_top_ratio` / `roi_bottom_ratio` | `0.32` / `0.44` | Vertical lookahead band (fraction of image height) |
| `show_tuning_ui` | `false` | Open OpenCV trackbar window for live HSV tuning |
| `publish_debug` | `true` | Publish `/camera/lane_debug` overlay image |

---

## 8. Quick Troubleshooting

* **`Cannot open camera on /dev/video4`:** Re-run `ls -l /dev/video*` to confirm the actual device number and ensure no other process/node is currently using the camera.
* **No output on `/lane/error_px`:** In `use_direct_camera:=false` mode, verify the camera stream is active with `ros2 topic hz /camera/image_raw`.
* **Laptop does not see Pi topics:** Confirm both devices are on the same Wi-Fi network and share the exact same `ROS_DOMAIN_ID`.
* **Permission denied on `/dev/video*`:** Add your user to the `video` group (`sudo usermod -aG video $USER`) and reboot/re-login.