# quick_sim — track arena (6.74 m × 7.92 m), Quanser QCar + Hiwonder Ackermann car (ROS 2 Jazzy / Gazebo Harmonic)

## Build & run
```bash
cd ~/gazebo_sim
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch quick_sim sim.launch.py                          # track world, Gazebo GUI + RViz
ros2 launch quick_sim sim.launch.py world:=arena_5x5.sdf     # the original 5 x 5 m test arena
ros2 launch quick_sim sim.launch.py gui:=false rviz:=false   # headless (EGL rendering)
```

Launch args: `gui`, `rviz`, `world` (`track.sdf` | `arena_5x5.sdf` | path), `floor_image`, `all_cameras`,
`spawn_qcar`, `spawn_hiwonder`, `qcar_x qcar_y qcar_yaw`, `hiwonder_x hiwonder_y hiwonder_yaw`.
When the pose args are left empty, each world's default pose of `base_link` is used:

| World | Size (inner) | QCar spawn | Hiwonder spawn |
|---|---|---|---|
| `track.sdf` (default) | track 6.74 (x) × 7.92 (y) m; walls 0.2 m outside it (7.14 × 8.32 m), 0.3 m tall | (0, −3.65), yaw 0: bottom corridor, heading +x | (0, 3.60), yaw π: top corridor, heading −x |
| `arena_5x5.sdf` | 5 × 5 m, walls 0.6 m tall | (−1.5, −1.0), yaw 0 | (1.0, 1.0), yaw π |

## Track world (`track.sdf`)
The floor shows only the **tape markings** of the real track: the yellow loops, the white Y-lines, the white circle and the
white border. They were extracted from the photo `track.jpg` and drawn on a plain floor, at the measured size
(6.74 × 7.92 m, white-border centre-line).
- **Axes:** the origin is the centre of the white border. +X points right in the image, and +Y points up toward the door side of the real room.
  A point in track-image metres (u from the left, v from the top) is at world `X = u − 3.37`, `Y = 3.96 − v`.
- **Walls:** they stand 0.2 m outside the white border, with inner faces at x = ±3.57 and y = ±4.16. The floor texture covers the same 7.14 × 8.32 m.
- **How the texture is made:** `scripts/make_track_markings.py` takes `~/gazebo_sim/track_topview.png`, the photo rectified to 400 px/m.
  It segments the tape by colour and drops objects smaller than 0.6 m, such as tape rolls and paper, plus thin tile-seam highlights.
  It then skeletonises each marking, prunes spurs, and redraws it at a uniform 6 cm tape width.
  The outer border is redrawn as a rounded rectangle with the corner radii fitted from the photo:
  TL 1.41, TR 1.14 and BR 1.24 m. BL isn't visible in the photo, so it is assumed to equal BR.
  ```bash
  python3 -s src/quick_sim/scripts/make_track_markings.py ~/gazebo_sim/track_topview.png   # regenerate
  ```
  `python3 -s` makes the system OpenCV use the system NumPy instead of the NumPy 2 in `~/.local`.
- **Rectification:** `~/gazebo_sim/track_topview_homography.txt` maps `track.jpg` pixels to track metres.
  It is fitted so the white border tape forms a 6.74 × 7.92 m rounded rectangle, with residuals under 1 cm.
  Two independent checks pass: the white circle comes out round (1.44 × 1.44 m, centred at the track centre),
  and the floor tiles come out square (about 0.62 m). The marking positions are accurate to a few cm near the photographer
  and to about 5–10 cm at the far (door) end, where the photo is blurrier.

## Floor image
The floor image is only a visual, so the cameras see it but physics and the lidars do not. It sits 1 mm above the ground.
```bash
ros2 launch quick_sim sim.launch.py floor_image:=~/my_track.png   # your own image (png/jpg)
ros2 launch quick_sim sim.launch.py floor_image:=none             # plain grey floor
```
- Orientation: the top of the image is +Y, the right is +X, and the centre is the world origin.
- Scale: the image is stretched to the floor's size, which is 7.14 × 8.32 m in `track.sdf` (track plus 0.2 m margin) and 5 × 5 m in `arena_5x5.sdf`. Match its aspect ratio.
- The 5 × 5 m arena's default image is a grid with an oval lane, from `scripts/make_floor_image.py`.

## Drive
Both real cars take `ackermann_cmd`, so the sim does too (plus `cmd_vel`):
```bash
ros2 topic pub -r 10 /qcar/ackermann_cmd ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {speed: 0.5, steering_angle: 0.3}}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/hiwonder/cmd_vel
```
- `ackermann_cmd`: speed in m/s, steering angle in rad (+ = left). `scripts/ackermann_to_twist.py` turns it into `cmd_vel`
  with each car's wheelbase. Like the real drivers, it stops the car 0.5 s after the last command.
- `cmd_vel`: `linear.x` is the rear-axle speed and `angular.z` the yaw rate. It only steers while moving.
  Gazebo keeps applying the last `cmd_vel` forever, so a node that drives through `cmd_vel` must send a stop itself.

## Robots
| | `qcar`: Quanser QCar | `hiwonder`: Hiwonder Ackermann chassis (acker_car) |
|---|---|---|
| Source | `~/repo/ros2_quanser/urdf/qcar.urdf` (Quanser's model and meshes) | `~/repo/acker_car/.../hardware_control/urdf/acker_car.urdf.xacro` |
| Wheelbase, track, wheel r | 0.257, 0.157, 0.033 m | 0.173, 0.1795, 0.02775 m |
| Mass | 2.8 kg (Quanser's) | 1.8 kg (estimate) |
| Steering limit, top speed | ±30° (Quanser's model), 3 m/s | ±18° (driver's limit), 0.8 m/s |
| `base_link` | the project's: 8.5 cm **behind** the rear axle, 1.2 cm above the floor | rear-axle centre **on the floor** |
| Lidar | `scan`: RPLidar, frame `lidar`, 360 beams from −π, 10 Hz, 12 m, beam 0 = forwards | `scan`: LDS-03, frame `base_scan`, 400 beams, 10 Hz, 0.10–10 m, mounted at 181°, so beam 0 points **backwards** as on the car |
| Cameras | `rgb/image_color`: RealSense colour, 640×480, 69°; `csi_front/image_raw`: 820×410, 160° | `zed/zed_node/left/image_rect_color`: ZED-M left, 1280×720, 90° |
| `all_cameras:=true` adds | `csi_left`, `csi_right`, `csi_back` | `zed/zed_node/right/image_rect_color` |
| IMU | `imu`, frame `base_link` | `zed/zed_node/imu/data`, frame `zed_camera_center` |

Both models keep the real cars' link names, so the TF tree looks like the real one with a `<ns>/` prefix.
Each model file says what came from the source URDF and what was added for simulation.

Things that differ from the real cars:
- **QCar steering:** the real car steers only about 20° left and 24° right (`~/repo/ros2_quanser/urdf/README.md`);
  the sim uses Quanser's 30°. Change `steering_limit` in `qcar.urdf.xacro` to match the car.
- **QCar commands:** the real car's own driving programs talk to `qcar_node` through `/qcar/user_command`, which isn't simulated.
  `qcar_ackermann.py`'s input, `ackermann_cmd`, is.
- **Hiwonder body:** its URDF has only a flat plate, so the body, wheel width, front track (= rear track), kingpins and
  masses are estimates. Wheelbase, rear track and the lidar and ZED-M poses are the measured ones.
- **Cameras:** pinhole images without lens distortion. The CSI cameras' 160° is stretched at the edges instead of fisheye.
  The ZED image is `rgb8`, where the real wrapper sends `bgra8`. A homography calibrated on the real camera won't fit exactly.
- **Wheel odometry** (`odom`) is the drive plugin's: it integrates the rear-axle motion and labels it `base_link`.
  For the QCar, whose `base_link` is 8.5 cm behind the axle, that is slightly off in turns. Use `ground_truth` for the exact pose.

## ROS topics (`<ns>` = `qcar` | `hiwonder`)
| Topic | Type | Dir |
|---|---|---|
| `/<ns>/ackermann_cmd` | ackermann_msgs/AckermannDriveStamped | → sim |
| `/<ns>/cmd_vel` | geometry_msgs/Twist | → sim |
| `/<ns>/odom` | nav_msgs/Odometry (50 Hz, wheel odom, frame `<ns>/odom`) | ← sim |
| `/<ns>/ground_truth` | nav_msgs/Odometry (50 Hz, exact pose of base_link, frame `world`) | ← sim |
| `/<ns>/scan` | sensor_msgs/LaserScan | ← sim |
| camera topics above, each with `camera_info` next to it | sensor_msgs/Image, CameraInfo | ← sim |
| `/qcar/imu`, `/hiwonder/zed/zed_node/imu/data` | sensor_msgs/Imu (100 Hz) | ← sim |
| `/<ns>/joint_states`, `/<ns>/robot_description` | | ← sim |
| `/tf`, `/tf_static`, `/clock` | | ← sim |

TF: `world → <ns>/odom` (static, at the spawn pose) `→ <ns>/base_link` (from the drive plugin) `→` the car's frames
(`qcar/lidar`, `qcar/qcar_camera_rgb_optical`, …; `hiwonder/base_scan`, `hiwonder/zed_left_camera_optical_frame`, …).
All nodes use `use_sim_time:=true`.

`/<ns>/ground_truth` is the reference for evaluating odometry, localization or SLAM. It is published
on the topic only, not on `/tf`, because `<ns>/base_link` already has `<ns>/odom` as its TF parent.
It is in the `world` frame, which matches the RViz fixed frame. Its velocities come from finite differences.
The covariance is zero.

## Files
- `src/quick_sim/worlds/track.sdf`: the track world, which is the default. It uses `textures/track_markings.png`. `arena_5x5.sdf` is the 5 × 5 m test arena. Add obstacles to either.
- `src/quick_sim/urdf/qcar.urdf.xacro`, `hiwonder_acker.urdf.xacro`: the cars. `meshes/qcar/` holds Quanser's meshes (Apache 2.0).
- `src/quick_sim/urdf/common.xacro`: the inertia, sensor, ground-truth and Ackermann-drive macros.
- `src/quick_sim/launch/sim.launch.py`: starts everything. It builds the ROS↔Gazebo bridge from the sensors and plugins
  in each car's URDF, so a sensor added to a model is bridged without further edits.
- `src/quick_sim/config/sim.rviz`, `src/quick_sim/scripts/ackermann_to_twist.py`
