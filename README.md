# quick_sim — track arena (6.74 m × 7.92 m), Ackermann car + unicycle robot (ROS 2 Jazzy / Gazebo Harmonic)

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

Launch args: `gui`, `rviz`, `world` (`track.sdf` | `arena_5x5.sdf` | path), `floor_image`, `spawn_car`, `spawn_diffbot`,
`car_x car_y car_yaw`, `diffbot_x diffbot_y diffbot_yaw`. When the pose args are left empty, each world's default pose is used:

| World | Size (inner) | Car spawn | Diffbot spawn |
|---|---|---|---|
| `track.sdf` (default) | track 6.74 (x) × 7.92 (y) m; walls 0.2 m outside it (7.14 × 8.32 m), 0.3 m tall | (0, −3.68), yaw 0: bottom corridor, heading +x | (0, 0), yaw 0: centre circle |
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
```bash
# Twist (both robots)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/car/cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diffbot/cmd_vel

# F1TENTH-style Ackermann command for the car
ros2 topic pub -r 10 /car/drive ackermann_msgs/msg/AckermannDriveStamped \
  "{drive: {speed: 0.5, steering_angle: 0.3}}"
```
For the car, `angular.z` is turned into a steering angle (R = v/ω). It only steers while it is moving.

## Robots
| | `car` (Ackermann, red) | `diffbot` (unicycle, blue) |
|---|---|---|
| Size | 0.48 × 0.18 m chassis, wheelbase 0.33, track 0.24, wheel r 0.05 | 0.30 × 0.22 m, wheel sep 0.28, wheel r 0.05, rear caster |
| Drive | gz `AckermannSteering`, RWD, steer limit ±0.42 rad, -3…5 m/s | gz `DiffDrive`, ±1.5 m/s, ±3 rad/s |
| Lidar | 270°, 720 samples, 20 Hz, 10 m | 360°, 360 samples, 10 Hz, 8 m |
| Camera | 640×480 @ 30 Hz, 80° HFOV, front | same |
| IMU | 100 Hz | 100 Hz |

`base_link` is at the centre of the rear axle (car) or the wheel axle (diffbot), 0.05 m above the ground.

## ROS topics (`<ns>` = `car` | `diffbot`)
| Topic | Type | Dir |
|---|---|---|
| `/<ns>/cmd_vel` | geometry_msgs/Twist | → sim |
| `/car/drive` | ackermann_msgs/AckermannDriveStamped | → sim |
| `/<ns>/odom` | nav_msgs/Odometry (50 Hz, wheel odom, frame `<ns>/odom`) | ← sim |
| `/<ns>/ground_truth` | nav_msgs/Odometry (50 Hz, exact pose of base_link, frame `world`) | ← sim |
| `/<ns>/scan` | sensor_msgs/LaserScan | ← sim |
| `/<ns>/camera/image_raw`, `/<ns>/camera/camera_info` | sensor_msgs/Image, CameraInfo | ← sim |
| `/<ns>/imu` | sensor_msgs/Imu | ← sim |
| `/<ns>/joint_states`, `/<ns>/robot_description` | | ← sim |
| `/tf`, `/tf_static`, `/clock` | | ← sim |

TF: `world → <ns>/odom` (static, at the spawn pose) `→ <ns>/base_link` (from the drive plugin) `→ <ns>/lidar_link, <ns>/camera_link → <ns>/camera_optical_link, wheels…`.
All nodes use `use_sim_time:=true`.

`/<ns>/ground_truth` is the reference for evaluating odometry, localization or SLAM. It is published
on the topic only, not on `/tf`, because `<ns>/base_link` already has `<ns>/odom` as its TF parent.
It is in the `world` frame, which matches the RViz fixed frame. Its velocities come from finite differences.
The covariance is zero.

## Files
- `src/quick_sim/worlds/track.sdf`: the track world, which is the default. It uses `textures/track_markings.png`. `arena_5x5.sdf` is the 5 × 5 m test arena. Add obstacles to either.
- `src/quick_sim/urdf/ackermann_car.urdf.xacro`, `diffbot.urdf.xacro`: the robots.
- `src/quick_sim/urdf/common.xacro`: the lidar, camera, IMU and inertia macros.
- `src/quick_sim/config/bridge.yaml`: the ROS↔Gazebo topic bridge. A new sensor needs an entry here.
- `src/quick_sim/config/sim.rviz`, `src/quick_sim/launch/sim.launch.py`, `src/quick_sim/scripts/ackermann_to_twist.py`
