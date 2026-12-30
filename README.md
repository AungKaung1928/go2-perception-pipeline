# Go2 Perception Pipeline

[![ci](https://github.com/AungKaung1928/go2-perception-pipeline/actions/workflows/ci.yml/badge.svg)](https://github.com/AungKaung1928/go2-perception-pipeline/actions/workflows/ci.yml) [![license: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE) [![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue)](.github/workflows/ci.yml)

A custom ROS2 C++ perception pipeline for the Unitree Go2 quadruped robot in Gazebo simulation.
Subscribes to raw Velodyne LiDAR point clouds, removes low points with a fixed height cut (PCL PassThrough,
keeps -0.3 m <= z <= 5.0 m; no plane fit), and publishes the rest for downstream perception tasks. On a flat floor with a level body that
leaves the obstacles; when the body pitches, floor points come through too, unless `level_frame` is set ([how many](#pipeline)).

![Top-down render of scan 000000, 80 m x 80 m, forward up: left pass-through, right RANSAC plane; grey = ground, red = kept as obstacle](docs/kitti_000000_topdown.png)

Scan 000000, left pass-through, right RANSAC; grey ground, red kept. Render derived from KITTI data, CC BY-NC-SA 3.0.

On 6 neighbouring KITTI scans (one stretch of road) the node's pass-through and a RANSAC plane both call 51-55 % of points ground but agree on only 0.82-0.84 of them; RANSAC costs 69-94 ms per scan vs 0.40-0.67 ms. Details: [Public replay](#public-replay-first-milestone-qualitative).

## What This Does

- Raw LiDAR `/velodyne_points` → ground filter node → `/velodyne_filtered` (points inside the height band)
- Custom Gazebo world with walls, boxes, and obstacles
- Pre-configured RViz layout showing raw (white) vs filtered (red) point clouds
- Teleop keyboard control of the Go2 in simulation

## Based On

This project builds on top of:
- [unitree-go2-ros2](https://github.com/architjain19/unitree-go2-ros2) — Go2 URDF, CHAMP controller, Gazebo/RViz integration
- Custom perception pipeline (`perception_pipeline` package) written from scratch

## System Requirements

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- PCL 1.12
- ros-humble-velodyne and related packages

## Installation
```bash
# Install dependencies
sudo apt install ros-humble-gazebo-ros2-control \
  ros-humble-xacro ros-humble-robot-localization \
  ros-humble-ros2-controllers ros-humble-ros2-control \
  ros-humble-velodyne ros-humble-velodyne-gazebo-plugins \
  ros-humble-velodyne-description ros-humble-teleop-twist-keyboard \
  python3-rosdep -y

# Create workspace and clone
mkdir -p ~/go2_sim_ws/src
cd ~/go2_sim_ws/src
git clone https://github.com/architjain19/unitree-go2-ros2.git
git clone https://github.com/AungKaung1928/go2-perception-pipeline.git perception_pipeline

# Install ROS dependencies
cd ~/go2_sim_ws
source /opt/ros/humble/setup.bash
sudo rosdep init   # first time on this machine only; an error that the file already exists is fine
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# Build
colcon build
source install/setup.bash
```

## Usage

Terminal 1 — Launch Gazebo with custom world:
```bash
source ~/go2_sim_ws/install/setup.bash
ros2 launch go2_config gazebo_velodyne.launch.py \
  world:=$HOME/go2_sim_ws/src/perception_pipeline/config/perception_world.world
```

Terminal 2 — Run perception node:
```bash
source ~/go2_sim_ws/install/setup.bash
ros2 run perception_pipeline ground_filter_node
# or, to cut on heights levelled with tf:
ros2 run perception_pipeline ground_filter_node --ros-args -p level_frame:=base_footprint
```

Terminal 3 — Launch RViz with saved config:
```bash
source ~/go2_sim_ws/install/setup.bash
rviz2 -d ~/go2_sim_ws/src/perception_pipeline/config/go2_perception.rviz
```

Terminal 4 — Teleop keyboard:
```bash
source ~/go2_sim_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Pipeline
```
/velodyne_points (raw)
        |
  ground_filter_node (PCL PassThrough, keeps -0.3 m <= z <= 5.0 m in the sensor frame)
        |
/velodyne_filtered (points inside the band)
```

By default the cut is in the sensor frame, so it tilts with the body. With `level_frame` set, the node turns the cloud into that frame with tf before it applies the limits. A ray-cast model of this world (`scripts/world_raycast.py`: robot at the origin, default stance of the Go2 simulation package) gives:

| Body pitch | Raw points | Kept | Floor points kept | Kept, `level_frame` | Floor points kept, `level_frame` |
|---|---|---|---|---|---|
| 0 deg | 5,239 | 2,507 | 0 of 2,665 | 2,507 | 0 |
| 1 deg | 5,238 | 2,715 | 212 of 2,655 | 2,483 | 0 |
| 2 deg | 5,211 | 3,310 | 866 of 2,655 | 2,488 | 0 |
| 3 deg | 5,222 | 3,607 | 1,204 of 2,656 | 2,495 | 0 |

Check against Gazebo 11 (2026-12-31): the same world with four fixed VLP-16 sensors at these poses, no robot. Gazebo's sensor plugin returns the same raw counts as the model at all four angles (5,239 at 0 deg), and the same cut on its clouds keeps 2,507, 2,712, 3,314 and 3,607 points, at most 4 away from the model. Which points are floor comes from the model only.

The `level_frame` columns assume an exact attitude and a flat floor. This option was tested with a launch test and this model only: the node itself has not run with it in Gazebo or on a robot.

How `level_frame` behaves:
- Only the rotation is used. Heights stay relative to the sensor, so -0.3 m means the same as before, and the published points keep their own frame and stamp.
- The transform is looked up at the cloud's timestamp, waiting up to 50 ms. Without it the cloud is dropped with a warning: falling back to the tilted cut would publish floor as obstacles without a sign.
- It is read at startup. Changing it on the running node is refused: before 2026-12-28 `ros2 param set` was accepted without any effect.
- It is only as good as the frame. In the simulation package `base_footprint` is the plane of the feet when 3 or 4 touch the ground. With fewer it needs the IMU, and that is off by default (`orientation_from_imu`), so part of the tilt can remain while trotting. `odom` adds no levelling: its filter runs in 2D mode on top of `base_footprint`. `base_link` tilts with the body.
- It does not solve slopes or stairs. That needs a ground fit.

Test without Gazebo: `cd src/perception_pipeline && launch_test test/test_launch_filter.py` (after `source install/setup.bash`) starts the installed node, sends one cloud with points just inside and outside those limits and checks exactly which come back (9 sent: 4 inside, 4 outside, 1 NaN; only the 4 inside return). `test/test_launch_level.py` pitches the sensor 2 deg with tf and checks four cases: no parameter (3 floor points kept, 1 low obstacle lost), `level_frame` (exactly the 5 obstacles), a late transform and a missing one. `test/test_launch_odd_clouds.py` sends an empty cloud (an empty cloud comes back) and three unreadable ones: data cut short, no data, float64 coordinates (dropped with a warning). CI runs all three in `ros:humble` on every push to main.

![Launch-test cloud on a height axis: the 4 points between -0.3 m and 5.0 m come back, the 4 outside do not](docs/filter.svg)

The launch test's known-answer cloud (CSV written by the test, plotted by `scripts/plot_filter.py`). The NaN point has no height, so the figure shows 8.

## Public replay, first milestone (qualitative)

The same PCL pass-through, run outside ROS on 6 recorded scans from a real car (neighbouring scans are 0.69-0.74 m apart, about 3.6 m in total, so this is one place, not six), next to one alternative: a RANSAC plane fit (`pcl::SACSegmentation`, `SACMODEL_PLANE`). Data: the 6 KITTI Velodyne HDL-64E scans bundled in [Patchwork++](https://github.com/url-kaist/patchwork-plusplus/tree/master/data) (about 124k points each, sensor frame, no tf, no timestamps). The scans are KITTI data (CC BY-NC-SA 3.0) and are not stored here; `bench/fetch_kitti6.sh` downloads them by pinned commit and checks sha256.

The node's cut (-0.3 m) is for the Go2 mount; here it is moved to the KITTI mount: ground at -1.73 m ([Geiger et al., IJRR 2013](https://www.cvlibs.net/publications/Geiger2013IJRR.pdf), sensor setup figure), so pass-through calls ground everything below z = -1.53 m (0.2 m band). RANSAC uses the same 0.2 m as its inlier distance, at most 1000 iterations (PCL stops early at 99 % confidence, here after 25-33) and PCL's fixed seed (12345), so reruns give identical counts.

| Per scan (6 scans) | Pass-through | RANSAC plane |
|---|---|---|
| Called ground | 51.0-54.8 % | 52.5-55.0 % |
| Time, filter call plus one label per point, 1 thread, median of 7 | 0.40-0.67 ms | 69-94 ms |

Shared ground / ground of either method: 0.82-0.84 per scan, so the two disagree on about 1 in 6 ground points. The fitted plane sits 1.74-1.76 m below the sensor and is tilted 1.5-2.0 deg from the sensor's horizontal; a fixed z cut cannot follow that tilt (1.8 deg is 0.63 m of height at 20 m, three times the band). There are no labels, so this says where the methods differ, not which one is right. Numbers: `runs/kitti6_r1.json`; iterations and scan spacing: `runs/claims_2026-12-24.json`. Timing: Intel Core Ultra 5 225H laptop, WSL2, pinned to one core; not a Jetson, not end-to-end.

Render of scan 000000: top of this page.

Reproduce (needs PCL 1.12 dev headers and CMake, no ROS): `bench/reproduce.sh` builds, runs the known-answer test (flat plane + box: both methods must split it exactly), fetches the scans into `bench/data/`, reruns, and fails if any point count differs from `runs/kitti6_r1.json`.

Next: per-point ground labels (SemanticKITTI) to turn this into a ground F1 per method.

## Corrections

- 2026-12-24: "obstacles only" was too wide: floor points pass the cut when the body pitches (table above).
- 2026-12-24: removed "~9Hz, ~5000 pts" and "~2700 pts" from the pipeline: no log was kept. In the ray-cast model at most 2,583 points are not floor (2,169 before the correction of 2026-12-31), so 2,700 kept points would include floor.
- 2026-12-24: the 6 KITTI scans are neighbours on one stretch of road, not six places.
- 2026-12-24: RANSAC ran 25-33 iterations per scan, not 1000; 1000 is the limit.
- 2026-12-24: plane tilt is 1.5-2.0 deg, not 1.6-2.0; the timed call also builds one label per point.
- 2026-12-31: the pitch table used wrong sizes for two objects, and a wrong height for one of them. The world file enlarges `wall_2` and the sphere and lifts the sphere in its `<state>` block, and the script had the values from before that. Kept points at 0-3 deg were 2,098 / 2,287 / 2,912 / 3,208 and are 2,507 / 2,715 / 3,310 / 3,607; floor points kept were 0 / 219 / 866 / 1,211 and are 0 / 212 / 866 / 1,204. The script now reads the sizes from the world file. The conclusion is the same.

## License

MIT, see LICENSE.
