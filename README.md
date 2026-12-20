# ros2-slam-nav2-warehouse

**Personal re-implementation.** A small differential-drive robot, designed from scratch, maps a self-made
Gazebo warehouse with `slam_toolbox` and then navigates to named stations with Nav2.
This repository contains no files from any company or team project; every model, world and parameter
change here was written for this repo.

Stack: Ubuntu 24.04 (WSL2) · ROS 2 Jazzy · Gazebo Harmonic (gz-sim 8) · slam_toolbox · Nav2 (AMCL, NavFn, MPPI) · RViz 2

## Results (simulation, measured)

| Test | Result |
|---|---|
| Mapping drive (12 waypoints, every aisle) | done in 282 s, closed map 20.2 × 14.2 m at 5 cm |
| Map accuracy vs Gazebo ground truth | mapped walls/shelves: mean 1.7 cm from the true surface, 100 % of cells within 10 cm (2 cells); object centres mean 5.4 cm, max 6.6 cm (about one 5 cm map cell) |
| Navigation, 10 goals to named stations | **10/10 reached, 0 collisions**, mean 36 s per goal |
| 3 obstacles added after mapping, 10 goals | **10/10 reached, 0 collisions**, 5 direct encounters |
| Stop accuracy vs Gazebo ground truth, 10 goals | position error mean 14.4 cm, max 19.9 cm; heading 12.3° mean (Nav2 default tolerance 14.3°) |
| Goals set by clicking in RViz (Nav2 Goal tool) | 4/4 reached, recorded in the demo video |
| C++ mission node, 4-station mission | 4/4 reached; cancel and replace mid-mission work; gtest 3/3 |

Collisions are counted by a contact sensor on the chassis, not by eye. Details and every fix along the way are in
[docs/SPRINT_LOG.md](docs/SPRINT_LOG.md).

| Saved map | Paths around unmapped obstacles (red) |
|---|---|
| ![map](docs/sprint2_map.png) | ![paths](docs/sprint4_paths.png) |

Mapping: ![mapping](docs/sprint2_mapping.gif)  Avoidance (trial 1): ![avoidance](docs/sprint4_avoidance.gif)

Demo video (83 s, RViz, 4 goals clicked by hand, driving parts sped up): [docs/demo_rviz_nav2.mp4](docs/demo_rviz_nav2.mp4)

## Architecture

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Harmonic"]
    W[warehouse.sdf] --- R[amr robot<br/>diff drive, 2D LiDAR, IMU, bumper]
  end
  R <-->|ros_gz_bridge<br/>/cmd_vel /odom /tf /scan /imu /clock /chassis_contacts| B((ROS 2))
  B --> RSP[robot_state_publisher<br/>URDF/Xacro]
  B --> SLAM[slam_toolbox<br/>online async] -->|map.pgm/yaml| MAP[(maps/warehouse)]
  MAP --> NAV[Nav2: map_server, AMCL,<br/>NavFn planner, MPPI controller]
  NAV -->|/cmd_vel| B
  CLI[go_to.py station] -->|NavigateToPose| NAV
  MX[mission_executor C++<br/>/mission → /mission_status] -->|NavigateToPose| NAV
```

TF tree: `map → odom → base_footprint → base_link → {lidar_link, imu_link, wheels}`.
`map → odom` comes from slam_toolbox while mapping and from AMCL while navigating (never both).

## Packages

| Package | Content |
|---|---|
| `amr_description` | `urdf/amr.urdf.xacro`: 600×400×200 mm box chassis, 2 drive wheels (r = 80 mm, track 460 mm), 2 casters, 360-ray LiDAR (12 m, 10 Hz), IMU, chassis contact sensor. RViz config. |
| `amr_sim` | `worlds/warehouse.sdf` (20×14 m, 4 shelf rows with 2 m aisles, 2 pillars, 3 station zones), bridge config, `sim.launch.py`. |
| `amr_nav` | slam_toolbox and Nav2 parameters, saved map, `stations.yaml`, `mapping.launch.py`, `navigation.launch.py`, scripts `drive_route.py`, `go_to.py`, `run_trials.py` (logs ground-truth error), `rviz/nav.rviz`, C++ node `mission_executor` (station list → Nav2 goals, retry once, cancel/replace) with a gtest. |
| `tools/` | `record_map_gif.py` (map GIF), `map_check.py` (map vs world accuracy: surface distance and object centres), `plot_paths.py` (trial paths on the map). |

## How to run

```bash
# 1. dependencies (ROS 2 Jazzy already installed)
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-ros-gz ros-jazzy-xacro
# 2. build (the repo root is a colcon workspace)
git clone https://github.com/OussamaOmri/ros2-slam-nav2-warehouse.git ~/amr_ws && cd ~/amr_ws
colcon build --symlink-install && source install/setup.bash
# 3. simulation only (Gazebo + RViz)
ros2 launch amr_sim sim.launch.py
# 4. mapping: SLAM + automatic drive through every aisle, then save the map
ros2 launch amr_nav mapping.launch.py
ros2 run amr_nav drive_route.py --ros-args -p use_sim_time:=true
ros2 run nav2_map_server map_saver_cli -f src/amr_nav/maps/warehouse
# 5. navigation on the saved map, then send the robot to a station
ros2 launch amr_nav navigation.launch.py
ros2 run amr_nav go_to.py loading        # stations: home, charging, loading, dropoff
# 6. or run a whole mission with the C++ node
ros2 run amr_nav mission_executor --ros-args -p use_sim_time:=true
ros2 topic pub --once /mission std_msgs/msg/String "{data: 'loading dropoff home'}"
ros2 topic echo /mission_status        # an empty mission cancels, a new one replaces
# tests
colcon test --packages-select amr_nav && colcon test-result --verbose
```

Add `gui:=false rviz:=false` to any launch file to run headless.
On WSL2, set `GALLIUM_DRIVER=d3d12` (and `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` on laptops with two GPUs) so
Gazebo renders on the GPU instead of the CPU.

## Limits

- Simulation only: no real hardware, sensor noise is Gazebo's Gaussian model only.
- Odometry drifts 1–15° in yaw on straight runs (wheel slip in the physics engine); SLAM and AMCL correct it.
- "Reached" means Nav2's goal checker (0.25 m by AMCL); against ground truth the robot stops 14 cm off on average and up to 14° off in heading (default tolerances, not tuned).
- Obstacles are static boxes; no moving people, one robot, one map.
- Under WSL2 the Gazebo 3D window crashes when it runs together with Nav2 and RViz (GPU sync error), so the demo shows RViz only.
- Nav2 + Gazebo + RViz load a 12-thread laptop fully; the simulation then runs below real time (RTF 0.25–1.0).

## License

MIT, see [LICENSE](LICENSE).
