# Sprint log

## Sprint 0: environment (2026-12-14)
- Installed: navigation2, nav2-bringup, slam-toolbox, ros-gz, xacro, teleop-twist-keyboard (apt, no errors).
- WSL memory cap 3 GB → 5 GB (`.wslconfig`), Gazebo renders on the RTX 2050 through Mesa d3d12.
- Checked: `ros2 pkg list` shows nav2/slam_toolbox/ros_gz/xacro; Gazebo 8.15.0 opens in WSLg; `free -h` 4.8 GiB.

## Sprint 1: robot and world
- New: `amr_description` (URDF/Xacro robot), `amr_sim` (warehouse world, bridge config, `sim.launch.py`).
- Checked: all topics publish (`/clock /cmd_vel /odom /tf /scan /imu /joint_states`), real-time factor ≈ 1.0,
  `/scan` ≈ 9.9 Hz, `/cmd_vel` drives the robot, TF `odom → base_footprint → base_link → lidar_link` correct.
- Outputs: `docs/sprint1_gazebo.png`, `docs/sprint1_rviz.png`.

## Sprint 2: SLAM mapping
- New: package `amr_nav` with `config/mapper_params.yaml` (slam_toolbox online async), `launch/mapping.launch.py`,
  `scripts/drive_route.py` (drives a 12-waypoint loop through every aisle using the SLAM pose),
  `tools/record_map_gif.py`, `tools/map_check.py`; `gui:=false` launch switch for headless runs.
- Fixed on the way (found by comparing `/odom` with Gazebo ground truth):
  - cylinder wheels touched the ground on their inner edge, so odometry under-counted turns by ~9 %
    (30° error per full turn). Sphere wheel collisions fixed it: 0.1° error per half turn.
  - casters raised 3 mm so the drive wheels carry the load; acceleration limit 1 m/s²; physics step 2 ms.
  - Still open: on straight runs the robot can drift 1–15° in yaw from wheel slip that odometry does not see.
    SLAM and AMCL correct this from the LiDAR, which is also what happens on a real robot.
- Result: route done in 282 s (12/12 waypoints, no safety stops). Map 20.2 × 14.2 m at 5 cm/pixel,
  closed walls, 4 shelf rows and 2 pillars, no doubled walls.
- Accuracy vs ground truth (`tools/map_check.py`): object centres mean error 9.9 cm, max 26.8 cm (one shelf row,
  along its length).
- PC load during the run: peak load 4.1 on 12 threads, ≥ 3.8 GB free in WSL, GPU ≤ 50 °C.
- Outputs: `src/amr_nav/maps/warehouse.{pgm,yaml}`, `docs/sprint2_map.png`, `docs/sprint2_mapping.gif` (145 frames).

## Sprint 3: Nav2 on the saved map
- New: `config/nav2_params.yaml` (Jazzy defaults; base frame `base_footprint`, 0.62 × 0.42 m footprint,
  inflation 0.55 m for 2 m aisles, AMCL laser range 12 m and start pose at spawn), `config/stations.yaml`
  (home, charging, loading, dropoff), `launch/navigation.launch.py`, `scripts/go_to.py` (CLI),
  `scripts/run_trials.py` (N goals, CSV of result/time/collision); chassis contact sensor on `/chassis_contacts`.
- Fixed on the way: the contact sensor topic must be set inside `<contact>`, not on the sensor;
  `BasicNavigator.waitUntilNav2Active()` re-publishes a zero initial pose, so `go_to.py` skips that step.
- Bumper self-check: 0 contacts while idle, contacts reported when reversing into the west wall.
- Result: all Nav2 lifecycle nodes active; `go_to.py loading` reached in 41.0 s;
  **10/10 goals reached, 0 collisions** (dropoff → charging → home → loading, repeated).
  Time per goal: mean 36.0 s, max 53.1 s (wall clock, real-time factor ≈ 1.0).
- Not checked: goals sent by clicking in RViz (needs a person at the screen); position error at the goal against
  ground truth (Nav2 counts a goal as reached within its 0.25 m tolerance, measured by AMCL).
- PC load: peak load 5.0 on 12 threads, ≥ 3.8 GB free in WSL, GPU ≤ 50 °C.
- Outputs: `docs/sprint3_trials.csv`.

## Sprint 4: robustness, obstacles not on the map
- New: `run_trials.py` also logs each trial's AMCL path (`*_paths.csv`); `tools/plot_paths.py` draws the paths and
  obstacles on the map and animates one trial as a GIF.
- First attempt (kept in `docs/sprint4_attempt1_offpath/`): two boxes placed next to the stations were never on the
  planned path, so that run proved nothing about avoidance. The path plot showed it; the boxes were moved.
- Final setup: three 0.5 × 0.5 × 1 m boxes spawned after the map was made, on the paths seen in attempt 1:
  middle of aisle y = +2.6 and y = −2.6 (world x = 0), and on the dropoff ↔ loading line (world 8.5, 0).
  10 goals: loading → dropoff → home, repeated, starting from home.

| Trial | Goal | Reached | Time (s) | Collision | What the path shows |
|---|---|---|---|---|---|
| 1 | loading | yes | 43.9 | no | swerves round the north-aisle box |
| 2 | dropoff | yes | 28.5 | no | bends round the east box |
| 3 | home | yes | 62.0 | no | meets the south-aisle box, backs off, goes round it |
| 4 | loading | yes | 41.6 | no | re-plans through the centre aisle (boxes now in the costmap) |
| 5 | dropoff | yes | 29.3 | no | bends round the east box |
| 6 | home | yes | 47.2 | no | centre aisle |
| 7 | loading | yes | 41.8 | no | centre aisle |
| 8 | dropoff | yes | 28.5 | no | bends round the east box |
| 9 | home | yes | 47.0 | no | centre aisle |
| 10 | loading | yes | 41.8 | no | centre aisle |

- Result: **10/10 reached, 0 collisions** (bumper sensor); 5 trials (1, 2, 3, 5, 8) met a box directly, the others re-planned around boxes already seen.
  Trial 3 was the slowest (62 s vs 47 s): the box was seen late in a 2 m aisle and the robot backed up first.
- Failures: none in this run. Limits: static boxes only; no moving people; one map, one robot.
- PC load: peak load 5.1 on 12 threads, ≥ 3.5 GB free in WSL, GPU ≤ 49 °C.
- Outputs: `docs/sprint4_trials.csv`, `docs/sprint4_trials_paths.csv`, `docs/sprint4_paths.png`,
  `docs/sprint4_avoidance.gif` (trial 1).

## Sprint 5: package (local only, nothing pushed)
- New: README (results table, architecture diagram, how to run, limits), MIT `LICENSE`, `.gitignore`,
  `.gitattributes` (LF line endings), local git repo on branch `main`, tag `v0.1.0`.
- Fresh-clone test in a separate workspace (`/tmp/fresh_ws`): clone → `colcon build` (3 packages, 5.9 s) →
  `navigation.launch.py` → 7/7 key topics up → `go_to.py dropoff` reached in 40.4 s.
- Not done (needs you): review the repo, create the private GitHub repo and push, add GitHub topics,
  record a screen video of the demo, then decide when it goes public.

## Sprint 6: open limits closed (ground truth, RViz goals, demo video)
- New: `run_trials.py` reads the robot's true pose from Gazebo (`gz model -m amr -p`) after each goal and logs
  the position and heading error. 10 goals (drop-off, charging, home, loading; one box in the north aisle):
  **10/10 reached, 0 collisions; position error mean 14.4 cm, max 19.9 cm; heading 12.3° mean, 14.1° max.**
  The heading error sits just under Nav2's default yaw tolerance (0.25 rad = 14.3°): the robot stops as soon as
  the goal checker accepts. Output: `docs/trials_truth.csv`.
- Bug fixed: `navigation.launch.py rviz:=true` never opened RViz. The sim include passed `rviz: false`, and that
  launch argument overwrote the outer one. Fix: the include sits in a scoped `GroupAction`.
- New `rviz/nav.rviz`: Nav2's default view with the robot model on, the whole map centred, side panels removed.
- RViz goal test: `/goal_pose` published like the RViz tool, then 4 goals set with real mouse clicks on the
  "Nav2 Goal" tool (xdotool). All reached; true error 25, 13, 14 and 6 cm.
- Demo video `docs/demo_rviz_nav2.mp4` (83 s): screen recorded with ffmpeg x11grab, clicks at real speed,
  driving sped up ×2–×7 and labelled. The route was changed so the robot never meets the box (first take: the
  robot hesitated at it in the narrow aisle).
- Problems met: Gazebo GUI crashes with Nav2 + RViz under WSL2 (`dxgkio_create_sync_object: Ioctl failed: -75`),
  so the video shows RViz only; full stack + recording reaches load 12–14 on 12 threads and RTF 0.25–1.0;
  x11grab dropped frames unevenly, so click times were found from the pressed toolbar button in the video.

## Sprint 7: C++ mission node
- New: `mission_executor` (C++, rclcpp + rclcpp_action). It takes a station list on `/mission`
  (`"loading dropoff home"`), sends one Nav2 `NavigateToPose` goal per station, retries a failed goal once,
  then skips it, and reports on `/mission_status`. An empty mission cancels; a new mission replaces the running one.
  Station table read from the same `config/stations.yaml` (yaml-cpp), so the Python tools are unchanged.
- Unit test `test/test_stations.cpp` (gtest): station file load, mission parsing, unknown station rejected. 3/3 pass.
- Sim test (headless, `use_sim_time:=true`): typo `kitchen` rejected; mission loading → dropoff → charging → home
  **4/4 reached** (41.0, 27.7, 52.1, 15.6 s sim time), back home 16 cm from the true spawn point; cancel mid-way
  works; replace mid-way (twice, with a typo sent during the run) ends at home 2 cm off.
- Bug fixed: replacing a mission first cancelled the old goal. Nav2 already pre-empts the old goal when the new
  one arrives, so the late cancel hit the new goal (it failed after 0.1 s). Now only an empty mission cancels.
- Problems met: a node left running from the first test answered `/mission` too, so two nodes fought over
  Nav2; the test script now kills it. Build with 1 worker: free memory stayed above 3.7 GB, load 3–8 on 12 threads.

## Sprint 8: fairer map accuracy check
- Question: is the 9.9 cm mean / 26.8 cm max object-centre error (sprint 2) a SLAM problem or a measuring problem?
- Found: `map_check.py` took each object's centre as the mean of its occupied cells. The LiDAR hits some faces
  and ends more densely than others, so the mean drifts toward them (shelf 4: 26.8 cm along its length).
- New in `tools/map_check.py`, same saved map, no re-mapping:
  - object centre = bounding-box centre: **mean 5.4 cm, max 6.6 cm** (was 9.9 / 26.8);
  - surface error = how far each occupied cell lies outside the true walls, shelves and pillars:
    **mean 1.7 cm, median 0.7 cm, 95 % ≤ 5.8 cm, max 10.8 cm; 100 % of 5478 cells within 2 cells (10 cm)**;
  - best rigid fit of the whole map: shift 0.8 cm in x, 5.7 cm in y, 0.00° rotation. The remaining error is one
    uniform offset of about one 5 cm cell, not distortion; it is the grid resolution.
- Not done: re-mapping at 2.5 cm. It could halve the grid error but would invalidate every navigation trial run
  on the current map, for no change in navigation (2 m aisles, 0.42 m robot).
