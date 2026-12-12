# Jeff Navi Bot — Robot Navigation and Web-Based Inspection

**Simulation · ROS 2 Humble · Nav2 · TurtleBot3 · Gazebo Classic**

A browser-based workflow for configuring an inspection route, sending a simulated robot to each station, and reviewing ArUco results with camera evidence. Each run records both navigation progress and inspection findings, so a finished route can still report a missing or incorrect marker.

[中文说明](README.zh-CN.md) · [Inspection code](leap_inspection/) · [Experiment records](docs/evidence/inspection/results.json) · [System diagram (Chinese)](leap_inspection/architecture.html)

![Replay of a Gazebo inspection with completed stations and recorded camera evidence](docs/evidence/inspection/console-replay.png)

*Replay of the 20 November 2026 Gazebo run. Station A expected ID 5 and the camera read ID 6. Station B's sign was removed. The route finished with all three stations inspected.*

## Contributions and upstream components

I defined the inspection workflow and test cases, configured routes and expected marker IDs, and reviewed the Gazebo evidence. I used AI assistance to implement, test, and document the web console and ROS integration.

- **Project work** includes the JavaScript console, Python HTTP bridge, ordered station tasks, per-station scene controls, navigation-to-inspection coordination, timestamp and marker-size checks, and report export.
- **Upstream** TurtleBot3 and Gazebo provide the robot and simulation. Nav2 handles localization, path planning, and control. OpenCV provides ArUco detection. The project configures and integrates these components. It adds no new SLAM or planning algorithm.

## System and data flow

1. The browser sends start, cancel, and scene commands to the local Python server. It polls for task state and fetches map, camera, and evidence images.
2. The inspection node uses the Nav2 `NavigateToPose` action. After a navigation success, it waits for a pending sign change at that station and checks that fresh odometry shows the robot has settled.
3. The vision module accepts camera frames newer than the capture gate, filters detections by apparent marker size, and checks for stable IDs. The patrol advances after the station result is recorded.
4. The report keeps the outcome, timestamps, evidence image, scene events, and expected and observed IDs. A saved run can be exported as a single HTML replay.

## Reproduce a patrol

Use Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic 11, `colcon`, and an initialized `rosdep`. Create a separate workspace so that duplicate packages from a previous LEAP workspace are outside the build.

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-navigation2 \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-regulated-pure-pursuit-controller ros-humble-gazebo-ros-pkgs \
  python3-opencv python3-numpy python3-yaml
mkdir -p ~/jeff_inspection_ws/src
cd ~/jeff_inspection_ws/src
git clone https://github.com/coollooc3/Jeff_Navi_bot.git
cd ..
rosdep install --from-paths src/Jeff_Navi_bot/leap_nav_demo src/Jeff_Navi_bot/leap_patrol --ignore-src --rosdistro humble -r -y
colcon build --packages-select leap_nav_demo leap_patrol --symlink-install
python3 -c 'import cv2; assert hasattr(cv2, "aruco")'
```

Run this common setup in **both terminals**.

```bash
source /opt/ros/humble/setup.bash
source ~/jeff_inspection_ws/install/setup.bash
export ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
cd ~/jeff_inspection_ws/src/Jeff_Navi_bot/leap_inspection
```

In **terminal A**, generate the inspection world and the camera-equipped robot, then launch the simulation. Wait for `READY:`.

```bash
python3 patrol_scene.py "$HOME/leap_nav_data/inspection/assets" &&
ros2 run leap_nav_demo run_manual \
  --world "$HOME/leap_nav_data/inspection/assets/inspection.world" \
  --robot-sdf "$HOME/leap_nav_data/inspection/assets/burger_camera.sdf"
```

In **terminal B**, start the web console.

```bash
python3 console.py live "$HOME/leap_nav_data/inspection/console-runs"
```

Open [localhost:8780](http://127.0.0.1:8780/) on the Ubuntu machine running the console. When the header shows `仿真已就绪` (simulation ready), select `开始巡检` (start inspection). During travel, use `布置现场` (scene setup) to replace or hide a sign before its inspection starts. Select a station to see its evidence. Cancel a running patrol before shutting down the console and simulation.

To export a run without ROS, supply its report and the matching map. This requires Python and PyYAML.

```bash
python3 console.py replay /path/to/report.json --map /path/to/map.yaml --export-html replay.html
```

## Evidence and verification

| Recorded Gazebo scenario | Observed outcome |
| --- | --- |
| A → B → C with scene changes | `COMPLETED`, 3/3. A read 6 instead of 5. B produced valid frames with no marker after the sign was hidden. C matched 11. |
| Custom route C → B | `COMPLETED`, 2/2. C matched 11. B read 7 against the configured ID 9. |
| Unreachable goal at B | `FAILED` with Nav2 `ABORTED`, 1/3. The task stopped before inspecting B or proceeding to C. |

The [curated JSON](docs/evidence/inspection/results.json) preserves task and station results from these runs. A mismatch means a different ID was read. A missing marker means the camera supplied usable frames with no qualifying ID. The application has a separate result for no fresh camera data. A navigation abort is recorded at task level.

The release checkout passed **7 inspection and 20 patrol tests** using Python on Windows, including mocked navigation results and cancellation, timestamp gating, stopped-odometry checks, and route validation. Re-run from the repository root on Ubuntu:

```bash
python3 -m unittest discover -s leap_inspection
PYTHONPATH="$PWD/leap_patrol${PYTHONPATH:+:$PYTHONPATH}" python3 -m unittest discover -s leap_patrol/test
node --check leap_inspection/web/app.js
```

The screenshot was rendered from a historical Gazebo report on this checkout. The other historical runs are documented in the selected results. The Windows check could not run ROS-dependent operator tests because the ROS message packages were unavailable. No new end-to-end ROS/Gazebo trial was run for this release.

## Scope and credits

This is a controlled simulation with a fixed map, known station poses, and configurable signs. The evidence covers specific scenarios. Detection accuracy, hardware performance, and generalization to new sites were not measured.

[Chinese navigation, mapping, and MCAP guide](README.zh-CN.md) · [Upstream sources and import provenance](NOTICE.md) · [Component licenses](LICENSE)
