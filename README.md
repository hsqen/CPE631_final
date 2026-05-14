# EE631 Final Project: Socially-Aware Robot Navigation in a Dynamic Cafe Environment

**Author:** Shuangquan Hu
**Course:** EE631 Cooperating Autonomous Mobile Robots, Spring 2026
**Institution:** Stevens Institute of Technology
**Repository:** https://github.com/hsqen/CPE631_final

---

## 1. Project Summary

This project implements a complete robot motion planning and navigation system for an indoor cafe environment populated with dynamic pedestrian actors, built on ROS2 Jazzy and Gazebo Sim Harmonic.

To address the limitations of the standard Nav2 navigation stack in highly dynamic environments, we developed a **Social-Aware Potential Field (SAPF)** controller that combines Khatib's classical potential field method with Helbing's social force model. By explicitly modeling social distance using parameters drawn from Hall's proxemics literature, SAPF significantly outperforms default Nav2 in both efficiency and social comfort.

We additionally provide:
- A custom Python frontier-based exploration script for autonomous mapping.
- A critical bridge script that resolves an undocumented ROS2 Jazzy message-type incompatibility.
- A complete experimental evaluation suite with automated metrics logging.

### Key Performance Results

Twelve experimental runs across four conditions (3 runs each):

| Method | Time (s) | Path (m) | Encounters | Avg Min Dist (m) |
|--------|----------|----------|------------|------------------|
| Nav2 Static (baseline) | 470.7 | 15.88 | 1.3 | 4.80 |
| Nav2 Dynamic | 718.7 | 17.09 | 86 | 2.40 |
| **SAPF Social (ours)** | **207.4** | 20.26 | **15.3** | **3.00** |
| SAPF NoSocial (ablation) | 143.1 | 17.57 | 11.3 | 2.72 |

**SAPF achieves 3.5× faster traversal and 82% fewer pedestrian encounters than default Nav2, while maintaining a 25% larger average distance to humans.**

---

## 2. Repository Structure

```
ee631_final/
├── README.md                       (this file)
├── src/
│   └── cpe631_ros2/                (course-provided cafe environment)
├── scripts/
│   ├── auto_explore.py             (custom frontier exploration)
│   ├── twist_bridge.py             (Jazzy Twist/TwistStamped fix)
│   ├── social_navigator.py         (SAPF controller — main algorithm)
│   ├── metrics_recorder.py         (per-run performance logger)
│   └── plot_results.py             (generates comparison bar charts)
├── maps/
│   ├── cafe_map.pgm                (saved occupancy grid)
│   └── cafe_map.yaml
└── results/
    └── metrics.csv                 (raw experimental data, 12 rows)
```

---

## 3. Engineering Notes & Design Choices

### Custom Frontier Exploration (auto_explore.py)

We initially integrated the third-party `m-explore-ros2` package for autonomous mapping. While it functioned in early testing, the `humble` branch we required was no longer available on the upstream repository, and the `main` branch had build issues under ROS2 Jazzy.

To ensure a robust, self-contained submission, we authored a custom 150-line Python frontier exploration node (`scripts/auto_explore.py`). The algorithm reads the live occupancy grid from `/map`, identifies frontier cells (free cells adjacent to unknown cells) using `scipy.ndimage` morphological dilation, clusters them with connected-component labeling, and dispatches the centroid of the largest cluster as a `NavigateToPose` goal to Nav2. A blacklist mechanism prevents repeated retries on unreachable goals (e.g., blocked by moving pedestrians).

This implementation is inspired by Yamauchi's seminal 1997 paper [1] and integrates cleanly with our pipeline without third-party dependencies.

### ROS2 Jazzy Compatibility Fix (twist_bridge.py)

During Phase 3 navigation testing, we discovered that issuing a goal through RViz caused the Nav2 stack to produce velocity commands on `/cmd_vel`, but the robot did not move. Inspection with `ros2 topic info /cmd_vel --verbose` revealed:

- Nav2's `docking_server` and `collision_monitor` publish `geometry_msgs/Twist`.
- `ros_gz_bridge` in Jazzy subscribes to `/cmd_vel` as `geometry_msgs/TwistStamped`.

Because ROS2 silently allows multiple message types on the same topic and only delivers type-matching messages to subscribers, the bridge discarded all Twist messages. Our resolution is `twist_bridge.py`, a 32-line node that subscribes to `/cmd_vel` as Twist and republishes as TwistStamped on the same topic.

### DDS Workaround: CycloneDDS

The default FastDDS implementation in Jazzy exhibits a binary-incompatible ABI mismatch with the apt-installed `nav2_msgs`, causing `controller_server` to crash with an `undefined symbol: _ZN8eprosima7fastcdr3Cdr9serializeEj` error. We resolved this by switching the ROS Middleware to CycloneDDS (see Section 4).

---

## 4. Environment & Setup

### Prerequisites

- Ubuntu 24.04 LTS
- ROS2 Jazzy Jalisco (binary install from apt)
- Gazebo Sim Harmonic (8.x)

### Install Dependencies

```bash
sudo apt update && sudo apt install -y \
    ros-jazzy-slam-toolbox \
    ros-jazzy-nav2-bringup \
    ros-jazzy-navigation2 \
    ros-jazzy-turtlebot3 \
    ros-jazzy-turtlebot3-msgs \
    ros-jazzy-rmw-cyclonedds-cpp \
    python3-numpy python3-scipy python3-matplotlib
```

### Configure Environment Variables (CRITICAL)

Add these to your `~/.bashrc`:

```bash
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
source ~/.bashrc
```

The CycloneDDS export is required to avoid the FastDDS ABI mismatch described in Section 3.

### Build the Workspace

```bash
cd ~/ee631_final
colcon build --symlink-install
source install/setup.bash
```

---

## 5. How to Run the Experiments

### Phase 1: Autonomous Mapping (Static Environment)

We generate the occupancy grid map with pedestrians disabled to ensure a clean static map.

**Terminal 1** — Launch the cafe environment in mapping mode (no pedestrians):
```bash
ros2 launch cpe631_ros2 cafe.launch.py mapping:=true navigation:=true enable_peds:=false
```

Wait approximately 30 seconds for Gazebo, SLAM, and Nav2 to fully initialize.

**Terminal 2** — Run the Jazzy compatibility bridge (REQUIRED):
```bash
python3 ~/ee631_final/scripts/twist_bridge.py
```

**Terminal 3** — Run the custom frontier explorer:
```bash
python3 ~/ee631_final/scripts/auto_explore.py
```

The robot will autonomously explore the cafe. When the script reports "No more frontiers found" (typically after 5–15 minutes), save the map:

```bash
cd ~/ee631_final/maps
ros2 run nav2_map_server map_saver_cli -f cafe_map
```

Before proceeding to Phase 2, cleanly terminate all processes:

```bash
pkill -9 -f "gazebo|gz_sim|slam|nav2|auto_explore|twist_bridge"
sleep 3
```

### Phase 2: Dynamic Navigation Experiments

Four experimental conditions are evaluated, each repeated 3 times.

#### Experiment A: Nav2 (Static or Dynamic)

**Terminal 1** — Launch the environment. For Exp-1 (static baseline) use `enable_peds:=false`; for Exp-2 (dynamic) use `enable_peds:=true`:
```bash
ros2 launch cpe631_ros2 cafe.launch.py \
    navigation:=true \
    map_file:=$HOME/ee631_final/maps/cafe_map.yaml \
    enable_peds:=true
```

**Terminal 2** — Compatibility bridge (REQUIRED):
```bash
python3 ~/ee631_final/scripts/twist_bridge.py
```

**(Optional) Terminal 3** — Tune velocity for fairer comparison:
```bash
ros2 param set /controller_server FollowPath.max_vel_x 0.5
ros2 param set /controller_server FollowPath.max_speed_xy 0.5
ros2 param set /controller_server FollowPath.max_vel_theta 2.0
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.25
ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius 0.20
```

**Terminal 4** — Start performance logging:
```bash
python3 ~/ee631_final/scripts/metrics_recorder.py --run-id nav2_dynamic_1
```

Then in RViz:
1. Click **"2D Pose Estimate"** and place the arrow at the robot's actual location.
2. Click **"2D Goal Pose"** and draw an arrow at the goal location.

When the robot reaches the goal, press **Ctrl+C** in Terminal 4 to save metrics.

#### Experiment B: SAPF Controller (Social or NoSocial)

**Terminal 1** — Launch the simulator only (no Nav2):
```bash
ros2 launch cpe631_ros2 cafe.launch.py enable_peds:=true
```

**Terminal 2** — Run SAPF controller:
```bash
# Social mode (main algorithm, Exp-3)
python3 ~/ee631_final/scripts/social_navigator.py

# OR no-social mode (ablation, Exp-4)
python3 ~/ee631_final/scripts/social_navigator.py --no-social
```

**Terminal 3** — Performance logging:
```bash
python3 ~/ee631_final/scripts/metrics_recorder.py --run-id sapf_social_dynamic_1
```

**Terminal 4** — Send goal (SAPF uses `odom` frame, not `map` frame):
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'odom'}, pose: {position: {x: 10.0, y: 5.0, z: 0.0}, orientation: {z: 0.707, w: 0.707}}}"
```

When the robot reaches the goal, press **Ctrl+C** in Terminal 3 to save metrics.

### Important: Frame Differences

| Controller | Frame | Goal Format |
|------------|-------|-------------|
| Nav2 (Exp-1, Exp-2) | `map` | RViz 2D Goal Pose at e.g. `(-5, 6)` |
| SAPF (Exp-3, Exp-4) | `odom` | Command-line goal at e.g. `(10, 5)` |

Nav2 requires the saved map + AMCL localization, hence uses `map` frame. SAPF runs without map_server and uses the robot's odometry frame, which starts at `(0, 0)` whenever the simulation is restarted.

---

## 6. Generating Result Plots

After completing all 12 runs (run_ids: `nav2_static_1/2/3`, `nav2_dynamic_1/2/3`, `sapf_social_dynamic_1/2/3`, `sapf_nosocial_dynamic_1/2/3`):

```bash
python3 ~/ee631_final/scripts/plot_results.py
```

This produces five PNG bar charts in `~/ee631_final/report/figures/`:
- `figure_duration.png`
- `figure_path.png`
- `figure_encounters.png`
- `figure_avg_dist.png`
- `figure_comparison_all.png` (combined 2×2 figure)

---

## 7. Reproducing Our Results

For exact reproduction of the numbers reported above:

1. Place the robot at its default spawn pose in Gazebo (no manual repositioning).
2. For Nav2 experiments: set the initial pose in RViz at the spawned location, then send a 2D Goal Pose to the same approximate destination across all runs.
3. For SAPF experiments: restart the simulation between runs so the robot respawns at `(0, 0)` in odom, then send the goal `(10, 5)` in odom frame.
4. Each experiment is repeated 3 times to average over pedestrian-trajectory variability.

The raw per-run CSV is provided in `results/metrics.csv` for verification.

---

## 8. Known Issues and Limitations

- The pedestrian detector is geometry-based (LiDAR cluster width 0.10–0.55 m). It occasionally misclassifies chair legs as humans.
- The SAPF controller is purely reactive (no trajectory prediction). Pedestrians walking directly toward the robot can still produce close encounters (0.30–0.38 m closest distance).
- The closest-distance metric is similar across all methods because of the above limitation.
- See the Final Report for a full discussion of these issues.

---

## 9. References

[1] B. Yamauchi, "A frontier-based approach for autonomous exploration," in *Proc. IEEE Int. Symp. CIRA*, 1997.

[2] O. Khatib, "Real-time obstacle avoidance for manipulators and mobile robots," *Int. J. Robot. Res.*, 5(1), 1986.

[3] D. Helbing and P. Molnár, "Social force model for pedestrian dynamics," *Phys. Rev. E*, 51(5), 1995.

[4] E. T. Hall, *The Hidden Dimension*, Doubleday, 1966.

[5] S. Macenski et al., "The Marathon 2: A navigation system," in *Proc. IROS*, 2020.

Full reference list is in the final report PDF.
