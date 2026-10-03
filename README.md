# Online Motion Planning

ROS 2 package for autonomous exploration with a global-local planner. The system combines:

- **Occupancy-grid mapping** from LiDAR
- **Frontier-based exploration** for global goal selection
- **RRT\*** path planning over an inflated map
- **SAC-based local planning** for velocity control
- **Simulation and real-robot launch profiles**

The package was developed for the **Hands-On Planning** project at Universitat de Girona.

## Authors

- **Huu Truong Giang Nguyen**
- **Elchin Aslanli**

Universitat de Girona, Hands-On Planning course.

## Demo Video

[![Watch the demo on YouTube](https://img.youtube.com/vi/5KxcCdxkTQc/hqdefault.jpg)](https://www.youtube.com/watch?v=5KxcCdxkTQc)

### Live real-robot run

TurtleBot 2 exploring the lab maze (left) while the occupancy map, frontiers and RRT\* path build up in RViz (right):

[![Live real-robot exploration](Result/Images/demo_preview.gif)](Result/Video/result.mp4)

Full-resolution recording: [`Result/Video/result.mp4`](Result/Video/result.mp4) (1080p, ~36 s).
Presentation slides: [`Result/Slide/planning.pdf`](Result/Slide/planning.pdf).

---

## System Overview

![Conceptual design](Result/Images/conceptual_design.png)

1. LiDAR scans are fused into an **occupancy grid map**.
2. **Frontier detection** finds free cells bordering unknown space; **frontier selection** picks the best safe goal.
3. **RRT\*** plans a collision-free path to that goal and outputs a list of waypoints `(x0, y0) … (x_goal, y_goal)`.
4. The **RL (SAC) local planner** takes the waypoints, LiDAR, odometry and IMU, and outputs control commands `(v, ω)`.

---

## Frontier-Based Exploration Algorithm

Each exploration cycle runs the following steps:

1. **System check** – map, odometry and the startup spin must be ready before any goal is chosen.
2. **Failure handling** – keep the current goal while the robot is progressing; reset it when reached, timed out or stuck. Unreachable or low-progress frontier clusters are blacklisted (unless only one cluster remains). If every option is blacklisted, retry once without blacklist filtering.
3. **Frontier extraction** – detect free cells next to unknown space, then keep only reachable frontier cells.
4. **Cluster evaluation** – group frontiers into clusters, compute each centroid, and score clusters by *information gain − distance + cluster size*.
5. **Safe goal generation** – pick a candidate from the best cluster, shift it inward toward free space, and validate clearance, map borders, distance to unknown cells and inflated-map safety.

---

## DRL Local Planner

### Network architecture

![TurtleBot2 SAC network architecture](Result/Images/sac_network_architecture.png)

- **LiDAR preprocessing** – a validity mask (`lidar ≥ 0 → 1`, else `0`) is concatenated with the clamped scan, giving a `(2·N_STACK, LIDAR_DIM)` tensor.
- **LiDAR CNN** – three `Conv1d` + ReLU layers (32 → 64 → 128 channels, kernels 7/5/5, stride 3), `AdaptiveMaxPool1d(1)`, flatten, and `Linear(128 → 64)` + ReLU.
- **Fusion** – the 64-d LiDAR feature is concatenated with the robot-state vector and fed to the SAC actor/critic.
- **Action** – continuous `[linear_vel, angular_vel]`.

### Reward design

$$
R_{total} = 5r_1 + 3r_2 + 0.5r_3 + 0.3r_4 + r_5 + 0.2r_6 + 0.02r_7 + 1.5r_8 + r_9 + r_{10}
$$

| # | Term | Definition |
|---|------|------------|
| r1 | Go-straight reward | $r_{straight} = \min(v_{lin}, 0)$ |
| r2 | Waypoint distance progress | $r_{dist} = d_{t-1} - d_t,\; d_t = \lVert p_t - w_{next} \rVert_2$ |
| r3 | Heading angle progress | $r_{angle} = \lvert\psi_{t-1}\rvert - \lvert\psi_t\rvert$ ($\psi_t$: angle to next waypoint) |
| r4 | Velocity smoothness penalty | $r_{smooth} = -(\lvert\Delta v_{lin}\rvert + \lvert\Delta\omega\rvert) - \mathbb{1}[\text{direction reversal}]$ |
| r5 | Collision penalty | $-500$ on collision, else $0$ |
| r6 | Obstacle proximity penalty | $-1/\min(\text{lidar})$ if $\min(\text{lidar}) < 1.0$ m, else $0$ |
| r7 | Path following reward | $r_{path} = -0.85\, d_\perp - 0.15\,\lvert\phi\rvert$ |
| r8 | Turn-or-drive behaviour | $0.4\lvert\omega\rvert - 0.8\lvert v_{lin}\rvert$ if $\lvert\psi\rvert > \pi/3$, else $0$ |
| r9 | Waypoint reaching bonus | $r_{wp} = 50 \cdot (k+1)/N$ |
| r10 | Final goal / timeout | $+500$ on goal, $-500$ on timeout |

$d_\perp$: perpendicular distance to the reference path segment; $\phi$: heading error relative to the path direction; $k$: current waypoint index; $N$: number of waypoints.

### Training environment

The policy was trained in a MuJoCo TurtleBot 2 environment with randomized obstacles and RRT\*-style waypoint paths:

<p align="center"><img src="Result/Images/mujoco_training_env.png" width="420" alt="MuJoCo training environment"></p>

### Training results

![SAC training curves](Result/Images/training_curves.png)

Over ~250k steps the goal-reached rate converges to ~1.0, the collision rate drops close to 0, the actor loss decreases steadily, and the mean episode reward rises from about −2500 to a positive plateau.

---

## Real-World Experiment

The full stack was deployed on a TurtleBot 2 in a maze built at Universitat de Girona:

![Real-world maze setup](Result/Images/real_world_setup.jpg)

See the [live run](#live-real-robot-run) above for the result.

---

## Conclusion and Future Work

The proposed global-local planner combines frontier-based exploration with a DRL local planner and runs on a real robot, showing that the system can select useful exploration goals and generate safe motion commands in real-world conditions.

**Future work:** a CI/CD-style learning loop in which the robot keeps learning from every real-world run, not only from simulation.

---

## Task Division

| Elchin Aslanli | Huu Truong Giang Nguyen |
|----------------|-------------------------|
| Frontier-based exploration | RL model training |
| Tests with pose controller | RRT\* planner |
| Integration of RL model on the real robot | Model tests in MuJoCo environment |

---

## Repository Context

This package is intended to be used inside a ROS 2 workspace:

```bash
<ros2_ws>/
├── online_motion_planning/
├── turtlebot_simulation/
├── Models/
└── ...
```

`online_motion_planning` depends on ROS 2, Python ML dependencies, and the simulation package when running Gazebo/TurtleBot worlds.

---

## Features

### Global exploration

The frontier exploration node detects free cells next to unknown space, clusters reachable frontiers, ranks candidate clusters, and publishes safe exploration goals.

Important behaviors:

- Checks map, odometry, and startup scan readiness
- Filters unreachable frontier cells
- Scores clusters using information gain and distance
- Shifts selected goals inward toward known free space
- Validates clearance, borders, unknown distance, and inflated-map safety
- Handles failures with timeout, progress checks, and temporary blacklisting

### Global path planning

`planning_node` subscribes to frontier goals and runs RRT\* on the inflated occupancy map. It publishes a smoothed waypoint path to `/planned_path`.

### Local control

`control_node` tracks the planned path and publishes `/turtlebot/cmd_vel`.

The controller supports:

- SAC policy inference with LiDAR and robot-state inputs
- Classical proportional waypoint tracking fallback
- Startup spin for initial map coverage
- Real-robot velocity smoothing
- Goal feedback to frontier exploration

---

## Requirements

### System

- Ubuntu Linux
- ROS 2 Jazzy
- `colcon`
- Python 3

### Python packages

Create a virtual environment and install:

- `torch`
- `stable-baselines3`
- `gymnasium`

---

## One-Time Python Environment Setup

Run from the workspace root:

```bash
cd <ros2_ws>

python3 -m venv HOP_env
source HOP_env/bin/activate

python -m pip install --upgrade pip setuptools wheel
pip install torch stable-baselines3 gymnasium

# Prevent colcon from scanning the virtual environment.
touch HOP_env/COLCON_IGNORE
```

---

## Build

### Build the full workspace

Use a clean shell:

```bash
cd <ros2_ws>
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install
source install/setup.bash
```

### Build only this package

```bash
cd <ros2_ws>
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash

colcon build --packages-select online_motion_planning --symlink-install
source install/setup.bash
```

---

## Run in Simulation

Open two terminals.

### Terminal 1: start a TurtleBot simulation world

```bash
cd <ros2_ws>
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch turtlebot_simulation turtlebot_hoi_circuit1.launch.py
```

Other available worlds:

```bash
ros2 launch turtlebot_simulation turtlebot_hoi_circuit2.launch.py
```

```bash
ros2 launch turtlebot_simulation turtlebot_hoi_circuit2_closemod.launch.py
```

### Terminal 2: start planner and controller

```bash
cd <ros2_ws>
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch online_motion_planning online_motion_planning.launch.py mode:=sim
```

This starts the online motion planning stack and RViz with the simulation configuration.

---

## Run on Real Robot

```bash
cd <ros2_ws>
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch online_motion_planning online_motion_planning.launch.py mode:=real
```

Real mode uses the real-robot RViz configuration and real-robot parameter branches in the nodes.

---

## Launch Arguments

The main launch file accepts:

```bash
mode:=sim
mode:=real
```

Check available arguments:

```bash
ros2 launch online_motion_planning online_motion_planning.launch.py --show-args
```

---

## Main Nodes

| Node | Executable | Purpose |
|------|------------|---------|
| Localization | `localization_node` | Publishes robot odometry |
| Mapping | `grid_mapping` | Builds and publishes occupancy grid map |
| Frontier exploration | `frontier_exploration` | Selects exploration goals |
| Planning | `planning_node` | Runs RRT\* and publishes waypoint path |
| Control | `control_node` | Tracks path and publishes velocity commands |
| RViz | `rviz2` | Visualization for sim/real profiles |

---

## Main Topics

| Topic | Description |
|-------|-------------|
| `/turtlebot/scan` | LiDAR scan input |
| `/turtlebot/odom` | Robot odometry |
| `/turtlebot/imu` | IMU input used by frontier exploration |
| `/projected_map` | Occupancy grid map from `grid_mapping` |
| `/inflated_map` | Inflated occupancy map from `planning_node` |
| `/goal_pose` | Frontier-selected exploration goal |
| `/planned_path` | RRT\* waypoint path |
| `/goal_feedback` | Goal/path status handshake |
| `/start_spin_up` | Startup spin state |
| `/controller/set_paused` | Controller pause/resume service |
| `/turtlebot/cmd_vel` | Final velocity command |

---

## SAC Model

The learned local planner uses a Stable-Baselines3 SAC policy with a custom LiDAR feature extractor.

The current code expects a trained model checkpoint under the workspace `Models/` directory. If you move the workspace, update `MODEL_PATH` in:

```text
online_motion_planning/online_motion_planning/control_node.py
```

For a cleaner public release, it is recommended to replace the hard-coded path with a ROS parameter or launch argument.

---

## Quick Checks

Check Python ML dependencies:

```bash
cd <ros2_ws>
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash

which python
python -c "import torch, stable_baselines3, gymnasium; print('ML deps OK')"
```

Check package installation:

```bash
ros2 pkg prefix online_motion_planning
```

List executables:

```bash
ros2 pkg executables online_motion_planning
```

---

## Frontier Exploration Parameters

Important parameters and internal state variables include:

- `min_goal_distance_cells`: minimum robot-to-goal distance
- `goal_reached_distance_m`: distance threshold for goal completion
- `free_threshold`: maximum occupancy value treated as free
- `unknown_low`, `unknown_high`: occupancy band treated as unknown
- `occupied_threshold`: minimum occupancy value treated as occupied
- `goal_clearance_cells`: obstacle-free buffer around goals
- `border_margin_cells`: rejects goals too close to map borders
- `unknown_clearance_radius`: rejects goals too close to unknown cells
- `inward_goal_offset_cells`: shifts frontier goals inward
- `goal_timeout_sec`: timeout before abandoning an active goal
- `progress_check_sec`: progress monitoring interval
- `min_progress_m`: minimum progress required
- `goal_blacklist`: temporarily blocked failed goals
- `blacklist_duration_sec`: blacklist lifetime
- `blacklist_radius_cells`: blacklist radius around failed goals

---

## Project Structure

```text
online_motion_planning/
├── launch/
│   └── online_motion_planning.launch.py
├── online_motion_planning/
│   ├── control_node.py
│   ├── control_tb.py
│   ├── frontier_exploration_node.py
│   ├── grid_mapping.py
│   ├── localization_node.py
│   ├── planning_node.py
│   ├── RRT_star_algorithm.py
│   └── ...
├── rviz/
│   ├── rviz_HOP_sim.rviz
│   └── rviz_HOP_real.rviz
├── Models/
│   └── sac_turtlebot2_real_robot_ver_9.zip
├── Result/
│   ├── Images/      # figures used in this README
│   ├── Slide/       # presentation slides (planning.pdf)
│   └── Video/       # live real-robot recording (result.mp4)
├── test/
├── package.xml
├── setup.py
└── README.md
```

---

## Troubleshooting

### `ModuleNotFoundError: torch` or `stable_baselines3`

Activate the virtual environment before launching:

```bash
source HOP_env/bin/activate
```

Then rebuild/source again if needed.

### `colcon` tries to build the virtual environment

Make sure this file exists:

```bash
touch HOP_env/COLCON_IGNORE
```

### Package not found after build

Source the workspace:

```bash
source install/setup.bash
```

### RViz configuration not found

Rebuild with `--symlink-install` and source the workspace:

```bash
colcon build --packages-select online_motion_planning --symlink-install
source install/setup.bash
```

### Real robot mode uses wrong frames or map orientation

Confirm that the launch argument is set:

```bash
ros2 launch online_motion_planning online_motion_planning.launch.py mode:=real
```

---

## License

Apache-2.0. See `LICENSE`.

