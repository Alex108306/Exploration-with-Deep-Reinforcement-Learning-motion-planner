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

