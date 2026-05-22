# Online Motion Planning - Instructions

## Workspace

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
```

## One-time virtual environment setup

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
python3 -m venv HOP_env
source HOP_env/bin/activate
python -m pip install --upgrade pip setuptools wheel
pip install torch stable-baselines3 gymnasium
touch HOP_env/COLCON_IGNORE
```

## Build full workspace

Use a clean shell (recommended) for full-workspace builds:

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Build only online_motion_planning

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
colcon build --packages-select online_motion_planning --symlink-install
source install/setup.bash
```

## Run simulation world

Terminal 1:

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot_simulation turtlebot_hoi_circuit1.launch.py
```

Other available worlds:

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot_simulation turtlebot_hoi_circuit2.launch.py
```

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch turtlebot_simulation turtlebot_hoi_circuit2_closemod.launch.py
```

Terminal 2 (planner + controller):

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch online_motion_planning online_motion_planning.launch.py mode:=sim
```

## Run real robot mode

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch online_motion_planning online_motion_planning.launch.py mode:=real
```

## Quick checks

Check Python environment:

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
which python
python -c "import torch, stable_baselines3, gymnasium; print('ML deps OK')"
```

Check launch argument:

```bash
cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch online_motion_planning online_motion_planning.launch.py --show-args
```

## Notes

- Keep `HOP_env/COLCON_IGNORE` so `colcon` does not traverse the virtual environment.
- In `control_node.py`, the SAC model is loaded, but action inference is currently commented out. The controller currently follows the classical `kv/kw` logic.

## Frontier exploration parameter notes

- `min_goal_distance_cells`: minimum robot-to-goal distance in cells.
- `goal_reached_distance_m`: goal reached distance threshold in meters.
- `free_threshold`: max occupancy value treated as free.
- `unknown_low`, `unknown_high`: occupancy range treated as unknown.
- `occupied_threshold`: min occupancy value treated as occupied.
- `goal_clearance_cells`: obstacle-free buffer around candidate goal.
- `border_margin_cells`: reject goals too close to map borders.
- `unknown_clearance_radius`: reject goals near unknown cells.
- `inward_goal_offset_cells`: shift selected frontier goal inward.
- `active_goal_world`: active goal in world coordinates.
- `active_goal_cell`: active goal in grid coordinates.
- `active_goal_time`: timestamp when active goal was issued.
- `goal_timeout_sec`: timeout before abandoning active goal.
- `goal_start_robot_xy`: robot start position for progress check.
- `progress_check_sec`: interval for progress evaluation.
- `min_progress_m`: minimum required progress over interval.
- `goal_blacklist`: temporarily blocked failed goal cells.
- `blacklist_duration_sec`: blacklist duration.
- `blacklist_radius_cells`: blocked radius around failed goals.














cd /home/elchina/Documents/Exploration-with-Deep-Reinforcement-Learning-motion-planner
pwd
source HOP_env/bin/activate
source /opt/ros/jazzy/setup.bash
colcon build --packages-select online_motion_planning --symlink-install
source install/setup.bash
ros2 pkg prefix online_motion_planning
ros2 launch online_motion_planning online_motion_planning.launch.py mode:=real