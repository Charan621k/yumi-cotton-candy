# amcl_eval: Task 2, AMCL part (ROS 2 Humble, TurtleBot3, Nav2)

Covers slides 15–17 for the AMCL side:
- Nav2 on a **predefined map**
- **AMCL** configured with fixed, documented parameters
- the **same Nav2 goals** in every trial (`config/goals.yaml`, shared with the EKF person)
- all five **slide-17 metrics**, measured against Gazebo ground truth over **3 trials**

The reactive behaviour (stop/turn, re-plan) is another person's part. It runs on top of this same mission.

## Contents

| File | Purpose |
|---|---|
| `config/amcl_params.yaml` | AMCL block for the Nav2 params file, every value explained |
| `config/goals.yaml` | The fixed mission: start pose, 4 goals, timeout, 20 s stationary hold |
| `pose_logger` | Records estimate + covariance + Gazebo ground truth to CSV (AMCL **or** EKF) |
| `send_goals` | Sends the mission through Nav2, logs success/time/recoveries per goal |
| `analyze` | Computes the metrics, writes tables and 3 plots |

## 0. One-time setup

```bash
sudo apt install ros-humble-turtlebot3* ros-humble-navigation2 ros-humble-nav2-bringup \
                 ros-humble-nav2-simple-commander ros-humble-gazebo-ros-pkgs
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc     # use the model your group agreed on
mkdir -p ~/task2_ws/src && cp -r amcl_eval ~/task2_ws/src/
cd ~/task2_ws && colcon build --packages-select amcl_eval && source install/setup.bash
```

## 1. Predefined map (once; skip if Person 1 already made it)

Build the map **from the default spawn pose**. The analysis relies on map origin = spawn.

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py                     # terminal 1
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True # terminal 2
ros2 run turtlebot3_teleop teleop_keyboard                                    # terminal 3, drive around
ros2 run nav2_map_server map_saver_cli -f ~/task2_map                         # terminal 4, when done
```

## 2. Nav2 params with this AMCL block

```bash
cp $(ros2 pkg prefix turtlebot3_navigation2)/share/turtlebot3_navigation2/param/$TURTLEBOT3_MODEL.yaml \
   ~/task2_nav2_params.yaml
```
Open `~/task2_nav2_params.yaml` and replace its whole `amcl:` block with the one in
`config/amcl_params.yaml`. Keep everything else unchanged. The EKF person should use the
**same file**, so only the localiser differs between the two runs.

## 3. Check ground truth exists (do this first)

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 topic list | grep model_states        # must show /gazebo/model_states
```
If it's missing, the world file lacks the `gazebo_ros_state` plugin. Add this inside `<world>` of
`turtlebot3_world.world` (copy the world into your own package rather than editing the system file):
```xml
<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
  <ros><namespace>/gazebo</namespace></ros>
  <update_rate>50.0</update_rate>
</plugin>
```

## 4. One trial (repeat for trial 2 and 3)

Restart Gazebo for every trial, so each one starts from identical conditions.

```bash
# T1: simulation
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# T2: Nav2 + AMCL on the saved map
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True \
     map:=$HOME/task2_map.yaml params_file:=$HOME/task2_nav2_params.yaml
# T3: logger (start BEFORE the goals)
ros2 run amcl_eval pose_logger --ros-args -p method:=amcl -p trial:=1 -p use_sim_time:=true
# T4: mission
ros2 run amcl_eval send_goals --ros-args -p method:=amcl -p trial:=1 -p use_sim_time:=true
```
When T4 prints `Done`, stop T3 with Ctrl+C. Files appear in `~/task2_results/`.

Before trial 1, check the goals in RViz: the four stars must be in free space. If not, edit
`config/goals.yaml` (use the "Publish Point" tool and `ros2 topic echo /clicked_point`) and rebuild.

## 5. Results

```bash
ros2 run amcl_eval analyze                 # add --spawn X Y YAW if your robot spawns elsewhere
```
Output in `~/task2_results/`:
- `metrics_per_trial.csv`, `metrics_summary.csv` (AMCL and EKF side by side, once both exist)
- `pose_error.png`, `trajectories.png`, `pose_variance.png`

| Slide-17 metric | Column(s) |
|---|---|
| Pose accuracy | `pos_rmse_cm`, `pos_max_cm`, `pos_final_cm`, `yaw_rmse_deg` |
| Pose variance | `std_x_cm`, `std_y_cm`, `std_yaw_deg` (from covariance diagonal) |
| Path deviation | `path_dev_mean_cm`, `path_dev_max_cm`, `path_len_diff_pct`, plus `trajectories.png` |
| Stability | `still_jitter_mm`, `still_std_xy_cm` (while stationary at HOME) |
| Goal success rate | `goal_success_rate_pct` (over 3 trials × 4 goals), `mean_goal_time_s` |

## For the EKF person

Same goals file, same params file (with AMCL replaced by `robot_localization` and a static `map → odom`), and:
```bash
ros2 run amcl_eval pose_logger --ros-args -p method:=ekf -p trial:=1 -p use_sim_time:=true
ros2 run amcl_eval send_goals  --ros-args -p method:=ekf -p trial:=1 -p use_sim_time:=true
```
`analyze` then compares both automatically.

## Known limits

- The frame alignment assumes map and odom start at the spawn pose. `analyze` warns if the error
  at t = 0 is above 5 cm, which means `--spawn` or the initial pose is wrong.
- The default goals are computed from the turtlebot3_world layout, not yet tested on your map. Verify them (step 4).
- "Stability" uses the stretches where the robot is truly still (ground-truth speed < 1 cm/s for ≥ 3 s).
