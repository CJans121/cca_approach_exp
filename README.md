The `cca_approach_exp` package provides launch files and nodes to evaluate and compare the Closed-Chain Affordance (CCA) planner against standard MoveIt planning. It includes configurations for both the Boston Dynamics Spot robot with an arm and the Kinova Gen3 7DoF robot.

# Usage for Spot

## 🦿 1. Launch the Offline State Publisher

```bash
ros2 launch spot_description offline_state_publisher.launch.py configuration:='unstowed' has_arm:=True kinematic_model:="mobile_manipulation"
```

This launches:
- The `robot_state_publisher` for TF broadcasting  
- The `joint_state_publisher` to publish current joint states  
- A Spot model in the **unstowed** configuration, with the arm enabled

---

## ⚙️ 2. Set the Accessory Configuration

In all of the following shells, export the `SPOT_ACCESSORIES` environment variable.  
The `xacro` arguments for the robot description are derived from this variable.

```bash
export SPOT_ACCESSORIES="ARM"
```

---

## 🧠 3. Launch the Move Group Server

Start the Move Group server, which provides the planning and execution interface:

```bash
ros2 launch spot_moveit_config move_group.launch.py kinematic_model:="mobile_manipulation"
```

---

## 👁️ 4. Launch CCA Validation and Visualization Server

The launch file in the next step opens RViz and starts this server by default. Both are only needed to look at the robot and,
when `VISUALIZE` is `true` in `cca_approach_exp_node.cpp`, at the planned trajectories; the node plans with and validates all
planners in its own process. Pass `rviz:=false` to start the experiment node alone, e.g. when timing the planners.

---

## 🧩 5. Launch the Move Group Interface and CCA Planner Comparison

Finally, launch the node that performs sampled task planning through the Move Group interface, enabling direct comparison with the Closed-Chain Affordance (CCA) planner.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py
```

To plan for the body and the arm together (`spot_body_arm`: body x, y and yaw on the ground, and the six arm joints), use the following launch file
instead, with the same programs running. Its planning group is defined there, so `spot_moveit_config` stays as it is.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot_body_arm.launch.py
```

# Usage for Kinova

## 🦿 1. Launch the mock Kinova driver. This assumes you have installed the moveit config package from [here](https://github.com/Kinovarobotics/ros2_kortex) or as standard ROS binaries.

```bash
ros2 launch kinova_gen3_7dof_robotiq_2f_85_moveit_config robot.launch.py \
  robot_ip:=yyy.yyy.yyy.yyy \
  use_fake_hardware:=true
```

This launches:
- The `robot_state_publisher` for TF broadcasting  
- The `joint_state_publisher` to publish current joint states  
- The `move_group` server for planning and execution

Alternatively, to plan offline without the driver or its controllers, from a named configuration in the MoveIt config
(`Home`, `Retract` or `Vertical`):

```bash
ros2 launch cca_approach_exp offline_state_publisher_kinova_gen3_7dof.launch.py configuration:=Home
ros2 launch kinova_gen3_7dof_robotiq_2f_85_moveit_config move_group.launch.py
```

If launching fails with `Invalid parameter "isaac_joint_commands"`, the binary `robotiq_description` is too old; build
that package from [the source pinned by ros2_kortex](https://github.com/aalmrad/ros2_robotiq_gripper).

---

## 👁️ 4. Launch CCA Validation and Visualization Server

The launch file in the next step opens RViz and starts this server by default. Both are only needed to look at the robot and,
when `VISUALIZE` is `true` in `cca_approach_exp_node.cpp`, at the planned trajectories; the node plans with and validates all
planners in its own process. Pass `rviz:=false` to start the experiment node alone, e.g. when timing the planners.

---

## 🧩 5. Launch the Move Group Interface and CCA Planner Comparison

Finally, launch the node that performs sampled task planning through the Move Group interface, enabling direct comparison with the Closed-Chain Affordance (CCA) planner.

```bash
ros2 launch cca_approach_exp cca_approach_exp_kinova_gen3_7dof.launch.py
```

# 🚀 The Whole Study on a Fresh Machine

One script runs everything: E1 (`pose_goal`), E2 (`full_sequence`), the gamma study and the unrestricted run for all three robots, one
robot and one run at a time, then the timings of the real-robot tasks, and finally the analysis. The tables and figures in
`cca_approach_exp/data/revision/analysis/` are the end product. The query files are in the repository; nothing is sampled.

### 1. Install

ROS 2 Humble with MoveIt, and on Ubuntu:

```bash
sudo apt install ros-humble-moveit ros-humble-moveit-visual-tools ros-humble-pilz-industrial-motion-planner ros-humble-behaviortree-cpp \
  ros-humble-joint-state-publisher python3-pandas python3-matplotlib
# Kinova Gen3, for planning only; the driver is not needed
sudo apt install ros-humble-kinova-gen3-7dof-robotiq-2f-85-moveit-config ros-humble-kortex-description ros-humble-robotiq-description
```

If the Kinova launch files fail with `Invalid parameter "isaac_joint_commands"`, see the note on `robotiq_description` above.

### 2. Build, in this order and always as Release

1. The CCA library, branch `loop-closure-ik-additive` of `CJans121/closed-chain-affordance` (used so far: `ef16157`): build and install `affordance_util`, then
   `cc_affordance_planner`, as in its README.
2. `~/ws_cca_ros`: `CJans121/closed-chain-affordance-ros`, branch `devel`.
3. `~/ws_spot`: this repository (branch `experiment-rebuild`), `closed-chain-affordance-spot`, `closed-chain-affordance-kinova-gen3-7dof` (its node must use `get_node()` to build
   with the current `cca_ros`), `spot_ros` (for `spot_description`) and `spot_manipulation` (for `spot_moveit_config`).

```bash
source /opt/ros/humble/setup.bash
cd ~/ws_cca_ros && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash
cd ~/ws_spot && colcon build --packages-up-to cca_approach_exp cca_approach_demo cca_spot cca_kinova_gen3_7dof spot_description spot_moveit_config \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

If `move_group` crashes on macOS while loading the depth camera updaters, rename `spot_moveit_config/config/sensors_3d.yaml`, rebuild that package, and do not commit that.

### 3. Run

Source in this order, in the shell that runs the script. Close other programs, and plug in a laptop.

```bash
source /opt/ros/humble/setup.bash
source ~/ws_cca_ros/install/setup.bash
source ~/ws_spot/install/setup.bash
cd ~/ws_spot/src/cca_approach_exp

python3 cca_approach_exp/scripts/run_study.py --max-queries 3   # test: 3 queries per run, leaves data/revision alone

# Linux: keep the machine awake with systemd-inhibit
systemd-inhibit --what=idle:sleep python3 cca_approach_exp/scripts/run_study.py
# macOS: the script starts caffeinate itself. Do not wrap it in caffeinate, which would drop the library paths of the workspaces
python3 cca_approach_exp/scripts/run_study.py
```

The script starts and stops the joint states, `move_group` and the servers by itself, so nothing else has to be launched.

| Option | Effect |
|---|---|
| `--robots spot_arm kinova spot_body_arm` | Only these robots |
| `--experiments pose_goal full_sequence gamma unrestricted real_tasks` | Only these. `real_tasks` needs `spot_arm` among the robots |
| `--skip-star-planners` | Leaves out RRTstar and PRMstar for all robots |
| `--max-queries N` | Only the first N queries, for a test. The results go to `output/` in the log directory |
| `--output-dir`, `--log-dir`, `--ros-domain-id` | Other locations, and another ROS domain than 87 |

**Time:** about 4.5 hours on an Apple M5 Max, roughly 1.5 hours per robot, almost all of it in RRTstar and PRMstar, which take 5 s each per query on any machine.
With `--skip-star-planners` about 50 minutes, most of it the gamma study of the projection solver. This is added up from separate full runs on
that machine; on a slower one, expect mainly the part without RRTstar and PRMstar to grow.

**Progress and failures:** `~/cca_study_logs/<date and time>/progress.log`, next to one log per program. If a run crashes, hangs (15 minutes without output) or
does not write a result for every query, the script stops with a line `STOPPED: ...` that names the log to look at. The results are
copied to `data/revision` only after all runs have succeeded; until then they are in `results/` of the log directory. To go on after a failure, run
the missing robots or experiments with the options above and copy the earlier `results/` to `data/revision` as well, then run the analysis (see
*Tables and Figures*). The analysis always covers all robots that have results in the output directory. The conditions of the
run are in `run_info.txt`; update `data/revision/README.md` by hand.

# 🎯 Starts, Goals and Tasks

The starts, goals and affordative tasks of every run come from a query file, `cca_approach_exp/queries/queries_<robot>.yaml`, so all
methods and reruns get the same ones. It has 150 independent queries, each with its own start, one goal (for `pose_goal` and `gamma`)
and one task (for `full_sequence`). One launch runs them all; the joint states published by the robot are not used.
Results go to `/tmp/planner_metrics_<experiment>_<robot>.csv`, or `<experiment>_unrestricted` for unrestricted queries. `queries_<robot>_unrestricted.yaml` was sampled without the
start and goal criteria; select it with `query_file:=<path>`.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py experiment:=pose_goal
```

`skip_star_planners:=true` leaves out RRTstar and PRMstar, which always use the full planning time of 5 s. `experiment` sets the planners:
- `pose_goal` (default): CCA with LC-IK at gamma = 1, RRT, RRTstar, RRTConnect, PRM, PRMstar,
  `computeCartesianPath` (`CartesianPath` in the results) and Pilz LIN (`LIN`).
- `gamma`: CCA with LC-IK and with projection, each at seven gammas.
- `full_sequence`: approach and post-grasp motion of the affordative tasks, with CCA and LC-IK for both (`Unified`), and
  with each OMPL planner, `CartesianPath` and `LIN` for the approach and CCA for the post-grasp motion, using projection (`MoveIt+CCA_PROJ`) or LC-IK
  (`MoveIt+CCA_LC`) from the same approach path. The CSV has one row per task, method, approach planner and phase
  (`approach`, `post_grasp`, `full`). `failure` is `no_path` (none or incomplete), `invalid_path` (joint limits or
  collision) or `not_attempted` (the approach failed).

The planning times of the five real-robot tasks are separate from these experiments. With the offline Spot state publisher running:

```bash
ros2 launch cca_approach_demo exp_planning_times.launch.py
```

A task is a grasp pose and an affordance (rotation, translation or screw) to move along after the grasp, for the
`full_sequence` experiment. The three types take turns, so there are 50 of each. Tasks are kept only if the post-grasp motion succeeds from at least one IK
solution at the grasp, with LC-IK or with projection.

To sample a new query file (seed, criteria and affordance ranges are set at the top of `cca_approach_exp_node.cpp`),
start the robot's state publisher and move group as above and run the following. The published state provides the joints
outside of the arm. This takes several minutes, mostly for the tasks. Launch files use the installed copy, so rebuild after replacing the one in `queries/`.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py sample_to:=/tmp/queries_spot.yaml # sample_unrestricted:=true to leave out the criteria and tasks
```

# 📊 Tables and Figures

Copy the detailed CSVs (`planner_metrics_<experiment>_<robot>.csv`) to `cca_approach_exp/data/revision/` and run the
following, which needs pandas and matplotlib. LaTeX tables, figures and summary CSVs go to `data/revision/analysis/`.

```bash
python cca_approach_exp/data/analyze_results.py # optional arguments: data directory, output directory
python cca_approach_exp/data/analyze_results.py --robots spot_arm kinova # only these robots in the tables and figures
```

The robots are `spot_arm`, `kinova` and `spot_body_arm`, by default all. In file names, the Spot arm is `spot`. Robots can have different planners.

It also makes the gamma plots, with `data/approach_gamma/plot_approach_gamma_sensitivity.py`.

# 🧮 Other Notes

- **IK Solver Configuration:**  
  The inverse kinematics solver settings (solver type, tolerances, etc.) are specified in the `kinematics.yaml` file within the MoveIt config package.
- **Running Trials:**  
  When running long trials, set VISUALIZATION to `false` in the `cca_approach_exp_node.cpp` to disable RViz visualization for improved performance. Also launch with `rviz:=false` so that nothing else uses the CPU.
- **Start Configurations:** See *Starts, Goals and Tasks*.
