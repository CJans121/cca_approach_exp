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

Optional: only needed when `VISUALIZE` is `true` in `cca_approach_exp_node.cpp`, since the node plans with and validates
all planners in its own process. To visualize the robot and planned trajectories in RViz:

```bash
ros2 launch cca_approach_exp cca_approach_exp_viz_spot.launch.py
```

---

## 🧩 5. Launch the Move Group Interface and CCA Planner Comparison

Finally, launch the node that performs sampled task planning through the Move Group interface, enabling direct comparison with the Closed-Chain Affordance (CCA) planner.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py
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

Optional: only needed when `VISUALIZE` is `true` in `cca_approach_exp_node.cpp`, since the node plans with and validates
all planners in its own process. To visualize the robot and planned trajectories in RViz:

```bash
ros2 launch cca_kinova_gen3_7dof cca_kinova_gen3_7dof_val_and_viz.launch.py launch_rviz:=true
```

This should automatically open RViz with the MoveIt Motion Planning Plugin configured to interact with the running Move Group server.

---

## 🧩 5. Launch the Move Group Interface and CCA Planner Comparison

Finally, launch the node that performs sampled task planning through the Move Group interface, enabling direct comparison with the Closed-Chain Affordance (CCA) planner.

```bash
ros2 launch cca_approach_exp cca_approach_exp_kinova_gen3_7dof.launch.py
```

# 🎯 Starts, Goals and Tasks

The starts, goals and affordative tasks of every run come from a query file, `cca_approach_exp/queries/queries_<robot>.yaml`, so all
methods and reruns get the same ones. Each run uses one start; the joint states published by the robot are not used.
Results go to
`/tmp/planner_metrics_<experiment>_<robot>_<start>.csv`.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py experiment:=pose_goal start:=carry # first start in the file if not given
```

`experiment` sets the planners:
- `pose_goal` (default): CCA with LC-IK at gamma = 1, RRT, RRTstar, RRTConnect, PRM, PRMstar,
  `computeCartesianPath` (`CartesianPath` in the results) and Pilz LIN (`LIN`).
- `gamma`: CCA with LC-IK and with projection, each at seven gammas.
- `full_sequence`: approach and post-grasp motion of the affordative tasks, with CCA and LC-IK for both (`Unified`), and
  with each OMPL planner, `CartesianPath` and `LIN` for the approach and CCA for the post-grasp motion, using projection (`MoveIt+CCA_PROJ`) or LC-IK
  (`MoveIt+CCA_LC`) from the same approach path. The CSV has one row per task, method, approach planner and phase
  (`approach`, `post_grasp`, `full`). `failure` is `no_path` (none or incomplete), `invalid_path` (joint limits or
  collision) or `not_attempted` (the approach failed).

A task is a grasp pose and an affordance (rotation, translation or screw) to move along after the grasp, for the
`full_sequence` experiment. Tasks are kept only if the post-grasp motion succeeds from at least one IK
solution at the grasp, with LC-IK or with projection.

To sample a new query file (seed, criteria, affordance ranges and nominal postures are set at the top of `cca_approach_exp_node.cpp`),
start the robot's state publisher and move group as above and run the following. The published state provides the joints
outside of the arm. This takes several minutes, mostly for the tasks. Launch files use the installed copy, so rebuild after replacing the one in `queries/`.

```bash
ros2 launch cca_approach_exp cca_approach_exp_spot.launch.py sample_to:=/tmp/queries_spot.yaml
```

# 📊 Tables and Figures

Copy the detailed CSVs (`planner_metrics_<experiment>_<robot>_<start>.csv`) to `cca_approach_exp/data/revision/` and run the
following, which needs pandas and matplotlib. LaTeX tables, figures and summary CSVs go to `data/revision/analysis/`.

```bash
python cca_approach_exp/data/analyze_results.py # optional arguments: data directory, output directory
```

It also makes the gamma plots, with `data/approach_gamma/plot_approach_gamma_sensitivity.py`.

# 🧮 Other Notes

- **IK Solver Configuration:**  
  The inverse kinematics solver settings (solver type, tolerances, etc.) are specified in the `kinematics.yaml` file within the MoveIt config package.
- **Running Trials:**  
  When running long trials, set VISUALIZATION to `false` in the `cca_approach_exp_node.cpp` to disable RViz visualization for improved performance. Also launch the CCA validation and visualization server with `launch_rviz:=false` to avoid opening RViz.
- **Start Configurations:** See *Starts, Goals and Tasks*.
