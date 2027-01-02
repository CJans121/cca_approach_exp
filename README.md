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
