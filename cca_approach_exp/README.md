# cca_approach_exp

# Unified-planner paper experiments (`cca_exp_node`)

One node runs all three experiments on saved, seeded queries, and one Python script turns the raw results into
summaries, LaTeX tables and figures. The original `cca_approach_exp_node` is unchanged.

| Mode | Experiment | Methods |
|---|---|---|
| `sample` | writes the query file | start configurations, pose goals (E1/E3), affordative post-grasp tasks (E2) |
| `pose_goal` | E1: pose-goal planning | CCA-Approach (LC-IK), 5 OMPL planners, `computeCartesianPath`, Pilz `LIN` |
| `full_sequence` | E2: approach + post-grasp | Unified (LC-IK); MoveIt approach + CCA post-grasp with projection (baseline) or LC-IK, per OMPL planner |
| `gamma` | E3: gamma sensitivity | CCA-Approach on the E1 goals, over `gamma_sweep` |

All settings are in `config/exp_common.yaml` (shared) and `config/exp_spot.yaml` / `config/exp_kinova.yaml`.

## What every method gets
* The same queries, read from the query file written by `sample` (fixed `seed`).
* The same start configuration, passed to MoveIt with `setStartState` and to CCA directly (no robot motion needed).
* The same validator: joint limits and self-collision in a MoveIt planning scene, on the path resampled to
  `validation_max_joint_step`.
* The same timer: wall clock around the planner call plus validation.
* The same path metrics: joint distance, EE position and rotation distance (EE lengths on the path resampled to
  `metric_max_joint_step`), maximum joint step, final pose error.

## E2 query generation (affordative tasks)
For each start: sample a grasp pose in the same box as the pose goals (theta_grasp = 0), find up to
`ik_solutions_per_grasp` distinct collision-free IK solutions, sample a random affordance near the grasp (rotation,
translation or screw; axis within `aff_location_min..max` of the grasp; goal within the configured ranges), and keep
the task only if the post-grasp motion succeeds (planned and validated) from at least one IK solution with either
solver. The query file records how many IK solutions worked with each solver.

## Run (per robot; example for the Kinova)
Start the robot's MoveIt (`move_group`) with fake hardware as for the original experiments, then:

```bash
ros2 launch cca_approach_exp cca_exp_kinova.launch.py mode:=sample
ros2 launch cca_approach_exp cca_exp_kinova.launch.py mode:=pose_goal
ros2 launch cca_approach_exp cca_exp_kinova.launch.py mode:=full_sequence
ros2 launch cca_approach_exp cca_exp_kinova.launch.py mode:=gamma
ros2 run cca_approach_exp analyze_experiments.py --results /tmp/cca_exp_results
```

For the Spot arm, use `cca_exp_spot.launch.py` after exporting `SPOT_ACCESSORIES="ARM"` and starting the offline state
publisher and `move_group` as described above.

Outputs in `output_dir` (default `/tmp/cca_exp_results`):
* `queries_<robot>.yaml`: the sampled queries.
* `pose_goal_<robot>.csv`, `full_sequence_<robot>.csv`, `gamma_<robot>.csv`: one row per query, method, planner and
  phase (`approach`, `post_grasp`, `full`), with success, failure cause (`plan_failed`, `path_incomplete`,
  `ik_nonconvergence`, `joint_limit`, `self_collision`, `not_attempted`), time and metrics.
* `analysis/`: summary CSVs, `table_pose_goal.tex`, `table_full_sequence.tex`, `fig_full_sequence_success.pdf`,
  `fig_gamma.pdf`.

## Before running
* `cca_planning_group` in the robot yaml must be one of `cca_planning_groups` in the robot's
  `cca_<robot>_description.yaml`.
* The node checks that MoveIt's FK of `ee_link` in `base_frame` matches the CCA screw model and stops if not. Both
  default to the CCA reference and tool frames.
* Pilz `LIN` needs the Pilz pipeline loaded in `move_group` (`pilz_industrial_motion_planner` with a
  `pilz_cartesian_limits.yaml`). If a robot's MoveIt config lacks it, set `run_pilz_lin: false` or add the pipeline.
* Set `projection_ik_max_itr` to the iteration budget used in [2] for the baseline, and state it in the paper.
* Run robots one after another, with the machine otherwise idle, for clean timings.
