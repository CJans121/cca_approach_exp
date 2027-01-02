# Full runs, 2027-01-01 (second set, replaces the one of commit `fbbf8d1`)

- **Code:** commit `c9ab1a9`, CCA library `ef16157` (branch `loop-closure-ik-additive`), closed-chain-affordance-ros `7c83b11`.
- **Machine:** Apple M5 Max (18 cores), 48 GB RAM, macOS 27.2.1 (Darwin 27.2.0), on AC power.
- **Compiler:** clang 21.1.8 (arm64), `CMAKE_BUILD_TYPE=Release` (`-O3 -DNDEBUG`), also for the CCA packages.
- **Conditions:** one robot after the other (Spot, then Kinova), one launch per experiment, `rviz:=false`, an untimed warm-up call
  before each query. One-minute load average between experiments 1.2 to 3.7.
- **Pilz LIN** in E1 and E2 was rerun on the same day, after adding the waypoint check to its planning time (the commit that adds this line).
  Same conditions, load average 1.5 to 1.9. CCA and `computeCartesianPath` ran before it, as in the full runs, but were not kept;
  they were 1 to 6% faster than in the full runs. The unrestricted run was not repeated: its Pilz times do not include the check.
- **`Unified_free`** in E2 was rerun on the same day with 15 candidates instead of 8 (the commit that adds this line), without the MoveIt
  planners. Same conditions, load average 3.0 (Spot) and 2.3 (Kinova). First of two runs. The fixed grasp ran before it, as in the full runs, but was not kept.
- **`failure_causes_full_sequence_<robot>.csv`:** from that run. Why each failed task of Unified failed, one row per candidate grasp. `chosen` is
  1 for the fixed grasp and for the free grasp that was first. Joint values beyond a limit are in rad.
- **`spot_body_arm`** (Spot's body and arm): all runs on 2027-01-01 and 02 with the code of the commit that adds this line, without RRTstar and PRMstar, in the order E1,
  E2, gamma, unrestricted, one at a time. The gamma study was repeated after its first run crashed at goal 37, where projection returned a path with NaN joint
  values; the node now counts that as no path. The other runs had no such path, which would have crashed them as well.
- **Queries:** `queries/queries_<robot>.yaml`, 150 independent ones per robot, each with its own start, one goal and one task.
- **`planner_metrics_pose_goal_unrestricted_<robot>.csv`:** E1 without RRTstar and PRMstar on `queries/queries_<robot>_unrestricted.yaml` (150 start and goal pairs, only
  collision-free).
- **`real_tasks_times.csv`, `real_tasks_paths.csv`:** the five real-robot tasks of the paper, 20 trials each with projection and with LC-IK, at the
  settings of the draft, from `exp_planning_times` of `cca_approach_demo`. Nothing else running.
- **`trajectories_pose_goal_spot.csv`:** the solved trajectories of CCA and RRTConnect on the E1 queries, for the figure of the end-effector paths. The node now
  writes them with E1, outside of the timing; here they are from a separate run on the same day with only these two planners. CCA's are the
  ones of E1. RRTConnect is random, so its paths differ from those measured in E1. A rerun of E1 gives both from the same run.
- **`analysis/`:** all tables, figures and summaries, see below.
- **`diagnostics/`:** separate diagnostics, not part of the analysis and not regenerated with it. See its README.

## Regenerating the analysis

One command, from the root of the repository, makes everything in `analysis/` from the CSVs in this directory:

```bash
python cca_approach_exp/data/analyze_results.py
```

It needs Python 3 with numpy, pandas and matplotlib (used here: Python 3.14.10, numpy 2.5.5, pandas 3.1.2, matplotlib 3.11.2). Other directories:
`analyze_results.py <data directory> <output directory>`. `--robots spot_arm kinova` limits all tables and figures to these robots. Nothing in `analysis/` comes from another script, except that this one starts
`approach_gamma/plot_approach_gamma_sensitivity.py` itself. The same CSVs give identical files with the same package versions.

| Analysis | Output files in `analysis/` |
|---|---|
| E1, pose goals (with CCA + RRTConnect fallback) | `table_pose_goal.tex`, `fig_pose_goal.{pdf,png}`, `pose_goal_summary.csv` |
| E2, full sequences (with the Unified fallback) | `table_full_sequence.tex`, `fig_full_sequence.{pdf,png}`, `full_sequence_summary.csv`, `full_sequence_text.tex` |
| E1 and E2, motion of the arm and of the body, separately (`spot_body_arm`) | `table_body_motion.tex` |
| E2, ablations: post-grasp solver, unified against decoupled | `table_ablation_solver.tex`, `table_ablation_unified.tex` |
| E2, free grasp | `table_free_grasp.tex`, `free_grasp_summary.csv` |
| E2, why Unified fails | `failure_causes_summary.csv` |
| E1 and E2, hybrid with the fallback, and the full system | `table_hybrid.tex`, `hybrid_summary.csv` |
| E2, arrival analysis and its breakdowns by affordance type and joint | `table_arrival.tex`, `table_arrival_breakdown.tex`, `table_arrival_joints.tex`, `fig_arrival.{pdf,png}`, `arrival_summary.csv`, `arrival_breakdown.csv` |
| Gamma study | `approach_gamma_success_rates.{pdf,png}`, `approach_gamma_planning_times.{pdf,png}`, `approach_gamma_summary.csv` |
| Planning time breakdown (waypoint check and the rest) | `planning_time_breakdown.csv` |
| Joint jump rule, and success with other thresholds | `path_rule_summary.csv` |
| Waypoints and step sizes | `waypoint_summary.csv` |
| End-effector paths of CCA and RRTConnect on one Spot arm goal (Fig. 13 of the draft) | `fig_ee_paths.{pdf,png}`, `ee_paths_summary.csv` |
| Planning times of the real-robot tasks (Table I of the draft) | `table_real_tasks.tex`, `real_tasks_summary.csv`, `real_tasks_path_comparison.csv` |
| Unrestricted run (E1) | `unrestricted/`: `table_pose_goal.tex`, `fig_pose_goal.{pdf,png}`, `pose_goal_summary.csv`, `planning_time_breakdown.csv`, `path_rule_summary.csv`, `waypoint_summary.csv` |

Input, for each robot (`spot` for the Spot arm, `kinova`, `spot_body_arm`):

| File here | Written by the node to |
|---|---|
| `planner_metrics_pose_goal_<robot>.csv` | `/tmp/`, same name, `experiment:=pose_goal` |
| `planner_metrics_full_sequence_<robot>.csv` | `/tmp/`, same name, `experiment:=full_sequence` |
| `failure_causes_full_sequence_<robot>.csv` | `/tmp/`, same name, `experiment:=full_sequence` |
| `planner_metrics_gamma_<robot>.csv` | `/tmp/`, same name, `experiment:=gamma` |
| `planner_metrics_pose_goal_unrestricted_<robot>.csv` | `/tmp/`, same name, `experiment:=pose_goal query_file:=<path>/queries_<robot>_unrestricted.yaml` |
| `trajectories_pose_goal_spot.csv` (Spot only) | `/tmp/`, same name, `experiment:=pose_goal` |
| `real_tasks_times.csv`, `real_tasks_paths.csv` (Spot arm only) | `/tmp/`, same names, by `ros2 launch cca_approach_demo exp_planning_times.launch.py` |

For a rerun: copy the CSVs of this table from `/tmp` to this directory, in any order and also after all runs, and run the command. Every run has its
own file names; the node recognizes the unrestricted queries by their criteria, which are all 0. `skip_star_planners:=true` leaves out `RRTstar` and `PRMstar`, as in the unrestricted run and in all runs of `spot_body_arm`; the analysis takes
the planners it finds. The CSVs of all runs must be replaced together, and the conditions at the top of this file updated.
