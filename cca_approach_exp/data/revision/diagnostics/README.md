# Joint jumps in computeCartesianPath (diagnostic, 2027-01-01)

**This belongs to the first set of full runs (commit `fbbf8d1`, 5 starts x 30 queries), which has since been replaced.**

Not part of the main results, which are unchanged. `computeCartesianPath` was rerun on the E1 and E2 queries of both robots,
without a jump check (as in the main runs) and with `JumpThreshold(0.5, 0.0)`, i.e. 0.5 rad absolute.

- `cartesian_path_jumps.csv`: one row per query. `max_joint_step_rad` is the largest change of any single joint between
  consecutive waypoints of computeCartesianPath's own path, before time parameterization. The `full_*` columns (E2) are the whole
  sequence, with each post-grasp solver after this approach.
- `cartesian_path_jumps_summary.csv`: successes with 95% Wilson intervals, and with steps above 1 rad counted as failures.
- `cartesian_path_jumps.patch`: the temporary change to the experiment node, on commit `fbbf8d1`. The steps are in its log output.

MoveIt's IK restarts from random configurations when it gets stuck, so jumping paths differ from run to run, and the success
counts without a jump check differ slightly from the main runs. CCA's outcomes are the same as in the main runs.
Both robots ran in parallel, so planning times were not recorded here.

# CCA: large joint steps, density and approach variants (diagnostic, 2027-01-01)

On the current E1 queries (150 per robot), with the code of commit `cd9b20e` plus `cca_diagnostics.patch`. The main results are unchanged, and
CCA's rerun reproduces their outcomes exactly. One robot at a time, `rviz:=false`, with the warm-up. LC-IK unless stated otherwise.

- `cca_large_steps.csv`: the nine Spot goals where CCA has a joint step above 0.8 rad, at the largest step, with 30 waypoints (main run), 300 and
  3000. `smin` is the smallest singular value of the 6x6 Jacobian at the tool (rows in m and rad).
- `cca_large_steps_paths.csv`: their raw paths with 30 waypoints.
- `cca_density_and_variants.csv`: one row per goal, robot, variant and density. `_summary.csv`: success with and without the 1 rad rule,
  failure reasons, medians over each variant's own successes and over the goals that all variants in the comparison solved.
- `waypoint_check_cause` is `joint_limits` if any waypoint exceeds a limit. Not determined for projection.

**Large steps.** Eight goals (14, 15, 18, 21, 29, 31, 39, 85) are passes near the wrist singularity: wrist pitch 0.01 to 0.09 rad, elbow roll and wrist
roll change by opposite amounts that agree within 0.04 rad, and the other joints move at most 0.07 rad. Wrist pitch never changes sign. The steps shrink
in proportion to the density, and the path ends in the same configuration, so these are continuous motions and not branch switches.
Goal 50 is different: the wrist center passes 3 to 5 mm from the shoulder yaw axis (shoulder singularity). With 10, 20 or 30 waypoints CCA
steps over it onto another IK branch; with 300 and 3000 it follows the first branch, half a turn of shoulder yaw away, and
exceeds the wrist pitch limit. With 10 and 20 waypoints this switch stays below 1 rad, so the rule does not see it.

**Variants.** `CCA_DEFAULT`, `CCA_ROT`, `CCA_TRANS` and `CCA_SCREW` use the same approach screw and differ only in the affordance screw at the end of the
chain, whose goal is 1e-5. In the current library, `CCA_DEFAULT` is the same request as `CCA_ROT`; for the original pose-goal data of 2025-11 it
had another axis and a goal of 1e-7.

# Cross-check against `experiment-rerun` (2027-01-01)

The first 10 start and goal pairs of `queries/queries_spot.yaml` through both nodes: this one (commit `1ca20c4`) and `cca_exp_node` of the branch
`experiment-rerun` (`6b5da86`, in a temporary worktree). CCA approach, LC-IK, 30 waypoints, gamma 1, same CCA library (`ef16157`).

**No difference above 1e-6.** The largest ones:

| Compared | Pairs | Largest difference |
|---|---|---|
| Final joint configuration, any joint | 10 | 5.0e-8 rad |
| Joint distance | 7 | 4e-10 rad |
| EE position distance | 7 | 2e-11 m |
| EE rotation distance | 7 | 0 rad |

They are the rounding of the CSVs: 8 significant digits for the other node's joints, 10 for its distances, 10 decimals here. Both nodes solve the same
seven pairs and reject the same three (queries 2, 5 and 9, counted from 0), whose complete paths leave the joint limits. Neither node computes distances
for a rejected path, so these three are compared by their final joints only.

What it covers: the two nodes were written separately, with different CCA requests (`APPROACH` with a rotation affordance here, `CARTESIAN_GOAL` there) and
their own resampling and metrics. Both use the same CCA library and MoveIt's kinematics, so an error in those would not show.

- `crosscheck_experiment_rerun.csv`: both results and their differences for each pair.
- `crosscheck_experiment_rerun.patch`: everything changed on the other branch, two values in `config/exp_common.yaml`: 30 waypoints instead of 10, and
  only gamma 1 in the sweep. It ran in mode `gamma`, which plans with CCA only, through the same function as `pose_goal`.
- `crosscheck_experiment_rerun_queries.yaml`: the 10 pairs in that node's format, with the numbers copied as text.

This node does not record final joints, so a scratch copy that also writes the raw path was used, as in `cca_diagnostics.patch`. Its results for the 10
pairs equal the main results in every printed digit.
