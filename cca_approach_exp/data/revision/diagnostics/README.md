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
