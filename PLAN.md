# Plan: new experiments for the T-ASE revision

## Task

Extend the existing experiment code on `main` (do not rewrite it) so it produces the new results the revision
needs, then run them on both robots (Spot arm and Kinova Gen3, 7-DoF):

1. The pose-goal comparison (E1), now with CCA on LC-IK and with two MoveIt Cartesian planners added.
2. A new full-sequence comparison (E2): the unified planner against MoveIt + CCA, with an ablation.
3. The gamma study, for both projection and LC-IK.
4. A small unrestricted-start run.

Work through the steps in order. Stop for Janak's review after each step. The settled measurement and sampling
decisions are in `CLAUDE.md`.

## Experiment designs

- **E1, pose goals:** CCA-Approach vs. 5 OMPL planners (RRT, RRTstar, RRTConnect, PRM, PRMstar; 5 s limit) plus
  `computeCartesianPath` and Pilz LIN, on the same queries. Goals in a +-0.3 m, +-45 deg box around the start EE
  (as before), each with an IK solution that passes the start criteria.
- **E2, full sequence:** 5 starts x 30 tasks per robot, theta_grasp = 0. Random affordance per grasp (rotation,
  translation or screw) with ranges based on the paper's real tasks (door, valve, drawer, cabinet). Keep a task
  only if post-grasp succeeds from at least one IK solution at the grasp, with either solver (method-neutral).
  Methods: Unified (LC-IK); MoveIt approach + CCA post-grasp with projection (baseline, [2]'s iteration budget;
  the old code used 10000); MoveIt approach + LC-IK post-grasp, reusing the same MoveIt plans (ablation: isolates
  the solver from the coupled planning). All 5 OMPL planners. Record approach, post-grasp and full results.
- **Gamma:** CCA-Approach on the E1 goals, gamma in {1e-3, 1e-2, 1e-1, 1, 10, 1e2, 1e3} m/rad, both solvers.
- **Unrestricted run:** E1 only, a few starts per robot drawn over the full joint ranges (collision-free only),
  for one sentence on how success changes without the start criteria.
- Both robots: Spot arm and Kinova Gen3 (7-DoF).

## Steps

- [ ] 0. **First task:** read the start-state rows in the old CSVs in `data/` and report the start configurations used
      (Spot files are named `ready`, `carry`, `namaste`, `unstowed`, `carry_namaste`; Kinova `home`, `rand1` to `rand4`).
      Then get the old node building against the current `cca_ros` devel. Node-style `CcaRos` is likely gone (the
      old node failed on `get_logger()` / `declare_parameter()` on `CcaSpot`); port it minimally.
- [ ] 1. Switch CCA to LC-IK, keeping projection selectable (see the solver section in `CLAUDE.md`). The old node
      already sweeps gamma through `CCA_ABLATION` and `parseCcaPlannerId`; keep that working.
- [ ] 2. Measurement changes from the decisions in `CLAUDE.md`, one commit each: in-process MoveIt planning with
      wall-clock timing around the planner call only (CCA without the val-and-viz server); one validator for all
      methods (joint limits at waypoints, collisions also between waypoints), run outside the timed section; EE
      distances along the joint-interpolated path; waypoint count recorded. Compare a few results against the
      old code's output to confirm only the intended numbers changed.
- [ ] 3. Start and goal sampling with the start criteria in `CLAUDE.md`, seeded and saved to a query file so every
      method and every rerun gets the same queries. Report how many samples each criterion rejects per robot.
- [ ] 4. Add `computeCartesianPath` to E1.
- [ ] 5. Add Pilz LIN to E1.
- [ ] 6. Full-sequence experiment (E2) with the ablation (design above). This is new code; review it carefully.
- [ ] 7. Gamma study for both projection and LC-IK; update the old plot script for the new results.
- [ ] 8. Analysis: tables and figures (medians [IQR], success with 95% Wilson intervals). The analysis script on
      `experiment-rerun` is a reference; check how the old summaries were computed first.
- [ ] 9. Full runs, both robots, as if they were the final data: E1, E2, gamma, then the unrestricted run. Run the
      robots one after another with nothing else heavy running, and record the machine (CPU, OS, compiler flags)
      with the results.

## Notes and decisions made along the way

(Claude Code adds entries here.)
