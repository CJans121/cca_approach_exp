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

- [x] 0. **First task:** read the start-state rows in the old CSVs in `data/` and report the start configurations used
      (Spot files are named `ready`, `carry`, `namaste`, `unstowed`, `carry_namaste`; Kinova `home`, `rand1` to `rand4`).
      Then get the old node building against the current `cca_ros` devel. Node-style `CcaRos` is likely gone (the
      old node failed on `get_logger()` / `declare_parameter()` on `CcaSpot`); port it minimally.
- [x] 1. Switch CCA to LC-IK, keeping projection selectable (see the solver section in `CLAUDE.md`). The old node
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

Janak, 2026-12-31: work without review through steps 0 to 2 (one commit per change, each smoke-tested on Spot, no
push), skip Kinova for now, do not change frames without approval, stop before step 3.

### Step 0

**Start configurations in the old CSVs** (rad, 30 goals each). Margin is the smallest distance to a URDF joint limit
as % of the joint's range; the new start criterion is 15%.

| Spot start | yaw, shoulder pitch, elbow pitch, elbow roll, wrist pitch, wrist roll | margin |
|---|---|---|
| ready | -0.0004, -0.8996, 1.8030, 0.0076, -0.8989, -0.0025 | 25.5% |
| carry | -0.0041, -1.9104, 2.5029, 0.0675, -0.5444, -0.0606 | 20.3% |
| namaste | -0.0042, -1.3191, 2.2910, 0.0675, -1.8325, -0.0606 | 0.0% (wrist pitch) |
| carry_namaste | -0.0041, -1.9104, 2.5029, 0.0675, -1.8325, -0.0606 | 0.0% (wrist pitch) |
| unstowed | -0.0299, -2.6348, 2.9142, 0.0248, -0.2412, -0.0209 | 7.2% (elbow pitch) |
| rand (gamma study only) | -0.4353, -2.0639, 2.2298, -0.2088, 0.0488, -0.4489 | 29.0% |

| Kinova start | joint_1 to joint_7 |
|---|---|
| home | -0.0001, 0.2601, 3.1399, -2.2699, 0.0001, 0.9599, 1.5699 |
| rand1 | 1.1851, -0.0945, 2.0132, -1.5580, -0.8981, -0.0762, 2.6941 |
| rand2 | 0.6829, 0.7184, 1.6531, -1.2919, 1.7901, -0.7819, 0.3380 |
| rand3 | 1.5534, -1.3025, 2.2001, -1.7355, 0.6736, 0.1872, -0.5050 |
| rand4 | 0.3394, -0.7793, 0.0193, 2.1322, -0.4203, -1.2547, -0.2332 |
| gamma rand1 | same as home |
| gamma rand2 | -0.8209, -1.4222, 5.9774, 1.2541, 1.0103, -1.5188, -1.1453 |
| gamma rand3 | -0.3018, -0.5333, 9.6367, -1.5445, 0.2876, 0.0368, -7.7787 |
| gamma rand4 | -0.6875, -0.0501, 9.1347, -1.6914, 1.4367, -1.3844, -5.1315 |
| gamma rand5 | 0.1096, -0.3551, 7.1511, -0.2016, -1.4295, -1.0745, -9.2527 |

- The draft says "five random start configurations", but Spot's five pose-goal starts are named presets, and
  Kinova used home plus four random ones. The gamma study used a different set on both robots.
- namaste, carry_namaste and unstowed fail the new 15% margin.

**Port:** `CcaRos` now holds a ROS node (`get_node()`) instead of being one; only that changed in the old node.
Built against `cca_ros` branch `mac`, which is `devel` plus one CMake fix in the rviz plugin.

**7.9 mm final position error of CCA in the old Spot pose-goal data: explained, no frame change needed.** The data is
from 2025-11-05. `cca_spot` then described the arm with a hand-measured screw table (`cca_spot_description.yaml`),
which puts the tool at (0.93, 0.50, -8.60) mm from the URDF's `arm0_tool0` in the home position; MoveIt used the
URDF. `cca_spot` has built its model from the URDF since commit 3635b41 (2025-11-26). Check: solving the old goals
with the old table and evaluating with the URDF's FK reproduces the recorded errors goal by goal (all five starts,
125 goals, median difference 0.002 to 0.003 mm). The gamma data (2026-03) and the current code have errors of a few
um. So the old Spot pose-goal CCA rows used a slightly wrong model; the new runs replace them.

**Kinova: skipped for now.** `kinova_gen3_7dof_robotiq_2f_85_moveit_config` and `cca_kinova_gen3_7dof` are not on this
machine, so nothing below has been run on Kinova. Needed before the Kinova runs: both packages, and the 15% margin check of
`home` (joint_4 = -2.27).

**Smoke tests from here on** run a scratch copy of the packages with 3 goals and a fixed goal seed (Spot, `ready`), so
the committed constants are never the smoke-test ones.

### Step 1

- CCA IDs (`CCA_ROT`, ...) now use LC-IK (`ik_max_itr` 200, INVERSE). The suffix `_PROJ` (`CCA_ROT_PROJ`) selects
  projection (`ik_max_itr` 10000, BEST). Both can run in one sweep, and `CCA_ABLATION` / `parseCcaPlannerId` work as
  before (`CCA_ROT_PROJ_g0.001000`). `PLANNER_IDS` is now `CCA_ROT` and `CCA_ROT_PROJ`.
- `cca_ros` passes the whole `planner_config` to the library, including `ik_formulation`. No change was needed there.
- Smoke test, 7 gammas: LC-IK gives the same joint length, EE distances and final error at every gamma, as the notes
  predict. Projection works up to gamma = 10 and fails at 100 and 1000. This sweep had only 2 goals (next point); both
  solvers were then run on 3 goals at gamma = 1 and succeeded on all.
- The old goal sampler gives up after 10 attempts per requested goal and then runs with fewer goals (2 of 3 here).
  Step 3 should fix this; the smoke copy uses 100 attempts per goal.

**Needs Janak's decision: on Spot, "RRT" is really RRTConnect.** `spot_moveit_config/config/ompl_planning.yaml` has no
`RRT` entry, so MoveIt logs "Cannot find planning configuration for group 'arm' using planner 'RRT'. Will use
defaults instead" and runs `geometric::RRTConnect`. That file was last changed on 2025-10-30, before the old Spot data
(2025-11-05), so unless there were local edits the draft's Spot RRT row is a second RRTConnect run; the old numbers
fit that. Suggested fix: add an `RRT` entry (`type: geometric::RRT`) there, or pass one from this package's launch
file. Not changed, because it lives in another repo and changes a baseline. Kinova's config has to be checked too.
