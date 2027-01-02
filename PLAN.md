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
- **Queries:** 150 independent ones per robot, each with its own start, one goal (E1, gamma) and one task (E2).
- **E2, full sequence:** 150 tasks per robot, 50 of each type, theta_grasp = 0. Random affordance per grasp (rotation,
  translation or screw) with ranges based on the paper's real tasks (door, valve, drawer, cabinet). Keep a task
  only if post-grasp succeeds from at least one IK solution at the grasp, with either solver (method-neutral).
  Methods: Unified (LC-IK); MoveIt approach + CCA post-grasp with projection (baseline, [2]'s iteration budget;
  the old code used 10000); MoveIt approach + LC-IK post-grasp, reusing the same MoveIt plans (ablation: isolates
  the solver from the coupled planning). Approach planners: all 5 OMPL planners, `computeCartesianPath` and Pilz LIN. Record approach, post-grasp and full results.
  `Unified_free` also plans the rotation and screw tasks with the first of 15 candidate grasps that works.
- **Gamma:** CCA-Approach on the E1 goals, gamma in {1e-3, 1e-2, 1e-1, 1, 10, 1e2, 1e3} m/rad, both solvers.
- **Unrestricted run:** E1 only, 150 start and goal pairs per robot drawn without the criteria (collision-free only),
  for one sentence on how success changes without the start criteria.
- Both robots: Spot arm and Kinova Gen3 (7-DoF).

## Steps

- [x] 0. **First task:** read the start-state rows in the old CSVs in `data/` and report the start configurations used
      (Spot files are named `ready`, `carry`, `namaste`, `unstowed`, `carry_namaste`; Kinova `home`, `rand1` to `rand4`).
      Then get the old node building against the current `cca_ros` devel. Node-style `CcaRos` is likely gone (the
      old node failed on `get_logger()` / `declare_parameter()` on `CcaSpot`); port it minimally.
- [x] 1. Switch CCA to LC-IK, keeping projection selectable (see the solver section in `CLAUDE.md`). The old node
      already sweeps gamma through `CCA_ABLATION` and `parseCcaPlannerId`; keep that working.
- [x] 2. Measurement changes from the decisions in `CLAUDE.md`, one commit each: in-process MoveIt planning with
      wall-clock timing around the planner call only (CCA without the val-and-viz server); one validator for all
      methods (joint limits at waypoints, collisions also between waypoints), run outside the timed section; EE
      distances along the joint-interpolated path; waypoint count recorded. Compare a few results against the
      old code's output to confirm only the intended numbers changed.
- [x] 3. Start and goal sampling with the start criteria in `CLAUDE.md`, seeded and saved to a query file so every
      method and every rerun gets the same queries. Report how many samples each criterion rejects per robot.
- [x] 4. Add `computeCartesianPath` to E1.
- [x] 5. Add Pilz LIN to E1.
- [x] 6. Full-sequence experiment (E2) with the ablation (design above). This is new code; review it carefully.
- [x] 7. Gamma study for both projection and LC-IK; update the old plot script for the new results.
- [x] 8. Analysis: tables and figures (medians [IQR], success with 95% Wilson intervals). The analysis script on
      `experiment-rerun` is a reference; check how the old summaries were computed first.
- [x] 9. Full runs, both robots, as if they were the final data: E1, E2, gamma, then the unrestricted run. Run the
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

**Kinova: skipped for now** (since resolved, see "Kinova setup and Spot RRT"). `kinova_gen3_7dof_robotiq_2f_85_moveit_config` and `cca_kinova_gen3_7dof` are not on this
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

**On Spot, "RRT" was really RRTConnect** (since fixed, see "Kinova setup and Spot RRT"). `spot_moveit_config/config/ompl_planning.yaml` has no
`RRT` entry, so MoveIt logs "Cannot find planning configuration for group 'arm' using planner 'RRT'. Will use
defaults instead" and runs `geometric::RRTConnect`. That file was last changed on 2025-10-30, before the old Spot data
(2025-11-05), so unless there were local edits the draft's Spot RRT row is a second RRTConnect run; the old numbers
fit that. Suggested fix: add an `RRT` entry (`type: geometric::RRT`) there, or pass one from this package's launch
file. Not changed, because it lives in another repo and changes a baseline. Kinova's config has to be checked too.

### Build check (requested 2026-12-31)

`~/ws_cca_ros` was built after the CCA library was installed, so nothing was rebuilt: `/usr/local`'s
`libcc_affordance_planner.a` is from 2026-12-28 21:32 and `libcca_ros.dylib` from 21:51, both after the last library
commit (12-27). Installed headers match the `loop-closure-ik-additive` source, and both contain the LC-IK solver.
`/usr/local/lib/libaffordance_util.a` is older (12-18), but its machine code is identical to the 12-28 build.
`cca_spot` was built after that (12-30).

### Step 2

Four commits, each smoke-tested on Spot. The timed section and the request adapters were changed later, see "Timing until
the goal is built".

1. **Validator** (`isTrajectoryValid` in `motion_planning_exp_utils`): joint limits at waypoints, collisions at and
   between waypoints (joint step at most 0.01 rad), the same for every planner and outside the timed section. The old
   code validated CCA in the val-and-viz server at waypoints only. Unit tests cover a collision between waypoints.
2. **MoveIt in-process:** `PlanningPipeline` with OMPL, no request adapters, the pipeline's own solution check off (our
   validator does it), wall clock around `generatePlan`.
3. **CCA direct:** calls the library, wall clock around planner construction and planning. The val-and-viz server is
   only needed with `VISUALIZE = true`.
4. **EE distances** along the joint-interpolated path (0.01 rad), not between waypoints.

The waypoint count was already recorded (`trajectory_point_count`).

**Old against new code, same 3 goals:** only the intended numbers changed.
- CCA paths: same joint length, waypoint count and final error. Time went from 0.7-1.8 ms to 0.2-0.5 ms (LC-IK), since
  server validation is no longer included.
- CCA EE distances rise by 0.03 to 0.2% (position) and 0.3 to 0.7% (rotation).
- RRTConnect, 20 repeats per goal: the same two solution branches at similar rates, with the same joint lengths. Median
  time went from about 18 ms to 28 ms, because the wall clock covers the whole pipeline call and the old number was
  MoveIt's own planning time.
- MoveIt waypoint counts drop from about 150-240 to 16-26. The old counts came from time parameterization, which
  resampled the path. **The paper's waypoint-count comparison changes accordingly.**

**Wider check** (Spot `ready`, 30 goals requested, val-and-viz server stopped; my run limit cut it off after 26):
RRTConnect 21, LC-IK 19, projection 19 successes; each CCA solver also had 3 partial paths and 2 validation failures.
Median times 27.0, 0.16 and 11.5 ms. A check that the code works, not data for the paper. Gamma sweep on 10 goals:
LC-IK had 8 successes at every gamma, projection 8 up to gamma = 10 and 0 at 100 and 1000.

Decisions made along the way:
- Removed `EXECUTE_MOTION` (it was `false`): in-process plans have no timing and cannot be executed.
- `unwind()` is applied to MoveIt paths after timing. Time parameterization used to do this; without it, a continuous
  Kinova joint crossing +-pi would count as a full turn. No effect on Spot, not tested on Kinova.
- An invalid CCA request now stops the node with an exception instead of counting as a planner failure.
- `move_group` must still run: `MoveGroupInterface` is used for the robot model, current state and goal sampling.
- The Kinova launch file got the same one-line change as Spot's (`planning_pipelines` parameters), untested.

Problems to handle in step 3:
- The old sampler accepts goals whose IK solutions all collide. OMPL then spends its full 5 s and fails. Requiring an
  IK solution that passes the start criteria should remove these.
- The CSV is only complete once the node exits, so an interrupted run loses its last rows. Worth flushing per row
  before the long runs.

### Kinova setup and Spot RRT (2026-12-31, before step 3)

**Kinova now runs offline on this machine.** Where each package comes from:

| Package | Source |
|---|---|
| `kortex_description` | pixi (`ros-humble-kortex-description` 0.2.3, which also brings the picknik controllers). Differs from upstream `humble` only in driver/`ros2_control` names |
| `kinova_gen3_7dof_robotiq_2f_85_moveit_config` | source: `~/ws_spot/src/ros2_kortex`, `humble` 116d87a, sparse checkout of this package only (no driver) |
| `robotiq_description` | source: `~/ws_spot/src/ros2_robotiq_gripper`, `main` e58bcda (the repo pinned by `ros2_kortex`), this package only. pixi's 0.0.1 is too old for pixi's own `kortex_description` (`Invalid parameter "isaac_joint_commands"`); joint origins and collision meshes are identical |
| `cca_kinova_gen3_7dof` | `~/ws_spot/src`, needed the same `get_node()` port as the old node here. Local edit in that repo, not committed |

- New launch file `offline_state_publisher_kinova_gen3_7dof.launch.py`, the counterpart of Spot's: publishes a named SRDF
  state (default `Home`). The mock driver in the README starts at all zeros, and was not tried here (it also needs
  `ros-humble-gripper-controllers`).
- To run on Kinova, switch the constants block at the top of the node, as before.

**FK:** CCA and MoveIt agree to 2e-15 m and 5e-15 rad over 2000 random states (Spot: 6e-16 m, 5e-16 rad).

**Margins** (only joints 2, 4 and 6 have limits: +-2.24, +-2.57, +-2.09):
- `home` has 5.8% (joint_4 = -2.27), so it **fails the 15% margin** and is included only by the nominal-posture rule. It
  is collision-free with 16 cm self-clearance.
- Old pose-goal starts: rand1 19.7%, rand2 24.9%, rand3 16.2% pass; rand4 8.5% fails.

**Smoke test** (`Home`, 3 goals, seeded): 3/3 for all five OMPL planners, LC-IK and projection; final CCA error at most
6 um; the largest joint step between waypoints is 0.34 rad although joint_3 starts next to +-pi, so continuous joints are
unwound correctly. Gamma sweep on 8 goals: LC-IK 7 successes at every gamma with identical medians; projection 7 up to
gamma = 1, 6 at 10, 0 at 100 and 1000 (1 validation failure each, except projection at 100 and 1000). Same pattern as
Spot.

**RRT:**
- Spot: `cca_approach_exp_spot.launch.py` now adds an `RRT` entry (`geometric::RRT`, range 0.0, goal bias 0.05, as in
  Kinova's config). The logs show RRT being used and no fallback warning; the old launch file warns on every goal. Only
  the node needs the entry, since it plans in its own process; `spot_moveit_config` is unchanged.
- Kinova: no fallback. Its config defines all five planner IDs under `manipulator`, including `RRTkConfigDefault`.

**For step 3:** the 3 cm self-clearance needs a definition. Over the whole robot, Spot's clearance is 1.4 cm because of
its two front hips (checked in the default leg pose only), which the arm cannot change, so every start would likely be
rejected. Suggested: count only link pairs that include an arm link.

### Step 3 (2026-12-31)

Janak's decisions: only starts that meet the criteria (Kinova `home` is out, nominal postures only if they pass); the
3 cm self-clearance counts only link pairs that involve the arm.

**How it works** (`query_sampling` in `motion_planning_exp_utils`; the node samples with `sample_to:=<path>` and
otherwise reads `queries/queries_<robot>.yaml`):
- Starts: random configurations, uniform over the joint limits (one turn for continuous joints), until 10000 are
  collision-free. The 25th percentiles of their translational and rotational manipulability are the thresholds (two
  indices instead of one combined since Janak's review of step 3; numbers below are for the two). All samples are then checked against all
  criteria. Nominal postures that pass come first, then the first random samples that pass, 5 starts per robot.
- Goals: 30 per start in the same box as before, kept if KDL finds an IK solution that meets the start criteria from
  the start configuration or 99 random seeds. The solution is stored with the goal.
- Seed 1. Sampling twice gives identical files. The files also hold the joints outside of the arm (Spot's legs as in
  `ready`), the criteria and the counts below.

**Start samples rejected by each criterion** (a sample can fail several):

| | Spot | Kinova |
|---|---|---|
| samples | 12674 | 10144 |
| collision | 2674 (21.1%) | 144 (1.4%) |
| joint margin below 15% | 11159 (88.0%) | 6612 (65.2%) |
| self-clearance below 3 cm | 3112 (24.6%) | 238 (2.3%) |
| translational manipulability below threshold | 4373 (34.5%) | 2639 (26.0%) |
| rotational manipulability below threshold | 3293 (26.0%) | 2510 (24.7%) |
| **passed** | **947 (7.5%)** | **2078 (20.5%)** |
| translational threshold (m^3/rad^3) | 0.0388 | 0.0526 |
| rotational threshold | 2.330 | 3.196 |

The margin rates are as expected for uniform samples: 1 - 0.7^6 = 88.2% and, with three limited joints, 1 - 0.7^3 = 65.7%.

**Goal samples rejected** (a criterion counts if every IK solution found fails it; all starts together):

| | Spot | Kinova |
|---|---|---|
| samples | 710 | 432 |
| no IK solution found | 344 | 237 |
| collision | 2 | 0 |
| joint margin | 171 | 45 |
| self-clearance | 7 | 0 |
| translational manipulability | 14 | 0 |
| rotational manipulability | 64 | 0 |
| **passed** | **150** | **150** |

**Starts:** Spot `ready`, `carry`, `rand1` to `rand3`; Kinova `rand1` to `rand5`. Nominal postures: `ready` (margin
25.5%, clearance 6.3 cm, manipulability 0.145 and 2.447) and `carry` (20.3%, 6.3 cm, 0.079 and 2.423) pass, `home` fails the margin only.

**Two adjacent Spot link pairs are left out of the clearance criterion (approved by Janak):** the rule is self-clearance
between non-adjacent links. With every arm pair counted, no
Spot configuration passes: `arm0_base_link` is always 1.8 cm from `arm0_shoulder_pitch` and at most 2.5 cm from
`arm0_shoulder_roll` (3000 random configurations). They are neighbors that the SRDF does not mark as such. Both are still
checked for collisions. All other pairs, on both robots, can be more than 3 cm apart.

**End-to-end check** (30 goals, all 10 starts, `RRT`, `RRTConnect` and LC-IK; a check that the code works, not data for the
paper): RRT and RRTConnect solve 30/30 from every start, so goals with only colliding IK solutions are gone. LC-IK solves
126/150 on Spot and 145/150 on Kinova; every LC-IK failure is a complete path that fails validation (joint limits or
collision).

Other changes:
- One run per start; output files are named `planner_metrics_<experiment>_<robot>_<start>.csv`.
- CSV rows are written as soon as they are finished.
- The old sampler (`sampleIKValidPoses`) is removed.
- To run both robots' stacks at the same time, give them different `ROS_DOMAIN_ID`s: both publish `/robot_description`,
  and the joint state publishers pick up the wrong robot.
- `VISUALIZE = true` tested on Spot (start `carry` while the state publisher was at `ready`, 3 goals, RRTConnect and
  CCA): all paths and markers were published to the topics RViz shows, starting at the saved start. An invalid CCA path
  is shown only up to where the viz server rejects it. MoveIt paths have no time stamps now, so RViz needs a fixed
  "State Display Time" (0.05 s in `spot_viz.rviz`), not a realtime factor such as `3x`. Tested on Kinova in step 5.

### Experiment argument (2026-12-31)

- `experiment:=pose_goal` or `gamma` replaces `PLANNER_IDS` and `CCA_ABLATION`; `getPlannerIds` lists the planners of each.

### Step 4 (2026-12-31)

- `CartesianPath` calls MoveIt's `CartesianInterpolator::computeCartesianPath` in the node, like move_group's service does:
  eef_step 0.01 m (MoveIt then allows 0.035 rad of rotation per step), absolute jump threshold 0.5 rad per joint step, collision check at
  each waypoint. Only fraction 1.0 counts as success. No TF is needed.
- Checked against move_group's `/compute_cartesian_path` service on 180 queries (3 starts per robot), both with the
  relative threshold of 2.0 used at first (the service has no absolute one): the same goals succeed in both.
- **Jump threshold changed from relative (2.0) to absolute (0.5 rad), decided by Janak on 2027-01-01.** The relative one
  compares each step with the mean step, so it also rejected smooth paths: of the 115 paths that only it rejected, 53 had a
  joint step above 0.5 rad (branch flips), but 43 had none above 0.2 rad. On Kinova `rand4` it rejected all 30 paths
  because of a first step of at most 0.29 rad.
- Smoke test with the absolute threshold, 30 goals from each start: Spot ready 30, carry 28, rand1 22, rand2 22, rand3 20;
  Kinova rand1 30, rand2 22, rand3 26, rand4 30, rand5 15. About 1 ms per plan. All complete paths pass the validation.
  Counts can change by one between runs because the IK solver restarts randomly.
- What the threshold still rejects (separate diagnostic run; joint steps from planning again without the check):

  | | Spot | Kinova |
  |---|---|---|
  | success, relative 2.0 (before) | 99/150 | 84/150 |
  | success, absolute 0.5 rad | 122/150 | 123/150 (122 in the diagnostic run) |
  | rejected only by the threshold | 22 | 28 |
  | their largest joint step | 0.75-3.13 rad | 1.54-3.23 rad, and one 0.09 rad (see below) |
  | incomplete even without the check | 6 | 0 |
  | largest joint step in accepted paths | 0.48 rad | 0.29 rad |

  The one 0.09 rad case (Kinova `rand3`) is a path that jumped in the checked run but not when planned again.

- **Jump threshold removed (0), decided by Janak on 2027-01-01**, superseding the 0.5 rad above. CCA has no jump rule either,
  so every planner is judged by the shared validator and the metrics. Smoke test: Spot ready 30, carry 30, rand1 27, rand2
  29, rand3 28 (144/150); Kinova rand1 30, rand2 28, rand3 30, rand4 30, rand5 27 (145/150). All complete paths pass the
  validation. 22 (Spot) and 21 (Kinova) of them have a joint step above 0.5 rad between waypoints, up to 5.4 and 3.4 rad;
  LC-IK has 4 and 13, up to 0.9 and 0.7 rad; the OMPL planners and Pilz none. Pilz still rejects jumps itself, because
  they exceed its joint velocity limits.

### Step 5 (2027-01-01)

- `LIN` runs Pilz in the node through a second `PlanningPipeline` without request adapters, timed like the OMPL planners.
  The launch files now also pass the joint limits and the Pilz Cartesian limits of the MoveIt configs.
- Pilz times its path and puts a waypoint every 0.1 s, so its waypoint count is a result of the velocity limits and scaling,
  not of the path. It also fails when a joint would exceed its velocity or acceleration limit, which depends on the
  scaling too. Successes over all 150 queries per robot and median waypoint counts (range over starts):

  | Scaling | Spot | Kinova |
  |---|---|---|
  | **0.1** (MoveIt's default, used) | 123, 348-404 waypoints | 120, 52-56 waypoints |
  | 0.5 | 120, 72-82 | 71, 15-17 |
  | 1.0 | 108, 38-44 | 27, 10-12 |

- Spot's MoveIt config limits the tool to 0.075 m/s (Kinova's: 1 m/s), hence the many waypoints on Spot, and the longer
  planning time (6 ms against 1.3 ms). Do not compare Pilz's waypoint counts between the robots.
- Smoke test, 30 goals from each start: Spot ready 30, carry 29, rand1 22, rand2 22, rand3 20; Kinova rand1 30, rand2 21,
  rand3 24, rand4 30, rand5 15. All complete paths pass the validation. One run per robot with all eight planners (3 goals)
  also works.
- `VISUALIZE = true` (1 goal, no star planners): paths of all planners are published on both robots. On Kinova, the CCA val-and-viz server
  crashes if a request arrives before it has received joint states (null state in its callback). Start it a few seconds
  before the node.

### Step 6a: affordative tasks (2027-01-01)

- The query files now also hold 30 tasks per start, 10 each of rotation, translation and screw (the types take turns, and a
  rejected sample is redrawn with the same type). The E1 part of the files is unchanged, and sampling twice gives
  identical files. Sampling takes about 13 minutes with both robots at once.
- **Ranges**, from the parameters of the real tasks in `cca_approach_demo` (radius is the distance of the grasp from the
  axis):

  | Real task | Displacement | Radius | Arc length |
  |---|---|---|---|
  | door closing | 30 deg | 0.84 m | 0.44 m |
  | cabinet opening | 60 deg | 0.49 m | 0.51 m |
  | valve turning | 270 deg | 0.14 m | 0.66 m |
  | drawer closing, opening | 0.23 m, 0.45 m | | |

  Rotation: radius 0.14-0.84 m and arc length 0.44-0.66 m, both uniform; the angle is their ratio (30-270 deg). Drawing the
  angle on its own would pair door radii with valve angles. Translation: 0.23-0.45 m. Screw (no real task;
  pitch and angle decided by Janak on 2027-01-01, replacing drawer travel along the axis): 1-10 mm per turn, nuts to coarse
  lead screws, turned like the valve: 0.14 m radius, 90-270 deg (the lower end and the fixed radius are our choice). Axis direction uniform over the sphere.
- **Filter:** the grasp has to meet the E1 goal criteria. Then the post-grasp motion is planned from up to 10 distinct valid IK
  solutions with LC-IK and with projection (inverse and transpose, 10000 iterations), and has to be complete and pass the
  common validator at least once.
- **Post-grasp motion** (confirmed by Janak)**:** rigid grasp (`VirtualScrewOrder::NONE`, Algorithm 1 in the draft; the recorded door-closing requests
  left the orientation free), 30 waypoints as for the valve.

| | Spot rot. | Spot transl. | Spot screw | Kinova rot. | Kinova transl. | Kinova screw |
|---|---|---|---|---|---|---|
| samples | 828 | 421 | 2201 | 497 | 292 | 418 |
| grasp: no IK solution found | 412 | 203 | 1108 | 291 | 152 | 243 |
| grasp: collision | 4 | 3 | 23 | 0 | 0 | 0 |
| grasp: joint margin | 180 | 94 | 504 | 52 | 42 | 44 |
| grasp: self-clearance | 8 | 4 | 28 | 0 | 0 | 0 |
| grasp: translational manipulability | 14 | 3 | 24 | 0 | 0 | 1 |
| grasp: rotational manipulability | 38 | 35 | 182 | 1 | 0 | 1 |
| grasp passed | 204 | 93 | 454 | 153 | 98 | 130 |
| post-grasp: no complete path | 113 | 36 | 276 | 96 | 46 | 71 |
| post-grasp: joint limits | 41 | 7 | 127 | 7 | 2 | 9 |
| post-grasp: collision | 0 | 0 | 1 | 0 | 0 | 0 |
| **kept** | **50** | **50** | **50** | **50** | **50** | **50** |

A grasp can fail several criteria. Post-grasp failures are counted by the best result over IK solutions and solvers.

- Kept angles: rotations median 60 deg (Spot, 32-208) and 73 deg (Kinova, 31-234); screws 137 deg (91-256) and 162 deg
  (91-263).
- The filter barely favors a solver: of the 300 kept tasks, 1 is solved only by LC-IK and 2 only by projection (from the IK
  solutions tried).
- In 164 of the 300 kept tasks, LC-IK succeeds from some of the tried IK solutions but not from others, so the configuration an
  approach ends in matters.
- Measured on the first version of the tasks (longer screw travel): accepted post-grasp paths stay close to the affordance
  between waypoints: 0.1-0.2 mm median deviation with LC-IK and 1-2 mm
  with projection (its 10% accuracy setting), at most 12 mm. A few screw paths have a joint step above 0.5 rad between
  waypoints (at most 2.6 rad); the validator has no jump check, and Janak decided not to add one.
- KDL draws from the global `std::rand()` when it is stuck, so all goals are sampled before the tasks. Otherwise the tasks
  would change the E1 goals of later starts.

### Step 6b: full-sequence experiment (2027-01-01)

- `experiment:=full_sequence` runs all tasks of a start with `Unified` (LC-IK for both phases), `MoveIt+CCA_PROJ` (projection,
  BEST, 10000 iterations) and `MoveIt+CCA_LC`. For each OMPL planner, both post-grasp solvers start from the end of the same
  approach path.
- Output: one row per task, method, approach planner and phase, a different format from E1. `failure` is `no_path`,
  `invalid_path` or `not_attempted`. Metrics are empty for failed phases.
- The post-grasp motion is attempted only after a valid approach. The full sequence succeeds if both phases do; its time is
  the sum, and its path is the joined one (39 waypoints for Unified). Approach: 10 waypoints, gamma = 1.
- Final pose error: the approach against the grasp, the post-grasp motion against the affordance applied to where the
  approach really ended, the full sequence against the affordance applied to the grasp. The target is computed apart from CCA.
- Checked on all 6300 rows of the smoke test: times, lengths and waypoint counts of the phases add up, and both solvers share the
  approach.

Smoke test, full-sequence successes over all 150 tasks per robot, without RRTstar and PRMstar (not data for the paper):

| Method | Spot | Kinova | Median time Spot, Kinova |
|---|---|---|---|
| Unified | 99 | 117 | 0.26, 0.33 ms |
| RRT + projection / LC-IK | 115 / 115 | 112 / 111 | 24 / 21, 25 / 21 ms |
| RRTConnect + projection / LC-IK | 108 / 109 | 123 / 123 | 34 / 31, 34 / 31 ms |
| PRM + projection / LC-IK | 114 / 114 | 107 / 107 | 33 / 30, 33 / 29 ms |

- **Unified does not have a higher success rate overall:** lowest on Spot, in the middle on Kinova. On Spot, 21 of its 51
  failures are approach paths that fail validation, and 30 are post-grasp paths. MoveIt's approach never failed.
- Projection and LC-IK have nearly the same success from the same approach (at most 1 task apart), so the ablation shows a
  time difference only: post-grasp about 3 ms against 0.2 ms.
- On tasks that all methods solve, Unified has shorter paths: joint distance 3.4 against 3.6-3.8 rad on Spot (67 tasks), and
  3.7 against 6.2-6.5 rad on Kinova (77 tasks).
- All five planners ran on 3 tasks per robot. `VISUALIZE = true` publishes the joined paths on both robots.

### Timing until the goal is built (decided by Janak on 2027-01-01)

- Planning time now runs until the FollowJointTrajectory goal is built (see Timing in `CLAUDE.md`). Before, it covered the
  planner call only, without time parameterization. Validation stays untimed.
- OMPL loads the request adapters from each robot's MoveIt config; both list MoveIt's default ones. `computeCartesianPath`
  uses the same class as the adapter (`TimeOptimalTrajectoryGeneration`) and the same scaling (0.1). CCA uses the goal builder
  of `cca_ros` with its default time step, 0.3 s.
- Validation and metrics use the trajectory in the goal. Time parameterization resamples to 0.1 s and rounds corners (path
  tolerance 0.1), so **OMPL and `computeCartesianPath` have more waypoints again**, now set by the velocity scaling.
- The joint-step metric (`max_joint_delta`) is removed from the code and the CSVs.

E1 smoke test, 150 goals per robot, without RRTstar and PRMstar. Medians over successes:

| Planner | Spot: success | time | waypoints | Kinova: success | time | waypoints |
|---|---|---|---|---|---|---|
| CCA, LC-IK | 126 | 0.07 ms | 10 | 145 | 0.08 ms | 10 |
| RRT | 150 | 19.6 ms | 135 | 150 | 24.4 ms | 221 |
| RRTConnect | 150 | 29.0 ms | 133 | 150 | 32.3 ms | 211 |
| PRM | 150 | 28.6 ms | 147 | 150 | 32.3 ms | 217 |
| `computeCartesianPath` | 143 | 5.8 ms | 131 | 149 | 4.2 ms | 87 |
| Pilz LIN | 123 | 5.8 ms | 382 | 120 | 1.3 ms | 53 |

- Full sequence, same conditions: Unified 0.18 ms (Spot) and 0.22 ms (Kinova), MoveIt + CCA 20-32 and 24-36 ms. Post-grasp
  alone: LC-IK 0.12 and 0.16 ms, projection 1.9-2.0 and 2.3 ms. RRTstar and PRMstar: 5.01 s (3 tasks per robot).
- Do not compare these with the earlier tables: the machine ran about 30% faster this time (CCA and Pilz got faster although they
  do more). Split within one run (2 starts per robot), the steps after the planner call take 0.002 ms for CCA, at most 0.03 ms for
  the OMPL planners (whose time parameterization is inside the call) and Pilz, and 4.3 (Spot) and 2.8 ms (Kinova) for
  `computeCartesianPath`, against 0.7 ms for its planning.
- CCA's fixed 0.3 s per waypoint ignored the velocity limits: its largest steps in the earlier smoke test (0.92 rad on Spot,
  0.73 rad on Kinova) needed 3.1 and 2.4 rad/s, against limits of 1.0 and 1.2-1.4 rad/s. **Fixed on 2027-01-01, decided by
  Janak:** the time step now scales with each path (`computeUniformTimeStep`) to stay within 10% of each joint's limit.
  Checked on 5 goals per robot: CCA, OMPL and `computeCartesianPath` all peak at 10.0% of a joint limit.
- Pilz is different: its scaling applies to the tool speed, and it checks joints against their full limits. It peaked at 7%
  (Spot) and 36% (Kinova) of a joint limit in the same check.

### E2: Cartesian approach planners added (2027-01-01, decided by Janak)

- `computeCartesianPath` and Pilz LIN now plan E2 approaches too, each followed by CCA post-grasp with projection and with
  LC-IK from the same approach path, like the OMPL planners. Same timing: until the goal is built, summed over the phases.
- Smoke test (5 tasks per robot, start `rand1`): all rows consistent. Full successes out of 5, Spot / Kinova:
  `computeCartesianPath` 5 / 3, Pilz LIN 3 / 3, Unified 3 / 3, with either post-grasp solver.

### Notes for later (Janak, 2027-01-01)

- `computeUniformTimeStep` has a floor of 1 ms, so a path that does not move still gets increasing timestamps.
- `Unified` stays as two sequential CCA calls (approach, then post-grasp) for now. A planning type that plans the unified motion
  in a single call will be added to the CCA library later.

### Step 7: gamma study (2027-01-01)

All E1 goals (150 per robot), seven gammas, both solvers. CSVs in `cca_approach_exp/data/revision/`, plots and
`approach_gamma_summary.csv` in its `analysis/`. Run with both robots in parallel, so step 9 repeats it for the final times.
Times below are medians over the goals that all variants with at least 50% success solved (121 on Spot, 144 on Kinova).

| | Spot: success of 150 | time | Kinova: success of 150 | time |
|---|---|---|---|---|
| LC-IK, every gamma | 126 | 0.06-0.07 ms | 145 | 0.07-0.08 ms |
| Projection, 1e-3 to 1e-1 | 124 | 7.5-7.6 ms | 145 | 8.5-8.7 ms |
| Projection, 1 | 126 | 4.1 ms | 145 | 5.5 ms |
| Projection, 10 | 121 | 104 ms | 145 | 123 ms |
| Projection, 100 | 2 | - | 0 | - |
| Projection, 1000 | 0 | - | 0 | - |

- **The prediction in `ik_solver_notes.pdf` holds:** LC-IK has the same outcome on all 300 goals at every gamma, and the same
  joint distance to the last written digit. Projection behaves as in the draft: best at 1, slow at 10, failing from 100 on.
- The success rates of the two solvers differ by at most 5 goals up to gamma = 10. Distances do not depend on gamma or solver.
- LC-IK looks 10-20% slower at gamma = 1e-3 only because that variant runs first for each goal: with the order reversed, 1e3 is
  the slow one (5 goals per robot). The same cold start counts against CCA in E1 and Unified in E2, which also run first.

### Step 8: analysis (2027-01-01)

- `cca_approach_exp/data/analyze_results.py` makes the LaTeX tables, figures and summary CSVs of E1, E2 and gamma.
  `experiment_data.py` has the loading and statistics it shares with the gamma plot script.
- Success over all queries with 95% Wilson intervals. Times and distances: medians [IQR] on the queries every method solved, as in
  the draft (which used means). E2 uses one such set for all its methods, so its tables agree. Times over each method's own
  successes are in the summary CSVs.
- E2, as decided by Janak: the main table, figure and text compare MoveIt + CCA (projection) with Unified (LC-IK). The ablations
  are separate: projection against LC-IK after the same MoveIt approach (post-grasp phase only), and MoveIt + CCA (LC-IK)
  against Unified. `full_sequence_text.tex` has the numbers in sentences, in the same order.
- The script stops if a method lacks results for some queries, or if the two solvers did not share the approach.
- Checked against a separate implementation on earlier smoke-test CSVs: all values agree. The LaTeX was not compiled (no LaTeX on
  this machine). Tables for the paper need the full runs of step 9.
- In E1, CCA's paths are as long as those of the Cartesian planners (ratio of medians 0.99-1.01 on Spot); the shorter
  paths are an advantage over the sampling-based planners only.

### Before the full runs (2027-01-01, decided by Janak)

- New launch argument `rviz` (default `true`) in both experiment launch files: also opens RViz and starts the val-and-viz server.
  All timed runs use `rviz:=false`. Before this, my Spot smoke tests and the step 7 gamma study had RViz open on the side.
- An untimed warm-up call of the first method precedes each query: CCA in E1 and gamma, Unified (both phases) in E2, on the same
  query. On 5 goals per robot, LC-IK then takes the same median time at every gamma; before, the first variant was slower.

### Step 9: full runs (2027-01-01)

Machine, versions and conditions are in `cca_approach_exp/data/revision/README.md`; tables and figures in its `analysis/`.

- E1, CCA: 126/150 Spot, 145/150 Kinova; median 0.051 and 0.062 ms. OMPL planners solve all goals, `computeCartesianPath` 145 and
  149, Pilz LIN 123 and 120.
- E2, Unified: 99/150 Spot, 117/150 Kinova; median 0.163 and 0.215 ms. MoveIt + CCA (projection): 98 to 119 and 105 to 125,
  depending on the approach planner. Medians cover only the 62 tasks per robot that every method solves.
- Gamma: LC-IK has identical outcomes and distances at every gamma on all 300 goals. Projection fails from gamma 100 on.
- Unrestricted, CCA: 59/150 Spot, 99/150 Kinova. The criteria were dropped for starts and goals. Spot's rand3 solves 0 of 30.

### Diagnostic: joint jumps in computeCartesianPath (2027-01-01, requested by Janak)

Main results unchanged; numbers in `cca_approach_exp/data/revision/diagnostics/`. Of its successes, 24/147 (E1 Spot), 26/149 (E1
Kinova), 17/145 (E2 approach Spot) and 28/150 (E2 approach Kinova) have a single-joint step above 1 rad. Counting these as
failures gives 123, 123, 128 and 122 of 150; CCA solves 126, 145, 129 and 141. With MoveIt's jump check at 0.5 rad: 122, 124, 128
and 120.

### Six changes before the final runs (2027-01-01, decided by Janak)

These replace the 5 x 30 design, the missing jump rule and the 10-waypoint approaches described in the steps above.

1. **One launch for all queries** (`95cc16b`). The node loops over the starts of a query file. The results of 5 starts in one launch were the
   same as in separate launches.
2. **150 independent queries per robot** (`8245891`), seed 1 as before. Starts: the first 150 random samples that pass the criteria, all
   different; no named presets. Tasks alternate between the types, 50 each, with the same ranges. The unrestricted file is sampled with
   `sample_unrestricted:=true`. CSVs have one file per experiment and robot, with the start in each row (E1, gamma) or in the
   query file (E2).
3. **CCA approaches have 30 waypoints** (`3343c8c`), including the start.
4. **Path continuity rule** (`f47998c`): `joint_jump` if a joint moves more than 1 rad between two raw waypoints.
   - Raw output: for `computeCartesianPath` the path before TOTG, for Pilz and CCA their own waypoints. For OMPL the pipeline
     includes TOTG, so the recorded step is that of the timed path; the rule does not apply there.
   - Continuous joints are unwound first, so crossing +-pi is not a jump.
   - After an approach that fails only this rule, the post-grasp motion is still planned and its steps are recorded, but it counts as
     `not_attempted`. This allows evaluating other thresholds without rerunning.
   - The task filter uses the rule and the waypoint check too. Resampling with them gave the same 150 tasks on both robots.
5. **Waypoint check in CCA's planning time** (`cb68550`): failure `waypoint_check`, time in its own column. It rejects paths that the
   shared validation would reject anyway, so successes do not change.
   - **What Pilz LIN checks** (source of MoveIt 2.5.10): position limits and zero velocity of the start; the IK solution of the goal, with
     self-collision; for each path sample only that an IK solution exists (within the IK solver's joint limits) and that joint
     velocity, acceleration and deceleration stay within the limits. **It does not check the path for self-collision**: the function has
     an option for it, which is off by default and which LIN does not set. It never checks collisions with the scene. MoveIt's
     check of the finished path is off for all planners in our node, because the shared validation does it. Since then, the node
     checks Pilz's waypoints itself, see "Waypoint check for Pilz LIN".
6. **Free grasp** (`32c7fd0`): `Unified_free` in E2, rotation and screw tasks only.
   - `theta_grasp` is CCA's own input (`goal.affordance` of the approach), with the fixed grasp as reference. The approach ends at the
     fixed grasp moved by theta_grasp along the affordance (for screws including the pitch); checked to about 1e-6 m.
   - The CCA library can only cancel a plan through a lower-level class, not through the interface used here. So the other threads
     finish, and are joined before the next query, outside of the planning time.
   - Which candidate is first can differ between runs, so the chosen grasp is not reproducible.
   - Phase times of `Unified_free` are those of the chosen thread; only the time of `full` is the wall clock of the whole method.
   - The time of failed plans is recorded as well (`elapsed_time`), for the worst case.

The analysis (`1bd492b`) has new outputs: `table_free_grasp.tex`, `free_grasp_summary.csv`, `path_rule_summary.csv` (rejections, largest
accepted step, success at 0.5, 1 and 2 rad) and `waypoint_summary.csv` (raw waypoints, their spacing, time of the waypoint check).

**Task samples of the new query files** (all queries together):

| | Spot rot. | Spot transl. | Spot screw | Kinova rot. | Kinova transl. | Kinova screw |
|---|---|---|---|---|---|---|
| samples | 1653 | 958 | 2536 | 401 | 259 | 393 |
| grasp passed the criteria | 174 | 100 | 375 | 133 | 84 | 146 |
| post-grasp: no complete path | 80 | 33 | 215 | 80 | 33 | 88 |
| post-grasp: joint jump | 2 | 0 | 5 | 0 | 0 | 0 |
| post-grasp: joint limits | 38 | 13 | 104 | 3 | 1 | 8 |
| post-grasp: collision | 4 | 4 | 1 | 0 | 0 | 0 |
| **kept** | **50** | **50** | **50** | **50** | **50** | **50** |

### Step 9, second set of full runs (2027-01-01)

Replaces the first set. Took about 2 h. Tables and figures in `cca_approach_exp/data/revision/analysis/`, conditions in the README next to it.
A separate implementation of the statistics agrees on all 2752 values checked.

- **E1, success of 150:** CCA 111 on Spot, 147 on Kinova; `computeCartesianPath` 111 and 136; Pilz LIN 111 and 128; OMPL 150. On Spot, the three
  Cartesian methods solve exactly the same 111 goals. CCA's median time is 0.29 ms on both, of which 0.16 and 0.13 ms are the
  waypoint check.
- **E2, success of 150:** Unified 88 (58.7%) on Spot, 123 (82.0%) on Kinova; MoveIt + CCA (projection) 90 to 118 and 98 to 121. So Unified is
  lowest on Spot and highest on Kinova. Median time 0.58 and 0.59 ms.
- **Free grasp:** solves 57 against 54 (Spot) and 80 against 78 (Kinova) of the 100 rotation and screw tasks, and every task the fixed grasp
  solves. It is slower: 2.1 and 1.9 ms against 0.58 and 0.59 ms. Starting the threads counts, and each waypoint check takes 4 to 5 times as
  long in the approach phase with 8 threads at once. If no candidate works, up to 22 ms.
- **Gamma:** LC-IK has the same outcome, distance and largest step on every goal at every gamma. Projection solves 3 to 8 goals fewer up to gamma = 10
  and none from 100 on.
- **Unrestricted, success of 150:** CCA 78 (Spot) and 123 (Kinova), `computeCartesianPath` 78 and 127, Pilz LIN 75 and 114, RRT, RRTConnect and PRM 150.
- **Joint jump rule:** rejects mostly `computeCartesianPath`: 31 and 14 paths in E1, 28 and 24 approaches in E2, 53 and 18 in the unrestricted
  run. CCA: 4 in E1 (the same 4 at each gamma with LC-IK) and 3 approaches of Unified, all on Spot, no post-grasp path. Pilz: none. Thresholds of 0.5 or
  2 rad change success by at most 3.4 percentage points.

### Waypoint check for Pilz LIN (2027-01-01, decided by Janak)

- Pilz LIN now gets the same timed check of joint limits and collisions at each of its raw waypoints as CCA (one shared function), after
  planning and before the message is built. Failure reason `waypoint_check`. Tested on an unrestricted Kinova query where Pilz's path was
  invalid: the check rejects it.
- **Only Pilz LIN was rerun** (E1, and its approaches in E2 with both post-grasp solvers; all 150 queries per robot) and only its data was
  replaced. CCA and `computeCartesianPath` ran before it as in the full runs, but were not kept.
- **Outcomes are unchanged on every query:** 111 and 128 successes in E1, 115 and 119 approaches in E2 (Spot, Kinova). Full sequences: 90 and 98 with
  projection, 89 and 98 with LC-IK.
- Median time in E1: 5.01 to 6.67 ms on Spot, 1.27 to 1.42 ms on Kinova. The check takes 1.86 and 0.24 ms (351 and 56 waypoints). CCA,
  `computeCartesianPath` and Pilz without the check were 1 to 6% faster than in the full runs, so Pilz has a small advantage from the machine.
- The unrestricted run was not repeated, so its Pilz times do not include the check. Its success counts are not affected.
- New output `analysis/planning_time_breakdown.csv`: median total time, time of the waypoint check and time without it, for CCA, Unified and
  Pilz LIN, on the queries every method solved. In E2 both phases together, so Pilz's rows include the check of CCA's post-grasp motion.
  The main tables stay on the total time.

### Diagnostics: CCA's large steps, density and approach variants (2027-01-01, requested by Janak)

Main results and the default approach unchanged. Data, patch and details in `cca_approach_exp/data/revision/diagnostics/`.

- Of the nine Spot goals with a CCA step above 0.8 rad, eight pass near the wrist singularity without changing branch. One (50) passes the
  shoulder singularity and switches branch. Of the 4 paths that the 1 rad rule rejects, 3 (18, 21, 29) are continuous motions sampled too
  coarsely: with 300 waypoints no step exceeds 1 rad and they succeed (114/150). The fourth is goal 50, which then exceeds a joint limit.
- Density 10, 20, 30: success 110, 111, 111 (Spot) and 144, 147, 147 (Kinova); without the rule 115 and 147 at every density. Time grows
  in proportion to the density; joint distance barely changes.
- The four approach variants of the original experiments have the same outcome on every goal with LC-IK.

### Free grasp in both directions, and failure causes (2027-01-01, decided by Janak)

- `Unified_free` now has 15 candidates instead of 8: theta_grasp = 0, and theta and theta - 360 for 45, 90, ..., 315 deg. Same stopping rule and
  timing. Threads start in the order of |theta|, positive first. `theta_grasp_deg` in the CSV is the chosen one, with its sign.
- For screws, theta and theta - 360 end one lead apart along the axis (1 to 10 mm in these tasks), so they are not exactly the same grasp.
  The target of each candidate includes this.
- New `failure_causes_full_sequence_<robot>.csv`: for every failed task of Unified (fixed: 1 row, free: 15 rows), the joints beyond their limits and
  the colliding links at the waypoint where the check stopped. Looked up after the timing. `failure_causes_summary.csv` counts them.
- **Only `Unified_free` was rerun** and replaced. The fixed grasp, which runs before it, gave exactly the main results again.
- **Result:** 74 of 100 on Spot and 91 on Kinova (before: 57 and 80; fixed: 54 and 78). A negative theta_grasp was chosen in 30 of 75 and 37 of 91 cases.
  Median time 2.28 and 2.14 ms. The old version with 8 candidates, rerun in the same session: 58 and 80 solved, 2.06 and 2.05 ms.
- **The outcome depends on which thread is first:** two repeats gave 71 and 74 on Spot, 91 and 91 on Kinova. The joint jump rule is only
  applied to the chosen candidate. In the repeat with 71, the chosen one failed this rule in 3 tasks that another candidate solves,
  one of them solved by the fixed grasp.
- **Causes:** mostly elbow roll and wrist roll limits on Spot, and joint_6 and joint_2 limits on Kinova. Self-collisions are rare. With the free
  grasp, about half (Spot) and 79% (Kinova) of the candidates of failed tasks have no complete path.

### Free grasp of screws: candidates at the object's height (2027-01-01, decided by Janak)

- The approach to a candidate now uses the affordance as a pure rotation (zero pitch), so every candidate is the original grasp rotated about the
  axis without advancing along it, and theta and theta - 360 are the same pose. The post-grasp motion keeps the real pitch. Replaces the note
  above that they end one lead apart. Rotation tasks and the fixed grasp are unaffected.
- The targets used for the pose errors follow the same definition. The results are rerun together with the next change.

### Free grasp: joint jump rule before a candidate is chosen (2027-01-01, decided by Janak)

- Each thread applies the 1 rad rule to its raw waypoints, after the waypoint check and inside the timed region. Only a candidate that passes both
  can be chosen. An approach with a jump gets no post-grasp plan. The shared validation of the chosen candidate stays untimed.
- **Only `Unified_free` was rerun**, twice, together with the zero-pitch approach, and replaced by the first run. **Both runs solve the same tasks:**
  73 of 100 on Spot and 91 on Kinova. The failure causes are identical too. Which candidate is chosen still varies (34 and 44 tasks differ).
- Against the previous run only Spot task 44 is lost: it was solved at 270 deg with the pitch included, and has no complete path at the
  object's actual height.
- Median time 2.12 (Spot) and 2.11 ms (Kinova). A negative theta_grasp was chosen in 30 of 73 and 37 of 91 tasks.
- `table_free_grasp.tex` also has the success of MoveIt (RRTConnect) + CCA on the same tasks, which has the fixed grasp: 67 with either solver on
  Spot; 78 with projection and 79 with LC-IK on Kinova.
- `path_rule_summary.csv` has no other thresholds for `Unified_free`, since the rule now decides which candidate is chosen.

### Hybrid with RRTConnect as the fallback (2027-01-01, requested by Janak, analysis only)

- New `table_hybrid.tex` and `hybrid_summary.csv`, and a row in the tables of E1, E2 and ablation 2. Not in the figures or the ratios. The other
  numbers are unchanged. A separate implementation agrees.
- **E1:** 100% on both robots. CCA alone solves 74.0% (Spot) and 98.0% (Kinova). Median time 0.298 and 0.290 ms, mean 8.70 and 1.05 ms.
- **E2:** 128 of 150 (85.3%) on Spot, 137 (91.3%) on Kinova. Unified alone solves 58.7% and 82.0%. Median time 0.593 and 0.586 ms, mean 11.5
  and 4.15 ms.
- On the common set the hybrid never needs the fallback, so its time and distances there are those of CCA (Unified).
- **Time of failed CCA goals in E1** was not recorded (42 goals). It is estimated as the recorded time of their own waypoint check plus
  the median of the rest over the solved goals. On solved goals this is off by at most 0.09 ms. In E2 the time is recorded.
- The fallback also starts after a joint jump (4 goals in E1, 3 tasks in E2, all Spot), but that rule is not timed for the fixed grasp.

### Arrival analysis of E2 (2027-01-01, requested by Janak, analysis only)

- New `table_arrival.tex`, `fig_arrival`, `arrival_summary.csv`: tasks that failed in the approach, that reached the grasp but failed in the
  post-grasp motion, and that succeeded. `table_arrival_breakdown.tex` splits the second group by affordance type and cause,
  `table_arrival_joints.tex` by joint. `arrival_breakdown.csv` has both. A separate implementation agrees on the counts.
- Every task is feasible from at least one configuration at its grasp, so the second group counts arrivals in non-affordative configurations.
  The task filter accepts either solver, so this is not strictly guaranteed for each solver alone; the two differ by at most 1 task here.
- **Free grasp:** a failed task counts as arrived if the approach to any candidate succeeded (from the failure causes file). The main CSV has
  `no_candidate` in the approach phase for all of them.
- **The failing joint is recorded for Unified only.** For MoveIt + CCA the runs have only the reason (waypoint check or no complete path),
  and not the arrival configuration, so the joint cannot be computed without new runs.
- **Result:** arrived but infeasible, of all successful approaches: Spot 22.8% Unified, 21.3 to 30.7% MoveIt + CCA; Kinova 16.9% and 17.5 to 24.7%. The free
  grasp lowers it from 28.9 to 18.9% (Spot) and from 21.2 to 9.0% (Kinova) on the rotation and screw tasks. The rates are over different
  tasks, since the approaches of OMPL always succeed.

### Full system (2027-01-01, requested by Janak, analysis only)

- New row in `table_hybrid.tex` and `hybrid_summary.csv` for E2, all 150 tasks: Unified with the free grasp on rotations and screws and with the
  fixed grasp on translations, then MoveIt (RRTConnect) + CCA (LC-IK) if that fails, with the time of both. A separate implementation agrees.
- **Spot:** 135 of 150 (90.0%), 71.3% without the fallback, median 2.09 and mean 9.79 ms. **Kinova:** 145 (96.7%), 90.7%, 1.95 and 4.76 ms.

### One command for the whole analysis (2027-01-01, requested by Janak)

`python cca_approach_exp/data/analyze_results.py`, from the root of the repository, makes every file in `data/revision/analysis/` from the raw CSVs
in `data/revision/`. New in it: the unrestricted run, which had only been evaluated by hand. It is E1 without the hybrid, since its failed CCA
times can only be computed for complete paths and one Spot goal has none. Two runs into empty directories gave identical files (PDFs no longer
contain the date), and everything but the PDFs equals what was committed before. The script stops if a robot's failure causes are missing.
Input files and how to copy them after a rerun: `data/revision/README.md`. `data/revision/diagnostics/` is separate.

| Analysis | Output files in `analysis/` |
|---|---|
| E1, pose goals (with CCA + RRTConnect fallback) | `table_pose_goal.tex`, `fig_pose_goal.{pdf,png}`, `pose_goal_summary.csv` |
| E2, full sequences (with the Unified fallback) | `table_full_sequence.tex`, `fig_full_sequence.{pdf,png}`, `full_sequence_summary.csv`, `full_sequence_text.tex` |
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

### Step 9 approved, cross-check against `experiment-rerun` (2027-01-01, requested by Janak)

- Results approved by Janak.
- The first 10 Spot E1 pairs through this node and `experiment-rerun`'s `cca_exp_node`, with the same settings: no difference above 1e-6 in final joints
  (at most 5.0e-8 rad), joint distance (4e-10 rad), EE position (2e-11 m) and EE rotation distance (0), which is the CSVs' rounding. Same seven solved
  and same three rejected for joint limits. Only two config values changed there; the temporary worktree is removed and nothing was committed
  to that branch. Details: `data/revision/diagnostics/README.md`.

### Unrestricted run with its own file names (2027-01-01, requested by Janak)

The node writes the results of a query file whose criteria are all 0 to `/tmp/planner_metrics_pose_goal_unrestricted_<robot>.csv`, so this run no longer
overwrites E1. The recorded CSVs were renamed the same way and moved from `data/revision/unrestricted/` to `data/revision/`; their contents and all
analysis outputs are unchanged. After a rerun, all CSVs can be copied from `/tmp` in any order.

### Real-robot tasks re-timed (2027-01-01 and 02, requested by Janak)

Separate from the experiments of this package: `exp_planning_times` in `cca_approach_demo`, the program that timed the draft's Table I. (A first version
inside `cca_approach_exp_node`, with 30 + 30 waypoints, was taken out again.) It now runs all five tasks with both solvers and records the paths.

- **What the draft timed:** the arm-only stage, with the waypoints of the robot runs (20 + 10 door, 15 + 15 cabinet and drawers, 20 + 30 valve), starts from the logged
  runs. The time is `cca_ros`'s: IK of both motions plus the validation service's check of limits and collisions at each waypoint, in
  whole microseconds. It leaves out the service call and building the message.
- **Differences from the robot runs:** it sets no gripper goal, so no gripper trajectory was planned; with the goals of the robot runs the times do not change
  measurably (checked). And the end-effector freedom after the grasp was set by hand per task (none for opening, YZ for the valve, all for closing); the last
  committed version had none of these lines active. The values of the robot logs are used now.
- **Reproduces the draft:** projection takes 8.3, 22.0, 9.9, 31.0 and 4.2 ms here, against 7.5, 24.9, 10.7, 34.5 and 4.6 ms in the draft (table order).
- **LC-IK (mean):** door 1.06, cabinet 1.06, drawer opening 1.04, valve 1.74 ms. Most of it is the waypoint check. Repeated runs differ by up to about 20%. Closing the drawer: no valid path.
- **Paths of the two solvers:** largest joint difference 0.038 (door), 0.014 (cabinet), 0.020 (drawer opening), 0.024 rad (valve). With tight tolerances in both solvers
  (accuracy 1e-4, closure 1e-7 rad and 1e-8 m) it is at most 2e-5 rad for the cabinet and the drawer opening and for all approaches but the closing drawer's, so
  these are the same path. After the grasp of the door and the valve, 0.017 and 0.008 rad remain: the end effector may rotate freely there,
  and the solvers use that freedom slightly differently.
- **Closing drawer:** another path. At the wrist singularity (between waypoints 1 and 4) LC-IK stays on the continuous branch, with elbow roll and wrist roll 3.14 rad away from
  projection's, which steps across. The elbow roll then exceeds its limit of 2.79 rad. The same for LC-IK with 10 to 3000 waypoints; projection finds no complete path
  with 20 or more. What to report is open.
- **Build:** the demo node of that package needs `nrg_utility_behaviors`, which not every machine has; without it only `exp_planning_times` is built.
- **Known issue, not ours to fix here:** the validation server crashes if a request arrives before it has loaded the robot model. The launch file waits 5 s.

### End-effector paths, for the draft's Fig. 13 (2027-01-02, requested by Janak; replaces a plot of the joint trajectories)

- **Recording:** E1 now also writes the solved trajectories of CCA and RRTConnect, joints and end-effector positions, to
  `/tmp/trajectories_pose_goal_<robot>.csv`, after all planners of a query, so no timing changes. For the current results they were recorded in a separate Spot
  run with these two planners.
- **Choice of the goal:** closest to the 75th percentile of the ratio of the joint distances (RRTConnect / CCA, 111 Spot goals solved by both; 3.25), both in the
  E1 results and in the recorded trajectories: goal 6 (counted from 0), ratio 3.10 in both, 1.29 against 3.98 rad.
- **Describe it as what it is:** an example near the 75th percentile. At the median the two are equally long (ratio 0.99), and RRTConnect is shorter on 56% of the goals.

### Third robot: Spot's body and arm (2027-01-02, requested by Janak)

- **One executable for all robots.** The robot-dependent constants of the node are now a table, and the launch file sets the parameter `robot`, so nothing has to be
  commented in or out. New launch file `cca_approach_exp_spot_body_arm.launch.py`, which calls the one of the Spot arm.
- **Group:** `body_and_arm`, `base_footprint` to `arm0_tool0`, 9 joints, KDL, added to the SRDF in memory. CCA's group is `mobile_body_and_arm`.
- **Limits:** body velocity as shipped (0.1 m/s, 0.1 rad/s), body acceleration 1 m/s^2 and 1 rad/s^2 (10 times the velocity, as for the arm), body x and y within 2 m.
- **Start criteria:** on the arm only, body at 0. The goals' IK solutions and the grasps have to meet the same arm criteria, with the body wherever IK puts it.
- **Metrics:** joint distance of the arm, body translation and body rotation separately, in all CSVs (0 for the other robots) and in `table_body_motion.tex`.
  E1 and gamma CSVs now also have the time of failed plans.
- **`skip_star_planners`** launch argument, for every robot and experiment.
- **Unchanged for the others:** the unrestricted query files of Spot and Kinova are reproduced byte by byte, and so are the sample counts of the first 80 and 126 tasks (I
  stopped these runs early). The analysis with `--robots spot_arm kinova` gives the numbers of the previous commit.
- **NaN paths:** projection can diverge to NaN and report a full path. NaN passes the joint limits and crashed the collision check, in the gamma study at goal 37
  (gamma 100 or 1000). Now counted as `no_path`, with a warning. Once in 150 goals. The library itself is not changed.
- **Results:** see `data/revision/analysis`. Only 18 E2 tasks are solved by all methods, so the medians of that comparison are over few tasks.

### One script for the whole study (2027-01-02, requested by Janak)

- `cca_approach_exp/scripts/run_study.py` runs E1, E2, gamma and unrestricted for the three robots, one at a time, then the real-robot tasks, and then the analysis. How to
  use it on a fresh machine is in the README.
- It starts every program in its own process group and stops the whole group afterwards, since leftovers of an interrupted launch have made later runs hang.
- `ros2 launch` returns 0 even if the node crashed. The script therefore also checks for a crash in the log, for fresh CSVs, and that every query has a result.
- Results are copied to `data/revision` only when all runs have succeeded, so old and new ones are not mixed.
- **Not yet tested on Linux.** The full study has not been run with it either, only the test with 3 queries per run.
