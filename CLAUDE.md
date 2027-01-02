# cca_approach_exp: context for Claude Code

## Context

Janak is revising his CCA unified paper ("approach, grasp and post-grasp as one closed-chain mechanism"), which
T-RO rejected, for a new submission to T-ASE. The review will be double-anonymous: the paper cites the CCA paper
as [2] in the third person and never calls it "our previous work".

The existing draft (PDF) is the rejected version. It does not yet contain what this repo is being extended to
produce: the new closed-chain IK solver, loop-closure IK (LC-IK), offered next to the original projection solver
from [2]; the comparison against MoveIt's Cartesian planners; or the full-sequence comparison of the unified
planner against MoveIt + CCA. Those results are new and will be written into the revision afterwards. The
current task and its steps are in `PLAN.md`.

## How to work

- Work on the branch `experiment-rebuild`, branched off `main`. Never commit to `main` or `experiment-rerun`,
  and do not push unless Janak asks.
- Build on the existing, tested code on `main` (`cca_approach_exp_node.cpp`, `motion_planning_exp_utils`). Do not
  rewrite it. Ask before any larger restructuring.
- One change per commit. After each change: build, run a smoke test, show Janak the diff and the output, and commit only
  after he approves.
- A smoke test is at most 5 tasks (or goals) per robot, skips RRTstar and PRMstar unless the change touches them, and runs
  both robots in parallel. Larger runs only when Janak asks.
- Commit messages start with a lowercase verb ("add ...", "fix ...", "update ...").
- Keep `PLAN.md` current: tick off steps as they are approved and note anything decided along the way.

## References

- Unified paper draft (PDF, the rejected version): ask Janak for its path. Its experiments section and gamma
  study describe the original pose-goal protocol that the old code on `main` implements.
- `ik_solver_notes.pdf` (Janak's Google Drive): LC-IK formulation, projection convergence rate, and Section 4,
  a derivation predicting that LC-IK results do not depend on gamma. Treat that as a prediction to check.
- Branch `experiment-rerun` in this repo: an earlier rewrite (`cca_exp_node.cpp`) that was too much new code to
  review. Use it as a reference only (Cartesian planner calls, frame handling, analysis script); merge nothing.
- `README.md` on `main`: how the old experiments were launched (Spot offline state publisher plus move_group).
  For the Kinova Gen3 MoveIt setup, check the Kinova launch file in `cca_approach_exp/launch/` and ask Janak.
- Old results and scripts on `main`: `cca_approach_exp/data/`, including
  `data/approach_gamma/plot_approach_gamma_sensitivity.py`.
- CCA library: `CJans121/closed-chain-affordance`, branch `loop-closure-ik-additive` (see the solver section).
  ROS layer: `CJans121/closed-chain-affordance-ros`, branch `devel`.

## The two IK solvers

CCA solves closed-chain IK at every trajectory point. The library offers two formulations, selected by the
`ik_formulation` member of `cc_affordance_planner::PlannerConfig` (in `cc_affordance_planner.hpp`):

- `IkFormulation::PROJECTION` (the default): the original solver from [2]. It takes Newton steps on the secondary
  (task) joint error and then projects back onto the closure constraint; it converges linearly.
- `IkFormulation::LOOP_CLOSURE` ("LC-IK" everywhere in this repo and in the paper): pins the secondary joints at
  each step's goal and runs Newton-Raphson on the closure error in the primary (robot) joints alone, with a damped
  fallback step; it converges quadratically. Details in `ik_solver_notes.pdf`.

The formulation lives in the fork `CJans121/closed-chain-affordance`, branch `loop-closure-ik-additive` (build and
install that branch). With `cca_ros`, set it through `PlanningRequest::planner_config`, the same struct the old
node already sets `ik_max_itr` on; check that `cca_ros` forwards the whole struct to the library, including
`ik_formulation`. Settings to use:

- LC-IK: `ik_max_itr = 200`, `update_method = UpdateMethod::INVERSE`.
- Projection: `ik_max_itr` = [2]'s budget (the old node used 10000), `update_method = UpdateMethod::BEST`.
- Both: the same `accuracy` and closure thresholds (`closure_err_threshold_ang = 1e-4`, `_lin = 1e-5` by default).

## Decisions (settled; do not change without asking)

- **Start criteria (main runs):** every joint at least 15% of its range from both limits, at least 3 cm
  self-collision clearance, translational and rotational manipulability each above the 25th percentile of random
  valid (collision-free) configurations for that robot. Both are sqrt(det(J J^T)), from the position rows and from the
  orientation rows of the EE Jacobian, each with its own threshold. The clearance is the self-clearance between non-adjacent links, and only for link pairs that involve the arm
  (arm against arm, and arm against body or legs), not pairs like Spot's hips. Adjacent links are the pairs disabled
  in the SRDF plus, on Spot, `arm0_base_link` with `arm0_shoulder_pitch` and with `arm0_shoulder_roll`, which are
  never 3 cm apart; these two are still checked for collisions. Use only starts that meet the criteria. All starts are random; named presets (`ready`, `carry`,
  `home`) are not included.
  Thresholds are fixed now and must not be tuned after seeing results; no criterion may depend on any planner's
  outcome.
- **Queries:** 150 independent queries per robot, each with its own start, one goal (E1 and gamma) and one task (E2; 50
  rotations, 50 translations, 50 screws). The unrestricted file has 150 start and goal pairs without the criteria. One launch runs
  all queries of a file.
- **Robots:** Spot arm (`spot_arm` in options, `spot` in file names), Kinova Gen3, and Spot's body and arm (`spot_body_arm`, 9 joints: body x, y, yaw and the arm;
  decided 2027-01-02). The planning group of the last one is defined in this package's launch file (`base_footprint` to `arm0_tool0`, KDL), never in `spot_moveit_config`.
  It has the shipped velocity limits of the body (0.1 m/s, 0.1 rad/s), acceleration limits of 10 times those, as for the arm, and body x and y within 2 m. Its start
  criteria apply to the arm only (group `arm`), with the body starting at 0. Its joint distance is the one of the arm joints; the body's translation (m) and rotation
  (rad) are recorded separately. On Janak's machine it runs without RRTstar and PRMstar (`skip_star_planners:=true`).
- **CCA approaches have 30 waypoints** (`CCA_TRAJECTORY_DENSITY`), about 1 cm per step for the median approach, like
  `computeCartesianPath`, and as many as the post-grasp motion.
- **Timing:** wall clock from the planner call until a `control_msgs` FollowJointTrajectory goal is built, in-process,
  before sending, for every method. Run MoveIt planners inside the node (PlanningPipeline) so no action round trip to
  move_group is counted. Call CCA directly, without the val-and-viz server. The time includes: for OMPL, MoveIt's default
  request adapters (with time parameterization) and the conversion to the message; for `computeCartesianPath`, time
  parameterization with the same method (TOTG) and the conversion; for Pilz, the waypoint check and the
  conversion; for CCA, the waypoint check, uniform timestamps and building the message. The waypoint check covers joint limits and
  collisions at each raw waypoint (the `isStateColliding` check of `computeCartesianPath`), because neither CCA nor Pilz LIN checks its
  path itself. A plan that fails it is a failure, and its time is also recorded separately. So every method's time includes a
  collision check of its own path. CCA's time step is the shortest at which the path's largest joint step stays within the velocity
  scaling the MoveIt planners use (10% of each joint's limit); computing it is timed. The trajectory in the goal is the one that is validated and measured. An untimed
  warm-up call of the first method (CCA in E1 and gamma, Unified in E2) precedes each query.
- **Validation:** same validator for every method, not counted in planning time. Joint limits at waypoints
  (enough under linear joint interpolation); collisions also between waypoints. Path continuity: a path fails (`joint_jump`) if any
  joint changes by more than 1 rad between two consecutive waypoints of the planner's raw output, before time parameterization.
  This holds for every path of `computeCartesianPath`, Pilz LIN and CCA, in all experiments and phases. OMPL paths are exempt: their waypoints are
  joined by straight lines in joint space that are executed as planned. The largest step of every path is recorded.
- **Free grasp (E2):** `Unified_free`, rotation and screw tasks only, 15 candidates in parallel, one thread each, LC-IK:
  theta_grasp = 0, and theta and theta - 360 for each of 45, 90, ..., 315 deg, since the two directions give different approach paths.
  Candidates are the original grasp rotated about the axis: for screws, the approach uses the affordance with zero pitch, so that theta and
  theta - 360 are the same pose. The post-grasp motion keeps the real pitch.
  The time runs until the first candidate passes both phases with the waypoint check and the 1 rad joint jump rule on its raw
  waypoints, or until all 15 failed. Only the chosen one is validated. No baseline gets this variant, and the fixed-grasp results stay as they are.
- **Metrics:** joint distance between waypoints; EE position and rotation distance summed along the
  joint-interpolated path (fine resampling, about 0.01 rad), not between waypoints only. Record the waypoint
  count too (a separate CCA benefit). Final pose error. The largest joint step is recorded for the continuity rule, not compared as a metric.
- **Hybrid (analysis only, no runs):** "CCA + RRTConnect fallback" (E1) and "Unified + MoveIt (RRTConnect) + CCA (LC-IK) fallback" (E2, fixed
  grasp): the first method's result if it succeeds, otherwise the fallback's, with the time of both. Computed from the separate results.
  The full system (E2, all tasks) does the same with Unified's free grasp on rotations and screws and the fixed one on translations.
  On the common set the first two equal CCA (Unified) by construction, so its median and mean time are given over its solved queries.
- **Reporting:** medians [IQR] in tables; success over all queries with 95% Wilson intervals.

## Known pitfalls (already hit; do not lose time on these)

- Spot MoveIt frames: use `arm0_base_link` and `arm0_tool0`; CCA's tool frame name (`cca_arm_tool_frame`) is not a
  URDF link. Kinova: `base_link`, `end_effector_link`. Verify MoveIt FK and CCA FK agree before running.
- Offline Spot: nothing publishes `odom -> base_footprint`, so `computeCartesianPath` fails with a TF error. Run
  `ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_footprint`.
- Pilz is already loaded by Spot's move_group (default config builder); no extra config needed there.
- `computeCartesianPath`: count success only at fraction 1.0; eef_step 0.01 m; MoveIt's jump check is off (`JumpThreshold(0.0)`), so the
  validator's 1 rad rule is the only check on IK branch flips. Pilz also rejects jumps itself, through its joint velocity limits.
- Pilz LIN checks self-collision only at the goal, not along its path, and never collisions with the scene. The node
  therefore checks its waypoints within the planning time.
- RRTstar and PRMstar always use the full planning time; their time is a setting, not a result.
- move_group crashes (GLUT on a non-main thread) when loading the depth-camera octomap updaters in
  `spot_moveit_config/config/sensors_3d.yaml`; rename that file locally (never commit the rename).
- `cca_ros` lives in `~/ws_cca_ros`; source it before `~/ws_spot`. Do not wrap runs in
  `caffeinate ... zsh -c` (macOS strips DYLD paths, so `libcca_ros.dylib` is not found); run
  `caffeinate -i -w $$ &` separately instead.
- ROS parameters: values in YAML parameter files override launch-file overrides here; pass run-specific values
  (output paths, mode) only one way. Auto-declaring parameter overrides clashes with
  `cca_ros::CcaRos::get_planning_group_info_map`, which declares its own parameters.
- After switching the CCA library branch, rebuild and reinstall it, then rebuild `cca_ros` and this package, so
  nothing links against an old copy without `ik_formulation`.
- After editing config YAML, rebuild (`colcon build --packages-select cca_approach_exp`): launch reads the
  installed copy.
- OMPL is random: approach plans differ between runs, so E2's ablation must reuse the same MoveIt plan for both
  post-grasp solvers.
