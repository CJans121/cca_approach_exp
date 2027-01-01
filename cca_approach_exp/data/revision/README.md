# Full runs, 2027-01-01

- **Code:** commit `161de9a`, CCA library `ef16157` (branch `loop-closure-ik-additive`), closed-chain-affordance-ros `7c83b11`.
- **Machine:** Apple M5 Max (18 cores), 48 GB RAM, macOS 27.2.1 (Darwin 27.2.0), on AC power.
- **Compiler:** clang 21.1.8 (arm64), `CMAKE_BUILD_TYPE=Release` (`-O3 -DNDEBUG`), also for the CCA packages.
- **Conditions:** one robot after the other (Spot, then Kinova), `rviz:=false`, an untimed warm-up call before each query, load
  average 1.6 to 2.8 between experiments. Spot's idle move_group and state publishers stayed up during the Kinova runs by
  mistake; they used about 2% of one core.
- **Queries:** `queries/queries_<robot>.yaml`, 5 starts with 30 goals and 30 tasks each.
- **`unrestricted/`:** E1 without RRTstar and PRMstar on `queries/queries_<robot>_unrestricted.yaml`. These were sampled with
  seed 1 after temporarily setting `START_JOINT_MARGIN`, `START_SELF_CLEARANCE`, `START_MANIPULABILITY_PERCENTILE` and
  `NUM_TASKS` to 0 and leaving out the nominal starts: the first 5 collision-free random configurations, and goals that only
  need a collision-free IK solution.
- **`analysis/`:** output of `python analyze_results.py`.
