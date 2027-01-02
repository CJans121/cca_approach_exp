# Full runs, 2027-01-01 (second set, replaces the one of commit `fbbf8d1`)

- **Code:** commit `c9ab1a9`, CCA library `ef16157` (branch `loop-closure-ik-additive`), closed-chain-affordance-ros `7c83b11`.
- **Machine:** Apple M5 Max (18 cores), 48 GB RAM, macOS 27.2.1 (Darwin 27.2.0), on AC power.
- **Compiler:** clang 21.1.8 (arm64), `CMAKE_BUILD_TYPE=Release` (`-O3 -DNDEBUG`), also for the CCA packages.
- **Conditions:** one robot after the other (Spot, then Kinova), one launch per experiment, `rviz:=false`, an untimed warm-up call
  before each query. One-minute load average between experiments 1.2 to 3.7.
- **Queries:** `queries/queries_<robot>.yaml`, 150 independent ones per robot, each with its own start, one goal and one task.
- **`unrestricted/`:** E1 without RRTstar and PRMstar on `queries/queries_<robot>_unrestricted.yaml` (150 start and goal pairs, only
  collision-free).
- **`analysis/`:** output of `python analyze_results.py`.
- **`diagnostics/`:** an earlier diagnostic on the previous queries (commit `fbbf8d1`), not comparable query by query.
