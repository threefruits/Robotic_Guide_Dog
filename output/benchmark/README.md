# Planning times on Apple M2

The C++17 Release build uses acados v0.6.2. Each row pools three runs of the named scenario. The scenarios have different maps, horizons and stopping criteria, so their timings describe different workloads.

| Planner | Calls | Mean ms | Median ms | P95 ms | Max ms | Calls over interval |
|---|---:|---:|---:|---:|---:|---:|
| Hybrid, junction | 69 | 128.17 | 111.43 | 277.68 | 552.57 | 0 |
| Hybrid, local | 39 | 72.04 | 71.98 | 90.35 | 99.60 | 0 |
| Hybrid, corridor | 117 | 131.71 | 122.14 | 224.64 | 501.80 | 0 |
| Comfort H2, human | 123 | 44.29 | 1.15 | 183.97 | 457.29 | 1 |
| Comfort H2, robot | 615 | 0.80 | 0.79 | 1.22 | 2.29 | 0 |
| Comfort H1, human | 426 | 6.01 | 0.48 | 17.91 | 245.62 | 0 |
| Comfort H1, robot | 2130 | 0.51 | 0.48 | 0.65 | 1.31 | 0 |
| CANINE, rigid guide | 147 | 4.28 | 4.06 | 7.89 | 15.63 | 0 |

## How to read the results

The [per-call log](calls.csv) compares elapsed wall time with each command's simulated duration. All **225 hybrid planning calls** finished within their simulated intervals. Comfort planning uses 400 ms for a human step and 80 ms for a robot step. These are offline simulations. They advance by the commanded interval even when computation takes longer.

The [summary](summary.csv) reports throughput as 1,000 divided by mean milliseconds. The simulated call rate counts decisions per active second. The door planner makes no planning calls during the 7.225 s opening phase. Its 40 Hz handoff checks are separate from planning.

## Measurement procedure

A door run warmed up the solvers. The six scenarios then ran sequentially in rotating order. The hybrid planner used four parallel acados instances with deterministic selection. The table reports pooled calls and nearest-rank 95th percentiles. Timings depend on host load.

- Hybrid timing includes preview, binary mode enumeration, numerical retries and validation. Each admissible sequence gives one continuous optimization problem per pass.
- The human stage includes preview, gait search and continuous optimization. The robot stage times each tracking solve. The two stages are timed separately. State estimation and spool simulation are excluded.
- CANINE timing covers target selection, preparation of the panel obstacle and the validated rigid-guide plan. The parked phase and final docking correction do not invoke MPC.
- Initialization, simulated sensing during motion, plant integration, rendering and file export are excluded.

The simulated corridor survey averaged 17.82 ms and its A* search averaged 54.59 ms. Human A* with the robot feasibility search averaged 26.45 ms for H2 and 25.48 ms for H1. CANINE uses fixed task waypoints.

[Demonstrations](../../README.md) · [Formulations](../../METHOD.md) · [Simulation results](../../RUNNING.md#recorded-results)
