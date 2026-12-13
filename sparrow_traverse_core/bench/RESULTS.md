# Benchmark results (sparrow_traverse_core)

**These are laptop numbers (Apple M1, Release build, single thread, 6 pairs per case, cap 1,000,000 expansions).
They do NOT predict Jetson Orin Nano Super timing. Do not extrapolate.** Every number in the table is measured;
nothing here is estimated. Reproduce: `sparrow_bench 6 1000000`.

Columns: f/n/c = plans found / no-route / capped (expansion or node limit hit). ms and "expanded med" are over
FOUND plans only. "expanded tot" includes failures. Terrain: synthetic, ridge-free, cell 5 m, Safest mode.

| scenario               | grid    | f/n/c | ms median | ms max    | expanded med | expanded tot | peak MiB | notes |
|------------------------|---------|-------|-----------|-----------|--------------|--------------|----------|-------|
| static                 |  96x96  | 6/0/0 |       3.5 |       5.4 |         1923 |        10415 |      0.3 |  |
| static+battery (exact) |  96x96  | 6/0/0 |     169.7 |     223.4 |        44843 |       224285 |      4.8 |  |
| static+battery eps=0.05 |  96x96  | 6/0/0 |       5.7 |       8.1 |         2591 |        14334 |      0.4 |  |
| sunlight               |  96x96  | 6/0/0 |      73.8 |     128.9 |        31100 |       170960 |      9.7 | sun precompute 18 ms, masks 324 KiB |
| sunlight+battery (exact) |  96x96  | 0/0/6 |       0.0 |       0.0 |            0 |      3889662 |     96.0 | sun precompute 18 ms, masks 324 KiB |
| sunlight+battery eps=.05 |  96x96  | 6/0/0 |     169.6 |     364.0 |        60434 |       365903 |     14.4 | sun precompute 18 ms, masks 324 KiB |
| static                 | 256x256 | 6/0/0 |      32.8 |      37.0 |        17296 |        85130 |      2.4 |  |
| static+battery (exact) | 256x256 | 0/0/6 |       0.0 |       0.0 |            0 |      6000000 |     87.2 |  |
| static+battery eps=0.05 | 256x256 | 6/0/0 |      73.0 |     106.0 |        30063 |       165709 |      3.5 |  |
| sunlight               | 256x256 | 5/0/1 |    1941.3 |    3617.6 |       595633 |      3968933 |    171.1 | sun precompute 159 ms, masks 2304 KiB |
| sunlight+battery (exact) | 256x256 | 0/0/6 |       0.0 |       0.0 |            0 |      6000000 |    183.0 | sun precompute 159 ms, masks 2304 KiB |
| sunlight+battery eps=.05 | 256x256 | 1/0/5 |    3022.8 |    3022.8 |       646153 |      5646153 |    110.7 | sun precompute 159 ms, masks 2304 KiB |

## Reading the table
- Static planning is cheap: 3.5 ms median at 96x96, 33 ms at 256x256.
- Sunlight (time dimension) costs ~20x at 96x96 (74 ms) and 256x256 median is 1.94 s, max 3.6 s: that is at or over the
  MR-521 replan budget (2 s) on a laptop, so it is a real risk on the Orin. One of six 256x256 sunlight plans hit the cap.
- Exact battery labels (Pareto on cost and charge) are the worst offender: static+battery exact is 170 ms at 96x96 and
  hit the cap on all six 256x256 plans. `battery_eps = 0.05 Wh` brings static+battery back to 5.7 ms / 73 ms
  (identical costs in the unit tests) but is only partially effective with sunlight (1/6 found at 256x256 under the cap).
- Plans that fail (no route or cap) dominate total work; an infeasible goal makes the time-expanded search exhaust
  the space. A cheap 2D pre-check and an expansion cap are required in the ROS layer (step 5).
- Peak search memory (labels only) is 0.3 MiB static 96x96 up to 183 MiB at the 4M-node cap (256x256 sunlight+battery).

## ORIN (Jetson Orin Nano Super) - NOT YET MEASURED
Record here. Run on the Orin in MAXN SUPER mode with `sudo tegrastats --interval 500 --logfile orin.log` alongside.

| scenario | grid | f/n/c | ms median | ms max | expanded med | peak RAM (tegrastats) | CPU % | power (W) |
|---|---|---|---|---|---|---|---|---|
| _TBD_ | | | | | | | | |
