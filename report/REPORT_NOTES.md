# Report notes (running log)

Every number and caveat that may go into the README. Append after each milestone.

## Baseline audit of the old code (2026-12-26)

Command: `python tools/audit_baseline.py <old_code_dir>` (run on a copy in a cloud Linux sandbox).

| | Min-time | Min-energy |
|---|---|---|
| Duration | 10 (fixed) | 10 (fixed) |
| Distance | 101.60 | 97.64 |
| Peak speed | 10.16 | 39.36 |
| Peak acceleration | 79.0 | 5588.7 |
| Integral of a^2 dt | 1.95e4 | 2.87e5 |

Both: formation offset error about 1e-13, minimum clearance from the true obstacle about 2.1,
minimum drone spacing 1.41.

Findings
1. Min-energy uses about 15x more of the energy proxy than min-time.
2. Both durations are hard-coded to 10, so neither is faster.
3. The README observations (faster, smoother, lower energy) do not match the output.
4. Cause of the spikes: speed ~ sqrt(radius of curvature), normalised by its maximum. The radius
   blows up where curvature crosses zero.
5. Min-time flies the raw grid path, min-energy a smoothed one, and `path_plot.png` shows a third.
6. The printed energy is a sum of a^2 over samples (91 vs 500), so the two values are not comparable.
7. Analytic shortest path at inflated radius 13 is 93.78; grid A* gives 101.60 (8.3% longer).

## Open items
- [x] Letters A, I, T, K, W with 11 drones
- [ ] Confirm submission deadline

## M0 to M3 (2026-12-26)

Commands: `python -m pytest -q tests` (27 pass), `python simulate.py --all` (writes `results/metrics.json`),
`python tools/audit_baseline.py legacy` (reproduces the baseline numbers above).
Environment: cloud Linux, numpy 2.5.3, scipy 1.18.1, matplotlib 3.11.2. Runtimes are from that machine.

Config: see `config.py`. Start (8, 50), goal (92, 50) (moved inward from x = 5 and 95 so that every letter
stays on the map). Safety gap 1.0 beyond the drone radius 0.5; planners keep 1.0 extra for smoothing.

### Changes from the plan
- Forbidden region is the exact union of 11 discs, not one disc of radius r + max offset. The reference
  path is therefore the taut side of the convex hull of that union (checked against the closed form for
  one disc).

### Results (RRT*: mean ± std over 20 seeds; others deterministic)

| Letter | Planner | Reference | Raw | Shortcut | vs reference | Smoothed | Min clearance | Max curvature | Nodes | s |
|---|---|---|---|---|---|---|---|---|---|---|
| A | dijkstra | 91.17 | 98.08 | 91.48 ± 0.00 | +0.34% | 90.92 | 1.54 | 0.035 | 7008 | 0.44 |
| A | astar | 91.17 | 98.08 | 91.33 ± 0.00 | +0.18% | 90.90 | 1.53 | 0.036 | 1860 | 0.21 |
| A | rrtstar | 91.17 | 93.65 | 91.98 ± 0.53 | +0.89% | 91.37 | 1.31 | 0.055 | 2539 | 0.48 |
| I | dijkstra | 91.72 | 98.91 | 92.04 ± 0.00 | +0.35% | 91.38 | 1.47 | 0.054 | 7288 | 0.49 |
| I | astar | 91.72 | 98.91 | 91.89 ± 0.00 | +0.19% | 91.37 | 1.47 | 0.054 | 2197 | 0.29 |
| I | rrtstar | 91.72 | 94.00 | 92.19 ± 0.21 | +0.52% | 91.54 | 1.23 | 0.050 | 2545 | 0.46 |
| T | dijkstra | 90.49 | 97.25 | 90.73 ± 0.00 | +0.27% | 90.26 | 1.48 | 0.036 | 6959 | 0.48 |
| T | astar | 90.49 | 97.25 | 90.68 ± 0.00 | +0.21% | 90.34 | 1.66 | 0.036 | 1630 | 0.28 |
| T | rrtstar | 90.49 | 93.28 | 91.09 ± 0.63 | +0.66% | 90.54 | 1.40 | 0.042 | 2539 | 0.39 |
| K | dijkstra | 91.88 | 98.91 | 92.20 ± 0.00 | +0.35% | 91.58 | 1.50 | 0.044 | 7171 | 0.37 |
| K | astar | 91.88 | 98.91 | 92.04 ± 0.00 | +0.17% | 91.56 | 1.48 | 0.045 | 2137 | 0.22 |
| K | rrtstar | 91.88 | 94.25 | 92.34 ± 0.19 | +0.50% | 91.71 | 1.24 | 0.045 | 2522 | 0.41 |
| W | dijkstra | 91.56 | 98.91 | 91.91 ± 0.00 | +0.38% | 91.18 | 1.40 | 0.057 | 6994 | 0.36 |
| W | astar | 91.56 | 98.91 | 92.30 ± 0.00 | +0.81% | 91.80 | 1.48 | 0.035 | 2124 | 0.25 |
| W | rrtstar | 91.56 | 94.07 | 92.22 ± 0.34 | +0.72% | 91.56 | 1.25 | 0.049 | 2518 | 0.48 |

Reference and shortcut lengths use the planning radius (with buffer). Smoothed paths use part of that
buffer, so they can be slightly shorter than the reference. They never go under the safety gap of 1.0.

### Observations and caveats
- The 8-connected grid cannot tell the two sides apart: for I, K and W the raw cost is 98.912 either way
  up to tie-breaking. For W the sides really differ (above 91.56, below 92.12). A* goes below, which is
  why its gap is 0.81%, against 0.19% relative to the side it chose.
- Every planner is within 0.45% of the shortest path on the side it chose (seed 0, shortcut length).
- Shortcutting does most of the work for the grid planners (about 98 to 92).
- A* expands about a quarter to a third as many nodes as Dijkstra. Runtime differences are under a factor of 3.
- RRT* results are for 3000 iterations; "Nodes" is tree size for RRT* and expanded cells for grid planners.
- Smoothing: clamped cubic B-spline; the widest control spacing that stays collision-free is used.
  Curvature is continuous and at most 0.057 for the default seed (turn radius above 17).

## M4 to M7 (2026-12-26)

Commands: `python -m pytest -q tests` (39 pass), `python simulate.py --all` (about 3.5 min on 2 cores).
Fresh virtual environment (cloud Linux, Python 3.13, numpy 2.5.5, cvxpy 1.10.0, clarabel 0.11.1):
install, `python simulate.py` and tests all pass. Not yet run on Windows.

Limits: v_max 10, a_max 4 (total), rest to rest. Min-energy duration = 1.5 T_min.

### Verification
| Check | Result |
|---|---|
| Straight line, min time (L = 90) | 11.500 vs L/v + v/a = 11.5 |
| Straight line, min energy, no limits (L = 90, T = 15) | 28.7998 vs 12 L^2/T^3 = 28.8 |
| Two-pass vs convex solver on the A* path (A) | 11.589945 vs 11.589946 s |
| Energy from drone positions vs optimiser value, 30 runs | within 0.24% |
| Formation offset error, 30 runs | at most 3.4e-14 |
| Min clearance / spacing, 30 runs | 1.25 (required 1.0) / 1.60 (required 1.5) |

### Results over 15 letter and planner combinations
- Min-time: 11.52 to 11.77 s, energy 102.2 to 110.2 per drone.
- Min-energy: 17.27 to 17.66 s, energy 27.4 to 29.1 per drone (73% to 74% less).
- A, A*: 11.59 s / 105.93 against 17.39 s / 28.50. Slowing min-time to 17.39 s gives 31.39, so the
  optimiser itself contributes 9%; the rest is the longer duration (energy scales as T^-3).

### Caveats
- The energy proxy ignores hover power. A real multirotor may use more battery on the slower flight.
- Time-optimal means optimal on the chosen path.
- For A with A*, max curvature 0.036 gives lateral acceleration 3.6 < a_max at full speed, so min-time
  does not slow down in the turn.

### Open
- [ ] Push to GitHub as `end_term/`. The repository currently has `end term/` (space) with `__pycache__`.

## Report and repository layout (2026-12-26)

- Decision: no `end_term/` folder; all files at the root of `main`. (The course guide says only `end_term/` is evaluated.)
- Added `REPORT.md` (built by `tools/build_report.py`) and `tools/extra_analysis.py`.
- One-disc inflation instead of the exact union would lengthen the shortest path by 0.2% (I) to 2.8% (T).
