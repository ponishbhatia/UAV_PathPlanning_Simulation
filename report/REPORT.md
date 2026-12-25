# Formation-Based UAV Path Planning: Report

11 UAVs fly past a circular obstacle as a rigid letter shape. This report records what was built, what was
measured, what was wrong with the first version, and what could be done next. Numbers come from
`results/metrics.json` and `results/extra.json`.

![Formation flight, letter A](../results/formation_animation.gif)

## 1. Summary

- Min-time: **11.59 s**. Min-energy: **17.39 s** with **73% less** control energy (letter A, A\*).
- Most of that saving comes from the longer flight. At equal duration the optimiser gains **9%**.
- All 30 flights kept the shape, stayed at least 1.25 from the obstacle and at least 1.60 apart.
- Planners: Dijkstra, A\* and RRT\*. Formations: A, I, T, K, W.

## 2. Problem and set-up

| Item | Value |
|---|---|
| Map | 100 x 100 |
| Start and goal of the formation centre | (8, 50) and (92, 50) |
| Obstacle | disc at (50, 50), radius 10 |
| Drones | 11, radius 0.5, at least 1.5 apart |
| Safety gap to the obstacle | 1.0 (planners keep 1.0 more, used by smoothing) |
| Limits | speed 10, total acceleration 4, start and end at rest |

Pipeline: formation offsets, free space, planner, line-of-sight shortcutting, B-spline smoothing, time law,
simulation and measurement.

## 3. What was wrong with the first version

The first version is kept in `legacy/`. Measured with `python tools/audit_baseline.py legacy`:

| | Old min-time | Old min-energy |
|---|---|---|
| Duration | 10 (fixed) | 10 (fixed) |
| Peak speed | 10.16 | 39.36 |
| Peak acceleration | 79.0 | 5588.7 |
| Energy (integral of a² dt) | 19,491 | 286,513 |

![Old speed and acceleration](../legacy/results/trajectory_comparison.png)

- The "min-energy" run used about 15 times **more** energy than the min-time run.
- Both durations were set to 10, so neither was faster.
- Speed was set from the square root of the turn radius and normalised by its maximum. The radius blows up
  where curvature crosses zero, which produced the spikes.
- The path plot, min-time and min-energy each used a different path.
- The formation itself held, and no drone hit the obstacle.

![Old path](../legacy/results/path_plot.png)

## 4. Formations

Each letter is a set of strokes. Every corner and junction gets a drone, and the rest are spread along the
strokes. Offsets have zero mean and stay constant in flight.

![Formations](../results/formations.png)

## 5. Free space

The formation only translates, so drone $i$ at $c+\delta_i$ is safe when $c$ is at least $R$ from
$o-\delta_i$. The forbidden region for the centre is therefore the union of 11 discs.

![Forbidden region](../results/obstacle_inflation.png)

The simpler choice, one disc of radius $R+\max_i\lVert\delta_i\rVert$, forbids free space:

| Letter | Shortest path, exact union | Shortest path, one disc | Extra |
|---|---|---|---|
| A | 91.17 | 92.29 | 1.2% |
| I | 91.72 | 91.88 | 0.2% |
| T | 90.49 | 93.05 | 2.8% |
| K | 91.88 | 92.70 | 0.9% |
| W | 91.56 | 92.73 | 1.3% |

## 6. Planning

The reference is geometric: the shortest path past one side of the obstacle region is that side of the convex
hull of start, goal and region. It does not depend on any planner.

- **Dijkstra / A\*:** 8-connected unit grid, every edge checked exactly. A\* uses the Euclidean heuristic.
- **RRT\*:** 3000 iterations with rewiring, reported over 20 seeds.
- **Shortcutting:** dynamic programming over points of the raw path, keeping the shortest visible chain.

![All letters and planners](../results/paths_all.png)

| Letter | Planner | Reference | Raw | Shortcut | Smoothed | Nodes | Runtime (s) |
|---|---|---|---|---|---|---|---|
| A | Dijkstra | 91.17 | 98.08 | 91.48 | 90.92 | 7008 | 0.61 |
| A | A* | 91.17 | 98.08 | 91.33 | 90.90 | 1860 | 0.32 |
| A | RRT* | 91.17 | 93.65 | 91.98 | 91.37 | 2539 | 0.52 |
| I | Dijkstra | 91.72 | 98.91 | 92.04 | 91.38 | 7288 | 0.51 |
| I | A* | 91.72 | 98.91 | 91.89 | 91.37 | 2197 | 0.31 |
| I | RRT* | 91.72 | 94.00 | 92.19 | 91.54 | 2545 | 0.58 |
| T | Dijkstra | 90.49 | 97.25 | 90.73 | 90.26 | 6959 | 0.79 |
| T | A* | 90.49 | 97.25 | 90.68 | 90.34 | 1630 | 0.37 |
| T | RRT* | 90.49 | 93.28 | 91.09 | 90.54 | 2539 | 0.51 |
| K | Dijkstra | 91.88 | 98.91 | 92.20 | 91.58 | 7171 | 0.90 |
| K | A* | 91.88 | 98.91 | 92.04 | 91.56 | 2137 | 0.45 |
| K | RRT* | 91.88 | 94.25 | 92.34 | 91.71 | 2522 | 0.56 |
| W | Dijkstra | 91.56 | 98.91 | 91.91 | 91.18 | 6994 | 0.39 |
| W | A* | 91.56 | 98.91 | 92.30 | 91.80 | 2124 | 0.31 |
| W | RRT* | 91.56 | 94.07 | 92.22 | 91.56 | 2518 | 0.49 |

Runtimes are from a 2-core cloud Linux machine.

**Findings**

- Dijkstra and A\* always reach the same grid cost, and A\* expands about a quarter to a third as many cells.
- Shortcutting matters: it takes the grid paths from about 98 to about 92.
- The grid cannot separate the two sides of the obstacle. For W the exact lengths are 91.56 above and
  92.12 below, yet both have the same grid cost, so tie-breaking decides and A\* goes below.
- RRT\* raw paths are shorter than grid paths (any heading is allowed), but after shortcutting all three are
  close. Its result varies with the seed.

## 7. Smoothing

A clamped cubic B-spline follows control points spaced along the shortcut path. The widest spacing that stays
collision-free is used. Curvature is continuous, at most 0.057 for the default seed.

![Planned path](../results/path_plot.png)

![Curvature](../results/curvature.png)

## 8. Trajectories

With $w=v^2$ along the path, the tangential acceleration is $a_t=\tfrac12\,dw/ds$ and the lateral one is
$\kappa w$.

**Min-time.** Limit $w \le \min(v_{max}^2,\ a_{max}/|\kappa|)$, then a forward pass (accelerate) and a
backward pass (brake) with $\sqrt{a_t^2+(\kappa w)^2}\le a_{max}$.

**Min-energy.** For a fixed duration $T = 1.5\,T_{min}$:

$$\min_{w}\int \left(a_t^2+\kappa^2 w^2\right)dt \quad\text{subject to}\quad \int dt \le T$$

and the same speed and acceleration limits. The problem is convex, so the solution is the global optimum for
that path and discretisation. It is solved with cvxpy (Clarabel).

![Speed and acceleration](../results/trajectory_comparison.png)

| Letter A, A\* | Time (s) | Energy per drone | Energy, 11 drones | Peak speed | Peak acceleration |
|---|---|---|---|---|---|
| min-time | 11.59 | 105.93 | 1165.2 | 10.00 | 4.00 |
| min-energy | 17.39 | 28.50 | 313.5 | 6.94 | 2.16 |

![Energy against flight time](../results/energy_vs_time.png)

| Flight time (s) | Optimal | Min-time profile slowed down | Gain |
|---|---|---|---|
| 11.59 | 105.93 | 105.93 | 0.0% |
| 12.75 | 72.26 | 79.59 | 9.2% |
| 14.49 | 49.24 | 54.24 | 9.2% |
| 17.38 | 28.50 | 31.39 | 9.2% |
| 20.28 | 17.95 | 19.77 | 9.2% |
| 23.18 | 12.02 | 13.24 | 9.2% |
| 28.97 | 6.16 | 6.78 | 9.2% |
| 34.77 | 3.56 | 3.92 | 9.2% |

Energy falls roughly as $T^{-3}$, so the duration matters far more than the shape of the speed profile.

### All 30 flights

| Letter | Planner | Type | Time (s) | Distance | Energy per drone | Min clearance | Min spacing |
|---|---|---|---|---|---|---|---|
| A | Dijkstra | min-time | 11.59 | 90.92 | 105.97 | 1.54 | 1.60 |
| A | Dijkstra | min-energy | 17.39 | 90.92 | 28.52 | 1.54 | 1.60 |
| A | A* | min-time | 11.59 | 90.90 | 105.93 | 1.53 | 1.60 |
| A | A* | min-energy | 17.39 | 90.90 | 28.50 | 1.53 | 1.60 |
| A | RRT* | min-time | 11.58 | 90.83 | 105.34 | 1.43 | 1.60 |
| A | RRT* | min-energy | 17.37 | 90.83 | 28.36 | 1.43 | 1.60 |
| I | Dijkstra | min-time | 11.76 | 91.38 | 110.13 | 1.47 | 1.67 |
| I | Dijkstra | min-energy | 17.64 | 91.38 | 28.77 | 1.47 | 1.67 |
| I | A* | min-time | 11.76 | 91.37 | 110.18 | 1.47 | 1.67 |
| I | A* | min-energy | 17.65 | 91.37 | 28.73 | 1.47 | 1.67 |
| I | RRT* | min-time | 11.71 | 91.34 | 109.22 | 1.39 | 1.67 |
| I | RRT* | min-energy | 17.56 | 91.34 | 28.87 | 1.39 | 1.67 |
| T | Dijkstra | min-time | 11.53 | 90.26 | 103.53 | 1.48 | 1.67 |
| T | Dijkstra | min-energy | 17.29 | 90.26 | 27.80 | 1.48 | 1.67 |
| T | A* | min-time | 11.53 | 90.34 | 103.69 | 1.66 | 1.67 |
| T | A* | min-energy | 17.30 | 90.34 | 27.87 | 1.66 | 1.67 |
| T | RRT* | min-time | 11.52 | 90.15 | 102.24 | 1.43 | 1.67 |
| T | RRT* | min-energy | 17.27 | 90.15 | 27.39 | 1.43 | 1.67 |
| K | Dijkstra | min-time | 11.68 | 91.58 | 108.93 | 1.50 | 2.29 |
| K | Dijkstra | min-energy | 17.53 | 91.58 | 29.09 | 1.50 | 2.29 |
| K | A* | min-time | 11.69 | 91.56 | 108.82 | 1.48 | 2.29 |
| K | A* | min-energy | 17.53 | 91.56 | 29.01 | 1.48 | 2.29 |
| K | RRT* | min-time | 11.66 | 91.60 | 106.43 | 1.41 | 2.29 |
| K | RRT* | min-energy | 17.49 | 91.60 | 28.68 | 1.41 | 2.29 |
| W | Dijkstra | min-time | 11.77 | 91.18 | 110.24 | 1.40 | 1.67 |
| W | Dijkstra | min-energy | 17.66 | 91.18 | 28.53 | 1.40 | 1.67 |
| W | A* | min-time | 11.68 | 91.80 | 107.02 | 1.48 | 1.67 |
| W | A* | min-energy | 17.52 | 91.80 | 28.83 | 1.48 | 1.67 |
| W | RRT* | min-time | 11.68 | 91.06 | 108.67 | 1.25 | 1.67 |
| W | RRT* | min-energy | 17.53 | 91.06 | 28.62 | 1.25 | 1.67 |

## 9. Animations for the other letters

| | |
|---|---|
| ![I](../results/formation_animation_I.gif) | ![T](../results/formation_animation_T.gif) |
| ![K](../results/formation_animation_K.gif) | ![W](../results/formation_animation_W.gif) |

## 10. Verification

| Check | Result |
|---|---|
| Straight line, min-time | 11.500 s against $L/v+v/a$ = 11.5 |
| Straight line, min-energy without limits | 28.7998 against $12L^2/T^3$ = 28.8 |
| Forward/backward pass against the convex solver (curved path) | 11.589945 s against 11.589946 s |
| Energy recomputed from drone positions | within 0.23% over 30 flights |
| Formation offset error | below 1e-13 |
| Reference path with one disc | matches tangent-arc-tangent formula |

`python -m pytest -q tests` runs these checks.

## 11. Limitations

- The energy measure ignores hover power. A real multirotor may use **more** battery on the slower flight.
- Time-optimal means optimal for the chosen path, not over all paths.
- Acceleration jumps instantly in the min-time profile. A real vehicle cannot do that.
- Drones are points that track the plan perfectly: no dynamics, wind or controller.
- One static, known obstacle in 2D. Drones start already in formation.
- At the default curvature, min-time does not slow in the turn: lateral acceleration stays under the limit.

## 12. Proposals (not implemented)

1. **Hover power:** minimise $\int (P_0 + k\lVert a\rVert^2)\,dt$, which gives a best flight time instead of a chosen one.
2. **Jerk or snap limits:** remove the acceleration jumps so a real quadrotor can track the profile.
3. **Path and timing together:** direct collocation, to measure what fixing the path costs.
4. **Any-angle planning** (Theta\*) or informed RRT\*, instead of shortcutting afterwards.
5. **Rotating or reshaping formations** to pass gaps, with drone-to-drone collision checks.
6. **Take-off assignment** with the Hungarian algorithm from arbitrary start positions.
7. **Several or moving obstacles**, with replanning.
8. **3D flight** and a quadrotor dynamics model with a tracking controller.

## 13. Reproduce

```bash
pip install -r requirements.txt
python simulate.py --all
python tools/extra_analysis.py
python tools/build_report.py
python -m pytest -q tests
```
