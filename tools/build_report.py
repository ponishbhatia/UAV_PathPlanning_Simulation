"""Write report/REPORT.md from results/metrics.json and results/extra.json.

    python simulate.py --all && python tools/extra_analysis.py && python tools/build_report.py
"""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

TEMPLATE = r"""# Formation-Based UAV Path Planning: Report

11 UAVs fly past a circular obstacle as a rigid letter shape. This report records what was built, what was
measured, what was wrong with the first version, and what could be done next. Numbers come from
`results/metrics.json` and `results/extra.json`.

![Formation flight, letter A](results/formation_animation.gif)

## 1. Summary

- Min-time: **@T_FAST@ s**. Min-energy: **@T_SLOW@ s** with **@SAVE@% less** control energy (letter A, A\*).
- Most of that saving comes from the longer flight. At equal duration the optimiser gains **@OPT@%**.
- All @RUNS@ flights kept the shape, stayed at least @CLEAR@ from the obstacle and at least @SPACE@ apart.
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

![Old speed and acceleration](legacy/results/trajectory_comparison.png)

- The "min-energy" run used about 15 times **more** energy than the min-time run.
- Both durations were set to 10, so neither was faster.
- Speed was set from the square root of the turn radius and normalised by its maximum. The radius blows up
  where curvature crosses zero, which produced the spikes.
- The path plot, min-time and min-energy each used a different path.
- The formation itself held, and no drone hit the obstacle.

![Old path](legacy/results/path_plot.png)

## 4. Formations

Each letter is a set of strokes. Every corner and junction gets a drone, and the rest are spread along the
strokes. Offsets have zero mean and stay constant in flight.

![Formations](results/formations.png)

## 5. Free space

The formation only translates, so drone $i$ at $c+\delta_i$ is safe when $c$ is at least $R$ from
$o-\delta_i$. The forbidden region for the centre is therefore the union of 11 discs.

![Forbidden region](results/obstacle_inflation.png)

The simpler choice, one disc of radius $R+\max_i\lVert\delta_i\rVert$, forbids free space:

| Letter | Shortest path, exact union | Shortest path, one disc | Extra |
|---|---|---|---|
@INFLATION@

## 6. Planning

The reference is geometric: the shortest path past one side of the obstacle region is that side of the convex
hull of start, goal and region. It does not depend on any planner.

- **Dijkstra / A\*:** 8-connected unit grid, every edge checked exactly. A\* uses the Euclidean heuristic.
- **RRT\*:** 3000 iterations with rewiring, reported over 20 seeds.
- **Shortcutting:** dynamic programming over points of the raw path, keeping the shortest visible chain.

![All letters and planners](results/paths_all.png)

| Letter | Planner | Reference | Raw | Shortcut | Smoothed | Nodes | Runtime (s) |
|---|---|---|---|---|---|---|---|
@PLANNING@

Runtimes are from a 2-core cloud Linux machine.

**Findings**

- Dijkstra and A\* always reach the same grid cost, and A\* expands about a quarter to a third as many cells.
- Shortcutting matters: it takes the grid paths from about 98 to about 92.
- The grid cannot separate the two sides of the obstacle. For W the exact lengths are @W_ABOVE@ above and
  @W_BELOW@ below, yet both have the same grid cost, so tie-breaking decides and A\* goes below.
- RRT\* raw paths are shorter than grid paths (any heading is allowed), but after shortcutting all three are
  close. Its result varies with the seed.

## 7. Smoothing

A clamped cubic B-spline follows control points spaced along the shortcut path. The widest spacing that stays
collision-free is used. Curvature is continuous, at most @KMAX@ for the default seed.

![Planned path](results/path_plot.png)

![Curvature](results/curvature.png)

## 8. Trajectories

With $w=v^2$ along the path, the tangential acceleration is $a_t=\tfrac12\,dw/ds$ and the lateral one is
$\kappa w$.

**Min-time.** Limit $w \le \min(v_{max}^2,\ a_{max}/|\kappa|)$, then a forward pass (accelerate) and a
backward pass (brake) with $\sqrt{a_t^2+(\kappa w)^2}\le a_{max}$.

**Min-energy.** For a fixed duration $T = 1.5\,T_{min}$:

$$\min_{w}\int \left(a_t^2+\kappa^2 w^2\right)dt \quad\text{subject to}\quad \int dt \le T$$

and the same speed and acceleration limits. The problem is convex, so the solution is the global optimum for
that path and discretisation. It is solved with cvxpy (Clarabel).

![Speed and acceleration](results/trajectory_comparison.png)

| Letter A, A\* | Time (s) | Energy per drone | Energy, 11 drones | Peak speed | Peak acceleration |
|---|---|---|---|---|---|
@DEFAULT@

![Energy against flight time](results/energy_vs_time.png)

| Flight time (s) | Optimal | Min-time profile slowed down | Gain |
|---|---|---|---|
@SWEEP@

Energy falls roughly as $T^{-3}$, so the duration matters far more than the shape of the speed profile.

### All @RUNS@ flights

| Letter | Planner | Type | Time (s) | Distance | Energy per drone | Min clearance | Min spacing |
|---|---|---|---|---|---|---|---|
@FLIGHTS@

## 9. Animations for the other letters

| | |
|---|---|
| ![I](results/formation_animation_I.gif) | ![T](results/formation_animation_T.gif) |
| ![K](results/formation_animation_K.gif) | ![W](results/formation_animation_W.gif) |

## 10. Verification

| Check | Result |
|---|---|
| Straight line, min-time | 11.500 s against $L/v+v/a$ = 11.5 |
| Straight line, min-energy without limits | 28.7998 against $12L^2/T^3$ = 28.8 |
| Forward/backward pass against the convex solver (curved path) | 11.589945 s against 11.589946 s |
| Energy recomputed from drone positions | within @FD@% over @RUNS@ flights |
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
"""


def build():
    with open(os.path.join(ROOT, "results", "metrics.json")) as f:
        d = json.load(f)
    with open(os.path.join(ROOT, "results", "extra.json")) as f:
        extra = json.load(f)
    res = d["default"]["results"]
    fast, slow = res["min-time"], res["min-energy"]
    flights = d["trajectories"]
    stretched = next(r for r in d["energy_sweep"] if r["factor"] == 1.5)["stretched_min_time"]
    names = {"dijkstra": "Dijkstra", "astar": "A*", "rrtstar": "RRT*"}
    w = next(r for r in extra if r["letter"] == "W")
    fill = {
        "T_FAST": f"{fast['time']:.2f}",
        "T_SLOW": f"{slow['time']:.2f}",
        "SAVE": f"{100 * (1 - slow['energy_per_drone'] / fast['energy_per_drone']):.0f}",
        "OPT": f"{100 * (1 - slow['energy_per_drone'] / stretched):.0f}",
        "RUNS": str(len(flights)),
        "CLEAR": f"{min(r['min_clearance'] for r in flights):.2f}",
        "SPACE": f"{min(r['min_spacing'] for r in flights):.2f}",
        "INFLATION": "\n".join(
            f"| {r['letter']} | {r['union_length']:.2f} | {r['disc_length']:.2f} | "
            f"{100 * (r['disc_length'] / r['union_length'] - 1):.1f}% |" for r in extra),
        "PLANNING": "\n".join(
            f"| {r['letter']} | {names[r['planner']]} | {r['reference_length']:.2f} | {r['raw_length'][0]:.2f} | "
            f"{r['length'][0]:.2f} | {r['smooth_length'][0]:.2f} | {r['nodes'][0]:.0f} | {r['seconds'][0]:.2f} |"
            for r in d["planning"]),
        "W_ABOVE": f"{w['above']:.2f}",
        "W_BELOW": f"{w['below']:.2f}",
        "KMAX": f"{max(r['max_curvature'][0] for r in d['planning']):.3f}",
        "DEFAULT": "\n".join(
            f"| {n} | {m['time']:.2f} | {m['energy_per_drone']:.2f} | {m['energy_swarm']:.1f} | "
            f"{m['peak_speed']:.2f} | {m['peak_accel']:.2f} |" for n, m in res.items()),
        "SWEEP": "\n".join(
            f"| {r['time']:.2f} | {r['optimal']:.2f} | {r['stretched_min_time']:.2f} | "
            f"{100 * (1 - r['optimal'] / r['stretched_min_time']):.1f}% |" for r in d["energy_sweep"]),
        "FLIGHTS": "\n".join(
            f"| {r['letter']} | {names[r['planner']]} | {r['kind']} | {r['time']:.2f} | {r['distance']:.2f} | "
            f"{r['energy_per_drone']:.2f} | {r['min_clearance']:.2f} | {r['min_spacing']:.2f} |" for r in flights),
        "FD": f"{100 * max(abs(r['energy_from_positions'] / r['energy_per_drone'] - 1) for r in flights):.2f}",
    }
    text = TEMPLATE
    for key, value in fill.items():
        text = text.replace(f"@{key}@", value)
    # image paths are relative to report/
    return text.replace("](results/", "](../results/").replace("](legacy/", "](../legacy/")


if __name__ == "__main__":
    with open(os.path.join(ROOT, "report", "REPORT.md"), "w", encoding="utf-8", newline="\n") as f:
        f.write(build())
    print("wrote report/REPORT.md")
