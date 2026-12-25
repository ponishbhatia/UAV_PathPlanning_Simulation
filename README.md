# Formation-Based UAV Path Planning

A 2D simulation of 11 UAVs that fly past a circular obstacle while holding the shape of a letter.
The path is planned with **A\*** (also **Dijkstra** and **RRT\***), smoothed with a cubic B-spline, and flown two
ways: **minimum time** and **minimum energy**.

![Formation flight](results/formation_animation.gif)

**Full write-up with all findings, figures and proposals: [report/REPORT.md](report/REPORT.md)**

## Quick start

```bash
git clone https://github.com/ponishbhatia/UAV_PathPlanning_Simulation.git
cd UAV_PathPlanning_Simulation
pip install -r requirements.txt
python simulate.py
```

No window opens. It prints a table (time, distance, energy, peak speed and acceleration, clearance, spacing)
and writes the plots and `formation_animation.gif` to `results/`.

```bash
python simulate.py --letter K --planner rrtstar   # --letter A|I|T|K|W  --planner dijkstra|astar|rrtstar
python simulate.py --all                          # all combinations, all animations, metrics.json (a few minutes)
python -m pytest -q tests
```

## How it works

```mermaid
flowchart LR
    A[Letter offsets] --> B[Free space of the centre]
    B --> C[Dijkstra / A* / RRT*]
    C --> D[Shortcut and B-spline]
    D --> E[Min-time]
    D --> F[Min-energy]
    E --> G[Simulate, measure, animate]
    F --> G
```

- **Obstacle:** the formation only translates, so the forbidden region for its centre is the union of 11
  shifted discs, one per drone.
- **Min-time:** curvature speed limit, then a forward and a backward pass, with speed at most 10 and total
  acceleration at most 4. It is time-optimal for the chosen path, not over all paths.
- **Min-energy:** convex optimisation of the speed profile along the same path for a fixed duration.
- **Formation:** each drone holds one fixed point of the letter, at `centre(t) + offset`. Drones start in formation.

## Repository layout

| Path | Contents |
|---|---|
| `simulate.py` | runs everything, measures, plots, animates |
| `config.py` | every constant |
| `map_setup.py` | obstacle, free space, reference shortest path |
| `path_planner.py` | Dijkstra, A\*, RRT\*, shortcutting |
| `trajectory.py` | smoothing, min-time and min-energy |
| `formation.py` | letter shapes |
| `results/` | plots, animations, `metrics.json` |
| `tests/` | checks against closed-form answers and the README/report numbers |
| `tools/` | report builder, extra measurements, audit of the old version |
| `legacy/` | the first version, kept for comparison |
| `report/` | full report and running log |

## Results

![Path](results/path_plot.png)

![Speed and acceleration](results/trajectory_comparison.png)

### Observation (letter A, A\*)

| | Time (s) | Distance | Energy per drone | Peak speed | Peak acceleration |
|---|---|---|---|---|---|
| Min-time | 11.59 | 90.90 | 105.93 | 10.00 | 4.00 |
| Min-energy | 17.39 | 90.90 | 28.50 | 6.94 | 2.16 |

**Min-time is faster** by 5.80 s (33% less time). **Min-energy uses less energy**: 73% less.

Most of that saving comes from allowing 50% more time (a design choice, `ENERGY_TIME_FACTOR = 1.5`).
Simply slowing the min-time profile to 17.39 s would give 31.39; optimising the speed profile for that duration
gives 28.50, a further 9%.

![Energy against flight time](results/energy_vs_time.png)

Across all 15 letter and planner combinations, min-energy uses 73% to 74% less energy than min-time.

**Energy here means the integral of |a|² dt**, a measure of control effort. It leaves out the power a real
multirotor spends just hovering, which grows with flight time, so it does not show that the slower flight saves
battery.

### Planners

![All letters and planners](results/paths_all.png)

Path length after shortcutting, compared with the geometric shortest path (RRT\*: mean of 20 seeds):

| Letter | Shortest | Dijkstra | A\* | RRT\* |
|---|---|---|---|---|
| A | 91.17 | 91.48 | 91.33 | 91.98 |
| I | 91.72 | 92.04 | 91.89 | 92.19 |
| T | 90.49 | 90.73 | 90.68 | 91.09 |
| K | 91.88 | 92.20 | 92.04 | 92.34 |
| W | 91.56 | 91.91 | 92.30 | 92.22 |

- Dijkstra and A\* find the same grid cost; A\* expands about a quarter to a third as many cells.
- The 8-connected grid cannot always tell the two sides of the obstacle apart. For W, A\* passes the longer side.
