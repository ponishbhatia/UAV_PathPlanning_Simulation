"""Formation flight: plan, smooth, time (min-time and min-energy), simulate, plot.

    python simulate.py                              # letter A, A*
    python simulate.py --letter K --planner rrtstar
    python simulate.py --all                        # every letter and planner, plus all animations
    python simulate.py --no-anim                    # skip the GIF
"""
import argparse
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

import config as cfg
from formation import min_separation, offsets
from map_setup import Space, path_length, reference_path
from path_planner import plan
from trajectory import min_energy, min_time, smooth

RESULTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")


def run(letter, planner, seed=cfg.DEFAULT_SEED):
    off = offsets(letter)
    safe, planning = Space(off), Space(off, cfg.PLAN_BUFFER)
    raw, short, info = plan(planning, planner, seed)
    path = smooth(safe, short)
    info.update(smooth_length=path.length, max_curvature=float(np.abs(path.kappa).max()),
                spacing=path.spacing, clearance=safe.clearance(path.xy))
    return safe, planning, raw, short, path, info


def draw_map(ax, planning, letter):
    ax.add_patch(plt.Circle(cfg.OBSTACLE_CENTER, cfg.OBSTACLE_RADIUS, color="red", label="Obstacle", zorder=1))
    th = np.linspace(0, 2 * np.pi, 200)
    for i, c in enumerate(planning.centers):       # union of discs = forbidden centroid region
        ax.fill(c[0] + planning.radius * np.cos(th), c[1] + planning.radius * np.sin(th),
                color="#ffdcb0", lw=0, zorder=0, label="Forbidden for centroid" if i == 0 else None)
    ax.plot(*cfg.START, "go", label="Start")
    ax.plot(*cfg.GOAL, "bs", label="Goal")
    ax.plot(*(np.array(cfg.START) + planning.offsets).T, "k.", ms=4, label=f"Formation '{letter}'")
    ax.set(xlim=(0, cfg.MAP_SIZE), ylim=(0, cfg.MAP_SIZE), xlabel="x", ylabel="y", aspect="equal")


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, name), dpi=150)
    plt.close(fig)


def plot_single(letter, planner, planning, raw, short, path):
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_map(ax, planning, letter)
    ax.plot(*raw.T, color="gray", lw=1, label="Raw planner path")
    ax.plot(*short.T, "k--", lw=1, label="Shortcut waypoints")
    ax.plot(*path.xy.T, "b", lw=2, label="Smoothed centroid path")
    ax.set_title(f"Path planning: {planner}, letter {letter}")
    ax.legend(loc="upper left", fontsize=8)
    save(fig, "path_plot.png")

    fig, ax = plt.subplots(figsize=(8, 3.5))
    ax.plot(path.s, path.kappa)
    ax.set(xlabel="arc length s", ylabel="signed curvature (1/unit)",
           title=f"Curvature of the smoothed path ({planner}, {letter})")
    save(fig, "curvature.png")


def plot_formations():
    fig, axs = plt.subplots(1, len(cfg.LETTERS), figsize=(3 * len(cfg.LETTERS), 3.6))
    for ax, letter in zip(axs, cfg.LETTERS):
        off = offsets(letter)
        ax.plot(*off.T, "o")
        ax.set(title=f"{letter}: {len(off)} drones, min gap {min_separation(off):.2f}",
               xlim=(-6, 6), ylim=(-7, 7), aspect="equal", xlabel="dx", ylabel="dy")
    save(fig, "formations.png")


def benchmark():
    rows, fig_data = [], {}
    for letter in cfg.LETTERS:
        planning = Space(offsets(letter), cfg.PLAN_BUFFER)
        ref = path_length(reference_path(planning))
        for planner in cfg.PLANNERS:
            seeds = cfg.RRT_SEEDS if planner == "rrtstar" else (cfg.DEFAULT_SEED,)
            infos = []
            for seed in seeds:
                _, planning, raw, short, path, info = run(letter, planner, seed)
                infos.append(info)
                if seed == cfg.DEFAULT_SEED:
                    fig_data[letter, planner] = (planning, path)
            stat = lambda k: [float(np.mean([i[k] for i in infos])), float(np.std([i[k] for i in infos]))]
            row = {"letter": letter, "planner": planner, "runs": len(seeds), "reference_length": ref}
            row.update({k: stat(k) for k in ("raw_length", "length", "smooth_length", "seconds",
                                             "nodes", "max_curvature")})
            row["min_clearance"] = min(i["clearance"] for i in infos)
            row["above_reference_pct"] = 100 * (row["length"][0] / ref - 1)
            rows.append(row)
            print(f"{letter} {planner:8s} ref {ref:6.2f} | raw {row['raw_length'][0]:6.2f} "
                  f"| shortcut {row['length'][0]:6.2f} +-{row['length'][1]:4.2f} "
                  f"(+{row['above_reference_pct']:.2f}%) | smooth {row['smooth_length'][0]:6.2f} "
                  f"| clear {row['min_clearance']:.2f} | kmax {row['max_curvature'][0]:.3f} "
                  f"| nodes {row['nodes'][0]:6.0f} | {row['seconds'][0]:.2f} s", flush=True)

    fig, axs = plt.subplots(2, 3, figsize=(15, 8.5))
    for ax, letter in zip(axs.flat, cfg.LETTERS):
        draw_map(ax, fig_data[letter, "astar"][0], letter)
        for planner, style in zip(cfg.PLANNERS, ("-", "--", ":")):
            ax.plot(*fig_data[letter, planner][1].xy.T, style, lw=2, label=planner)
        ax.set(title=f"Letter {letter}", ylim=(15, 85))
    handles, labels = axs.flat[0].get_legend_handles_labels()
    labels = ["Formation" if l.startswith("Formation") else l for l in labels]
    axs.flat[-1].legend(handles, labels, loc="center")
    axs.flat[-1].axis("off")
    save(fig, "paths_all.png")
    return rows


def trajectories(path):
    fast = min_time(path)
    return {"min-time": fast, "min-energy": min_energy(path, cfg.ENERGY_TIME_FACTOR * fast.duration)}


def measure(letter, traj, rate=100):
    """Fly all drones and measure from their positions, independently of the optimiser."""
    off = offsets(letter)
    n = int(np.ceil(traj.duration * rate)) + 1
    t = np.linspace(0, traj.duration, n)
    centre, speed, accel = traj.samples(t)
    drones = centre[:, None] + off[None]                               # (time, drone, 2)
    offset_error = np.abs(drones - drones.mean(1, keepdims=True) - off[None]).max()
    gap = np.linalg.norm(drones - np.array(cfg.OBSTACLE_CENTER), axis=2)
    pair = np.linalg.norm(drones[:, :, None] - drones[:, None], axis=3)
    i, j = np.triu_indices(len(off), 1)
    acc_fd = np.diff(centre, 2, axis=0) / (t[1] - t[0]) ** 2
    return {
        "time": traj.duration,
        "distance": path_length(drones[:, 0]),
        "energy_per_drone": traj.energy,
        "energy_swarm": traj.energy * len(off),
        "energy_from_positions": float((acc_fd ** 2).sum() * (t[1] - t[0])),
        "peak_speed": float(speed.max()),
        "peak_accel": float(accel.max()),
        "min_clearance": float(gap.min() - cfg.OBSTACLE_RADIUS - cfg.DRONE_RADIUS),
        "min_spacing": float(pair[:, i, j].min()),
        "max_offset_error": float(offset_error),
    }


def print_summary(letter, planner, results):
    print(f"\nLetter {letter}, planner {planner}, {cfg.N_DRONES} drones")
    print(f"{'':12s}{'time':>8s}{'distance':>10s}{'E/drone':>9s}{'E swarm':>9s}{'v max':>7s}"
          f"{'a max':>7s}{'clear':>7s}{'spacing':>9s}")
    for name, m in results.items():
        print(f"{name:12s}{m['time']:8.2f}{m['distance']:10.2f}{m['energy_per_drone']:9.2f}"
              f"{m['energy_swarm']:9.1f}{m['peak_speed']:7.2f}{m['peak_accel']:7.2f}"
              f"{m['min_clearance']:7.2f}{m['min_spacing']:9.2f}")


def plot_trajectories(letter, planner, trajs):
    fig, (av, aa) = plt.subplots(1, 2, figsize=(12, 4))
    for (name, tr), color in zip(trajs.items(), ("C0", "C1")):
        t = np.linspace(0, tr.duration, 3000)
        _, speed, accel = tr.samples(t)
        av.plot(t, speed, color=color, label=name)
        aa.plot(t, accel, color=color, label=name)
    av.axhline(cfg.V_MAX, color="gray", ls=":", label="v_max")
    aa.axhline(cfg.A_MAX, color="gray", ls=":", label="a_max")
    av.set(title="Speed vs time", xlabel="time (s)", ylabel="speed (units/s)")
    aa.set(title="Acceleration magnitude vs time", xlabel="time (s)", ylabel="|a| (units/s^2)")
    av.legend()
    aa.legend()
    fig.suptitle(f"Letter {letter}, planner {planner}")
    save(fig, "trajectory_comparison.png")


def energy_sweep(path):
    fast = min_time(path)
    rows = []
    for f in cfg.ENERGY_SWEEP:
        opt = fast if f == 1.0 else min_energy(path, f * fast.duration)
        rows.append({"factor": f, "time": f * fast.duration, "optimal": opt.energy,
                     "stretched_min_time": fast.energy / f ** 3})
    return rows


def plot_sweep(letter, planner, rows):
    fig, ax = plt.subplots(figsize=(7, 4.5))
    t = [r["time"] for r in rows]
    ax.plot(t, [r["stretched_min_time"] for r in rows], "o--", label="min-time profile, slowed down")
    ax.plot(t, [r["optimal"] for r in rows], "o-", label="optimal for this duration")
    ax.axvline(cfg.ENERGY_TIME_FACTOR * t[0], color="gray", ls=":", label="chosen min-energy duration")
    ax.set(title=f"Energy against flight time ({letter}, {planner})", xlabel="flight time T (s)",
           ylabel="integral of |a|^2 dt per drone")
    ax.legend()
    save(fig, "energy_vs_time.png")


def animate(letter, trajs, planning, filename):
    off = offsets(letter)
    end = max(tr.duration for tr in trajs.values())
    times = np.arange(0, end + 1.0, 1.0 / cfg.ANIM_FPS)          # one clock; 1 s hold at the end
    data = {name: tr.samples(times)[0] for name, tr in trajs.items()}
    fig, axs = plt.subplots(1, len(trajs), figsize=(10, 4.2), dpi=72)
    artists = []
    for ax, (name, tr) in zip(axs, trajs.items()):
        ax.add_patch(plt.Circle(cfg.OBSTACLE_CENTER, cfg.OBSTACLE_RADIUS, color="red", label="Obstacle"))
        ax.plot(*cfg.START, "go", label="Start")
        ax.plot(*cfg.GOAL, "ms", label="Goal")
        ax.plot(*tr.path.xy.T, color="gray", lw=0.8, label="Centroid path")
        dots, = ax.plot([], [], "b.", ms=7, label="UAVs")
        clock = ax.text(0.02, 0.95, "", transform=ax.transAxes, va="top")
        ax.set(xlim=(0, cfg.MAP_SIZE), ylim=(15, 85), aspect="equal", xlabel="x", ylabel="y",
               title=f"{name} (T = {tr.duration:.2f} s)")
        ax.legend(loc="lower right", fontsize=7)
        artists.append((name, tr, dots, clock))
    fig.suptitle(f"Formation '{letter}': both runs on the same clock")
    fig.tight_layout()

    def update(k):
        out = []
        for name, tr, dots, clock in artists:
            dots.set_data(*(data[name][k] + off).T)
            clock.set_text(f"t = {min(times[k], tr.duration):5.2f} s"
                           + ("  arrived" if times[k] >= tr.duration else ""))
            out += [dots, clock]
        return out

    FuncAnimation(fig, update, frames=len(times)).save(
        os.path.join(RESULTS, filename), writer=PillowWriter(fps=cfg.ANIM_FPS))
    plt.close(fig)


def benchmark_trajectories(planner_for_anim, animate_all):
    rows = []
    for letter in cfg.LETTERS:
        for planner in cfg.PLANNERS:
            _, planning, _, _, path, _ = run(letter, planner)
            trajs = trajectories(path)
            for name, tr in trajs.items():
                rows.append({"letter": letter, "planner": planner, "kind": name, **measure(letter, tr)})
            if animate_all and planner == planner_for_anim and letter != cfg.DEFAULT_LETTER:
                animate(letter, trajs, planning, f"formation_animation_{letter}.gif")
        print(f"trajectories done for letter {letter}", flush=True)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--letter", default=cfg.DEFAULT_LETTER, choices=cfg.LETTERS)
    ap.add_argument("--planner", default=cfg.DEFAULT_PLANNER, choices=cfg.PLANNERS)
    ap.add_argument("--seed", type=int, default=cfg.DEFAULT_SEED, help="RRT* seed")
    ap.add_argument("--all", action="store_true", help="every letter and planner; writes metrics.json")
    ap.add_argument("--no-anim", action="store_true", help="skip the animation")
    args = ap.parse_args()
    os.makedirs(RESULTS, exist_ok=True)
    plot_formations()
    planning_rows = benchmark() if args.all else None

    _, planning, raw, short, path, info = run(args.letter, args.planner, args.seed)
    plot_single(args.letter, args.planner, planning, raw, short, path)
    trajs = trajectories(path)
    results = {name: measure(args.letter, tr) for name, tr in trajs.items()}
    plot_trajectories(args.letter, args.planner, trajs)
    sweep = energy_sweep(path)
    plot_sweep(args.letter, args.planner, sweep)
    if not args.no_anim:
        animate(args.letter, trajs, planning, "formation_animation.gif")

    if args.all:
        rows = benchmark_trajectories(args.planner, not args.no_anim)
        with open(os.path.join(RESULTS, "metrics.json"), "w") as f:
            json.dump({"planning": planning_rows, "trajectories": rows,
                       "default": {"letter": args.letter, "planner": args.planner, "results": results},
                       "energy_sweep": sweep}, f, indent=2)
    print_summary(args.letter, args.planner, results)
    print("Outputs are in results/")


if __name__ == "__main__":
    sys.exit(main())
