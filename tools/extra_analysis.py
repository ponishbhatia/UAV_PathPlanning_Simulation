"""Two supporting measurements for REPORT.md. Writes results/extra.json and obstacle_inflation.png.

    python tools/extra_analysis.py
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import config as cfg
from formation import offsets
from map_setup import Space, path_length, reference_path


def side_length(space, side):
    """Shortest path forced above (side=+1) or below (-1): add a wall of hull points."""
    from scipy.spatial import ConvexHull
    th = np.linspace(0, 2 * np.pi, 4000, endpoint=False)
    ring = space.radius * np.c_[np.cos(th), np.sin(th)]
    pts = np.vstack([space.start, space.goal] + [c + ring for c in space.centers])
    hull = list(ConvexHull(pts).vertices)
    i, j = hull.index(0), hull.index(1)
    arc = lambda a, b: hull[a:b + 1] if a <= b else hull[a:] + hull[:b + 1]
    chains = [pts[arc(i, j)], pts[arc(j, i)][::-1]]
    return path_length(max(chains, key=lambda c: side * c[:, 1].mean()))


def main():
    rows = []
    for letter in cfg.LETTERS:
        off = offsets(letter)
        union = Space(off, cfg.PLAN_BUFFER)
        reach = float(np.linalg.norm(off, axis=1).max())
        disc = Space(np.zeros((1, 2)), cfg.PLAN_BUFFER)
        disc.radius += reach
        rows.append({"letter": letter, "max_offset": reach,
                     "union_length": path_length(reference_path(union)),
                     "disc_length": path_length(reference_path(disc)),
                     "above": side_length(union, 1), "below": side_length(union, -1)})
    with open(os.path.join(ROOT, "results", "extra.json"), "w") as f:
        json.dump(rows, f, indent=2)

    off = offsets(cfg.DEFAULT_LETTER)
    union = Space(off, cfg.PLAN_BUFFER)
    big = union.radius + np.linalg.norm(off, axis=1).max()
    th = np.linspace(0, 2 * np.pi, 300)
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.add_patch(plt.Circle(cfg.OBSTACLE_CENTER, big, color="#dddddd", label="one disc, radius R + max offset"))
    for i, c in enumerate(union.centers):
        ax.fill(c[0] + union.radius * np.cos(th), c[1] + union.radius * np.sin(th), color="#ffdcb0",
                zorder=2, label="exact: union of 11 discs" if i == 0 else None)
    ax.add_patch(plt.Circle(cfg.OBSTACLE_CENTER, cfg.OBSTACLE_RADIUS, color="red", zorder=3, label="obstacle"))
    ax.set(xlim=(20, 80), ylim=(20, 80), aspect="equal", xlabel="x", ylabel="y",
           title=f"Forbidden region for the formation centre ({cfg.DEFAULT_LETTER})")
    ax.legend(loc="lower left", fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(ROOT, "results", "obstacle_inflation.png"), dpi=150)
    for r in rows:
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()})


if __name__ == "__main__":
    main()
