"""Letter formations: strokes -> N drone offsets about the centroid."""
import numpy as np

import config as cfg


def _strokes(letter):
    """Vertices (unit box [-1, 1]^2) and edges of each letter. Junctions are vertices."""
    if letter == "A":
        f = 0.4                                    # crossbar height as a fraction of the leg
        v = [(-1, -1), (1, -1), (0, 1), (-1 + f, -1 + 2 * f), (1 - f, -1 + 2 * f)]
        e = [(0, 3), (3, 2), (1, 4), (4, 2), (3, 4)]
    elif letter == "I":
        v = [(-.6, 1), (0, 1), (.6, 1), (-.6, -1), (0, -1), (.6, -1)]
        e = [(0, 1), (1, 2), (1, 4), (3, 4), (4, 5)]
    elif letter == "T":
        v = [(-1, 1), (0, 1), (1, 1), (0, -1)]
        e = [(0, 1), (1, 2), (1, 3)]
    elif letter == "K":
        v = [(-.8, 1), (-.8, 0), (-.8, -1), (.8, 1), (.8, -1)]
        e = [(0, 1), (1, 2), (1, 3), (1, 4)]
    elif letter == "W":
        v = [(-1, 1), (-.5, -1), (0, .4), (.5, -1), (1, 1)]
        e = [(0, 1), (1, 2), (2, 3), (3, 4)]
    else:
        raise ValueError(f"unknown letter {letter!r}; choose from {cfg.LETTERS}")
    half = np.array([cfg.LETTER_WIDTH / 2, cfg.LETTER_HEIGHT / 2])
    return np.array(v, float) * half, e


# Drones between the two ends of each stroke (same order as the edges) for 11 drones,
# chosen by hand so that every letter is symmetric and readable.
_PRESET_11 = {"A": (1, 1, 1, 1, 2), "I": (0, 0, 5, 0, 0), "T": (1, 1, 5),
              "K": (1, 1, 2, 2), "W": (2, 1, 1, 2)}


def offsets(letter=cfg.DEFAULT_LETTER, n=cfg.N_DRONES):
    """(n, 2) offsets with zero mean.

    Every vertex gets a drone. For 11 drones the rest follow _PRESET_11; for any
    other n they go, one at a time, to the stroke with the widest drone spacing.
    """
    v, edges = _strokes(letter)
    if n < len(v):
        raise ValueError(f"letter {letter} needs at least {len(v)} drones")
    length = np.array([np.linalg.norm(v[j] - v[i]) for i, j in edges])
    inner = np.zeros(len(edges), int)
    if n == 11:
        inner[:] = _PRESET_11[letter]
    else:
        for _ in range(n - len(v)):
            inner[np.argmax(length / (inner + 1) - 1e-9 * np.arange(len(edges)))] += 1
    pts = list(v)
    for (i, j), k in zip(edges, inner):
        pts += [v[i] + (v[j] - v[i]) * m / (k + 1) for m in range(1, k + 1)]
    pts = np.array(pts)
    if min_separation(pts) < cfg.MIN_SEPARATION:
        raise ValueError(f"{n} drones are too crowded for letter {letter}")
    return pts - pts.mean(axis=0)


def min_separation(off):
    d = np.linalg.norm(off[:, None] - off[None], axis=2)
    return d[np.triu_indices(len(off), 1)].min()
