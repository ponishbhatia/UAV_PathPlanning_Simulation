import numpy as np
import pytest

import config as cfg
from formation import min_separation, offsets
from map_setup import Space, path_length, reference_path
from path_planner import grid_search, plan, shortcut
from trajectory import smooth

L = cfg.LETTERS


@pytest.mark.parametrize("letter", L)
def test_formation(letter):
    off = offsets(letter)
    assert off.shape == (cfg.N_DRONES, 2)
    assert np.allclose(off.mean(0), 0)
    assert min_separation(off) >= cfg.MIN_SEPARATION
    for p in (cfg.START, cfg.GOAL):
        d = np.array(p) + off
        assert (d >= cfg.DRONE_RADIUS).all() and (d <= cfg.MAP_SIZE - cfg.DRONE_RADIUS).all()


def test_reference_matches_closed_form():
    """One disc, centred between start and goal: tangent + arc + tangent."""
    sp = Space(np.zeros((1, 2)))
    d, r = (cfg.GOAL[0] - cfg.START[0]) / 2, sp.radius
    exact = 2 * np.sqrt(d * d - r * r) + 2 * r * np.arcsin(r / d)
    assert path_length(reference_path(sp)) == pytest.approx(exact, rel=1e-6)


def test_segment_check_is_exact():
    sp = Space(np.zeros((1, 2)))
    y = cfg.OBSTACLE_CENTER[1] + sp.radius
    assert sp.segments_free([30, y + 1e-6], [70, y + 1e-6])[0]
    assert not sp.segments_free([30, y - 1e-3], [70, y - 1e-3])[0]     # both ends free


@pytest.mark.parametrize("letter", L)
def test_astar_equals_dijkstra(letter):
    sp = Space(offsets(letter), cfg.PLAN_BUFFER)
    _, d = grid_search(sp, False)
    _, a = grid_search(sp, True)
    assert a["cost"] == pytest.approx(d["cost"], abs=1e-9)
    assert a["nodes"] < d["nodes"]


@pytest.mark.parametrize("letter", L)
@pytest.mark.parametrize("planner", cfg.PLANNERS)
def test_path_and_smoothing(letter, planner):
    off = offsets(letter)
    safe, planning = Space(off), Space(off, cfg.PLAN_BUFFER)
    raw, short, info = plan(planning, planner)
    assert planning.segments_free(short[:-1], short[1:]).all()
    assert info["length"] <= info["raw_length"] + 1e-9
    assert info["length"] >= path_length(reference_path(planning)) - 1e-3
    path = smooth(safe, short)
    assert np.allclose(path.xy[0], cfg.START) and np.allclose(path.xy[-1], cfg.GOAL)
    assert safe.segments_free(path.xy[:-1], path.xy[1:]).all()
    assert safe.clearance(path.xy) >= cfg.SAFETY_MARGIN - 1e-3
    assert path.length >= path_length(reference_path(safe)) - 1e-3
    # curvature is continuous (C2) and bounded: no spikes
    assert np.abs(path.kappa).max() < 0.1
    assert np.abs(np.diff(path.kappa)).max() < 0.05
