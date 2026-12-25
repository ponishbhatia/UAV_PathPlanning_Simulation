import numpy as np
import pytest

import config as cfg
from simulate import measure, run
from trajectory import Path, min_energy, min_time, solve_convex


def straight(length=90.0, ds=0.1):
    s = np.linspace(0, length, int(round(length / ds)) + 1)
    return Path(s, np.c_[s, 0 * s], 0 * s, 0.0)


@pytest.fixture(scope="module")
def curved():
    return run(cfg.DEFAULT_LETTER, cfg.DEFAULT_PLANNER)[4]


def test_min_time_straight_line_trapezoid():
    L = 90.0
    exact = L / cfg.V_MAX + cfg.V_MAX / cfg.A_MAX
    assert min_time(straight(L)).duration == pytest.approx(exact, rel=1e-2)


def test_min_time_straight_line_triangle():
    L = 9.0                                                  # too short to reach v_max
    assert min_time(straight(L, 0.01)).duration == pytest.approx(2 * np.sqrt(L / cfg.A_MAX), rel=1e-2)


def test_min_energy_straight_line():
    L, T = 90.0, 15.0
    tr = min_energy(straight(L), T, v_max=None, a_max=None)
    assert tr.duration == pytest.approx(T, rel=1e-3)
    assert tr.energy == pytest.approx(12 * L ** 2 / T ** 3, rel=1e-2)


def test_two_pass_agrees_with_convex_solver(curved):
    fast = min_time(curved)
    check, _ = solve_convex(curved)
    assert fast.duration == pytest.approx(check.duration, rel=1e-4)


def test_limits(curved):
    fast = min_time(curved)
    slow = min_energy(curved, cfg.ENERGY_TIME_FACTOR * fast.duration)
    for tr in (fast, slow):
        assert tr.v.max() <= cfg.V_MAX * (1 + 1e-4)
        assert tr.total_accel().max() <= cfg.A_MAX * (1 + 1e-4)
        assert tr.v[0] == 0 and tr.v[-1] == 0
    # time-optimal: at almost every point one of the two limits is active
    active = (fast.v[:-1] > 0.99 * cfg.V_MAX) | (fast.total_accel() > 0.99 * cfg.A_MAX)
    assert active.mean() > 0.95


def test_energy_ordering(curved):
    fast = min_time(curved)
    f = cfg.ENERGY_TIME_FACTOR
    slow = min_energy(curved, f * fast.duration)
    assert slow.duration == pytest.approx(f * fast.duration, rel=1e-3)
    assert slow.energy < fast.energy / f ** 3 < fast.energy


@pytest.mark.parametrize("letter", cfg.LETTERS)
def test_flight(letter):
    path = run(letter, cfg.DEFAULT_PLANNER)[4]
    fast = min_time(path)
    for tr in (fast, min_energy(path, cfg.ENERGY_TIME_FACTOR * fast.duration)):
        m = measure(letter, tr)
        assert m["max_offset_error"] < 1e-9
        assert m["min_clearance"] >= cfg.SAFETY_MARGIN - 1e-3
        assert m["min_spacing"] >= cfg.MIN_SEPARATION
        assert m["energy_from_positions"] == pytest.approx(m["energy_per_drone"], rel=0.02)
        xyt = tr.time_stamped()
        assert np.allclose(xyt[0, :2], cfg.START) and np.allclose(xyt[-1, :2], cfg.GOAL)
