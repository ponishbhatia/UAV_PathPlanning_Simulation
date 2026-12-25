"""Smooth geometric path, then the two time laws along it.

State along the path is w = v^2 at each grid point; the tangential acceleration on a
segment is a_t = (w[i+1] - w[i]) / (2 ds), constant, so dt = 2 ds / (v[i] + v[i+1]).

min_time:   forward/backward pass (maximum speed at every point).
min_energy: convex program minimising the integral of |a|^2 for a fixed duration.
"""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import BSpline, CubicSpline

import config as cfg
from map_setup import path_length
from path_planner import resample


@dataclass
class Path:
    s: np.ndarray        # arc length, uniform
    xy: np.ndarray       # (M, 2)
    kappa: np.ndarray    # signed curvature
    spacing: float       # control-point spacing that was accepted

    @property
    def length(self):
        return float(self.s[-1])


def _spline(ctrl):
    """Clamped uniform cubic B-spline (C2): starts and ends exactly on the end points."""
    k = 3
    knots = np.r_[[0] * k, np.linspace(0, 1, len(ctrl) - k + 1), [1] * k]
    return BSpline(knots, ctrl, k)


def _control_points(poly, spacing):
    """Equally spaced points along the polyline."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(poly, axis=0), axis=1))]
    u = np.linspace(0, s[-1], max(4, int(np.ceil(s[-1] / spacing)) + 1))
    return np.c_[np.interp(u, s, poly[:, 0]), np.interp(u, s, poly[:, 1])]


def _evaluate(spl, ds):
    fine = np.linspace(0, 1, 20001)
    s_fine = np.r_[0, np.cumsum(np.linalg.norm(np.diff(spl(fine), axis=0), axis=1))]
    s = np.linspace(0, s_fine[-1], int(np.ceil(s_fine[-1] / ds)) + 1)
    u = np.interp(s, s_fine, fine)
    d1, d2 = spl(u, 1), spl(u, 2)
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.linalg.norm(d1, axis=1) ** 3
    return s, spl(u), kappa


def smooth(space, poly):
    """Widest control spacing (smoothest curve) whose spline is collision-free in `space`.

    `space` is the safety space (no planning buffer). As the spacing shrinks the
    spline tends to the polyline, which has PLAN_BUFFER to spare, so the repair
    loop terminates.
    """
    for spacing in cfg.SMOOTH_SPACINGS:
        s, xy, kappa = _evaluate(_spline(_control_points(poly, spacing)), cfg.PATH_DS)
        if space.segments_free(xy[:-1], xy[1:]).all():
            return Path(s, xy, kappa, spacing)
    raise RuntimeError("smoothing failed: increase PLAN_BUFFER")


@dataclass
class Trajectory:
    path: Path
    w: np.ndarray        # v^2 on path.s

    def __post_init__(self):
        self.v = np.sqrt(np.maximum(self.w, 0.0))
        ds = np.diff(self.path.s)
        self.dt = 2 * ds / (self.v[:-1] + self.v[1:])
        self.t = np.r_[0.0, np.cumsum(self.dt)]
        self.a_t = np.diff(self.w) / (2 * ds)

    @property
    def duration(self):
        return float(self.t[-1])

    @property
    def energy(self):
        """Integral of |a|^2 dt for one drone: tangential part exact, lateral by trapezoid."""
        ds = np.diff(self.path.s)
        lat = self.path.kappa ** 2 * self.v ** 3              # (kappa v^2)^2 / v, per unit length
        return float(np.sum(self.a_t ** 2 * self.dt) + np.sum(0.5 * (lat[1:] + lat[:-1]) * ds))

    def total_accel(self):
        """Largest |a| on each segment (its two ends)."""
        lat = np.abs(self.path.kappa) * self.w
        return np.hypot(self.a_t, np.maximum(lat[1:], lat[:-1]))

    def samples(self, t):
        """Centroid position (n,2), speed and |a| at times t; t beyond the end holds the goal."""
        t = np.clip(np.asarray(t, float), 0.0, self.duration)
        i = np.clip(np.searchsorted(self.t, t, side="right") - 1, 0, len(self.dt) - 1)
        tau = t - self.t[i]
        s = self.path.s[i] + self.v[i] * tau + 0.5 * self.a_t[i] * tau ** 2
        speed = self.v[i] + self.a_t[i] * tau
        xy = CubicSpline(self.path.s, self.path.xy)(s)
        lat = np.interp(s, self.path.s, self.path.kappa) * speed ** 2
        return xy, speed, np.hypot(self.a_t[i], lat)

    def time_stamped(self, rate=20):
        """(n, 3) array of (x, y, t), the form asked for in the guide."""
        t = np.linspace(0, self.duration, int(np.ceil(self.duration * rate)) + 1)
        return np.c_[self.samples(t)[0], t]


def _reach(w0, k0, k1, ds, a_max):
    """Largest w one step away from w0 with sqrt(a_t^2 + (k w)^2) <= a_max at both ends."""
    lim0 = w0 + 2 * ds * np.sqrt(max(a_max ** 2 - (k0 * w0) ** 2, 0.0))
    c = (2 * ds * k1) ** 2                    # other end: quadratic in w1
    disc = (1 + c) * (2 * ds * a_max) ** 2 - c * w0 ** 2
    lim1 = (w0 + np.sqrt(max(disc, 0.0))) / (1 + c)
    return min(lim0, lim1)


def min_time(path, v_max=cfg.V_MAX, a_max=cfg.A_MAX):
    k, ds = np.abs(path.kappa), np.diff(path.s)
    with np.errstate(divide="ignore"):
        w = np.minimum(v_max ** 2, a_max / k)            # curvature speed limit
    w[0] = w[-1] = 0.0
    for i in range(len(ds)):                             # forward: accelerate
        w[i + 1] = min(w[i + 1], _reach(w[i], k[i], k[i + 1], ds[i], a_max))
    for i in range(len(ds) - 1, -1, -1):                 # backward: brake
        w[i] = min(w[i], _reach(w[i + 1], k[i + 1], k[i], ds[i], a_max))
    return Trajectory(path, w)


def solve_convex(path, duration=None, v_max=cfg.V_MAX, a_max=cfg.A_MAX):
    """duration given: minimum energy in that time. duration None: minimum time (used to
    check the forward/backward pass). Both are convex in w, so the optimum is global.
    v_max / a_max may be None (no limit)."""
    import cvxpy as cp

    ds, k = np.diff(path.s), np.abs(path.kappa)
    n = len(path.s)
    w = cp.Variable(n, nonneg=True)
    z = cp.Variable(n, nonneg=True)                      # z <= sqrt(w), tight at the optimum
    a_t = cp.multiply(cp.diff(w), 1 / (2 * ds))
    total_v = z[:-1] + z[1:]
    time = cp.sum(cp.multiply(2 * ds, cp.inv_pos(total_v)))
    cons = [z <= cp.sqrt(w), w[0] == 0, w[n - 1] == 0]
    if v_max is not None:
        cons.append(w <= v_max ** 2)
    if a_max is not None:
        for end in (slice(0, n - 1), slice(1, n)):
            cons.append(cp.norm(cp.vstack([a_t, cp.multiply(k[end], w[end])]), 2, axis=0) <= a_max)
    if duration is None:
        objective = time
    else:
        cons.append(time <= duration)
        u = cp.Variable(n - 1)                           # u >= a_t^2 / (v0 + v1)
        cons += [cp.SOC(total_v[i] + u[i], cp.hstack([2 * a_t[i], total_v[i] - u[i]]))
                 for i in range(n - 1)]
        weight = k ** 2 * (np.r_[ds, 0] + np.r_[0, ds]) / 2
        objective = cp.sum(cp.multiply(2 * ds, u)) + cp.sum(cp.multiply(weight, cp.power(w, 1.5)))
    prob = cp.Problem(cp.Minimize(objective), cons)
    prob.solve(solver=cp.CLARABEL)
    if prob.status not in ("optimal", "optimal_inaccurate"):
        raise RuntimeError(f"solver status: {prob.status}")
    w_opt = np.maximum(w.value, 0.0)
    w_opt[0] = w_opt[-1] = 0.0
    return Trajectory(path, w_opt), prob.status


def min_energy(path, duration, v_max=cfg.V_MAX, a_max=cfg.A_MAX):
    return solve_convex(path, duration, v_max, a_max)[0]
