import numpy as np
from scipy.interpolate import CubicSpline
import numpy as np

def compute_velocity(x, y, t):
    x = np.array(x)
    y = np.array(y)
    t = np.array(t)

    n = len(x)

    vx = np.zeros(n)
    vy = np.zeros(n)

    # forward difference for all except last
    for i in range(n - 1):
        dt = t[i+1] - t[i]
        vx[i] = (x[i+1] - x[i]) / dt
        vy[i] = (y[i+1] - y[i]) / dt

    # last point = same as second last
    vx[-1] = vx[-2]
    vy[-1] = vy[-2]

    speed = np.sqrt(vx**2 + vy**2)

    print(speed)

    return vx, vy, speed

def generate_min_energy_trajectory(path, total_time=10):
    path = np.array(path)

    # distances
    segment_lengths = np.sqrt(np.sum(np.diff(path, axis=0)**2, axis=1))
    s = np.insert(np.cumsum(segment_lengths), 0, 0)
    s = s / s[-1]

    # time parameter
    t = np.linspace(0, 1, 300)

    # minimum-energy scaling (smooth acceleration)
    u = 3*t**2 - 2*t**3

    # interpolate along path
    x = np.interp(u, s, path[:,0])
    y = np.interp(u, s, path[:,1])

    t_real = t * total_time

    return x, y, t_real

def generate_trajectory(path, total_time=10, mode="time"):
    path = np.array(path)

    segment_lengths = np.sqrt(np.sum(np.diff(path, axis=0)**2, axis=1))
    total_length = np.sum(segment_lengths)

    time_stamps = [0]
    for length in segment_lengths:
        time_stamps.append(time_stamps[-1] + (length / total_length) * total_time)

    time_stamps = np.array(time_stamps)

    # # Resample trajectory (increase resolution)
    # t_new = np.linspace(0, total_time, 300)

    # x = np.interp(t_new, time_stamps, path[:,0])
    # y = np.interp(t_new, time_stamps, path[:,1])

    x=path[:,0]
    y=path[:,1]

    return x, y, time_stamps

def compute_metrics(x, y, t):
    vx, vy, speed=compute_velocity(x,y,t)
    ax,ay,accel=compute_velocity(vx,vy,t)

    distance = np.sum(np.sqrt(np.diff(x)**2 + np.diff(y)**2))
    total_time = t[-1]

    energy = np.sum(accel**2)  # proxy

    return speed, accel, distance, total_time, energy