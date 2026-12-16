#!/usr/bin/env python3
"""
Analyze a rosbag of /cf_N/pose recorded while running `ros2 run crazyflie_examples figure8`
several times, and print per-run, per-drone numbers so you can see whether (and how)
the flights get worse from run to run.

Usage (needs `source ~/install/setup.bash` first):
    python3 analyze_figure8_bag.py /tmp/figure8_runs
    python3 analyze_figure8_bag.py /tmp/figure8_runs --yaml ~/ros_ws/src/crazyflie_test/config/crazyflies_sim.yaml

What it measures, for every run and every drone:
  ground_err  : distance (XY) between where the drone sat before takeoff and its yaml home
  hover_err   : 3D distance between the drone and (home + 1 m) right before the figure-8 starts
                (= how well goTo(initialPosition + [0,0,1]) worked)
  rms / max   : tracking error during the figure-8 vs. the ideal path
                (ideal = figure8.csv shifted to start where the drone was, like relative=True)
  land_err    : XY distance between landing spot and yaml home
  max_tilt    : largest tilt angle during the run (big = aggressive / unstable / crash)
  status      : 'ok', 'NO-FLIGHT' (never took off) or 'CRASH?' (tilted > 60 deg)

Only reads the bag file; it does not talk to the simulator or ROS.
"""
import argparse
import math
import os
from pathlib import Path

import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import PoseStamped
from crazyflie_py.uav_trajectory import Trajectory

FIG8_CSV = Path.home() / 'crazyswarm2/crazyflie_examples/crazyflie_examples/data/figure8.csv'
DEFAULT_YAML = Path.home() / 'ros_ws/src/crazyflie_test/config/crazyflies_sim.yaml'
FLY_Z = 0.3          # [m] above this height a drone counts as "flying"
MIN_FLIGHT_S = 8.0   # [s] shorter airborne segments are ignored (a figure8 run is ~17 s)
CRASH_TILT = 60.0    # [deg]


def read_poses(bag_dir):
    """Return {drone_name: (t[N], pos[N,3], quat[N,4] as x,y,z,w)} using bag receive time."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    data = {}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        if not topic.endswith('/pose'):
            continue
        name = topic.strip('/').split('/')[0]
        m = deserialize_message(raw, PoseStamped)
        p, q = m.pose.position, m.pose.orientation
        data.setdefault(name, []).append((t_ns * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    out = {}
    for name, rows in data.items():
        a = np.array(rows)
        out[name] = (a[:, 0], a[:, 1:4], a[:, 4:8])
    return out


def tilt_deg(q):
    """Angle between the drone's body z-axis and world z-axis, for quaternions q[N,4] (x,y,z,w)."""
    x, y = q[:, 0], q[:, 1]
    cos_tilt = 1.0 - 2.0 * (x * x + y * y)
    return np.degrees(np.arccos(np.clip(cos_tilt, -1.0, 1.0)))


def find_runs(all_poses):
    """Find figure8 runs as time windows where at least one drone is airborne long enough."""
    t_all = np.unique(np.concatenate([t for t, _, _ in all_poses.values()]))
    t_all = t_all[::5]  # coarse grid is plenty
    airborne = np.zeros(len(t_all), dtype=bool)
    for t, p, _ in all_poses.values():
        airborne |= np.interp(t_all, t, p[:, 2]) > FLY_Z
    runs, start = [], None
    for i, a in enumerate(airborne):
        if a and start is None:
            start = t_all[i]
        if not a and start is not None:
            if t_all[i] - start >= MIN_FLIGHT_S:
                runs.append((start, t_all[i]))
            start = None
    if start is not None and t_all[-1] - start >= MIN_FLIGHT_S:
        runs.append((start, t_all[-1]))
    return runs


def ideal_path(traj, ts):
    return np.array([traj.eval(min(max(s, 0.0), traj.duration)).pos for s in ts])


def analyze_drone(t, p, q, home, run, traj):
    t0, t1 = run
    res = {}
    # ground position: last 1 s before the run starts
    pre = (t > t0 - 1.5) & (t < t0 - 0.2)
    res['ground_err'] = (np.linalg.norm(p[pre, :2].mean(0) - home[:2])
                         if pre.any() else float('nan'))
    win = (t >= t0 - 0.5) & (t <= t1 + 2.0)
    tw, pw, qw = t[win], p[win], q[win]
    if len(tw) < 10 or pw[:, 2].max() < FLY_Z:
        res['status'] = 'NO-FLIGHT'
        return res

    # figure-8 start: search the time t_s where the ideal relative path best matches.
    # (takeoff 2.5 s + goTo 2.5 s means it should start ~4.5-6.5 s after liftoff)
    lift = tw[np.argmax(pw[:, 2] > FLY_Z)]
    best = None
    for ts in np.arange(lift + 3.0, lift + 8.0, 0.05):
        seg = (tw >= ts) & (tw <= ts + traj.duration)
        if seg.sum() < 20:
            continue
        start_pos = np.array([np.interp(ts, tw, pw[:, k]) for k in range(3)])
        ideal = start_pos + ideal_path(traj, tw[seg] - ts) - traj.eval(0.0).pos
        err = np.linalg.norm(pw[seg] - ideal, axis=1)
        rms = math.sqrt((err ** 2).mean())
        if best is None or rms < best[0]:
            best = (rms, err.max(), ts, start_pos)
    if best is None:
        res['status'] = 'NO-FLIGHT'
        return res
    res['rms'], res['max'], ts, start_pos = best
    res['hover_err'] = np.linalg.norm(start_pos - (home + np.array([0, 0, 1.0])))

    # landing spot: last samples of the window that are near the ground
    post = (t > t1) & (t < t1 + 3.0)
    res['land_err'] = (np.linalg.norm(p[post, :2].mean(0) - home[:2])
                       if post.any() else float('nan'))
    res['max_tilt'] = tilt_deg(qw).max()
    res['status'] = 'CRASH?' if res['max_tilt'] > CRASH_TILT else 'ok'
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', help='bag folder, e.g. /tmp/figure8_runs')
    ap.add_argument('--yaml', default=str(DEFAULT_YAML), help='crazyflies yaml with initial_position')
    args = ap.parse_args()

    cfg = yaml.safe_load(open(os.path.expanduser(args.yaml)))
    homes = {n: np.array(r['initial_position'], dtype=float)
             for n, r in cfg['robots'].items() if r.get('enabled', True)}
    traj = Trajectory()
    traj.loadcsv(FIG8_CSV)

    poses = read_poses(args.bag)
    names = sorted(poses)
    runs = find_runs(poses)
    t_first = min(t[0] for t, _, _ in poses.values())

    print(f'bag: {args.bag}   drones: {", ".join(names)}   runs found: {len(runs)}')
    print(f'homes from: {args.yaml}')
    print(f'figure8: {traj.duration:.1f} s   errors in meters, tilt in degrees\n')
    hdr = f'{"run":>3} {"t[s]":>6} {"drone":>5} {"ground_err":>10} {"hover_err":>9} ' \
          f'{"rms":>6} {"max":>6} {"land_err":>8} {"max_tilt":>8}  status'
    print(hdr)
    print('-' * len(hdr))

    def f(v):
        return '   -  ' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:6.3f}'

    for i, run in enumerate(runs, 1):
        for n in names:
            if n not in homes:
                continue
            t, p, q = poses[n]
            r = analyze_drone(t, p, q, homes[n], run, traj)
            print(f'{i:>3} {run[0] - t_first:6.0f} {n:>5} {f(r.get("ground_err")):>10} '
                  f'{f(r.get("hover_err")):>9} {f(r.get("rms"))} {f(r.get("max"))} '
                  f'{f(r.get("land_err")):>8} {r.get("max_tilt", float("nan")):8.1f}  {r["status"]}')
        print()


if __name__ == '__main__':
    main()
