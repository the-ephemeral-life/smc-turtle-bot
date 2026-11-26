"""Lightweight closed-loop simulator (no ROS / Gazebo needed).

Uses the *same* tracker, SMC and obstacle avoidance code as the ROS node, a
unicycle plant with first-order actuator lag, bounded matched disturbances,
pose noise, and a ray-cast 2D LiDAR against circular obstacles.  Used for
unit tests, gain tuning and for the figures in the README.

    ros2 run smc_turtlebot offline_sim --traj figure8 --plot out.png
    python3 -m smc_turtlebot.simulation --traj random --obstacles 6 --seed 3
"""

import argparse
import math

import numpy as np

from .smc_controller import SlidingModeController, SMCGains, RobotLimits, GoalRegulator
from .obstacle_avoidance import ObstacleAvoidance, AvoidanceParams
from .trajectories import make_trajectory, TRAJECTORY_TYPES
from .tracker import TrajectoryTracker, TrackerConfig
from .utils import wrap_angle


def raycast_circles(x, y, th, obstacles, n_beams=360, r_max=3.5, r_min=0.12):
    """Simulated 360 deg LiDAR.  obstacles: list of (cx, cy, radius)."""
    ang = np.linspace(0.0, 2 * math.pi, n_beams, endpoint=False)
    ranges = np.full(n_beams, np.inf)
    dirs = np.stack([np.cos(ang + th), np.sin(ang + th)], axis=1)
    for cx, cy, r in obstacles:
        oc = np.array([x - cx, y - cy])
        b = dirs @ oc
        cterm = oc @ oc - r * r
        disc = b * b - cterm
        hit = disc >= 0
        t = -b - np.sqrt(np.where(hit, disc, 0.0))
        t = np.where(hit & (t > 0), t, np.inf)
        ranges = np.minimum(ranges, t)
    ranges[ranges > r_max] = np.inf
    return ranges, 0.0, 2 * math.pi / n_beams, r_min, r_max


def random_obstacles(n, start, goal, seed=None, keep_out=0.6, area=None,
                     r_range=(0.1, 0.25)):
    """Random circular obstacles that keep clear of start and goal."""
    rng = np.random.default_rng(seed)
    sx, sy = start
    gx, gy = goal
    if area is None:
        pad = 1.0
        area = (min(sx, gx) - pad, max(sx, gx) + pad,
                min(sy, gy) - pad, max(sy, gy) + pad)
    obs = []
    tries = 0
    while len(obs) < n and tries < 1000:
        tries += 1
        r = rng.uniform(*r_range)
        cx, cy = rng.uniform(area[0], area[1]), rng.uniform(area[2], area[3])
        if math.hypot(cx - sx, cy - sy) < keep_out + r:
            continue
        if math.hypot(cx - gx, cy - gy) < keep_out + r:
            continue
        if any(math.hypot(cx - ox, cy - oy) < r + orr + 0.45 for ox, oy, orr in obs):
            continue
        obs.append((cx, cy, r))
    return obs


def simulate(traj_kind='figure8', start=(0.0, 0.0, 0.0), goal=(3.0, 1.0),
             init_offset=(0.0, 0.0, 0.0), obstacles=(), dt=0.02, t_max=None,
             v_ref=0.15, gains=None, limits=None, tracker_cfg=None,
             avoid_params=None, disturbance=0.0, actuator_tau=0.1,
             pose_noise=0.0, seed=0, laps=1, **traj_kw):
    """Run a closed-loop simulation and return a dict of logged arrays."""
    rng = np.random.default_rng(seed)
    limits = limits or RobotLimits()
    smc = SlidingModeController(gains or SMCGains(), limits)
    goal_reg = GoalRegulator(limits=limits)
    avoid = ObstacleAvoidance(avoid_params or AvoidanceParams())
    traj = make_trajectory(traj_kind, start[:2], start[2], goal, v_ref=v_ref,
                           laps=laps, seed=traj_kw.pop('traj_seed', seed),
                           **traj_kw)
    cfg = tracker_cfg or TrackerConfig()
    tracker = TrajectoryTracker(traj, smc, goal_reg, avoid, cfg)

    x = start[0] + init_offset[0]
    y = start[1] + init_offset[1]
    th = wrap_angle(start[2] + init_offset[2])
    v_act, w_act = 0.0, 0.0
    if t_max is None:
        t_max = (traj.duration if math.isfinite(traj.duration) else 60.0) * 1.6 + 20.0

    log = {k: [] for k in ('t', 'x', 'y', 'th', 'xr', 'yr', 'thr', 'v', 'w',
                           'vr', 'wr', 'xe', 'ye', 'the', 's1', 's2',
                           'avoid', 'dmin', 'rate', 'phase')}
    t = 0.0
    min_clear = math.inf
    collided = False
    while t < t_max:
        if obstacles:
            avoid.set_scan(*raycast_circles(x, y, th, obstacles))
            for cx, cy, r in obstacles:
                d = math.hypot(x - cx, y - cy) - r - avoid.p.robot_radius
                min_clear = min(min_clear, d)
                if d < 0.0:
                    collided = True
        else:
            avoid.set_points(np.zeros((0, 2)))
        xm = x + rng.normal(0, pose_noise)
        ym = y + rng.normal(0, pose_noise)
        thm = th + rng.normal(0, pose_noise)
        out = tracker.step(xm, ym, thm, dt)

        # plant: first-order actuator lag + bounded matched disturbance
        a = dt / (actuator_tau + dt) if actuator_tau > 0 else 1.0
        v_act += a * (out.v - v_act)
        w_act += a * (out.w - w_act)
        dv = disturbance * 0.1 * math.sin(1.3 * t) if disturbance else 0.0
        dw = disturbance * math.sin(0.7 * t + 1.0) if disturbance else 0.0
        x += (v_act + dv) * math.cos(th) * dt
        y += (v_act + dv) * math.sin(th) * dt
        th = wrap_angle(th + (w_act + dw) * dt)

        ref = out.ref
        s = out.smc
        for k, val in (('t', t), ('x', x), ('y', y), ('th', th), ('xr', ref.x),
                       ('yr', ref.y), ('thr', ref.theta), ('v', out.v),
                       ('w', out.w), ('vr', ref.v), ('wr', ref.w),
                       ('xe', s.x_e if s else np.nan),
                       ('ye', s.y_e if s else np.nan),
                       ('the', s.th_e if s else np.nan),
                       ('s1', s.s1 if s else np.nan),
                       ('s2', s.s2 if s else np.nan),
                       ('avoid', float(bool(out.avoid and out.avoid.active))),
                       ('dmin', out.avoid.min_distance if out.avoid else np.inf),
                       ('rate', out.rate), ('phase', out.phase)):
            log[k].append(val)
        t += dt
        if tracker.done:
            break
    res = {k: np.asarray(v) for k, v in log.items()}
    res['path'] = traj.sample_path()
    res['obstacles'] = list(obstacles)
    res['done'] = tracker.done
    res['collided'] = collided
    res['min_clearance'] = min_clear
    gx, gy = traj.end_point()
    res['final_goal_error'] = math.hypot(x - gx, y - gy)
    res['trajectory'] = traj
    return res


def plot_result(res, title='', filename=None, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(13, 7.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.25, 1])
    ax = fig.add_subplot(gs[:, 0])
    px, py = res['path']
    ax.plot(px, py, '--', color='0.55', lw=1.2, label='reference path')
    ax.plot(res['x'], res['y'], color='#1f6feb', lw=2.0, label='robot')
    for cx, cy, r in res['obstacles']:
        ax.add_patch(plt.Circle((cx, cy), r, color='#d1495b', alpha=0.75))
    ax.plot(res['x'][0], res['y'][0], 'o', color='#2da44e', ms=8, label='start')
    ax.plot(px[-1], py[-1], '*', color='#bf8700', ms=14, label='goal / end')
    av = res['avoid'] > 0.5
    if np.any(av):
        ax.plot(res['x'][av], res['y'][av], '.', color='#e36209', ms=3,
                label='avoidance active')
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.legend(loc='best', fontsize=8)
    ax.set_title(title or 'Trajectory tracking')

    t = res['t']
    a1 = fig.add_subplot(gs[0, 1])
    a1.plot(t, res['xe'], label='$x_e$')
    a1.plot(t, res['ye'], label='$y_e$')
    a1.plot(t, res['the'], label=r'$\theta_e$')
    a1.set_ylabel('tracking error')
    a1.legend(fontsize=8, ncol=3)
    a1.grid(alpha=0.3)
    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    a2.plot(t, res['s1'], label='$s_1$')
    a2.plot(t, res['s2'], label='$s_2$')
    a2.set_ylabel('sliding surfaces')
    a2.legend(fontsize=8)
    a2.grid(alpha=0.3)
    a3 = fig.add_subplot(gs[2, 1], sharex=a1)
    a3.plot(t, res['v'], label='v [m/s]')
    a3.plot(t, res['w'], label=r'$\omega$ [rad/s]')
    a3.plot(t, res['vr'], '--', color='0.5', lw=1, label='$v_r$')
    a3.set_ylabel('control input')
    a3.set_xlabel('t [s]')
    a3.legend(fontsize=8, ncol=3)
    a3.grid(alpha=0.3)
    fig.tight_layout()
    if filename:
        fig.savefig(filename, dpi=110)
    if show:
        plt.show()
    plt.close(fig)


def summarize(res):
    m = res['phase'] == 'TRACK'
    e = np.hypot(res['xe'][m], res['ye'][m])
    n = len(e)
    tail = e[n // 3:] if n > 3 else e
    return {
        'rmse_pos': float(np.sqrt(np.nanmean(e ** 2))) if n else math.nan,
        'rmse_pos_steady': float(np.sqrt(np.nanmean(tail ** 2))) if n else math.nan,
        'max_pos_err': float(np.nanmax(e)) if n else math.nan,
        'final_goal_error': res['final_goal_error'],
        'collided': res['collided'],
        'min_clearance': res['min_clearance'],
        'done': res['done'],
        'sim_time': float(res['t'][-1]),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description='Offline SMC TurtleBot simulation')
    ap.add_argument('--traj', default='figure8', choices=TRAJECTORY_TYPES)
    ap.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    metavar=('X', 'Y', 'YAW'))
    ap.add_argument('--goal', type=float, nargs=2, default=[3.0, 1.0])
    ap.add_argument('--offset', type=float, nargs=3, default=[0.0, 0.0, 0.0],
                    help='initial pose error w.r.t. the trajectory start')
    ap.add_argument('--obstacles', type=int, default=0,
                    help='number of random obstacles')
    ap.add_argument('--obstacle-seed', type=int, default=None)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--v-ref', type=float, default=0.15)
    ap.add_argument('--laps', type=int, default=1)
    ap.add_argument('--disturbance', type=float, default=0.0)
    ap.add_argument('--noise', type=float, default=0.0)
    ap.add_argument('--switching', default='sat', choices=['sign', 'sat', 'tanh'])
    ap.add_argument('--plot', default='', help='save figure to this file')
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args(argv)

    obs = []
    if a.obstacles:
        obs = random_obstacles(a.obstacles, a.start[:2], a.goal,
                               seed=a.obstacle_seed if a.obstacle_seed is not None
                               else a.seed)
    res = simulate(a.traj, tuple(a.start), tuple(a.goal), tuple(a.offset),
                   obstacles=obs, v_ref=a.v_ref, laps=a.laps,
                   disturbance=a.disturbance, pose_noise=a.noise, seed=a.seed,
                   gains=SMCGains(switching=a.switching))
    for k, v in summarize(res).items():
        print('%-18s %s' % (k, v))
    if a.plot or a.show:
        plot_result(res, title='SMC tracking: %s' % a.traj,
                    filename=a.plot or None, show=a.show)


if __name__ == '__main__':
    main()
