"""Plot a CSV log written by the smc_tracker node (parameter ``log_csv``).

    ros2 run smc_turtlebot plot_log ~/smc_logs/run.csv --out run.png
    ros2 run smc_turtlebot plot_log run.csv --world worlds/obstacles.sdf --out run.png
"""

import argparse
import csv
import math
import xml.etree.ElementTree as ET

import numpy as np


def load_world_obstacles(sdf_file):
    """Return [('cyl', x, y, r)] and [('box', x, y, sx, sy, yaw)] from a world."""
    out = []
    for model in ET.parse(sdf_file).getroot().iter('model'):
        pose = model.find('pose')
        if pose is None:
            continue
        x, y, _, _, _, yaw = [float(v) for v in pose.text.split()]
        geom = model.find('./link/collision/geometry')
        if geom is None:
            continue
        if geom.find('cylinder') is not None:
            out.append(('cyl', x, y, float(geom.find('cylinder/radius').text)))
        elif geom.find('box') is not None:
            sx, sy, _ = [float(v) for v in geom.find('box/size').text.split()]
            out.append(('box', x, y, sx, sy, yaw))
    return out


def draw_obstacles(ax, obstacles):
    import matplotlib.patches as mp
    import matplotlib.transforms as mt
    for o in obstacles:
        if o[0] == 'cyl':
            ax.add_patch(mp.Circle((o[1], o[2]), o[3], color='#d1495b', alpha=0.75))
        else:
            _, x, y, sx, sy, yaw = o
            r = mp.Rectangle((x - sx / 2, y - sy / 2), sx, sy, color='#8b8f99', alpha=0.8)
            r.set_transform(mt.Affine2D().rotate_around(x, y, yaw) + ax.transData)
            ax.add_patch(r)


def load(fn):
    with open(fn) as f:
        rows = list(csv.reader(f))
    head, data = rows[0], np.array(rows[1:], dtype=float)
    return {h: data[:, i] for i, h in enumerate(head)}


def metrics(d):
    track = d['phase'] == 0.0
    e = np.hypot(d['x_e'][track], d['y_e'][track])
    out = {
        'duration_s': float(d['time'][-1] - d['time'][0]),
        'rmse_position_m': float(np.sqrt(np.nanmean(e ** 2))) if e.size else math.nan,
        'max_position_err_m': float(np.nanmax(e)) if e.size else math.nan,
        'rmse_heading_rad': float(np.sqrt(np.nanmean(d['theta_e'][track] ** 2)))
        if e.size else math.nan,
        'avoidance_time_fraction': float(np.mean(d['avoid_active'])),
        'min_obstacle_dist_m': float(np.nanmin(d['min_obstacle_dist']))
        if np.any(np.isfinite(d['min_obstacle_dist'])) else math.nan,
        'final_phase': {-1.0: 'WAIT', 0.0: 'TRACK', 0.5: 'REJOIN', 1.0: 'GOAL', 2.0: 'ALIGN',
                        3.0: 'DONE'}.get(float(d['phase'][-1]), '?'),
    }
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv')
    ap.add_argument('--out', default='')
    ap.add_argument('--world', default='', help='world .sdf to draw obstacles from')
    ap.add_argument('--title', default='')
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args(argv)
    d = load(a.csv)
    for k, v in metrics(d).items():
        print('%-26s %s' % (k, v))

    import matplotlib
    if not a.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t = d['time'] - d['time'][0]
    fig = plt.figure(figsize=(13, 7.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.25, 1])
    ax = fig.add_subplot(gs[:, 0])
    ax.plot(d['x_r'], d['y_r'], '--', color='0.5', label='reference')
    ax.plot(d['x'], d['y'], color='#1f6feb', lw=2, label='robot (odometry)')
    av = d['avoid_active'] > 0.5
    if np.any(av):
        ax.plot(d['x'][av], d['y'][av], '.', ms=3, color='#e36209', label='avoidance active')
    if a.world:
        draw_obstacles(ax, load_world_obstacles(a.world))
        pad = 0.6
        ax.set_xlim(min(d['x'].min(), d['x_r'].min()) - pad, max(d['x'].max(), d['x_r'].max()) + pad)
        ax.set_ylim(min(d['y'].min(), d['y_r'].min()) - pad, max(d['y'].max(), d['y_r'].max()) + pad)
    ax.plot(d['x'][0], d['y'][0], 'o', color='#2da44e', ms=8, label='start')
    ax.plot(d['x_r'][-1], d['y_r'][-1], '*', color='#bf8700', ms=14, label='goal / end')
    if a.title:
        ax.set_title(a.title)
    ax.set_aspect('equal')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    a1 = fig.add_subplot(gs[0, 1])
    for k, lab in (('x_e', '$x_e$'), ('y_e', '$y_e$'), ('theta_e', r'$\theta_e$')):
        a1.plot(t, d[k], label=lab)
    a1.legend(fontsize=8, ncol=3)
    a1.set_ylabel('tracking error')
    a1.grid(alpha=0.3)
    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    a2.plot(t, d['s1'], label='$s_1$')
    a2.plot(t, d['s2'], label='$s_2$')
    a2.legend(fontsize=8)
    a2.set_ylabel('sliding surfaces')
    a2.grid(alpha=0.3)
    a3 = fig.add_subplot(gs[2, 1], sharex=a1)
    a3.plot(t, d['v_cmd'], label='v [m/s]')
    a3.plot(t, d['w_cmd'], label=r'$\omega$ [rad/s]')
    a3.plot(t, d['v_r'], '--', color='0.5', lw=1, label='$v_r$')
    a3.legend(fontsize=8, ncol=3)
    a3.set_xlabel('t [s]')
    a3.set_ylabel('command')
    a3.grid(alpha=0.3)
    fig.tight_layout()
    if a.out:
        fig.savefig(a.out, dpi=110)
        print('saved', a.out)
    if a.show:
        plt.show()


if __name__ == '__main__':
    main()
