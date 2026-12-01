"""Analyse the real TurtleBot3 CSV logs written by ``smc_tracker`` and produce
metrics and figures.

    python analysis/real_robot_report.py <real_logs_dir> [--out docs/real_robot]

Writes, under ``--out``:
    metrics.json, metrics.md          per-run metrics table
    images/runs/<run>.png             per-run dashboard
    images/*.png                      cross-run summary figures
"""

import argparse
import glob
import json
import math
import os

import numpy as np
import pandas as pd
import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

# ---------------------------------------------------------------- style
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
REF = '#8a8a8a'
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
GROUP_COLOR = {'R1': BLUE, 'R2': AQUA, 'R3': ORANGE}
GROUP_NAME = {'R1': 'R1 - square (4 line legs)',
              'R2': 'R2 - trajectory library',
              'R3': 'R3 - obstacle on a line'}
PHASES = {-1.0: 'WAIT', 0.0: 'TRACK', 0.5: 'REJOIN', 1.0: 'GOAL', 2.0: 'ALIGN', 3.0: 'DONE'}

# real_robot.yaml values the runs used
PHI1, PHI2 = 0.06, 0.15
V_MAX, W_MAX = 0.15, 1.5

DESCRIPTION = {
    'R1_A': 'Square leg 1: (0,0) to (1.1,0), align to +y',
    'R1_B': 'Square leg 2: (1.1,0) to (1.1,1.1), align to -x',
    'R1_C': 'Square leg 3: (1.1,1.1) to (0,1.1), align to -y',
    'R1_D': 'Square leg 4: (0,1.1) to (0,0)',
    'R2_line': 'Line, 1.2 m',
    'R2_sine': 'Sine, 1.2 m, amplitude 0.25 m',
    'R2_random': 'Random spline to (1.2, 0)',
    'R2_circle': 'Circle, r = 0.7 m, one lap',
    'R2_circle_v2': 'Circle repeat, different heading, obstacles near path',
    'R2_figure8': 'Figure-8, lobes 0.83 m',
    'R2_figure8_v2': 'Figure-8 repeat, obstacles near path',
    'R3_try1_box_not_seen': 'Box on 1.2 m line, not detected by LiDAR',
    'R3_try2_orbit': 'Box on 1.2 m line, detected; robot orbits it',
}
ORDER = list(DESCRIPTION)


def setup_style():
    plt.rcParams.update({
        'font.size': 10, 'axes.edgecolor': '#bdbdbd', 'axes.labelcolor': INK2,
        'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True,
        'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.spines.top': False,
        'axes.spines.right': False, 'axes.titleweight': 'bold',
        'axes.titlesize': 11, 'axes.titlecolor': INK, 'legend.frameon': False,
        'figure.dpi': 110, 'savefig.dpi': 160, 'savefig.bbox': 'tight',
        'lines.linewidth': 1.8,
    })


# ---------------------------------------------------------------- data
def load_run(path):
    d = pd.read_csv(path)
    d['t'] = d['time'] - d['time'].iloc[0]
    d['e_pos'] = np.hypot(d['x_e'], d['y_e'])
    return d


def active_end(d):
    """Time the run finished (first DONE sample) or the end of the log."""
    done = np.nonzero(d['phase'].values == 3.0)[0]
    return float(d['t'].iloc[done[0]]) if done.size else float(d['t'].iloc[-1])


def metrics(name, d):
    tr = d['phase'].values == 0.0
    e = d['e_pos'].values[tr]
    t_end = active_end(d)
    act = d['t'].values <= t_end
    a = d[act]
    dt = np.diff(a['t'].values)
    dw = np.abs(np.diff(a['w_cmd'].values))
    ph = d['phase'].values
    transitions = [PHASES.get(p, '?') for i, p in enumerate(ph) if i == 0 or p != ph[i - 1]]
    in_bl = (np.abs(d['s1'].values[tr]) < PHI1) & (np.abs(d['s2'].values[tr]) < PHI2)
    ref_len = float(np.sum(np.hypot(np.diff(d['x_r']), np.diff(d['y_r']))))
    path_len = float(np.sum(np.hypot(np.diff(a['x']), np.diff(a['y']))))
    finite = np.isfinite(d['min_obstacle_dist'].values)
    return {
        'run': name,
        'group': name[:2],
        'description': DESCRIPTION.get(name, ''),
        'samples': int(len(d)),
        'rate_hz': float(1.0 / np.median(np.diff(d['time']))),
        'log_duration_s': float(d['t'].iloc[-1]),
        'active_duration_s': t_end,
        'final_phase': PHASES.get(float(ph[-1]), '?'),
        'phase_sequence': ' > '.join(transitions),
        'ref_length_m': ref_len,
        'path_length_m': path_len,
        'path_ratio': path_len / ref_len if ref_len > 0 else math.nan,
        'rmse_position_m': float(np.sqrt(np.mean(e ** 2))) if e.size else math.nan,
        'max_position_err_m': float(np.max(e)) if e.size else math.nan,
        'p95_position_err_m': float(np.percentile(e, 95)) if e.size else math.nan,
        'rmse_along_m': float(np.sqrt(np.mean(d['x_e'].values[tr] ** 2))),
        'rmse_lateral_m': float(np.sqrt(np.mean(d['y_e'].values[tr] ** 2))),
        'rmse_heading_rad': float(np.sqrt(np.mean(d['theta_e'].values[tr] ** 2))),
        'final_goal_err_m': float(np.hypot(d['x'].iloc[-1] - d['x_r'].iloc[-1],
                                           d['y'].iloc[-1] - d['y_r'].iloc[-1])),
        'boundary_layer_frac': float(np.mean(in_bl)) if in_bl.size else math.nan,
        'avoidance_frac': float(np.mean(a['avoid_active'] > 0.5)),
        'rejoin_frac': float(np.mean(a['phase'] == 0.5)),
        'min_obstacle_dist_m': float(np.min(d['min_obstacle_dist'].values[finite]))
        if finite.any() else math.nan,
        'mean_abs_v': float(np.mean(np.abs(a['v_cmd']))),
        'rms_w': float(np.sqrt(np.mean(a['w_cmd'] ** 2))),
        'w_sat_frac': float(np.mean(np.abs(a['w_cmd']) >= 0.99 * W_MAX)),
        'w_variation_rad_s2': float(np.sum(dw) / np.sum(dt)) if dt.size else math.nan,
        'min_governor_rate_track': float(a['governor_rate'][a['v_r'].abs() > 1e-3].min())
        if (a['v_r'].abs() > 1e-3).any() else math.nan,
    }


# ---------------------------------------------------------------- figures
def path_axes(ax, d, title=None, legend=True, small=False):
    ax.plot(d['x_r'], d['y_r'], '--', color=REF, lw=1.4 if small else 1.6, label='reference')
    ax.plot(d['x'], d['y'], color=BLUE, lw=1.6 if small else 2.0, label='robot (odometry)')
    av = d['avoid_active'].values > 0.5
    if av.any():
        ax.scatter(d['x'][av], d['y'][av], s=4 if small else 7, color=ORANGE, zorder=3,
                   label='avoidance active')
    ax.plot(d['x'].iloc[0], d['y'].iloc[0], 'o', color=INK, ms=6 if small else 8,
            mfc='white', mew=2, zorder=4, label='start')
    ax.plot(d['x_r'].iloc[-1], d['y_r'].iloc[-1], '*', color=INK, ms=10 if small else 14,
            zorder=4, label='goal')
    ax.set_aspect('equal', adjustable='datalim')
    if title:
        ax.set_title(title, loc='left')
    if legend:
        ax.legend(fontsize=8, loc='best')


def fig_run(name, d, m, out):
    t_end = min(m['active_duration_s'] + 3.0, d['t'].iloc[-1])
    a = d[d['t'] <= t_end]
    obst = m['avoidance_frac'] > 0 or name.startswith('R3')
    rows = 4 if obst else 3
    fig = plt.figure(figsize=(14, 7.6))
    gs = fig.add_gridspec(rows, 2, width_ratios=[1.15, 1], hspace=0.35, wspace=0.18)
    ax = fig.add_subplot(gs[:, 0])
    path_axes(ax, d)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('%s - %s' % (name, m['description']), loc='left')

    a1 = fig.add_subplot(gs[0, 1])
    a1.plot(a['t'], a['x_e'], color=BLUE, label='$x_e$ [m]')
    a1.plot(a['t'], a['y_e'], color=AQUA, label='$y_e$ [m]')
    a1.plot(a['t'], a['theta_e'], color=ORANGE, label=r'$\theta_e$ [rad]')
    a1.set_ylabel('tracking error')
    a1.legend(fontsize=8, ncol=3, loc='upper right')

    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    a2.axhspan(-PHI2, PHI2, color='#f0f0f0', zorder=0, label=r'boundary layer $\phi_2$')
    a2.plot(a['t'], a['s1'], color=BLUE, label='$s_1$')
    a2.plot(a['t'], a['s2'], color=ORANGE, label='$s_2$')
    a2.set_ylabel('sliding surfaces')
    a2.legend(fontsize=8, ncol=3, loc='upper right')

    a3 = fig.add_subplot(gs[2, 1], sharex=a1)
    a3.plot(a['t'], a['v_r'], '--', color=REF, lw=1.2, label='$v_r$ [m/s]')
    a3.plot(a['t'], a['v_cmd'], color=BLUE, label='v [m/s]')
    a3.plot(a['t'], a['w_cmd'], color=ORANGE, label=r'$\omega$ [rad/s]')
    a3.set_ylabel('command')
    a3.legend(fontsize=8, ncol=3, loc='upper right')
    last = a3
    if obst:
        a4 = fig.add_subplot(gs[3, 1], sharex=a1)
        md = a['min_obstacle_dist'].clip(upper=3.5)
        a4.plot(a['t'], md, color=INK2, lw=1.4, label='closest LiDAR return [m]')
        a4.plot(a['t'], a['governor_rate'], color=AQUA, label='governor rate')
        av = a['avoid_active'].values > 0.5
        a4.fill_between(a['t'], 0, 1, where=av, color=ORANGE, alpha=0.25,
                        transform=a4.get_xaxis_transform(), label='avoiding', lw=0)
        a4.set_ylim(0, 3.6)
        a4.set_ylabel('obstacles')
        a4.legend(fontsize=8, ncol=3, loc='upper right')
        last = a4
    last.set_xlabel('t [s]')
    for axx in fig.axes[1:-1]:
        plt.setp(axx.get_xticklabels(), visible=False)
    fig.savefig(out)
    plt.close(fig)


def fig_overview(runs, ms, out):
    names = [n for n in ORDER if n in runs]
    cols = 5
    rows = math.ceil(len(names) / cols)
    fig, axs = plt.subplots(rows, cols, figsize=(17, 3.6 * rows))
    for ax in axs.flat[len(names):]:
        ax.axis('off')
    for ax, n in zip(axs.flat, names):
        path_axes(ax, runs[n], legend=False, small=True)
        ax.set_title(n, loc='left', fontsize=10, color=GROUP_COLOR[n[:2]])
        ax.text(0.02, 0.02, 'RMS %.1f mm  |  %s' % (ms[n]['rmse_position_m'] * 1e3,
                                                     ms[n]['final_phase']),
                transform=ax.transAxes, fontsize=8, color=INK2)
        ax.tick_params(labelsize=7)
    h, lab = axs.flat[0].get_legend_handles_labels()
    from matplotlib.lines import Line2D
    h.append(Line2D([], [], marker='o', ls='', color=ORANGE, ms=5))
    lab.append('avoidance active')
    fig.legend(h, lab, loc='lower right', ncol=1, fontsize=10, bbox_to_anchor=(0.98, 0.08))
    fig.suptitle('All 13 real-robot runs: reference vs odometry path', x=0.01, ha='left',
                 fontweight='bold', fontsize=14, color=INK)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_square(runs, ms, out):
    legs = [n for n in ('R1_A', 'R1_B', 'R1_C', 'R1_D') if n in runs]
    fig, (ax, az) = plt.subplots(1, 2, figsize=(13, 5.8), gridspec_kw={'width_ratios': [1, 1.1]})
    for n in legs:
        d = runs[n]
        ax.plot(d['x_r'], d['y_r'], '--', color=REF, lw=1.4)
        ax.plot(d['x'], d['y'], color=BLUE, lw=2)
        mx, my = d['x_r'].iloc[len(d) // 30], d['y_r'].iloc[len(d) // 30]
    lab = {'R1_A': (0.55, -0.12), 'R1_B': (1.2, 0.55), 'R1_C': (0.55, 1.2), 'R1_D': (-0.12, 0.55)}
    for n in legs:
        x, y = lab[n]
        ax.text(x, y, n, ha='center', va='center', fontsize=10, color=INK2)
    d0, d3 = runs[legs[0]], runs[legs[-1]]
    ax.plot(d0['x'].iloc[0], d0['y'].iloc[0], 'o', mfc='white', mec=INK, mew=2, ms=9)
    ax.set_aspect('equal')
    ax.set_xlim(-0.35, 1.45)
    ax.set_ylim(-0.35, 1.45)
    ax.set_title('Square from four chained line legs (odom frame)', loc='left')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    close = math.hypot(d3['x'].iloc[-1] - d0['x'].iloc[0], d3['y'].iloc[-1] - d0['y'].iloc[0])
    ax.text(0.02, 0.97, 'loop closure (odometry): %.1f mm' % (close * 1e3),
            transform=ax.transAxes, va='top', fontsize=9, color=INK2)
    for n, c in zip(legs, [BLUE, AQUA, ORANGE, '#6a4ce2']):
        d = runs[n]
        tr = d['phase'] == 0
        az.plot(d['t'][tr], d['e_pos'][tr] * 1e3, color=c, label=n)
    az.set_title('Position error during tracking', loc='left')
    az.set_xlabel('t [s]')
    az.set_ylabel('|e| [mm]')
    az.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_error_bars(ms, out):
    names = [n for n in ORDER if n in ms]
    rms = np.array([ms[n]['rmse_position_m'] for n in names]) * 1e3
    mx = np.array([ms[n]['max_position_err_m'] for n in names]) * 1e3
    cols = [GROUP_COLOR[n[:2]] for n in names]
    fig, ax = plt.subplots(figsize=(13, 5.2))
    y = np.arange(len(names))[::-1]
    ax.barh(y, mx, color=cols, alpha=0.28, height=0.7, label='max error')
    ax.barh(y, rms, color=cols, height=0.38, label='RMS error')
    for yi, r, m in zip(y, rms, mx):
        ax.text(m * 1.08, yi, '%.1f / %.0f mm' % (r, m), va='center', fontsize=9, color=INK)
    ax.set_xscale('log')
    ax.set_yticks(y)
    ax.set_yticklabels(names)
    ax.set_xlabel('position error during TRACK phase [mm] (log scale)  -  solid: RMS, light: max')
    ax.set_xlim(1, 3000)
    ax.grid(axis='y', visible=False)
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=GROUP_COLOR[g], label=GROUP_NAME[g]) for g in GROUP_COLOR],
              loc='upper right', fontsize=9)
    ax.set_title('Tracking accuracy per run', loc='left')
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_error_box(runs, out):
    names = [n for n in ORDER if n in runs]
    data = [runs[n]['e_pos'][runs[n]['phase'] == 0].values * 1e3 for n in names]
    fig, ax = plt.subplots(figsize=(13, 4.6))
    bp = ax.boxplot(data, tick_labels=names, showfliers=False, patch_artist=True, widths=0.55,
                    medianprops={'color': INK, 'lw': 1.5})
    for patch, n in zip(bp['boxes'], names):
        patch.set_facecolor(GROUP_COLOR[n[:2]])
        patch.set_alpha(0.55)
        patch.set_edgecolor(GROUP_COLOR[n[:2]])
    ax.set_yscale('log')
    ax.set_ylabel('|e| [mm] (log)')
    ax.set_title('Distribution of position error while tracking (whiskers 1.5 IQR)', loc='left')
    plt.setp(ax.get_xticklabels(), rotation=25, ha='right')
    ax.grid(axis='x', visible=False)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_sim_vs_real(ms, out):
    # README results: offline closed-loop simulation (RMS mm)
    sim = {'line': 1.2, 'circle': 0.8, 'figure8': 0.9, 'sine': 3.3, 'random': 3.1}
    keys = [k for k in sim if 'R2_' + k in ms]
    real = [ms['R2_' + k]['rmse_position_m'] * 1e3 for k in keys]
    x = np.arange(len(keys))
    fig, ax = plt.subplots(figsize=(9, 4.6))
    b1 = ax.bar(x - 0.19, [sim[k] for k in keys], 0.36, color=BLUE, label='offline simulation')
    b2 = ax.bar(x + 0.19, real, 0.36, color=ORANGE, label='real TurtleBot3 (odometry)')
    for bars in (b1, b2):
        for b in bars:
            ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.15,
                    '%.1f' % b.get_height(), ha='center', fontsize=9, color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels(keys)
    ax.set_ylabel('RMS position error [mm]')
    ax.set_title('Simulation vs real robot, obstacle-free runs', loc='left')
    ax.legend(fontsize=9, loc='upper left')
    ax.grid(axis='x', visible=False)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_phase_portrait(runs, out):
    sel = [n for n in ('R2_line', 'R2_sine', 'R2_circle', 'R2_figure8') if n in runs]
    fig, axs = plt.subplots(1, len(sel), figsize=(15, 4.0))
    for ax, n in zip(np.atleast_1d(axs), sel):
        d = runs[n]
        tr = (d['phase'] == 0).values
        u, w = d['s1'].values[tr] / PHI1, d['s2'].values[tr] / PHI2
        ax.add_patch(plt.Rectangle((-1, -1), 2, 2, color='#eeeeee', zorder=0))
        ax.plot(u, w, color=BLUE, lw=1.0)
        ax.plot(u[0], w[0], 'o', mfc='white', mec=INK, mew=1.8, ms=7, zorder=3)
        out_frac = np.mean((np.abs(u) > 1) | (np.abs(w) > 1)) * 100
        lim = max(1.4, 1.15 * max(np.abs(u).max(), np.abs(w).max()))
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect('equal')
        ax.set_title(n, loc='left')
        ax.text(0.03, 0.03, 'outside layer: %.1f %% of samples' % out_frac,
                transform=ax.transAxes, fontsize=8, color=INK2)
        ax.set_xlabel(r'$s_1/\phi_1$')
    np.atleast_1d(axs)[0].set_ylabel(r'$s_2/\phi_2$')
    fig.suptitle('Sliding surfaces normalised by the boundary layer (grey square; '
                 r'$\phi_1$ = 60 mm, $\phi_2$ = 0.15 rad). Circle marks the start',
                 x=0.01, ha='left', fontsize=11, fontweight='bold')
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_obstacles(runs, ms, out):
    sel = [n for n in ('R3_try1_box_not_seen', 'R3_try2_orbit', 'R2_circle_v2', 'R2_figure8_v2')
           if n in runs]
    fig, axs = plt.subplots(2, len(sel), figsize=(17, 7.4),
                            gridspec_kw={'height_ratios': [1.5, 1]})
    for i, n in enumerate(sel):
        d = runs[n]
        path_axes(axs[0, i], d, title=n, legend=(i == 1), small=True)
        t_end = min(ms[n]['active_duration_s'] + 3, d['t'].iloc[-1])
        a = d[d['t'] <= t_end]
        ax = axs[1, i]
        ax.plot(a['t'], a['min_obstacle_dist'].clip(upper=3.5), color=INK2, lw=1.3,
                label='closest LiDAR return [m]')
        ax.plot(a['t'], a['governor_rate'], color=AQUA, lw=1.5, label='governor rate')
        ax.fill_between(a['t'], 0, 1, where=a['avoid_active'].values > 0.5, color=ORANGE,
                        alpha=0.25, transform=ax.get_xaxis_transform(), lw=0, label='avoiding')
        ax.set_ylim(0, 3.6)
        ax.set_xlabel('t [s]')
        if i == 0:
            ax.legend(fontsize=8, loc='upper right')
    fig.suptitle('Obstacle runs: path (top) and LiDAR / avoidance / governor timeline (bottom)',
                 x=0.01, ha='left', fontsize=13, fontweight='bold')
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_control(ms, out):
    names = [n for n in ORDER if n in ms]
    var = [ms[n]['w_variation_rad_s2'] for n in names]
    sat = [ms[n]['w_sat_frac'] * 100 for n in names]
    cols = [GROUP_COLOR[n[:2]] for n in names]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(14, 4.8), sharey=True)
    y = np.arange(len(names))[::-1]
    a1.barh(y, var, color=cols, height=0.6)
    for yi, v in zip(y, var):
        a1.text(v + 0.01, yi, '%.2f' % v, va='center', fontsize=9)
    a1.set_yticks(y)
    a1.set_yticklabels(names)
    a1.set_xlabel(r'mean $|\Delta\omega|/\Delta t$ [rad/s$^2$]  (chattering indicator)')
    a1.set_title('Angular command activity', loc='left')
    a2.barh(y, sat, color=cols, height=0.6)
    for yi, v in zip(y, sat):
        a2.text(v + 0.04, yi, '%.1f %%' % v, va='center', fontsize=9)
    a2.set_xlabel(r'time at $|\omega| = \omega_{max}$ (1.5 rad/s) [%]')
    a2.set_title('Angular-rate saturation', loc='left')
    for a in (a1, a2):
        a.grid(axis='y', visible=False)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def fig_goal(ms, out):
    names = [n for n in ORDER if n in ms]
    fe = [ms[n]['final_goal_err_m'] * 1e3 for n in names]
    cols = [GROUP_COLOR[n[:2]] for n in names]
    fig, ax = plt.subplots(figsize=(13, 4.4))
    x = np.arange(len(names))
    bars = ax.bar(x, fe, color=cols, width=0.6)
    for b, v in zip(bars, fe):
        ax.text(b.get_x() + b.get_width() / 2, v * 1.08, '%.0f' % v, ha='center', fontsize=9)
    ax.axhline(60, color=INK2, lw=1, ls=':')
    ax.text(len(names) - 0.5, 66, 'goal tolerance 60 mm', ha='right', fontsize=9, color=INK2)
    ax.set_yscale('log')
    ax.set_xticks(x)
    ax.set_xticklabels(names, rotation=25, ha='right')
    ax.set_ylabel('final distance to goal [mm] (log)')
    ax.set_title('Final position error at end of log (odometry)', loc='left')
    ax.grid(axis='x', visible=False)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


# ---------------------------------------------------------------- tables
def write_tables(ms, out_dir):
    rows = [ms[n] for n in ORDER if n in ms]
    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(rows, f, indent=2)
    hdr = ('| Run | Description | Result | Active time [s] | RMS pos. err [mm] | Max err [mm] | '
           'RMS lateral [mm] | RMS heading [rad] | Final goal err [mm] | Path / ref length | '
           'Avoiding [%] | Closest LiDAR [m] | In boundary layer [%] |')
    lines = ['# Real TurtleBot3 runs: metrics', '',
             'Generated by `analysis/real_robot_report.py` from the CSV logs of `smc_tracker`. '
             'Positions are wheel/IMU odometry, not an external measurement. Errors are '
             'over the TRACK phase only (they include intentional detours).', '',
             hdr, '|' + '---|' * 13]
    for r in rows:
        lines.append('| %s | %s | %s | %.1f | %.1f | %.1f | %.1f | %.3f | %.1f | %.2f | %.0f | %.2f | %.0f |' % (
            r['run'], r['description'], r['final_phase'], r['active_duration_s'],
            r['rmse_position_m'] * 1e3, r['max_position_err_m'] * 1e3, r['rmse_lateral_m'] * 1e3,
            r['rmse_heading_rad'], r['final_goal_err_m'] * 1e3, r['path_ratio'],
            r['avoidance_frac'] * 100, r['min_obstacle_dist_m'], r['boundary_layer_frac'] * 100))
    lines += ['', '## Phase sequences', '']
    for r in rows:
        lines.append('- **%s**: %s' % (r['run'], r['phase_sequence']))
    with open(os.path.join(out_dir, 'metrics.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('logs')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'docs',
                                                  'real_robot'))
    a = ap.parse_args(argv)
    setup_style()
    img = os.path.join(a.out, 'images')
    os.makedirs(os.path.join(img, 'runs'), exist_ok=True)
    runs = {os.path.splitext(os.path.basename(f))[0]: load_run(f)
            for f in sorted(glob.glob(os.path.join(a.logs, '*.csv')))}
    ms = {n: metrics(n, d) for n, d in runs.items()}
    for n, d in runs.items():
        fig_run(n, d, ms[n], os.path.join(img, 'runs', n + '.png'))
        print('%-22s RMS %6.1f mm  max %6.1f mm  %s' % (
            n, ms[n]['rmse_position_m'] * 1e3, ms[n]['max_position_err_m'] * 1e3,
            ms[n]['final_phase']))
    fig_overview(runs, ms, os.path.join(img, 'overview_paths.png'))
    fig_square(runs, ms, os.path.join(img, 'square_R1.png'))
    fig_error_bars(ms, os.path.join(img, 'error_per_run.png'))
    fig_error_box(runs, os.path.join(img, 'error_distribution.png'))
    fig_sim_vs_real(ms, os.path.join(img, 'sim_vs_real.png'))
    fig_phase_portrait(runs, os.path.join(img, 'sliding_phase_portraits.png'))
    fig_obstacles(runs, ms, os.path.join(img, 'obstacle_runs.png'))
    fig_control(ms, os.path.join(img, 'control_effort.png'))
    fig_goal(ms, os.path.join(img, 'final_goal_error.png'))
    write_tables(ms, a.out)
    print('wrote', os.path.abspath(a.out))


if __name__ == '__main__':
    main()
