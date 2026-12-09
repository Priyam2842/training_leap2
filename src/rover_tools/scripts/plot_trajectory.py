#!/usr/bin/env python3
"""Plot one or more CSV files written by trajectory_evaluator.py.

    ros2 run rover_tools plot_trajectory.py run1.csv [run2.csv ...] [-o out.png]
"""

import argparse
import csv

import matplotlib.pyplot as plt


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: [float(r[k]) for r in rows] for k in rows[0]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+')
    ap.add_argument('-o', '--output', help='save to file instead of showing')
    args = ap.parse_args()

    fig, (ax_xy, ax_err, ax_yaw) = plt.subplots(1, 3, figsize=(16, 5))
    for i, path in enumerate(args.csv):
        d = load(path)
        t0 = d['t'][0]
        t = [v - t0 for v in d['t']]
        name = path.rsplit('/', 1)[-1]
        if i == 0:
            ax_xy.plot(d['gt_x'], d['gt_y'], 'k-', lw=2, label='ground truth')
        ax_xy.plot(d['est_x'], d['est_y'], '--', label=name)
        ax_err.plot(d['distance'], d['pos_err'], label=name)
        ax_yaw.plot(t, d['yaw_err_deg'], label=name)

    ax_xy.set(title='Trajectory (world frame)', xlabel='x [m]', ylabel='y [m]')
    ax_xy.axis('equal')
    ax_err.set(title='Position error vs distance', xlabel='distance travelled [m]',
               ylabel='error [m]')
    ax_yaw.set(title='Heading error', xlabel='time [s]', ylabel='error [deg]')
    for ax in (ax_xy, ax_err, ax_yaw):
        ax.grid(True, alpha=0.3)
        ax.legend()
    fig.tight_layout()
    if args.output:
        fig.savefig(args.output, dpi=120)
    else:
        plt.show()


if __name__ == '__main__':
    main()
