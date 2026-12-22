#!/usr/bin/env python3
"""Recompute localization error from the recorded runs and draw the README figures.

Every estimate is compared with ground truth interpolated to the same timestamp.

Usage: python3 results/evaluate_localization.py
"""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
IMAGES = HERE.parent / 'docs' / 'images'
MAIN_RUN = '2024-01-09'
ESTIMATES = {
    'uwb': 'UWB, smoothed', 'uwb_noisy': 'UWB, unsmoothed + noise', 'vio': 'VIO (simulated)',
    'fused_a': 'EKF: smoothed UWB + VIO', 'fused_b': 'EKF: noisy UWB + VIO',
}
COLORS = {'uwb': '#e0672b', 'uwb_noisy': '#e0672b', 'vio': '#9aa7ae', 'fused_a': '#1f55d6', 'fused_b': '#1f55d6'}

plt.rcParams.update({
    'font.size': 11, 'figure.dpi': 150, 'axes.grid': True, 'grid.color': '#e3e7ea', 'axes.axisbelow': True,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.titleweight': 'bold', 'axes.titlelocation': 'left',
})


def load(run, name):
    data = np.loadtxt(HERE / run / f'{name}.csv', delimiter=',', skiprows=1)
    return data[:, 0], data[:, 1:]


def errors(run, name):
    truth_time, truth = load(run, 'ground_truth')
    time, position = load(run, name)
    inside = (time >= truth_time[0]) & (time <= truth_time[-1])
    time, position = time[inside], position[inside]
    reference = np.column_stack([np.interp(time, truth_time, truth[:, i]) for i in range(3)])
    return position - reference


def rmse_table(run):
    table = {}
    for name in ESTIMATES:
        error = errors(run, name)
        table[name] = [*np.sqrt((error ** 2).mean(0)), np.sqrt((error ** 2).sum(1).mean())]
    return table


def save(fig, name):
    IMAGES.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(IMAGES / name, facecolor='white')
    plt.close(fig)


def main():
    for run in sorted(p.name for p in HERE.iterdir() if (p / 'ground_truth.csv').exists()):
        print(f'\n{run}: RMSE in metres\n{"":28s}{"X":>8s}{"Y":>8s}{"Z":>8s}{"3D":>8s}')
        for name, row in rmse_table(run).items():
            print(f'{ESTIMATES[name]:28s}' + ''.join(f'{v:8.3f}' for v in row))

    table = rmse_table(MAIN_RUN)
    names = list(ESTIMATES)[::-1]
    fig, axes = plt.subplots(1, 4, figsize=(14, 3.6), sharey=True)
    for i, (ax, title) in enumerate(zip(axes, ('X', 'Y', 'Z', '3D'))):
        bars = ax.barh([ESTIMATES[n] for n in names], [table[n][i] for n in names],
                       color=[COLORS[n] for n in names], height=0.62)
        ax.bar_label(bars, fmt='%.2f', padding=4)
        ax.set(title=title, xlabel='RMSE (m)', xlim=(0, 1))
        ax.grid(axis='y', visible=False)
        ax.tick_params(axis='y', length=0)
    save(fig, 'rmse.png')

    truth_time, truth = load(MAIN_RUN, 'ground_truth')
    fig, axes = plt.subplots(2, 2, figsize=(12, 8.6), gridspec_kw={'height_ratios': [1.35, 1]})
    for column, (name, color) in enumerate((('uwb_noisy', '#e0672b'), ('fused_b', '#1f55d6'))):
        time, position = load(MAIN_RUN, name)
        top, bottom = axes[0, column], axes[1, column]
        top.plot(position[:, 0], position[:, 1], color=color, lw=0.7, alpha=0.75, label='Estimate')
        top.plot(truth[:, 0], truth[:, 1], color='#1b2529', lw=2, label='Ground truth')
        top.set(title=ESTIMATES[name] + ', top view', xlabel='x (m)', ylabel='y (m)', xlim=(0.6, 5.8), ylim=(0.1, 5), aspect='equal')
        top.legend(frameon=False, loc='center left')
        bottom.plot(time - truth_time[0], position[:, 2], color=color, lw=0.7, alpha=0.85)
        bottom.plot(truth_time - truth_time[0], truth[:, 2], color='#1b2529', lw=2)
        bottom.set(title='Height', xlabel='Time (s)', ylabel='z (m)', ylim=(-2.6, 2))
    save(fig, 'path_before_after.png')


if __name__ == '__main__':
    main()
