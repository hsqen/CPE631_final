#!/usr/bin/env python3
"""
Generate publication-quality comparison plots from metrics.csv.

Usage:
  python3 plot_results.py

Outputs PNG plots in ~/ee631_final/report/figures/
"""

import csv
import os
import statistics
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

CSV_PATH = os.path.expanduser('~/ee631_final/results/metrics.csv')
OUT_DIR = Path(os.path.expanduser('~/ee631_final/report/figures'))
OUT_DIR.mkdir(parents=True, exist_ok=True)


def load_data():
    """Read metrics.csv and group by method."""
    groups = {}
    with open(CSV_PATH) as f:
        reader = csv.DictReader(f)
        for row in reader:
            # Strip trailing run number (e.g., 'nav2_dynamic_1' -> 'nav2_dynamic')
            key = '_'.join(row['run_id'].split('_')[:-1])
            if key not in groups:
                groups[key] = []
            groups[key].append({
                'duration': float(row['duration_s']),
                'path': float(row['path_length_m']),
                'speed': float(row['avg_speed_mps']),
                'encounters': float(row['encounters']),
                'avg_min_dist': float(row['avg_min_dist_human_m']),
                'closest_dist': float(row['closest_dist_human_m']),
            })
    return groups


def aggregate(groups):
    """Compute mean and std for each metric."""
    METHODS = ['nav2_static', 'nav2_dynamic', 'sapf_social_dynamic', 'sapf_nosocial_dynamic']
    LABELS = ['Nav2 Static\n(Baseline)', 'Nav2 Dynamic', 'SAPF Social\n(Ours)', 'SAPF NoSocial\n(Ablation)']
    METRICS = ['duration', 'path', 'encounters', 'avg_min_dist']

    means = {m: [] for m in METRICS}
    stds = {m: [] for m in METRICS}
    for method in METHODS:
        runs = groups.get(method, [])
        for metric in METRICS:
            vals = [r[metric] for r in runs if not np.isnan(r[metric])]
            if vals:
                means[metric].append(statistics.mean(vals))
                stds[metric].append(statistics.stdev(vals) if len(vals) > 1 else 0)
            else:
                means[metric].append(0)
                stds[metric].append(0)
    return LABELS, means, stds


def make_bar_chart(labels, values, errors, title, ylabel, filename, color='steelblue'):
    fig, ax = plt.subplots(figsize=(8, 5))
    x = np.arange(len(labels))
    bars = ax.bar(x, values, yerr=errors, capsize=8,
                  color=color, edgecolor='black', linewidth=1.2,
                  error_kw={'elinewidth': 1.5})
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=10)
    ax.set_ylabel(ylabel, fontsize=12)
    ax.set_title(title, fontsize=13, fontweight='bold')
    ax.grid(axis='y', linestyle='--', alpha=0.5)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)

    # Value labels on top of bars
    for bar, val in zip(bars, values):
        height = bar.get_height()
        ax.text(bar.get_x() + bar.get_width() / 2., height,
                f'{val:.1f}', ha='center', va='bottom', fontsize=10, fontweight='bold')

    plt.tight_layout()
    out = OUT_DIR / filename
    plt.savefig(out, dpi=200, bbox_inches='tight')
    plt.close()
    print(f'  Saved: {out}')


def make_combined_figure(labels, means, stds):
    """One figure with all 4 metrics as subplots."""
    fig, axes = plt.subplots(2, 2, figsize=(13, 10))
    fig.suptitle('Performance Comparison Across 4 Conditions (3 runs each)',
                 fontsize=15, fontweight='bold')

    configs = [
        ('duration', 'Time to Goal (s)', 'tomato', axes[0, 0]),
        ('path', 'Path Length (m)', 'mediumseagreen', axes[0, 1]),
        ('encounters', 'Human Encounters (<1.5 m)', 'goldenrod', axes[1, 0]),
        ('avg_min_dist', 'Avg Min Distance to Human (m)', 'cornflowerblue', axes[1, 1]),
    ]
    for metric, ylabel, color, ax in configs:
        x = np.arange(len(labels))
        bars = ax.bar(x, means[metric], yerr=stds[metric], capsize=8,
                      color=color, edgecolor='black', linewidth=1.2,
                      error_kw={'elinewidth': 1.5})
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9, rotation=10)
        ax.set_ylabel(ylabel, fontsize=11)
        ax.grid(axis='y', linestyle='--', alpha=0.5)
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        for bar, val in zip(bars, means[metric]):
            ax.text(bar.get_x() + bar.get_width() / 2., bar.get_height(),
                    f'{val:.1f}', ha='center', va='bottom', fontsize=10, fontweight='bold')

    plt.tight_layout()
    out = OUT_DIR / 'figure_comparison_all.png'
    plt.savefig(out, dpi=200, bbox_inches='tight')
    plt.close()
    print(f'  Saved combined: {out}')


def print_summary_table(labels, means, stds):
    print('\n' + '=' * 90)
    print(f'{"Method":<22} {"Time (s)":<15} {"Path (m)":<14} {"Encs":<10} {"AvgMinDist (m)":<15}')
    print('-' * 90)
    for i, label in enumerate(labels):
        label_one_line = label.replace('\n', ' ')
        print(f'{label_one_line:<22} '
              f'{means["duration"][i]:>6.1f} ± {stds["duration"][i]:<4.1f}    '
              f'{means["path"][i]:>5.2f} ± {stds["path"][i]:<4.2f}    '
              f'{means["encounters"][i]:>5.1f}    '
              f'{means["avg_min_dist"][i]:>5.2f}')
    print('=' * 90)


def main():
    if not os.path.exists(CSV_PATH):
        print(f'ERROR: {CSV_PATH} not found')
        return
    print(f'Loading: {CSV_PATH}')
    groups = load_data()
    print(f'Found groups: {list(groups.keys())}')

    labels, means, stds = aggregate(groups)
    print_summary_table(labels, means, stds)

    # Individual plots
    print('\nGenerating individual plots:')
    make_bar_chart(labels, means['duration'], stds['duration'],
                   'Time to Reach Goal', 'Duration (s)',
                   'figure_duration.png', color='tomato')
    make_bar_chart(labels, means['path'], stds['path'],
                   'Path Length', 'Path Length (m)',
                   'figure_path.png', color='mediumseagreen')
    make_bar_chart(labels, means['encounters'], stds['encounters'],
                   'Number of Human Encounters', 'Encounters (count)',
                   'figure_encounters.png', color='goldenrod')
    make_bar_chart(labels, means['avg_min_dist'], stds['avg_min_dist'],
                   'Average Minimum Distance to Humans',
                   'Distance (m)',
                   'figure_avg_dist.png', color='cornflowerblue')

    # Combined 2x2 figure
    print('\nGenerating combined figure:')
    make_combined_figure(labels, means, stds)

    print('\nDone! All plots in:', OUT_DIR)


if __name__ == '__main__':
    main()
