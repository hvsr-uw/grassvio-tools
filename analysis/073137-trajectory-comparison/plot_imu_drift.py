import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.ticker import FixedLocator, NullLocator
import numpy as np
from make_figures import load_csv


def main():
    parser = argparse.ArgumentParser(description="Show the five-frame drift mitigation pattern on recording 073137.")
    parser.add_argument("--data-dir", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    rgbd = load_csv(args.data_dir / "073137-rgbd.csv")
    imu = load_csv(args.data_dir / "073137-corrected-imu.csv")
    frames, rgbd_rows, imu_rows = np.intersect1d(rgbd[0], imu[0], return_indices=True)
    if not len(frames) or frames[0] != 2 or frames[-1] < 427 or np.any(np.diff(frames) != 1):
        raise ValueError("The drift plot needs consecutive shared RGB frames from 2 through at least 427")
    rgb_stamp, rgb_position, rgb_rotation = (array[rgbd_rows] for array in rgbd[1:])
    imu_stamp, imu_position, imu_rotation = (array[imu_rows] for array in imu[1:])
    if not np.array_equal(rgb_stamp, imu_stamp):
        raise ValueError("RGB-D and IMU timestamps disagree")

    rgb_delta = (rgb_position - rgb_position[0]) @ rgb_rotation[0].T
    imu_delta = (imu_position - imu_position[0]) @ imu_rotation[0]
    separation = np.linalg.norm(rgb_delta - imu_delta, axis=1) * 1000
    assert separation[0] == 0
    phase = (frames - frames[0]) % 5
    last_to_first = np.flatnonzero(phase[:-1] == 4)
    fall_count = int(np.count_nonzero(np.diff(separation)[last_to_first] < 0))
    by_phase = [separation[1:][phase[1:] == i] for i in range(5)]
    median = np.array([np.median(values) for values in by_phase])

    ink, muted, blue, green = '#14283e', '#4f657b', '#1766a5', '#0d7d68'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10.5, 'text.color': ink,
                         'axes.labelcolor': ink, 'axes.edgecolor': '#a6b8c5', 'xtick.color': muted,
                         'ytick.color': muted, 'pdf.fonttype': 42})
    fig, (zoom, grouped) = plt.subplots(1, 2, figsize=(11.6, 5.2),
                                        gridspec_kw={'width_ratios': [1.25, 1]})
    fig.subplots_adjust(left=.085, right=.967, top=.71, bottom=.18, wspace=.33)
    fig.text(.085, .945, 'Drift-mitigated IMU moves toward RGB-D every five frames',
             ha='left', va='top', fontsize=17.4, fontweight='bold')
    fig.text(.086, .856, '073137  |  Same RGB timestamps, one rigid alignment at frame 2',
             ha='left', fontsize=10.7, color=muted)
    part = (frames >= 402) & (frames <= 427)
    is_low = part & (phase == 0)
    for f in frames[is_low]:
        zoom.axvline(f, color='#b8dcd3', lw=.9, zorder=1)
    zoom.plot(frames[part], separation[part], color=blue, lw=2, marker='o', markersize=3.7,
              label='Matched poses', zorder=2)
    zoom.scatter(frames[is_low], separation[is_low], color=green, s=43, zorder=3,
                 label='Every fifth frame')
    zoom.set(title='A 26-frame excerpt', xlabel='RGB frame number', ylabel='3D separation (mm)',
             ylim=(0, None))
    zoom.xaxis.set_major_locator(FixedLocator(frames[is_low]))
    zoom.legend(frameon=False, loc='upper left', fontsize=8.6)
    lo, hi = np.array([np.quantile(values, [.25, .75]) for values in by_phase]).T
    x = np.arange(5)
    grouped.bar(x, median, color=[green]+[blue]*4, width=.63, zorder=2)
    grouped.errorbar(x, median, yerr=np.array([median-lo, hi-median]), fmt='none',
                     ecolor=ink, elinewidth=1.1, capsize=4, zorder=3)
    for j, value in enumerate(median):
        grouped.text(j, hi[j]+.21, f'{value:.2f}', ha='center', va='bottom', fontsize=9.1)
    grouped.set(title=f'Median separation across {len(frames) - 1} frames', xlabel='Frame within the five-frame cycle',
                ylabel='3D separation (mm)', ylim=(0, 9.6), xticks=x)
    for ax in (zoom, grouped):
        ax.spines[['top','right']].set_visible(False)
        ax.yaxis.set_minor_locator(NullLocator())
        ax.grid(axis='y', color='#a5b6c6', alpha=.32)
        ax.set_axisbelow(True)
        ax.title.set_fontweight('bold')
    fig.text(.085, .056, 'Bars exclude the shared start. Whiskers mark the middle 50% of values. '
             f'The gap fell at {fall_count} of {len(last_to_first)} five-frame boundaries.', fontsize=9, color=muted)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=190, facecolor='white')
    plt.close(fig)


if __name__ == "__main__":
    main()
