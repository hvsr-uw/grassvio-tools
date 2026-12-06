import argparse
from pathlib import Path
import csv

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np
from make_figures import mark_start_and_finish


def main():
    parser = argparse.ArgumentParser(description="Plot the measured 073137 trajectories on the same RGB frames.")
    parser.add_argument("--poses", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    with args.poses.open(newline='', encoding='utf-8') as file:
        rows = list(csv.DictReader(file))
    frames = np.array([int(row['frame']) for row in rows])
    assert len(frames) == 30 and frames[0] == 2 and frames[-1] == 725
    assert np.all(np.diff(frames) > 0)
    series = {
        'sfm': ('SfM', '#1265a6', '-', 2.7),
        'rgbd': ('SIFT RGB-D', '#b74e0e', '--', 2.4),
        'imu': ('IMU with drift mitigation', '#087663', ':', 2.5),
    }
    coordinates = {key: np.array([[float(row[f'{key}_d{axis}_m']) for axis in 'xyz']
                                  for row in rows]) for key in series}
    assert all(np.allclose(positions[0], 0, atol=1e-10) for positions in coordinates.values())
    ink, muted = '#152940', '#50677d'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11,
                         'text.color': ink, 'axes.labelcolor': ink, 'axes.edgecolor': '#a9bac8',
                         'xtick.color': muted, 'ytick.color': muted})
    fig = plt.figure(figsize=(12.5, 6.6))
    fig.subplots_adjust(left=.082, right=.97, top=.749, bottom=.14, wspace=.40, hspace=.60)
    grid = fig.add_gridspec(3, 2, width_ratios=[1.03, 1.30])
    route = fig.add_subplot(grid[:, 0])
    axes = [fig.add_subplot(grid[0, 1])]
    for idx in (1, 2):
        axes.append(fig.add_subplot(grid[idx, 1], sharex=axes[0]))
    for key, (label, color, linestyle, linewidth) in series.items():
        poses = coordinates[key]
        options = dict(color=color, linestyle=linestyle, linewidth=linewidth, label=label)
        if key == 'sfm':
            options.update(marker='o', markersize=3.4, markerfacecolor='white', markeredgewidth=.9)
        route.plot(poses[:, 0], poses[:, 1], **options)
        for j, time_axis in enumerate(axes):
            time_axis.plot(frames, poses[:, j], **options)
    for ax in [route, *axes]:
        ax.spines[['top','right']].set_visible(False)
        ax.grid(alpha=.22, color='#91a7ba')
        ax.set_axisbelow(True)
    route.set(title='Camera path from above', xlabel='X displacement (m)',
              ylabel='Y displacement (m)', aspect='equal')
    colors = {key: value[1] for key, value in series.items()}
    mark_start_and_finish(route, coordinates, colors)
    closeup = route.inset_axes([.29, .29, .52, .36])
    mark_start_and_finish(closeup, coordinates, colors)
    closeup.set(title='Start and last shared points', xlim=(-.047, .12), ylim=(-.034, .127),
                xticks=[-.04, 0, .04, .08, .12], yticks=[-.02, 0, .04, .08, .12])
    closeup.title.set_fontsize(9.3)
    closeup.tick_params(labelsize=7, length=2)
    closeup.grid(alpha=.20, color='#91a7ba')
    closeup.set_axisbelow(True)
    closeup.annotate('Frame 2\nShared start', xy=(0, 0), xytext=(.019, .027), fontsize=7.5,
                     arrowprops={'arrowstyle': '-', 'color': muted, 'shrinkB': 4})
    closeup.text(.96, .94, '× Frame 725', transform=closeup.transAxes, ha='right', va='top', fontsize=7.5)
    for j, (ax, axis) in enumerate(zip(axes, 'XYZ', strict=True)):
        ax.set(ylabel=f'Δ{axis} (m)', xlim=(-5, 738))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4))
        if j < 2:
            ax.tick_params(labelbottom=False)
    axes[0].set_title('Displacement on the three world axes')
    axes[-1].set_xlabel('RGB frame number')
    fig.text(.08, .95, '073137 | Three trajectories on the same recorded frames',
             fontsize=20, va='top', fontweight='bold')
    fig.text(.081, .88, '30 matched frames from 2 to 725. Displacement is measured from the shared camera pose at frame 2.',
             fontsize=11, color=muted, va='top')
    handles, labels = route.get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper left', bbox_to_anchor=(.075, .839), ncol=3,
               frameon=False, columnspacing=2.4, handlelength=3.2)
    fig.text(.081, .043, 'All three start at (0, 0, 0) m. Crosses mark the last shared points at frame 725.',
             color=muted, fontsize=9.2)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=180, facecolor='white')
    plt.close(fig)


if __name__ == "__main__":
    main()
