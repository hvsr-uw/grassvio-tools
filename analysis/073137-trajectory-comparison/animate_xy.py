"""Animate the matched 073137 poses on the existing ground-plane panorama."""

import argparse
import csv
import json
from pathlib import Path
from runpy import run_path

from matplotlib import animation, patheffects, pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from make_figures import CLIP, IMU, INK, STYLE, ground_mosaic

FPS = 30
DURATION = 8
FINAL_HOLD = 1.2


def render(data, poses, output, fill_grass=False):
    world = json.loads((data / "073137-sfm-world-poses.json").read_text())
    if world["recording"] != CLIP + ".db3":
        raise ValueError("Expected the 073137 world frame")
    with poses.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    frames = np.array([int(row["frame"]) for row in rows])
    timestamps = np.array([int(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    anchor_frame = world["reference_frame"]
    if (len(rows) < 2 or frames[0] != anchor_frame
            or timestamps[0] != world["world_frame_inputs"]["reference"]["timestamp_ns"]
            or np.any(np.diff(frames) <= 0) or np.any(np.diff(timestamps) <= 0)):
        raise ValueError("Expected the sorted 073137 poses with a shared start")
    anchor = np.asarray(world["sfm_poses_camera_to_world"])[
        world["registered_frames"].index(anchor_frame), :2, 3
    ]
    channels = ("SfM", "RGB-D", IMU)
    xy = {
        channel: np.array([[float(row[f"{key}_d{axis}_m"]) for axis in "xy"] for row in rows]) + anchor
        for channel, key in zip(channels, ("sfm", "rgbd", "imu"), strict=True)
    }
    if not all(np.isfinite(path).all() and np.allclose(path[0], anchor) for path in xy.values()):
        raise ValueError("Every trajectory must be finite and start at the shared anchor")
    extent = np.concatenate(tuple(xy.values()))
    lo, hi = extent.min(axis=0) - .40, extent.max(axis=0) + .40
    bounds = [lo[0], hi[0], lo[1], hi[1]]
    photo, _, _ = ground_mosaic(world, bounds, data)
    if fill_grass:
        overlay_script = (Path(__file__).resolve().parents[1]
                          / "074200-panorama-overlay" / "make_overlay.py")
        fill_texture = run_path(str(overlay_script))["fill_grass_texture"]
        photo = fill_texture(np.rint(photo * 255).astype(np.uint8))

    fig, ax = plt.subplots(figsize=(8.25, 8), dpi=120, facecolor="#192523")
    fig.subplots_adjust(left=.087, right=.992, top=.992, bottom=.075)
    ax.set_facecolor("#edf1f5")
    ax.imshow(photo, extent=bounds, origin="lower", alpha=.78, interpolation="bilinear")
    ax.set(xlim=bounds[:2], ylim=bounds[2:], aspect="equal",
           xlabel="World X (m)", ylabel="World Y (m)")
    ax.tick_params(labelsize=10, colors="#edf5f2", length=3)
    ax.xaxis.label.set(size=11, color="#edf5f2")
    ax.yaxis.label.set(size=11, color="#edf5f2")
    for spine in ax.spines.values():
        spine.set_color("#374943")

    lines, heads, handles = {}, {}, []
    for index, channel in enumerate(channels):
        color, linestyle = STYLE[channel]
        # Keep RGB-D visible either side of the IMU dashes and between them.
        # Both strokes are centered on the measured coordinates.
        if channel == "RGB-D":
            color, linestyle = "#e37419", "-"
        elif channel == IMU:
            color, linestyle = "#35f3db", (0, (2.3, 2.4))
        width = {"SfM": 3.0, "RGB-D": 6.0, IMU: 2.6}[channel]
        outline = "#103a37" if channel == IMU else "white"
        line, = ax.plot([], [], color=color, lw=width, ls=linestyle, zorder=3 + index)
        line.set_path_effects([patheffects.withStroke(linewidth=width + 1.6, foreground=outline)])
        lines[channel] = line
        heads[channel], = ax.plot([], [], marker="o", ls="", ms=6, color=color,
                                  markeredgecolor="white", zorder=7 + index)
        handles.append(Line2D([], [], color=color, ls=linestyle, lw=3,
                              label="IMU" if channel == IMU else channel,
                              path_effects=[patheffects.withStroke(linewidth=4.6, foreground=outline)]))

    ax.scatter(*anchor, s=68, color="white", edgecolor=INK, linewidth=1.5, zorder=11)
    ax.legend(handles=handles, loc="upper center", ncols=3, fontsize=11,
              facecolor="#192523", edgecolor="#374943", labelcolor="white", framealpha=.93)

    elapsed = (timestamps - timestamps[0]) / 1e9
    reveal_time = elapsed * (DURATION - FINAL_HOLD - .45) / elapsed[-1] + .45
    samples = np.searchsorted(reveal_time, np.arange(DURATION * FPS) / FPS, side="right")
    samples = np.maximum(samples, 1)
    assert samples[0] == 1 and samples[-1] == len(rows)
    output.parent.mkdir(parents=True, exist_ok=True)
    writer = animation.FFMpegWriter(
        fps=FPS, codec="libx264", extra_args=["-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart"],
    )
    with writer.saving(fig, str(output), dpi=120):
        for index, count in enumerate(samples):
            if index == 0 or count != samples[index - 1]:
                for channel, points in xy.items():
                    lines[channel].set_data(points[:count].T)
                    heads[channel].set_data(points[count - 1:count].T)
            writer.grab_frame()
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, required=True)
    parser.add_argument("--poses", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fill-grass", action="store_true",
                        help="Repeat grass texture in uncovered areas for presentation")
    args = parser.parse_args()
    render(args.data_dir, args.poses, args.output, args.fill_grass)
