"""Generate the 073137 GrassVIO trajectory, rotation and ground-plane figures."""
from __future__ import annotations

import argparse
import csv
from io import BytesIO
from itertools import combinations
import json
from pathlib import Path
from zipfile import ZipFile

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image
from scipy.ndimage import map_coordinates
from scipy.spatial.transform import Rotation

CLIP = "20261119_073137"
IMU = "IMU with drift mitigation"
STYLE = {
    "SfM": ("#1665a3", "-"),
    "RGB-D": ("#b44c12", "--"),
    IMU: ("#007b69", ":"),
}
PAIR_COLORS = ("#614aa4", "#1665a3", "#007b69")
INK = "#152940"
SOFT = "#52667d"
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": INK,
                     "xtick.color": SOFT, "ytick.color": SOFT, "axes.edgecolor": "#c5cfda",
                     "font.family": "DejaVu Sans", "pdf.fonttype": 42})


def load_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        rows = list(csv.DictReader(source))
    if not rows:
        raise ValueError(f"No camera poses in {path.name}")
    frames = np.array([int(row["frame"]) for row in rows])
    timestamps = np.array([int(row["timestamp_ns"]) for row in rows], dtype=np.int64)
    points = np.array([[float(row[axis + "_m"]) for axis in "xyz"] for row in rows])
    rotations = np.array([[[float(row[f"r{i}{j}"]) for j in range(3)] for i in range(3)]
                          for row in rows])
    if np.any(np.diff(frames) <= 0) or np.any(np.diff(timestamps) <= 0):
        raise ValueError(f"Non-increasing frames or timestamps in {path.name}")
    if not np.isfinite(points).all():
        raise ValueError(f"Invalid positions in {path.name}")
    verify_rotations(rotations)
    if "qx" in rows[0]:
        quaternions = [[float(row[f"q{axis}"]) for axis in "xyzw"] for row in rows]
        if not np.allclose(Rotation.from_quat(quaternions).as_matrix(), rotations, atol=1e-6):
            raise ValueError("IMU quaternions disagree with the rotation matrices")
    return frames, timestamps, points, rotations


def verify_rotations(matrices):
    if (not np.allclose(matrices @ matrices.transpose(0, 2, 1), np.eye(3), atol=2e-6)
            or not np.allclose(np.linalg.det(matrices), 1, atol=2e-6)):
        raise ValueError("Invalid rotation matrices")


def align_at_start(points, rotations, target_position, target_rotation):
    basis = target_rotation @ rotations[0].T
    aligned_points = (points - points[0]) @ basis.T + target_position
    return aligned_points, basis @ rotations


def angle_degrees(matrices):
    return np.rad2deg(Rotation.from_matrix(matrices).magnitude())


def pair_metrics(positions, rotations):
    pairs = {}
    for lhs, rhs in combinations(positions, 2):
        offset = positions[lhs] - positions[rhs]
        relative = rotations[lhs] @ rotations[rhs].transpose(0, 2, 1)
        pairs[(lhs, rhs)] = (np.linalg.norm(offset, axis=1), angle_degrees(relative))
    return pairs


def save_figure(fig, name, figures):
    figures.mkdir(parents=True, exist_ok=True)
    fig.savefig(figures / (name + ".pdf"), facecolor="white")
    fig.savefig(figures / (name + ".png"), facecolor="white", dpi=210)
    plt.close(fig)


def style_axis(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.grid(alpha=.20, color="#a3b3c4")
    ax.set_axisbelow(True)


def header(fig, title, subtitle):
    fig.text(.072, .955, title, ha="left", va="top", fontsize=19, fontweight="bold")
    fig.text(.073, .875, subtitle, ha="left", va="top", fontsize=10.1, color=SOFT)


def mark_start_and_finish(ax, positions, colors):
    for name, xyz in positions.items():
        ax.scatter(*xyz[-1, :2], s=37, marker="x", color=colors[name], linewidth=1.5, zorder=6)
    ax.scatter(0, 0, s=44, facecolor="white", edgecolor=INK, linewidth=1.4, zorder=7)


def plot_translation(positions, pairs, t, frames, figures):
    fig, (path, separation) = plt.subplots(1, 2, figsize=(10.8, 4.4),
                                           gridspec_kw={"width_ratios": [1, 1.42]})
    fig.subplots_adjust(left=.094, right=.975, bottom=.155, top=.81, wspace=.34)
    header(fig, "One recording, three camera paths",
           f"073137  |  {len(t)} shared RGB frames  |  common start at frame {frames[0]}")
    for name, xyz in positions.items():
        color, ls = STYLE[name]
        path.plot(*xyz[:, :2].T, color=color, ls=ls, linewidth=2.3, label=name)
    mark_start_and_finish(path, positions, {name: value[0] for name, value in STYLE.items()})
    path.annotate("Shared start", (0, 0), xytext=(27, 12), textcoords="offset points", fontsize=8.5,
                  arrowprops={"arrowstyle": "-", "color": SOFT, "shrinkB": 4})
    path.set(xlabel="X displacement (m)", ylabel="Y displacement (m)", aspect="equal")
    path.legend(frameon=False, loc="center", fontsize=8.1, labelspacing=.48)
    for (key, (translation, _)), color in zip(pairs.items(), PAIR_COLORS, strict=True):
        label = " / ".join(key).replace(IMU, "IMU")
        separation.plot(t, 100 * translation, color=color, linewidth=1.9, label=label)
    separation.set(xlabel="Seconds after frame 2", ylabel="3D separation (cm)", ylim=(0, None))
    separation.legend(frameon=False, loc="upper left", fontsize=8.2)
    for ax in (path, separation):
        style_axis(ax)
    fig.text(.073, .036, f"The ring marks frame {frames[0]}. Crosses mark the last shared points at frame {frames[-1]}.",
             color=SOFT, fontsize=8.2)
    save_figure(fig, "073137-translation", figures)


def plot_rotation(rotations, pairs, t, figures):
    fig, (change, separation) = plt.subplots(1, 2, figsize=(10.8, 4.4))
    fig.subplots_adjust(left=.09, right=.976, bottom=.155, top=.81, wspace=.34)
    header(fig, "How much did the camera turn?", f"073137  |  the same {len(t)} RGB frames used for translation")
    for name, rotation in rotations.items():
        color, ls = STYLE[name]
        angle = angle_degrees(rotation @ rotation[0].T)
        change.plot(t, angle, color=color, ls=ls, linewidth=2.3, label=name)
    change.set(xlabel="Seconds after frame 2", ylabel="Turn from start (°)", ylim=(0, None))
    for (key, (_, angle)), color in zip(pairs.items(), PAIR_COLORS, strict=True):
        label = " / ".join(key).replace(IMU, "IMU")
        separation.plot(t, angle, color=color, linewidth=1.9, label=label)
    separation.set(xlabel="Seconds after frame 2", ylabel="Pairwise rotation difference (°)", ylim=(0, None))
    change.legend(frameon=False, loc="lower center", fontsize=8.2)
    separation.legend(frameon=False, loc="upper left", fontsize=8.2)
    for ax in (change, separation):
        style_axis(ax)
    fig.text(.073, .036, "Turn and difference use the shortest angle between 3D orientations.", color=SOFT, fontsize=8.2)
    save_figure(fig, "073137-rotation", figures)


def project_inverse_brown(camera_points, intrinsics):
    # RealSense Inverse Brown Conrady projection, as in recording_camera.py.
    if intrinsics["model"] != "Inverse Brown Conrady":
        raise ValueError("Expected the recorded Inverse Brown Conrady calibration")
    x, y = (camera_points[:, :2] / camera_points[:, 2:]).T
    radius2 = x*x + y*y
    k1, k2, p1, p2, k3 = intrinsics["coeffs"]
    radial = 1 + ((k3 * radius2 + k2) * radius2 + k1) * radius2
    x, y = x * radial, y * radial
    px = (x + 2*p1*x*y + p2*(radius2 + 2*x*x)) * intrinsics["fx"] + intrinsics["ppx"]
    py = (y + 2*p2*x*y + p1*(radius2 + 2*y*y)) * intrinsics["fy"] + intrinsics["ppy"]
    return px, py


def ground_mosaic(world, bounds, data):
    frame_ids = [2, 225, 450, 675, 900]
    poses = dict(zip(world["registered_frames"], np.array(world["sfm_poses_camera_to_world"]), strict=True))
    intrinsics = json.loads((data / "073137-rgb-intrinsics.json").read_text())
    left, right, bottom, top = bounds
    pitch = .0075
    nx, ny = np.ceil(np.array([right - left, top - bottom]) / pitch).astype(int)
    xx, yy = np.meshgrid(left + (np.arange(nx) + .5) * (right-left) / nx,
                         bottom + (np.arange(ny) + .5) * (top-bottom) / ny)
    xyz = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, world["grass_height_m"])))
    colors = np.zeros((len(xyz), 3), dtype=float)
    scores = np.zeros(len(xyz), dtype=float)
    with ZipFile(data / "073137-rgb-samples.zip") as source:
        for frame in frame_ids:
            photo = np.asarray(Image.open(BytesIO(source.read(f"rgb-{frame:06d}.png"))).convert("RGB"))
            camera = (xyz - poses[frame][:3, 3]) @ poses[frame][:3, :3]
            # Avoid the nonphysical fold of the distortion polynomial outside
            # the calibrated field of view.
            z = camera[:, 2]
            front = (z > .2) & (z < 1.8)
            within_fov = (np.abs(camera[:, 0]) < .98 * z) & (np.abs(camera[:, 1]) < .78 * z)
            valid = np.flatnonzero(front & within_fov)
            u, v = project_inverse_brown(camera[valid], intrinsics)
            valid_pixels = (u >= 20) & (u < photo.shape[1] - 20) & (v >= 110) & (v < photo.shape[0] - 20)
            u, v = u[valid_pixels], v[valid_pixels]
            valid = valid[valid_pixels]
            # Use the closer, more central image sample at overlapping cells.
            quality = 1 / (camera[valid, 2]**2 * (1 + ((u-320)/320)**2 + ((v-315)/230)**2))
            better = quality > scores[valid]
            indices = valid[better]
            samples = np.vstack([v[better], u[better]])
            colors[indices] = np.column_stack([map_coordinates(photo[:, :, c], samples, order=1)
                                               for c in range(3)]) / 255
            scores[indices] = quality[better]
    covered = scores.reshape(ny, nx) > 0
    image = np.dstack((colors.reshape(ny, nx, 3), covered))
    return image, covered, frame_ids


def path_segments(xy, covered, bounds):
    # Subdivide display segments so lines stop at the coverage edges.
    left, right, bottom, top = bounds
    segments = []
    for start, end in zip(xy[:-1], xy[1:], strict=True):
        steps = max(2, int(np.ceil(np.linalg.norm(end-start) / .009)))
        samples = np.linspace(start, end, steps + 1)
        segments.extend(np.stack((samples[:-1], samples[1:]), axis=1))
    segments = np.asarray(segments)
    centers = segments.mean(axis=1)
    x = np.floor((centers[:, 0] - left) / (right-left) * covered.shape[1]).astype(int)
    y = np.floor((centers[:, 1] - bottom) / (top-bottom) * covered.shape[0]).astype(int)
    inside = (x >= 0) & (x < covered.shape[1]) & (y >= 0) & (y < covered.shape[0])
    visible = np.zeros(len(segments), dtype=bool)
    visible[inside] = covered[y[inside], x[inside]]
    return segments, visible


def plot_panorama(world, positions, data, figures):
    # Restore the shared camera origin before drawing on the absolute map.
    anchor = np.array(world["sfm_poses_camera_to_world"])[world["registered_frames"].index(2), :3, 3]
    world_positions = {name: values + anchor for name, values in positions.items()}
    all_xy = np.concatenate([xyz[:, :2] for xyz in world_positions.values()])
    low, high = all_xy.min(axis=0) - .62, all_xy.max(axis=0) + .62
    bounds = [low[0], high[0], low[1], high[1]]
    image, covered, photo_frames = ground_mosaic(world, bounds, data)
    fig, ax = plt.subplots(figsize=(10.8, 5.15))
    fig.subplots_adjust(left=.115, right=.80, bottom=.126, top=.82)
    header(fig, "Three paths on a ground-plane panorama", "073137  |  five real RGB views projected onto the same grass plane")
    ax.set_facecolor("#e9edf1")
    ax.imshow(image, extent=bounds, origin="lower", interpolation="nearest")
    legend = []
    coverage_m = {}
    covered_lines = {}
    for channel, xyz in world_positions.items():
        color, ls = STYLE[channel]
        segments, visible = path_segments(xyz[:, :2], covered, bounds)
        if not visible.any():
            raise RuntimeError(f"No panorama coverage for {channel}")
        lengths = np.linalg.norm(segments[:, 1] - segments[:, 0], axis=1)
        coverage_m[channel] = {"image_supported_m": float(lengths[visible].sum()),
                               "plotted_total_m": float(lengths.sum())}
        ax.add_collection(LineCollection(segments[~visible], colors=color, linewidths=1.1, alpha=.30))
        # Use the original connected line for different channel linestyles,
        # with a covered-cell mask sampled along it.
        indices = np.flatnonzero(visible)
        runs = np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1)
        covered_lines[channel] = []
        for run in runs:
            points = np.vstack((segments[run[0], 0], segments[run, 1]))
            covered_lines[channel].append(points)
            ax.plot(*points.T, color="white", linewidth=4.4, alpha=.8)
        legend.append(Line2D([], [], color=color, linestyle=ls, linewidth=2.3, label=channel))
    for channel, lines in covered_lines.items():
        color, ls = STYLE[channel]
        for points in lines:
            ax.plot(*points.T, color=color, linestyle=ls, linewidth=2.45)
    ax.scatter(*anchor[:2], s=46, c="white", edgecolors=INK, zorder=8)
    ax.annotate("Start", anchor[:2], xytext=(9, 8), textcoords="offset points", fontsize=8.2)
    ax.set(xlabel="World X (m)", ylabel="World Y (m)", xlim=bounds[:2], ylim=bounds[2:], aspect="equal")
    ax.spines[["top", "right"]].set_visible(False)
    fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(.717, .745), frameon=False, fontsize=9.5)
    fig.text(.73, .51, "Faded line\nArea outside photo coverage", color=SOFT, fontsize=9, linespacing=1.4)
    fig.text(.73, .33, "Grass plane\n10 cm above ground", color=SOFT, fontsize=9, linespacing=1.4)
    fig.text(.073, .027, "The routes and mosaic share SfM’s world frame. Photo coverage depends on the scene and the sampled views.",
             color=SOFT, fontsize=8.2)
    save_figure(fig, "073137-three-path-panorama", figures)
    return photo_frames, coverage_m


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, required=True, help="Directory containing the original pose exports.")
    parser.add_argument("--out-dir", type=Path, required=True, help="Directory for figures and comparison results.")
    parser.add_argument("--skip-panorama", action="store_true", help="Run the pose comparison without RGB samples.")
    args = parser.parse_args()
    data = args.data_dir
    output = args.out_dir
    figures = output / "figures"
    world = json.loads((data / "073137-sfm-world-poses.json").read_text())
    if world["recording"] != CLIP + ".db3" or not world["metric_scale"]["usable"]:
        raise ValueError("Wrong recording or unavailable SfM scale")
    sfm_frames = np.asarray(world["registered_frames"])
    sfm_poses = np.asarray(world["sfm_poses_camera_to_world"])
    verify_rotations(sfm_poses[:, :3, :3])
    rgbd = load_csv(data / "073137-rgbd.csv")
    imu = load_csv(data / "073137-corrected-imu.csv")
    overlap = np.intersect1d(rgbd[0], imu[0])
    if not np.array_equal(rgbd[1][np.searchsorted(rgbd[0], overlap)],
                          imu[1][np.searchsorted(imu[0], overlap)]):
        raise ValueError("RGB-D and IMU timestamps disagree")
    frames = np.intersect1d(sfm_frames, overlap)
    if len(frames) < 2 or frames[0] != world["reference_frame"]:
        raise ValueError("Need the world-frame reference and at least two shared frames")
    sfm = sfm_poses[np.searchsorted(sfm_frames, frames)]
    d = np.searchsorted(rgbd[0], frames)
    i = np.searchsorted(imu[0], frames)
    if rgbd[1][d[0]] != world["world_frame_inputs"]["reference"]["timestamp_ns"]:
        raise ValueError("The SfM reference timestamp does not match the pose CSVs")
    t = (rgbd[1][d] - rgbd[1][d[0]]) / 1e9
    start_point, start_orientation = sfm[0, :3, 3], sfm[0, :3, :3]
    # The RGB-D position columns are camera centers in its starting camera
    # frame. The rotation columns encode the reverse direction. Transpose
    # rotations before aligning the start pose; leave the centers intact.
    rgbd_as_is = align_at_start(rgbd[2][d], rgbd[3][d], start_point, start_orientation)[1]
    rgbd_aligned = align_at_start(rgbd[2][d], rgbd[3][d].transpose(0, 2, 1), start_point, start_orientation)
    imu_aligned = align_at_start(imu[2][i], imu[3][i], start_point, start_orientation)
    positions = {"SfM": sfm[:, :3, 3] - start_point, "RGB-D": rgbd_aligned[0] - start_point,
                 IMU: imu_aligned[0] - start_point}
    rotations = {"SfM": sfm[:, :3, :3], "RGB-D": rgbd_aligned[1], IMU: imu_aligned[1]}
    if not all(np.allclose(values[0], 0, atol=1e-10) for values in positions.values()):
        raise AssertionError("Camera starts must coincide")
    if not all(np.allclose(values[0], start_orientation, atol=3e-6) for values in rotations.values()):
        raise AssertionError("Camera orientations must coincide at the reference")
    pairs = pair_metrics(positions, rotations)
    as_is_delta = angle_degrees(rgbd_as_is @ imu_aligned[1].transpose(0, 2, 1))
    plot_translation(positions, pairs, t, frames, figures)
    plot_rotation(rotations, pairs, t, figures)
    photo_frames, coverage = (None, None)
    if not args.skip_panorama:
        photo_frames, coverage = plot_panorama(world, positions, data, figures)
    with (output / "073137-matched-poses.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        channels = ["sfm", "rgbd", "imu"]
        values = ["dx_m", "dy_m", "dz_m", *(f"r{r}{c}" for r in range(3) for c in range(3))]
        writer.writerow(["frame", "timestamp_ns", "seconds_from_anchor",
                         *(f"{channel}_{key}" for channel in channels for key in values)])
        for index, (frame, stamp, seconds) in enumerate(zip(frames, rgbd[1][d], t, strict=True)):
            writer.writerow([frame, stamp, seconds, *(v for name in positions
                              for v in [*positions[name][index], *rotations[name][index].ravel()])])
    summary = {
        "recording": CLIP, "shared_start_frame": int(frames[0]), "last_compared_frame": int(frames[-1]),
        "shared_frame_count": len(frames), "shared_duration_s": float(t[-1]),
        "shared_start_displacement_m": {name: xyz[0].tolist() for name, xyz in positions.items()},
        "rgbd_imu_exact_timestamp_count": len(overlap), "rgbd_last_frame": int(rgbd[0][-1]),
        "rgbd_imu_as_written_median_angle_deg": float(np.median(as_is_delta[1:])),
        "metrics_exclude_common_anchor": True, "mosaic_frames": photo_frames,
        "mosaic_path_coverage_m": coverage,
        "pairs": {" / ".join(key): {"median_separation_m": float(np.median(dist[1:])),
                                    "last_separation_m": float(dist[-1]),
                                    "median_rotation_difference_deg": float(np.median(angle[1:])),
                                    "last_rotation_difference_deg": float(angle[-1])}
                  for key, (dist, angle) in pairs.items()},
    }
    (output / "073137-summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
