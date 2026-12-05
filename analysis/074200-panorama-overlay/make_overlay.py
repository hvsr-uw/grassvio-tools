"""Place the archived 074200 camera tracks on the original offline stitch."""

import argparse
import csv
import json
from pathlib import Path

import cv2 as cv
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patheffects as effects
import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.spatial import cKDTree


RECORDING = "20261119_074200.db3"
ANCHORS = (0, 385)
# The common world-frame comparison uses the first RGB camera as its anchor.
# f385 supplies an independent check because the recording returns to the start.
MAX_ANCHOR_DISAGREEMENT_PX = 8
MAX_NEAREST_INLIER_PX = 110
MAX_TEXTURE_DEPTH_M = 3.2
CHANNEL_STYLES = {
    "RGB-D": ("#FFAA35", "-", 5.8, "o"),
    "SfM": ("#28DEFF", (0, (2.5, 2.0)), 3.2, "s"),
    "IMU": ("#FA65CF", "-", 3.6, "^"),
}


def read_json(path):
    return json.loads(path.read_text())


def through_homography(points, homography):
    return cv.perspectiveTransform(points[None], homography)[0]


def register_frame(sift, matcher, photo, panorama_keypoints, panorama_descriptors):
    keypoints, descriptors = sift.detectAndCompute(photo, None)
    forward = {
        a.queryIdx: a.trainIdx
        for a, b in matcher.knnMatch(descriptors, panorama_descriptors, k=2)
        if a.distance < 0.78 * b.distance
    }
    reverse = {
        a.queryIdx: a.trainIdx
        for a, b in matcher.knnMatch(panorama_descriptors, descriptors, k=2)
        if a.distance < 0.83 * b.distance
    }
    matches = [(i, j) for i, j in forward.items() if reverse.get(j) == i]
    source = np.array([keypoints[i].pt for i, _ in matches])
    target = np.array([panorama_keypoints[j].pt for _, j in matches])
    if len(source) < 40:
        raise ValueError("Too few mutual image matches to register an anchor")

    # Reserve a spatially distributed quarter of the matches before fitting.
    cells = np.floor(source / 53).astype(int)
    holdout = (cells[:, 0] + 3 * cells[:, 1]) % 4 == 0
    homography, training = cv.findHomography(
        source[~holdout], target[~holdout], cv.USAC_MAGSAC,
        3.0, maxIters=15000, confidence=0.999,
    )
    if homography is None:
        raise ValueError("Could not estimate the RGB-to-panorama transform")
    test_error = np.linalg.norm(
        through_homography(source[holdout], homography) - target[holdout], axis=1,
    )
    support = source[~holdout][training.ravel().astype(bool)]
    if len(support) < 120 or np.quantile(test_error, 0.9) > 4:
        raise ValueError("The RGB-to-panorama transform failed held-out image validation")
    return homography, cKDTree(support), {
        "mutual_matches": len(matches),
        "training_inliers": len(support),
        "held_out_matches": len(test_error),
        "held_out_median_error_px": round(float(np.median(test_error)), 3),
        "held_out_p90_error_px": round(float(np.quantile(test_error, 0.9)), 3),
    }


def project_into_rgb(points, pose, intrinsics):
    # P_w = R_wc P_c + t_wc; the rows below are P_c.
    camera = (points - pose[:3, 3]) @ pose[:3, :3]
    depth = camera[:, 2]
    normalized = camera[:, :2] / np.where(depth > 0.07, depth, 1)[:, None]
    x, y = normalized.T
    radius2 = x*x + y*y
    k1, k2, p1, p2, k3 = intrinsics["coeffs"]
    radial = 1 + ((k3 * radius2 + k2) * radius2 + k1) * radius2
    x, y = x * radial, y * radial
    u = (x + 2*p1*x*y + p2*(radius2 + 2*x*x)) * intrinsics["fx"] + intrinsics["ppx"]
    v = (y + 2*p2*x*y + p1*(radius2 + 2*y*y)) * intrinsics["fy"] + intrinsics["ppy"]
    valid = (
        (depth > 0.07)
        & np.all(np.abs(normalized) < [1.05, 0.85], axis=1)
        & (u >= 8) & (u < intrinsics["width"] - 8)
        & (v >= 8) & (v < intrinsics["height"] - 8)
    )
    return np.column_stack((u, v)), valid


def project_ground(xy, height, anchors, intrinsics, panorama_mask):
    points = np.column_stack((xy, np.full(len(xy), height)))
    pixels, valid, distances = [], [], []
    for pose, homography, match_tree in anchors:
        source, in_view = project_into_rgb(points, pose, intrinsics)
        pixels.append(through_homography(source, homography))
        valid.append(in_view)
        distances.append(match_tree.query(source)[0])
    primary, check = pixels
    disagreement = np.linalg.norm(primary - check, axis=1)
    # Use one pixel mapping for every line. The other anchor only checks it.
    width, height = panorama_mask.shape[1], panorama_mask.shape[0]
    render_valid = (
        (primary[:, 0] >= 0) & (primary[:, 0] < width - 1)
        & (primary[:, 1] >= 0) & (primary[:, 1] < height - 1)
    )
    x, y = np.rint(primary[render_valid]).astype(int).T
    render_valid[render_valid] = panorama_mask[y, x] != 0
    support = (
        np.logical_and.reduce(valid) & render_valid
        & (np.minimum(*distances) <= MAX_NEAREST_INLIER_PX)
        & (disagreement <= MAX_ANCHOR_DISAGREEMENT_PX)
    )
    return primary, support, disagreement


def imu_track(channels, origin, world_csv):
    if world_csv is not None:
        # Same CSV columns as the team world export. Require the original start
        # and a timestamp in the 074200 recording before using any position.
        with world_csv.open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        if not rows or int(rows[0]["frame"]) != 0:
            raise ValueError("The 074200 world CSV must include frame 0")
        start_s = int(rows[0]["timestamp_ns"]) / 1e9
        # 2026-11-19 07:42 Central time, with margin for recording startup.
        if abs(start_s - 1795092120) > 12:
            raise ValueError("The IMU CSV does not start at the 074200 recording time")
        frames = [int(row["frame"]) for row in rows]
        if frames != sorted(set(frames)) or frames[-1] > 385:
            raise ValueError("Expected unique ascending 074200 frame indices in [0, 385]")
        xyz = np.array([[float(row[k]) for k in ("x_m", "y_m", "z_m")] for row in rows])
        if not np.isfinite(xyz).all():
            raise ValueError("Invalid IMU position in the world CSV")
        # Input is already oriented in the team world axes. Align translation
        # at frame zero only, using the same start as the two visual paths.
        xyz += origin[:3, 3] - xyz[0]
        return dict(zip(frames, xyz, strict=True)), "IMU (world export)"

    pose = origin.copy()
    track = {0: pose[:3, 3]}
    for interval in channels["comparisons"]["raw_gyro"]:
        if interval["source_frame"] != next(reversed(track)) or interval["imu_status"] != "estimated":
            break
        relative = np.eye(4)
        relative[:3, :3] = interval["R_imu_source_to_target"]
        relative[:3, 3] = interval["t_imu_source_to_target_m"]
        pose = pose @ np.linalg.inv(relative)
        track[interval["target_frame"]] = pose[:3, 3]
    return track, "IMU (archived, raw gyro)"


def track_segments(track):
    frames = np.fromiter(track, dtype=int)
    xy = np.array(list(track.values()))[:, :2]
    # The visual tracks lose the connection after f150. Dense or sampled IMU
    # input also breaks if its coverage drops for more than one 25-frame step.
    cuts = np.flatnonzero(np.diff(frames) > 25) + 1
    return zip(np.split(frames, cuts), np.split(xy, cuts), strict=True)


def draw_panorama(ax, panorama, trajectories, project):
    # Same right-hand region as the RGB-D-only figure, with the full original
    # coordinate system preserved for all projections and the validation file.
    ax.imshow(panorama)
    ax.set(xlim=(1190, 2199), ylim=(1006, 208))
    ax.set_axis_off()

    metrics = {}
    for name, track in trajectories.items():
        color, line, weight, marker = CHANNEL_STYLES[name]
        frames = list(track)
        xy = np.array(list(track.values()))[:, :2]
        pixel, visible, check_error = project(xy)
        metrics[name] = {
            "frames": len(frames),
            "first_frame": frames[0],
            "last_frame": frames[-1],
            "visible_keyframes": {
                str(f): uv.round(2).tolist() for f, uv, keep in zip(frames, pixel, visible) if keep
            },
            "worst_anchor_disagreement_at_visible_keyframes_px": round(
                float(np.max(check_error[visible], initial=0)), 3,
            ),
            "path_breaks_after_frame": [
                a for a, b in zip(frames, frames[1:]) if b - a > 25
            ],
        }
        if visible.sum() < 2:
            raise ValueError(f"The panorama supports fewer than two {name} keyframes")
        for _, segment in track_segments(track):
            if len(segment) < 2:
                continue
            # Resample the segments in world XY before projecting and clipping
            # to verified image coverage. Never connect across a pose gap.
            fractions = np.linspace(0, 1, 24, endpoint=False)[:, None]
            dense = np.vstack([
                *(left + (right - left) * fractions for left, right in zip(segment, segment[1:])),
                segment[-1],
            ])
            curve, show, _ = project(dense)
            curve[~show] = np.nan
            path, = ax.plot(*curve.T, color=color, ls=line, lw=weight, solid_capstyle="round")
            if name != "SfM":
                path.set_path_effects([effects.Stroke(linewidth=weight + 2.5, foreground="#15151B"),
                                       effects.Normal()])
        show_markers = visible & ((np.array(frames) % 25) == 0)
        if name != "SfM":
            ax.plot(*pixel[show_markers].T, ls="none", marker=marker, ms=5.3,
                    markerfacecolor=color, markeredgecolor="#15151B", markeredgewidth=0.8)
        if name == "RGB-D":
            for f, uv, keep in zip(frames, pixel, visible):
                if keep and f in (100, 125, 150):
                    ax.annotate(f"f{f}", uv, xytext=(7, -12 if f == 150 else 5),
                                textcoords="offset points", color="white", fontsize=9,
                                weight="semibold", path_effects=[
                                    effects.withStroke(linewidth=2.7, foreground="#17171D")
                                ])
    return metrics


def draw_world(ax, trajectories, imu_label, project, over_photo=False):
    for name, track in trajectories.items():
        color, style, _, marker = CHANNEL_STYLES[name]
        label = imu_label if name == "IMU" else name
        for i, (_, xy) in enumerate(track_segments(track)):
            line, = ax.plot(*xy.T, color=color, ls=style, lw=2.4 if over_photo else 2.0,
                            label=label if i == 0 else None)
            if over_photo:
                line.set_path_effects([effects.Stroke(linewidth=3.7, foreground="#293445"),
                                       effects.Normal()])
            _, visible, _ = project(xy)
            ax.plot(*xy[visible].T, ls="none", marker=marker, color=color,
                    markeredgecolor="#172335", markeredgewidth=0.4, ms=4)
    origin = trajectories["RGB-D"][0][:2]
    ax.plot(*origin, marker="o", color="#263142", markerfacecolor="white", ms=5)
    ax.annotate("Shared start", origin, xytext=(-6, -12), textcoords="offset points",
                ha="right", fontsize=8.5, color="#263142")
    ax.axhline(0, color="#D9DFE8", lw=.7, zorder=0)
    ax.axvline(0, color="#D9DFE8", lw=.7, zorder=0)
    ax.set(xlabel="World X (m)", ylabel="World Y (m)", aspect="equal")
    ax.tick_params(labelsize=8, colors="#45536A")
    ax.grid(color="#E7EBF0", linewidth=.6)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_color("#CBD3DE")


def extend_sfm_coverage(worlds, motion):
    if motion["summary"]["recording"] != RECORDING:
        raise ValueError("Expected the 074200 archived motion report")
    frames = motion["frame_indices"]
    anchor = worlds[frames[0]]
    channel = "Visual SfM + initial depth scale"
    local = np.asarray(motion["camera_positions_m"][channel], dtype=float)
    rotations = np.asarray(motion["camera_rotations"][channel], dtype=float)
    if (local.shape != (len(frames), 3) or rotations.shape != (len(frames), 3, 3)
            or not np.isfinite(local).all() or not np.isfinite(rotations).all()):
        raise ValueError("Expected a metric pose at each archived SfM frame")
    poses = np.repeat(np.eye(4)[None], len(frames), axis=0)
    poses[:, :3, :3] = rotations
    poses[:, :3, 3] = local
    archived = dict(zip(frames, anchor @ poses, strict=True))
    common = worlds.keys() & archived.keys()
    if len(common) < 8:
        raise ValueError("Too few corresponding frames to validate the archived SfM poses")
    error = max(np.linalg.norm(archived[f][:3, 3] - worlds[f][:3, 3]) for f in common)
    cosine = min((np.trace(worlds[f][:3, :3].T @ archived[f][:3, :3]) - 1) / 2
                 for f in common)
    angle = float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))
    if error > .025 or angle > 1:
        raise ValueError("The archived SfM route does not match the world-frame reconstruction")
    # Keep the original estimates at shared frames. Add only archived poses
    # from the denser run where the original reconstruction has no pose.
    track = {**archived, **worlds}
    return dict(sorted(track.items())), {
        "additional_sfm_frames": sorted(archived.keys() - worlds.keys()),
        "sfm_overlap_frames": len(common),
        "sfm_max_overlap_disagreement_m": round(float(error), 5),
        "sfm_max_overlap_rotation_deg": round(angle, 3),
    }


def supplement_ground_texture(image, supported, xy, height, camera, worlds, data):
    atlas_dir = data / "atlas"
    atlas = read_json(atlas_dir / "atlas.json")
    if atlas["recording"] != RECORDING:
        raise ValueError("Expected the local RGB atlas from 074200")
    charts = [(atlas_dir, chart) for chart in atlas["maps"]]
    view_audit = {}
    geometry = data / "geometry"
    if (geometry / "panorama.json").is_file():
        from register_ground_views import register_geometry_views

        extra, worlds, view_audit = register_geometry_views(
            data, atlas_dir, atlas["maps"], worlds, camera, height,
        )
        charts.extend((geometry, chart) for chart in extra)
    candidates = np.flatnonzero(~supported)
    points = np.column_stack((xy[candidates], np.full(len(candidates), height)))
    confidence = np.zeros(len(candidates))
    chart_coverage = {}
    for directory, chart in charts:
        path = directory / chart["image"]
        pixels = cv.imread(str(path))
        if pixels is None:
            raise ValueError(f"Missing archived RGB view {path.name}")
        pixels = cv.cvtColor(pixels, cv.COLOR_BGR2RGB)
        interior = cv.erode(pixels.any(axis=2).astype("uint8"), np.ones((9, 9), "uint8"))
        shift = np.asarray(chart["canvas_shift"])
        before = np.count_nonzero(confidence)
        for f, warp in zip(chart["selected_frames"], chart["transforms_to_chart"], strict=True):
            if f not in worlds:
                continue
            pose = worlds[f]
            rgb_uv, in_view = project_into_rgb(points, pose, camera)
            x, y = rgb_uv.T
            depth = (points - pose[:3, 3]) @ pose[:3, 2]
            # Near grass and the interior of the source frame yield more
            # stable samples than shallow rays near the horizon.
            margin = np.minimum.reduce((x, camera["width"] - x, y - 90, camera["height"] - y))
            score = margin / np.maximum(depth, .18)**1.5
            select = np.flatnonzero(in_view & (y > 106) & (depth > .18)
                                    & (depth < MAX_TEXTURE_DEPTH_M)
                                    & (score > confidence))
            if len(select) == 0:
                continue
            chart_xy = through_homography(rgb_uv[select], shift @ np.asarray(warp))
            chart_height, chart_width = pixels.shape[:2]
            inside = (
                (chart_xy[:, 0] >= 5) & (chart_xy[:, 0] < chart_width - 5)
                & (chart_xy[:, 1] >= 5) & (chart_xy[:, 1] < chart_height - 5)
            )
            offsets = np.flatnonzero(inside)
            u, v = np.rint(chart_xy[offsets]).astype(int).T
            offsets = offsets[interior[v, u] != 0]
            positions = select[offsets]
            coords = chart_xy[offsets][:, ::-1].T
            image[candidates[positions]] = np.column_stack([
                map_coordinates(pixels[:, :, c], coords, order=1, prefilter=False) for c in range(3)
            ])
            confidence[positions] = score[positions]
        chart_coverage[path.name] = int(np.count_nonzero(confidence) - before)
    supported[candidates[confidence > 0]] = True
    return chart_coverage, view_audit


def rectify_panorama(photo, project, lower, upper, atlas_inputs=None):
    width, height = np.maximum(2, np.ceil((upper - lower) / .004).astype(int))
    dx, dy = (upper - lower) / [width, height]
    x, y = np.meshgrid(lower[0] + dx * (np.arange(width) + .5),
                       lower[1] + dy * (np.arange(height) + .5))
    xy = np.column_stack((x.ravel(), y.ravel()))
    uv, supported, _ = project(xy)
    uv[~supported] = -1
    mapping = uv.reshape(height, width, 2).astype(np.float32)
    image = cv.remap(photo, mapping, None, cv.INTER_LINEAR)
    original_pixels = int(supported.sum())
    chart_coverage = {}
    view_audit = {}
    if atlas_inputs is not None:
        chart_coverage, view_audit = supplement_ground_texture(
            image.reshape(-1, 3), supported, xy, *atlas_inputs,
        )
    alpha = supported.reshape(height, width).astype(np.uint8) * 255
    return np.dstack((image, alpha)), {
        "rectified_panorama_pixels": original_pixels,
        "additional_ground_pixels_by_chart": chart_coverage,
        "ground_view_registration": view_audit,
        "ground_coverage_pixels": int(supported.sum()),
        "ground_grid_pixels": len(supported),
        "texture_max_optical_depth_m": MAX_TEXTURE_DEPTH_M if atlas_inputs is not None else None,
    }


def fill_grass_texture(texture):
    """Repeat actual grass patches in pixels with no map imagery."""
    covered = texture[:, :, 3] > 0
    if covered.all():
        return texture.copy()
    height, width = covered.shape
    size = 96
    step = size // 2
    distance = cv.distanceTransform(covered.astype("uint8"), cv.DIST_C, 3)
    centers = np.argwhere(distance[step:height-step, step:width-step] > step) + step
    if not len(centers):
        raise ValueError("The map has no sufficiently large source grass patch")
    tree = cKDTree(centers)
    rng = np.random.default_rng(74200)
    edge = np.maximum(np.hanning(size), .01)
    weights = (edge[:, None] * edge[None, :]).astype(np.float32)
    field = np.zeros((height, width, 3), dtype=np.float32)
    weight_sum = np.zeros((height, width), dtype=np.float32)
    for y in range(-step, height, step):
        for x in range(-step, width, step):
            top, left = max(y, 0), max(x, 0)
            bottom, right = min(y + size, height), min(x + size, width)
            window = np.s_[top:bottom, left:right]
            if covered[window].all():
                continue
            _, near = tree.query((y + step, x + step), k=min(160, len(centers)))
            cy, cx = centers[rng.choice(np.atleast_1d(near))]
            patch = texture[cy-step:cy+step, cx-step:cx+step, :3]
            patch = np.rot90(patch, rng.integers(4))
            crop = np.s_[top-y:bottom-y, left-x:right-x]
            w = weights[crop]
            field[window] += patch[crop] * w[:, :, None]
            weight_sum[window] += w
    missing = ~covered
    fill = field[missing] / weight_sum[missing, None]
    # Soften the color at the join from the fill side. Keep each mapped pixel.
    edge_distance, nearest = distance_transform_edt(missing, return_indices=True)
    border = texture[nearest[0][missing], nearest[1][missing], :3]
    mix = np.clip(1 - edge_distance[missing] / 9, 0, 1)[:, None]
    filled = texture.copy()
    filled[missing, :3] = np.rint(fill * (1 - mix) + border * mix).astype(np.uint8)
    filled[missing, 3] = 255
    return filled


def render_full_paths(photo, project, tracks, imu_label, output, atlas_inputs, fill_ground):
    xyz = np.concatenate([list(track.values()) for track in tracks.values()])
    lower = xyz[:, :2].min(axis=0) - [.23, .24]
    upper = xyz[:, :2].max(axis=0) + [.24, .29]
    texture, ground_coverage = rectify_panorama(photo, project, lower, upper, atlas_inputs)
    if not ground_coverage["rectified_panorama_pixels"]:
        raise ValueError("The full path map has no registered panorama coverage")

    fig, (overview, detail) = plt.subplots(
        1, 2, figsize=(10.9, 7.7), gridspec_kw={"width_ratios": [1, 1.1]},
    )
    fig.subplots_adjust(left=.088, right=.951, bottom=.19, top=.84, wspace=.36)
    fig.text(.087, .94, "074200   Full camera paths on the panorama",
             size=20, weight="bold", color="#172335")
    fig.text(.087, .897, "Top-down view in the same world coordinates",
             size=11, color="#45536A")

    background = []
    for ax in (overview, detail):
        ax.set_facecolor("#F7F9FB")
        background.append(ax.imshow(texture, extent=(lower[0], upper[0], lower[1], upper[1]),
                                    origin="lower", zorder=1, alpha=.9))
        draw_world(ax, tracks, imu_label, project, over_photo=True)
        ax.set_title("Full recorded paths" if ax is overview else "Detail near the start",
                     loc="left", fontsize=12, weight="bold", color="#172335", pad=10)
    overview.set(xlim=(lower[0], upper[0]), ylim=(lower[1], upper[1]))
    visual = np.array(list(tracks["RGB-D"].values()))[:, :2]
    near_lower = visual.min(axis=0) - [.28, .24]
    near_upper = visual.max(axis=0) + [.24, .20]
    detail.set(xlim=(near_lower[0], near_upper[0]), ylim=(near_lower[1], near_upper[1]))
    imu_end = next(reversed(tracks["IMU"]))
    overview.annotate(f"IMU end · f{imu_end}", tracks["IMU"][imu_end][:2],
                      xytext=(7, 0), textcoords="offset points", color="#263142", fontsize=9)
    handles, labels = overview.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower left", bbox_to_anchor=(.083, .091),
               frameon=False, ncol=3, fontsize=10, handlelength=2.8)
    imagery = ("Ground imagery uses the original panorama and archived RGB charts."
               if atlas_inputs is not None else "Ground imagery uses the original panorama.")
    coverage_note = fig.text(.087, .073, imagery + " Blank areas have no mapped texture.",
                             fontsize=9, color="#45536A")
    fig.text(.087, .045, "RGB-D loses tracking after frame 150 and picks up again at 250. That gap stays open.",
             fontsize=9, color="#45536A")
    fig.savefig(output / "074200-full-path-panorama.png", dpi=180)
    fig.savefig(output / "074200-full-path-panorama.jpg", dpi=135,
                pil_kwargs={"quality": 90, "optimize": True})
    if fill_ground:
        filled = fill_grass_texture(texture)
        for layer in background:
            layer.set_data(filled)
        for ax in (overview, detail):
            for label in ax.texts:
                label.set_color("#FFFFFF")
                label.set_path_effects([effects.withStroke(linewidth=2.2, foreground="#293445")])
        coverage_note.remove()
        fig.savefig(output / "074200-filled-grass-overlay.png", dpi=180)
        fig.savefig(output / "074200-filled-grass-overlay.jpg", dpi=135,
                    pil_kwargs={"quality": 90, "optimize": True})
        ground_coverage["presentation_fill_pixels"] = int(np.count_nonzero(texture[:, :, 3] == 0))
    plt.close(fig)
    return {
        "bounds_xy_m": [lower.round(4).tolist(), upper.round(4).tolist()],
        **ground_coverage,
        "frame_counts": {name: len(track) for name, track in tracks.items()},
        "last_frames": {name: next(reversed(track)) for name, track in tracks.items()},
    }


def make_overlay(data, output, world_csv, fill_ground=False):
    cv.setNumThreads(2)
    cv.setRNGSeed(740200)
    sfm = read_json(data / "sfm-world-frame.json")
    channels = read_json(data / "channels_channels.json")
    camera = read_json(data / "rgb-camera.json")
    if sfm["recording"] != RECORDING or channels["recording"] != RECORDING:
        raise ValueError("Every trajectory must come from 20261119_074200")
    if not sfm["metric_scale"]["usable"] or camera["model"] != "Inverse Brown Conrady":
        raise ValueError("Expected usable metric SfM scale and recorded RGB calibration")

    worlds = dict(zip(sfm["registered_frames"], map(np.array, sfm["sfm_poses_camera_to_world"]), strict=True))
    origin = np.array(sfm["world_from_first_rgb_camera"])
    if not np.allclose(origin, worlds[0], atol=1e-8):
        raise ValueError("The archived frame-zero and world calibration poses disagree")
    rgbd = {}
    components = channels["rgbd_component_ids"]
    for f, component, T in zip(
        channels["rgbd_pose_indices"], components, channels["rgbd_poses_to_component"], strict=True,
    ):
        if component == components[0]:
            rgbd[f] = (origin @ np.asarray(T))[:3, 3]
    inertial, imu_label = imu_track(channels, origin, world_csv)
    trajectories = {"RGB-D": rgbd, "SfM": {f: T[:3, 3] for f, T in worlds.items()}, "IMU": inertial}
    if any(not np.allclose(track[0], origin[:3, 3], atol=1e-8) for track in trajectories.values()):
        raise ValueError("The channels disagree at frame zero in metric world coordinates")

    photo = cv.imread(str(data / "jinming_offline_panorama.png"))
    if photo is None or photo.shape[:2] != (1007, 2200):
        raise ValueError("Expected the 2200 by 1007 original offline panorama")
    photo = cv.cvtColor(photo, cv.COLOR_BGR2RGB)
    gray = cv.cvtColor(photo, cv.COLOR_RGB2GRAY)
    mask = cv.erode((gray > 0).astype("uint8"), np.ones((9, 9), dtype="uint8"))
    sift = cv.SIFT_create(nfeatures=14000, contrastThreshold=.018)
    matcher = cv.BFMatcher()
    panorama_kp, panorama_desc = sift.detectAndCompute(gray, None)
    anchors = []
    audit = {}
    for frame in ANCHORS:
        frame_rgb = cv.imread(str(data / f"rgb-{frame:06d}.png"), cv.IMREAD_GRAYSCALE)
        if frame_rgb is None or frame_rgb.shape != (camera["height"], camera["width"]):
            raise ValueError(f"Missing or incorrectly sized RGB anchor frame {frame}")
        homography, tree, validation = register_frame(sift, matcher, frame_rgb, panorama_kp, panorama_desc)
        anchors.append((worlds[frame], homography, tree))
        audit[str(frame)] = validation

    def project(xy):
        return project_ground(xy, sfm["grass_height_m"], anchors, camera, mask)

    fig = plt.figure(figsize=(11.9, 6.6), facecolor="#FFFFFF")
    pano = fig.add_axes((.043, .131, .625, .72))
    world = fig.add_axes((.710, .135, .246, .70))
    fig.text(.044, .942, "074200   Camera paths on the offline panorama", size=21,
             weight="bold", color="#172335")
    fig.text(.044, .887, "Original panorama · route area", size=12, weight="bold", color="#172335")
    fig.text(.71, .887, "Recorded paths in world XY", size=12, weight="bold", color="#172335")
    metrics = draw_panorama(pano, photo, trajectories, project)
    draw_world(world, trajectories, imu_label, project)
    handles, labels = world.get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower left", bbox_to_anchor=(.039, .069),
               frameon=False, ncol=3, fontsize=10, handlelength=2.8)
    fig.text(.044, .046, "The shared start is outside the image coverage. Markers in the world plot show visible poses.",
             fontsize=9, color="#45536A")
    fig.text(.044, .018, "Routes are projected onto the 10 cm grass plane. Gaps in visual tracking are left open.",
             fontsize=9, color="#45536A")
    output.mkdir(parents=True, exist_ok=True)
    fig.savefig(output / "074200-three-path-panorama.png", dpi=180)
    fig.savefig(output / "074200-three-path-panorama.jpg", dpi=135,
                pil_kwargs={"quality": 90, "optimize": True})
    plt.close(fig)
    full_tracks = trajectories.copy()
    motion_path = data / "motion_report.json"
    full_sfm_audit = {}
    full_worlds = worlds
    if motion_path.is_file():
        full_worlds, full_sfm_audit = extend_sfm_coverage(worlds, read_json(motion_path))
        full_tracks["SfM"] = {f: pose[:3, 3] for f, pose in full_worlds.items()}
    atlas_dir = data / "atlas"
    atlas_inputs = ((sfm["grass_height_m"], camera, full_worlds, data)
                    if (atlas_dir / "atlas.json").is_file() else None)
    full_route = render_full_paths(photo, project, full_tracks, imu_label, output, atlas_inputs, fill_ground)
    validation = {
        "recording": RECORDING,
        "panorama_size_px": [photo.shape[1], photo.shape[0]],
        "ground_plane_m": sfm["grass_height_m"],
        "same_world_start": True,
        "world_start_visible": bool(project(origin[None, :2, 3])[1][0]),
        "panorama_primary_rgb_frame": ANCHORS[0],
        "panorama_check_rgb_frame": ANCHORS[1],
        "max_anchor_disagreement_px": MAX_ANCHOR_DISAGREEMENT_PX,
        "max_nearest_anchor_match_px": MAX_NEAREST_INLIER_PX,
        "anchor_registration": audit,
        "imu_source": imu_label,
        "imu_last_measured_frame": next(reversed(inertial)),
        "tracks": metrics,
        "full_route_map": {**full_route, **full_sfm_audit},
    }
    (output / "validation.json").write_text(json.dumps(validation, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--imu-world-csv", type=Path,
                        help="Optional verified 074200 IMU CSV in the shared world axes")
    parser.add_argument("--fill-ground", action="store_true",
                        help="Also render a version with repeated grass in unmapped pixels")
    args = parser.parse_args()
    make_overlay(args.input, args.output, args.imu_world_csv, args.fill_ground)
