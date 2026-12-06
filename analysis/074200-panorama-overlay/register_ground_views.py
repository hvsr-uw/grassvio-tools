"""Use shared grass features to place additional 074200 RGB views."""

import json

import cv2 as cv
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def grass_points(image_uv, chart, pose, frame, intrinsics, distortion, height):
    index = chart["selected_frames"].index(frame)
    to_chart = np.asarray(chart["canvas_shift"]) @ chart["transforms_to_chart"][index]
    rgb_uv = cv.perspectiveTransform(image_uv[None], np.linalg.inv(to_chart))[0]
    x, y = rgb_uv.T
    normalized = cv.undistortPoints(rgb_uv[:, None], intrinsics, distortion).reshape(-1, 2)
    rays = np.column_stack((normalized, np.ones(len(rgb_uv)))) @ pose[:3, :3].T
    depth = np.divide(height - pose[2, 3], rays[:, 2], out=np.zeros(len(rays)),
                      where=np.abs(rays[:, 2]) > 1e-8)
    valid = (x > 4) & (x < 635) & (y > 125) & (y < 475) & (depth > .16) & (depth < 2.5)
    return rays * depth[:, None] + pose[:3, 3], valid


def solve_view(frame, gray, atlas, worlds, pose_prior, calibration, sift, matcher):
    intrinsics, distortion, height = calibration
    keypoints, descriptors = sift.detectAndCompute(gray, None)
    if descriptors is None:
        return None, None
    metric, source, used = [], [], set()
    for chart, chart_kp, chart_des in atlas:
        nearby = sorted((f for f in chart["selected_frames"] if f in worlds and abs(f - frame) <= 40),
                        key=lambda f: abs(f - frame))[:2]
        if not nearby:
            continue
        forward = {a.queryIdx: a.trainIdx for a, b in matcher.knnMatch(descriptors, chart_des, k=2)
                   if a.distance < .75 * b.distance}
        reverse = {a.queryIdx: a.trainIdx for a, b in matcher.knnMatch(chart_des, descriptors, k=2)
                   if a.distance < .82 * b.distance}
        pairs = np.array([(i, j) for i, j in forward.items()
                          if reverse.get(j) == i and i not in used], dtype=int)
        if len(pairs) < 8:
            continue
        chart_uv = np.array([chart_kp[j].pt for _, j in pairs])
        source_uv = np.array([keypoints[i].pt for i, _ in pairs])
        for anchor in nearby:
            xyz, valid = grass_points(chart_uv, chart, worlds[anchor], anchor,
                                      intrinsics, distortion, height)
            valid &= source_uv[:, 1] > 100
            metric.extend(xyz[valid])
            source.extend(source_uv[valid])
            used.update(pairs[valid, 0])
            pairs, chart_uv, source_uv = pairs[~valid], chart_uv[~valid], source_uv[~valid]
            if not len(pairs):
                break
    if len(source) < 35:
        return None, None
    xyz, uv = np.asarray(metric), np.asarray(source)
    cells = np.floor(uv / 55).astype(int)
    test = (cells[:, 0] + 3 * cells[:, 1]) % 4 == 0
    if test.sum() < 12 or (~test).sum() < 20:
        return None, None
    seed_r = cv.Rodrigues(pose_prior[:3, :3].T)[0]
    seed_t = -pose_prior[:3, :3].T @ pose_prior[:3, 3:4]
    ok, rvec, tvec, inliers = cv.solvePnPRansac(
        xyz[~test], uv[~test], intrinsics, distortion, seed_r, seed_t, True,
        iterationsCount=7000, reprojectionError=4.5, confidence=.999,
    )
    if not ok or inliers is None or len(inliers) < 18:
        return None, None
    pose = np.eye(4)
    pose[:3, :3] = cv.Rodrigues(rvec)[0].T
    pose[:3, 3] = -pose[:3, :3] @ tvec[:, 0]
    predicted, _ = cv.projectPoints(xyz[test], rvec, tvec, intrinsics, distortion)
    error = np.linalg.norm(predicted[:, 0] - uv[test], axis=1)
    agrees = int((error < 5).sum())
    median = float(np.median(error))
    if agrees < 12 or agrees / len(error) < .65 or median > 5:
        return None, None
    prior_angle = np.degrees(Rotation.from_matrix(pose_prior[:3, :3].T @ pose[:3, :3]).magnitude())
    if (np.linalg.norm(pose[:3, 3] - pose_prior[:3, 3]) > .26 or prior_angle > 15
            or not height + .13 < pose[2, 3] < height + 1.7):
        return None, None
    return pose, {
        "training_inliers": len(inliers),
        "held_out_matches": len(error),
        "held_out_within_5px": agrees,
        "held_out_median_px": round(median, 3),
    }


def register_geometry_views(data, atlas_dir, atlas_maps, worlds, intrinsics, height):
    geometry_dir = data / "geometry"
    meta = json.loads((geometry_dir / "panorama.json").read_text())
    rows = [json.loads(line) for line in (geometry_dir / "homographies.jsonl").read_text().splitlines()]
    calibration = np.asarray(intrinsics["K"]), np.asarray(intrinsics["coeffs"]), height
    sift = cv.SIFT_create(nfeatures=9500, contrastThreshold=.017)
    matcher = cv.BFMatcher()
    reference = []
    for chart in atlas_maps:
        gray = cv.imread(str(atlas_dir / chart["image"]), cv.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError(f"Missing archived RGB atlas chart {chart['image']}")
        keypoints, descriptors = sift.detectAndCompute(gray, None)
        reference.append((chart, keypoints, descriptors))

    frames = sorted(worlds)
    known = np.asarray([worlds[frame] for frame in frames])
    rotations = Slerp(frames, Rotation.from_matrix(known[:, :3, :3]))

    def prior_at(frame):
        pose = np.eye(4)
        pose[:3, :3] = rotations([frame]).as_matrix()[0]
        pose[:3, 3] = [np.interp(frame, frames, known[:, i, 3]) for i in range(3)]
        return pose

    registered, audit, charts = worlds.copy(), {}, []
    for index, chart in enumerate(meta["charts"]):
        candidates = sorted(geometry_dir.glob(f"chart_{index:02d}_frames_*.png"))
        if not candidates and index == len(meta["charts"]) - 1:
            candidates = [geometry_dir / "final_local_chart_07.png"]
        if len(candidates) != 1:
            raise ValueError(f"Expected one archived geometry image for chart {index}")
        path, = candidates
        fx, fy = -np.asarray(chart["canvas_origin_in_reference"], dtype=int)
        shift = np.eye(3)
        shift[:2, 2] = (fx, fy)
        frame = chart["start_frame"]
        if frame not in registered:
            original = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
            if original is None:
                raise ValueError(f"Missing archived geometry chart {path.name}")
            seed = original[fy:fy + intrinsics["height"], fx:fx + intrinsics["width"]]
            if seed.shape == (intrinsics["height"], intrinsics["width"]):
                recovered, metrics = solve_view(frame, seed, reference, worlds, prior_at(frame),
                                                calibration, sift, matcher)
                if recovered is not None:
                    registered[frame], audit[str(frame)] = recovered, metrics
        eligible = [r for r in rows if r.get("chart_id") == index and r["frame"] in registered
                    and "frame_to_reference" in r]
        if eligible:
            charts.append({
                "image": path.name, "canvas_shift": shift,
                "selected_frames": [r["frame"] for r in eligible],
                "transforms_to_chart": [r["frame_to_reference"] for r in eligible],
            })
    # The raw RGB pane for frame 193 was preserved in the depth-registration
    # comparison and provides an independent view between two archived poses.
    frame = 193
    rgb = data / f"rgb-{frame:06d}.png"
    if rgb.is_file():
        gray = cv.imread(str(rgb), cv.IMREAD_GRAYSCALE)
        recovered, metrics = solve_view(frame, gray, reference, worlds, prior_at(frame),
                                        calibration, sift, matcher)
        if recovered is not None:
            registered[frame], audit[str(frame)] = recovered, metrics
            charts.append({
                "image": str(rgb.resolve()), "canvas_shift": np.eye(3),
                "selected_frames": [frame], "transforms_to_chart": [np.eye(3)],
            })
    return charts, registered, audit
