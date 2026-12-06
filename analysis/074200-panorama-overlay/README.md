# 074200 offline panorama

![Full paths for SfM, RGB-D, and IMU on the top-down panorama](074200-full-path-panorama.jpg)

The [presentation overlay with filled grass](074200-filled-grass-overlay.jpg) repeats texture sampled from the recorded grass to cover the blank areas. This fill changes only the background and is illustrative. Use the figure above to see actual mapped coverage.

The full-path map projects the original panorama onto the grass plane and extends the ground texture using the archived 074200 RGB atlas, additional geometry charts, and saved frame 193. It draws every available pose in world XY. The center remains outside the accepted image coverage. The RGB-D tracking gap between frames 150 and 250 stays open.

The archived SfM motion report supplies six SfM poses between frames 150 and 275 for the full-path map. Its 11 shared poses agree with the original world reconstruction to within 1.2 cm and 0.56° after applying the frame-25 world pose. The full map keeps the original poses at shared frames. The chart renderer uses the calibrated SfM poses and saved frame-to-chart homographies. It restricts texture samples to the interiors of the contributing images and to ground-plane points no farther than 3.2 m along the camera's optical axis.

For additional imagery, the geometry chart anchor views and frame 193 were registered against features in the already placed atlas. Camera pose fitting used 3D points on the grass plane, a starting pose from the neighboring SfM estimates, and a spatially held-out portion of the image matches. These poses place image texture only. They do not supply additional points to the three trajectory lines.

The [original perspective overlay](074200-three-path-panorama.jpg) shows the part of the original stitch around the routes, with the verified segments drawn directly on the photo. RGB-D lands on the same three visible keyframes as the earlier RGB-D-only overlay, at frames 100, 125, and 150.

The IMU path uses the archived raw-gyro strapdown integration with an assumed zero initial velocity and gravity estimated from a low-motion window. It ends at frame 375, the last sampled pose with measured IMU coverage. The corrected IMU CSV available for 073137 belongs to a different recording. Both figures use the archived 074200 estimate.

## Mapping and validation

Each camera center's world X and Y define a point at the recorded 0.10 m grass-height plane. The recorded color intrinsics project that point into RGB frame 0. Mutual SIFT matches fit that image to the original offline panorama in its native pixel coordinates. This mapping accounts for the local perspective and stretch in the route area. The original stitch uses a frame mesh whose node coordinates are absent from its archive, so the new overlay estimates the mapping directly against the rendered pixels.

An independent fit from RGB frame 385 checks the placement and clips segments outside the region supported by both anchors. Held-out feature match error has a median of 0.36 px at frame 0 and 0.40 px at frame 385. The two anchor projections differ by less than 0.44 px at the visible trajectory keyframes. These are image-registration checks. They do not measure trajectory accuracy. The [validation report](validation.json) lists the checks and projected pixel coordinates.

## Reproduce

Run with Python and `numpy`, `scipy`, `matplotlib`, and `opencv-python-headless` (OpenCV 4.8 or newer). Prepare the following 074200 files in a local input directory.

| Filename | Archived source |
| --- | --- |
| `jinming_offline_panorama.png` | `02_jinming_offline_reference` in `GrassVIO_Results_20261121.zip`, original 2200 × 1007 panorama |
| `channels_channels.json` | 074200 JSON under `11_imu_rgbd_zero_start` in that archive |
| `sfm-world-frame.json` | `world-frame.json` inside the nested `20261119_074200-world-frame-results.zip` in `nov19-sfm-world-frame-results(4).zip` |
| `rgb-000000.png`, `rgb-000385.png`, `rgb-camera.json` | 074200 640 × 480 RGB frames and color calibration from `depth-registration-comparison-results.zip`. Crop the RGB pane at `(0, 32, 640, 512)` in each frame's comparison sheet. Use `calibration.recorded_color` from the 074200 entry in `depth-registration-comparison.json` for the calibration. |
| `motion_report.json` | 074200 report under `motion_comparison_figures` in `GrassVIO_Results_20261121.zip`. Supplies the six extra SfM poses for the full-path map if present. |
| `atlas/atlas.json`, `atlas/local_map_00.png` through `atlas/local_map_06.png` | Optional supplementary texture. Extract the 074200 files under `08_homography_atlas` in that archive and strip the `20261119_074200__` filename prefix. |
| `geometry/panorama.json`, `geometry/homographies.jsonl`, `geometry/chart_*.png`, `geometry/final_local_chart_07.png` | Optional extra texture. Extract the 074200 files under `07_geometry` in the same archive and strip the filename prefix. |
| `rgb-000193.png` | Optional RGB pane from frame 193, cropped the same way as the anchor frames. |

```sh
python analysis/074200-panorama-overlay/make_overlay.py \
  --input /path/to/074200-inputs --output /path/to/figures
```

Add `--fill-ground` to also export the presentation overlay.

The script also accepts `--imu-world-csv` for a 074200 IMU export in the shared world axes. It expects `frame,timestamp_ns,x_m,y_m,z_m` columns, a timestamp at the start of 074200, and a pose at frame 0. It translates the IMU track to the common start while preserving its direction and scale.
