# GrassVIO trajectory comparison for 073137

I compared SfM, SIFT RGB-D, and the existing IMU trajectory with drift mitigation on 30 shared RGB frames from frame 2 to frame 725. The RGB-D and IMU files have identical timestamps on their 733 shared frames. I matched the SfM frame IDs to those files and verified that the SfM reference timestamp matches frame 2.

![Top view and X, Y and Z displacement on the matched frames](figures/073137-measured-trajectories.png)

I used a single rigid transform per trajectory to align the camera pose at frame 2. I used the SfM world axes and set the displacement origin to the common camera center. The RGB-D CSV stores positions as camera centers and rotation matrices in the reference-to-camera direction. I transposed those matrices to compare them with the camera-to-world poses. The rotation metric is the shortest angle between the two 3D orientations.

The start at RGB frame 2 has displacement `(0, 0, 0)` m for each trajectory. The ring marks that common position. The crosses show the estimates at frame 725, the last frame shared by the three exports.

The [eight-second XY animation](figures/073137-xy-panorama-animation.mp4) reveals the three paths together on the grass mosaic from the same recording. Playback is compressed to fit the presentation. The motion advances at the timestamps of the 30 matched samples.

The [cropped grass-filled animation](figures/073137-xy-grass-cropped.mp4) shows the map, XY axes, and trajectory legend. The teal IMU dashes are drawn over a wider orange RGB-D line so both remain visible where they nearly coincide. The grass fill uses repeated imagery from the same recording. Add `--fill-grass` to the animation command to render it. This option also requires `opencv-python-headless`.

| Pair | Median 3D separation | Median rotation difference |
| --- | ---: | ---: |
| RGB-D and IMU with drift mitigation | 4.2 mm | 0.08° |
| SfM and RGB-D | 7.0 cm | 2.03° |
| SfM and IMU with drift mitigation | 7.0 cm | 2.02° |

I excluded the shared start from the medians. In the dense RGB-D and IMU comparison, the median separation was 2.1 mm over 732 frames. It fell at every five-frame boundary, consistent with the IMU export's `n5` setting. These are differences between pose estimates. The IMU export uses RGB-D for drift mitigation, so the comparison measures agreement with its reference.

![Five-frame drift mitigation pattern](figures/073137-imu-drift.png)

I used five 073137 RGB views to make a ground-plane panorama with a grass height of 10 cm. I drew all three paths with the same world-to-image mapping and faded the parts outside the image coverage. The [panorama](figures/073137-three-path-panorama.pdf), [translation](figures/073137-translation.pdf), and [rotation](figures/073137-rotation.pdf) figures are included in the [Beamer slides](073137-slides.pdf). The [074200 offline panorama](../074200-panorama-overlay/) uses the corresponding archived RGB-D, SfM, and IMU estimates from that recording.

## Reproduce the figures

Run these commands from this directory with Python 3.10 or newer and NumPy, SciPy, Matplotlib, and Pillow installed. Put the source files in a local data directory with the names below.

| Local filename | Source |
| --- | --- |
| `073137-sfm-world-poses.json` | `world-frame.json` from the 073137 SfM world-frame results |
| `073137-rgbd.csv` | SIFT RGB-D `trajectory.csv` for 073137 |
| `073137-corrected-imu.csv` | `world_trajectory_20261119_073137_n5_kp1_kv0p6_kr1.csv` |
| `073137-rgb-intrinsics.json` | `recorded_color` from the 073137 depth registration comparison |
| `073137-rgb-samples.zip` | Original RGB samples as `rgb-NNNNNN.png` for frames 2, 225, 450, 675, and 900 |

```sh
python make_figures.py --data-dir /path/to/073137-data --out-dir /path/to/073137-results
python animate_xy.py --data-dir /path/to/073137-data --poses /path/to/073137-results/073137-matched-poses.csv --output /path/to/073137-results/figures/073137-xy-panorama-animation.mp4
python plot_measured.py --poses /path/to/073137-results/073137-matched-poses.csv --out /path/to/073137-results/figures/073137-measured-trajectories.png
python plot_imu_drift.py --data-dir /path/to/073137-data --out /path/to/073137-results/figures/073137-imu-drift.png
pdflatex main.tex
```

Use `--skip-panorama` for the pose comparison when only the three pose files are available. `073137-summary.json` reports the frame counts and pairwise metrics. I push subsequent GrassVIO updates to a review branch and record the commit so I can resume from it.
