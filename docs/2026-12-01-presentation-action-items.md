# GrassVIO — December 1 meeting action items

Status: open unless explicitly marked otherwise. This is the working checklist for the December 3 preparation meeting, not a claim that the experiments below are complete. It supersedes earlier presentation-related checklists where requirements changed.

## Harsh — technical work

- [ ] **Correct the three-channel translation/trajectory comparison.** Inspect the exact source files, legend and channel assignments in the posted plot. Jinming observed that SfM and IMU appeared close, but RGB-D started elsewhere and did not agree with the drift-corrected IMU as expected. Confirm with Julius which IMU run was used (raw versus RGB-D-corrected), including correction frequency/gains and timestamps. Don said his previous data was in camera coordinates, with camera Z corresponding to world Y, and offered updated data in the meeting chat. Use the updated data and documented full coordinate transform, not an arbitrary axis swap or visually fitted alignment. Do not force the curves to agree.
- [ ] **Use the same reference pose/time for all three channels.** Match recording IDs and timestamps; use common valid start and end intervals. Transform all poses consistently into the agreed world frame (horizontal X forward, Y left, Z up). Verify all start at the same camera position; report endpoint differences and any missing poses. If presenting relative motion, subtract the same reference position consistently. Preserve the absolute ground-frame camera height when needed.
- [ ] **Increase SfM sampling.** Reconstruct more intermediate frames and check whether the jagged polyline improves; retain sufficient parallax and geometric validation. Compare actual estimated poses rather than interpolating and calling them new measurements. Preserve failed frame information.
- [ ] **Add rotation comparison** for SfM, RGB-D and IMU over the same valid intervals, using consistent conventions and units. Identify raw/corrected IMU and whether plotted values are relative or absolute.
- [ ] **Overlay all three trajectories on the final offline panorama.** The previous requested RGB-D-only overlay is now extended to SfM, RGB-D and IMU. Use one common world-to-panorama mapping, applying the same geometric warp to every trajectory if the panorama is stretched. Static final overlay is sufficient; live overlay is not required. Mark tracking gaps and unverified/out-of-coverage portions; don't claim pixel-level accuracy without independent validation.
- [ ] **Prepare wind results.** Choose a short real-recording animation with marked feature matches and a concise quantitative figure. Include actual grass-blower experiments where appropriate; report mixed/limited improvements honestly. Coordinate with Don on any ORB/ORB-SLAM3 tests in challenging windy cases; this is a team follow-up, not a confirmed separate Harsh assignment.

## Presentation materials

- [ ] Prepare wind and enhanced-robustness/three-channel comparison sections in shared Overleaf project. Current slide names/numbers are placeholders; final allocation to be decided together.
- [ ] Supply original plotting scripts and numerical inputs so the team can edit and regenerate figures. Team requested MATLAB plots and consistent style (colors, fonts, line widths, axis labels, units, legends); coordinate exact style before final export. Existing Python scripts/data should be retained, and MATLAB versions prepared as needed.
- [ ] Select the strongest graphs and short animations; avoid crowding the five-minute team video. Bring all materials and a concise proposed story to the next meeting.
- [ ] Contribute evidence-based conclusions and future work; distinguish inter-channel agreement from ground-truth accuracy and cross-checking from demonstrated fusion benefits. Do not claim ORB-SLAM3 fails on grass solely because ORB matching degrades; existing loop tests may remain successful. A closed-loop endpoint provides a limited reference, not full trajectory ground truth.

## Team story agreed in discussion

1. Visual odometry on vegetation is difficult due to repetitive features, illumination changes and wind-driven scene motion.
2. Explore three approaches: alternative feature descriptors beyond ORB; reliability/noise rejection; complementary RGB-D, SfM and IMU channels.
3. Explain the approach briefly; show simulations and real recordings, then report what actually worked or did not work without a predetermined winner.
4. Bring the channels together in a common comparison and, if validated, a panorama overlay.
5. Conclude with limitations and next steps.

## Coordination and deadlines

- Jinming: problem/motivation and assembling the final video; investigate blending slide images and separately recorded video segments. Final timing and speaker assignments to be agreed after materials are available.
- Don: descriptor comparison and feature-matching reliability; updated RGB-D data; coordinate challenging ORB-based odometry tests.
- Julius: illumination/simulation and IMU drift-correction studies; confirm corrected IMU inputs and parameters.
- Harsh: wind, three-channel comparison and enhanced robustness materials, plus panorama and technical corrections above. May contribute to shared introduction/conclusion as assigned.
- Next meeting: Thursday, December 3, around 6–7 PM, pending calendar invitation/time zone confirmation. Materials should be ready by then.
- Final video: five minutes total for the team. Assign per-section time after content selection; roughly 10–20 seconds per slide was discussed, not a fixed rule.
- Website: later than presentation; December 10 was mentioned tentatively, not verified. Prioritize slides now.

## Validation gates before final figures

- Exact recording ID, source filenames, axis conventions, reference timestamp and IMU configuration documented.
- Shared start and synchronized comparison interval confirmed numerically.
- No fabricated or illustrative trajectory curves presented as measurements.
- SfM sampling changes evaluated rather than merely smoothing a plot.
- Rotation and translation compared with explicit units and frame definitions.
- Panorama mapping and valid coverage documented; unavailable raw data or mappings recorded as blockers.

Source: December 1 team meeting discussion supplied in chat. This is a concise action record, not a verbatim meeting transcript.
