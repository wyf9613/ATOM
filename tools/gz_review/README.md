# Gazebo G1 approach camera audit

Use the repository root on the Mac. The four-slot fixture, temporary G1 RGB
camera, controllers and motion planning come from the existing
`atom-sim-offline:20261212` image. This is only a visual approach to ID 1.
Do not use the five-hole rack, the ATOM gripper offsets or physical devices.

```sh
name=g1_take3
bash tools/gz_review/run.sh "$name"
bash tools/gz_review/audit.sh "$name"
bash tools/gz_review/check_path.sh "$name"
tmp/film_env/bin/python tools/gz_review/film.py "tmp/gz_review/$name" "output/video/$name.mp4"
```

Use a fresh name and inspect the run status after each step. A camera or
task error is a failed run. The offline checks require the pre-observation
report and task summary. Without an approach report the FK audit only
describes the time window after pre-observation. For offline FK the Mac
needs NumPy and PyYAML. Use the same vendor parameters and compare against
a completed capture before using a local copy. Plotting needs Matplotlib.

```sh
python3 -B tools/gz_review/path_check.py tmp/gz_review/g1_1214_verify tmp/film/uf850_default_kinematics.yaml
python3 -B tools/gz_review/plot.py tmp/gz_review/comparison.png tmp/gz_review/g1_1214_09 tmp/gz_review/g1_1214_verify
```

The container has no network, uses software rendering, and receives a snapshot
of the launch/recorder scripts. It adds two passive static camera models
and headless rendering to the generated world. It also reuses
the previous stopped-frame refresh from tools/pick/refresh.py. This waits
for a newly timestamped measurement between segments without extending
the accepted observation age. The changes are confined to the container.
The original wrist sensor drives the approach. The two spectators never
supply a pose, target or command.

Read executive.exit, runtime_status.json, trial_summary.json, approach_report.json
and launch.log together. The original A/B trials had ROS image bridges
for 800x600 and 480x360 spectator cameras. The current lighter recording
uses 512x384 and 320x240 without spectator bridges. It still saves ROS joint
feedback and the 640x480 wrist view. The movie exclusively uses the
native Gazebo Transport streams saved in native/ as quality-95 JPEGs.
The three streams must share a frame at every 100 ms tick in the encoded
interval. There is no interpolation or frame borrowing across trials. The
video starts with the first accepted alignment snapshot (or the reported
pre-observation frame on failure) and includes planning waits. The two
goal timestamps come from the controller report when available. The green
outline is an independent offline AprilTag detection on the JPEG, and the
orange cross is the image centre. The wrist frame retains its published
orientation. Pixel residuals relative to (319.5, 239.5) are image diagnostics,
not a calibrated hardware measurement.

The signed pitch is the elevation of the tool extension axis (+Z) in link_base.
The path check uses vendor kinematics in the same Docker image and the six
measured simulated joints. Timestamps are deduplicated before FK. Each
segment window begins at its snapshot, including any intervening planning
wait. Compare endpoint FK against the task report before interpreting the
angles. Reported deviations from the starting pose do not guarantee a level
tool. No real-arm safety, full collision, insertion or grip claim is supported.

### G1 optical projection audit

Run audit.sh before check_path.sh. With pixels.json present, check_path.sh
also generates optical.json. This file is used only for scoring and video
annotation. The offline calculation uses the nominal tag centre from the
original scene, with a guard for the four-slot layout and ID 1. Only use
this mode with the unperturbed rack and original G1 wrist sensor. An
endpoint agreement check against the camera pose in approach_report.json
runs when available. Do not apply these constants to any other tool.

Nearest measured ROS joint sample within 5 ms of each Gazebo wrist frame,
no interpolation. The summary counts missed detections and excluded time
pairs. The residual is Euclidean distance between the measured tag centre
and its projection using the nominal geometry. It does not measure how
well the target is centred. The signed vertical image error is decomposed
into three terms using the same optical depth at the measured pose. Take
the vector from camera to tag, split it into forward horizontal, world
vertical and sideways components, then project each onto the image-down
axis with the common scale focal_length_px / depth_m. A level forward
axis has zero pitch contribution. These are contributions at one pose,
not predicted effects of changing hardware or moving the arm.

Run the five projection math checks with
`python3 -B tools/gz_review/test_optical.py`. See docs/GAZEBO_G1_REVIEW.md
for the test records. The original A/B archives remain unchanged. For
those runs copy joints.csv, pixels.json, audit.json, pre_observation_report.json
and approach_report.json (when available) into a separate review directory
before running path_check.py there.
