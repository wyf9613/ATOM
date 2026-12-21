# Fixed rack contact experiment

Run from the ATOM repository root. Local Docker image atom-sim-offline:20261212 contains the project camera_experiment.py, UF850 meshes, ROS and OpenCV. Project data stays in tmp/pick. The container has no network or device access. Use fresh run names.

## Current baseline · level, Tag only

Use the front-facing wrist camera and a horizontal tool. The aligned Tag
measurement fixes the forward distance. The feed uses no image updates.
A collision ends the run. No aperture or occupancy detector is called.
For the current V2 fixture, nominal fails before closure. Keep the nonzero
exit and inspect report.json. Never treat contact as a successful pick.

```sh
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 PICK_FROM=2 python3 /code/trial.py level_new nominal
# Replay separately after checking that the trace and report were written.
bash tools/pick/run.sh env LP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 python3 /code/movie.py level_new/nominal --fast
tmp/film_env/bin/python tools/pick/encode.py tmp/pick/level_new/nominal output/video/level_new.mp4
```

The sections below describe earlier runs. The historical V2 commands no
longer select the tilted workflow. Its trial scripts were preserved under
tmp/pick/archive_1214_oblique. The old video and check utilities can still
read archived evidence.

## Historical setup and reproduction

Current Mac already has tmp/pick/lib and tmp/film_env. To rebuild dependencies for this x86_64 Linux Python 3.12 image on a Mac:

```sh
python3 -m venv tmp/film_env
tmp/film_env/bin/pip install numpy pillow imageio-ffmpeg
tmp/film_env/bin/pip download --no-deps --only-binary=:all: --platform manylinux_2_28_x86_64 --platform manylinux2014_x86_64 --python-version 312 --implementation cp --abi cp312 -d tmp/pick/wheels mujoco==3.3.7 pyopengl==3.1.10 glfw==2.11.1 absl-py==2.5.1 etils==1.15.0 typing_extensions==4.16.0 zipp==4.1.2 fsspec==2026.9.0
python3 -c "import glob,zipfile; [zipfile.ZipFile(f).extractall('tmp/pick/lib') for f in glob.glob('tmp/pick/wheels/*.whl')]"
```

```sh
bash tools/pick/run.sh bash /code/approach.sh new_approach
bash tools/pick/run.sh env APPROACH_RUN=new_approach python3 /code/trial.py new_pick nominal
bash tools/pick/run.sh python3 /code/movie.py new_pick/nominal
tmp/film_env/bin/python tools/pick/encode.py tmp/pick/new_pick/nominal output/video/new_pick.mp4
bash tools/pick/run.sh python3 /code/trial.py new_checks empty slick stale missing bias plus1 minus1
```

Without APPROACH_RUN the contact scene starts from a nominal fixture pose. With the variable set, handoff.py requires a successful Tag 1 report, converts the final front reference position from link_base into a translated world frame, and initializes the new scene there. In proxy mode the new orientation is level, IK is solved again and the tube resets in slot 1. No continuous state, timestamp or contact transfer across simulators. The Gazebo overlay runs only in an ephemeral container, uses headless rendering and waits for another observed frame after alignment. It doesn't change the original 1 s freshness limit. It does not certify camera pipeline latency.

The original one-frame baseline is superseded. The current trial pauses for independent wrist measurements at pickup, after withdrawing the held tube, and after moving to a different observation point. Each fit requires the actual target ID and at least one other marker. Known intrinsics, extrinsics, marker layout and rack attitude are assumed. The final short approach uses the last accepted estimate. No continuous visual tracking. See the 2026-12-14 section for the new V2 occupancy screen. Keep multi-view replay separate from perception. Global and close cameras never feed the controller. movie.py uses the same saved qpos for all three cameras at each sample and a rear-facing close-up in the linked trial. Only encode after a successful movie run. Trial output frames are 40 ms apart, trace samples 1 ms apart. Positions are metres and angles radians. A Stop ends the simulation without simulating recovery. Review report.json for exploratory offsets, which have no preset required outcome.

Surrogate jaws use two position-driven slides. The arm follows IK targets with high numerical armature on the six prescribed axes to approximate a stiff motion source. Do not infer joint torque, real grip force or a feasible hardware trajectory. No equality constraint or direct pose writes move the free tube. Contact counts, support, tilt and slip checks use simulator state. The tool and rack contact checks exclude arm mesh contacts. See docs/TUBE_PICK_RESULTS.md.

## Re-observation and the parked configuration

The ATOM V2 experiment uses a different starting pose from G1. Do not supply APPROACH_RUN. Run in a fresh directory with the same image and libraries. The exported URDF and meshes already exist in this workspace.

```sh
# Only on a new machine, after dependency preparation
bash tools/pick/run.sh bash /code/export.sh
python3 -B tools/pick/clearance.py
python3 -B tools/pick/v2_scan.py
# Use a fresh directory name for every batch
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 python3 -u /code/trial.py parked_test nominal shift late_shift
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 python3 -u /code/trial.py fault_test occluded late_hidden place_stale drift blind_shift high_support slick empty
python3 tools/pick/check.py tmp/pick/parked_test/*/ tmp/pick/fault_test/*/
bash tools/pick/run.sh python3 /code/movie.py parked_test/shift
tmp/film_env/bin/python tools/pick/encode.py tmp/pick/parked_test/shift output/video/parked_test.mp4
```

The fixture moves only to inject disturbances. The target estimation path in vision.py uses wrist pixels and camera pose. Test inputs, ground-truth tube state and rack position are available separately to the test harness for scoring. The video briefly holds each detector input in the wrist panel for one second, with a timestamp and corners. The close and global views are replayed at 25 fps. For consistency use only successful run directories for the complete movie.

V2 uses arm-relative world coordinates, with the ground at z=-0.955 m. The parked model imports a fixed TRACER review body, wheel and pedestal geometry. It does not run Nav2 or the base controller. The camera pose and assumed flange rotation are not calibrated. For contact modelling, the V2 STL is for display and the moving fingers use distal pads and simplified support blocks. The arm uses inverse kinematics with position and rate checks, no whole-arm collision guarantee. Model setup and results are described in docs/REOBSERVATION.md.

The 2026-12-13 V2 cycle uses PICK_FROM=1 or PICK_FROM=2. The observation routine makes three independent RGB measurements, with a fourth consistency check of the visible guide outline before descent. The assumed target-to-marker offset is fixed in world axes. The solver is not general for arbitrary rack yaw. The guide test checks alignment with a visible edge pattern, not occupancy or physical contact. Pixel offsets and contour fit scores are saved in report.json. Green corners mark the selected ID. Orange/green segments in guide_check.png show expected/matched edges.

```sh
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 PICK_FROM=2 python3 /code/trial.py reverse_test nominal shift
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 python3 /code/trial.py extrinsics_test angle_error translation_error
bash tools/pick/run.sh python3 /code/guide_tests.py reverse_test/shift
bash tools/pick/run.sh python3 /code/calibration_sweep.py reverse_test/shift
python3 tools/pick/check.py tmp/pick/reverse_test/*/ tmp/pick/extrinsics_test/*/
```

Do not use past videos as hardware evidence. The earliest baseline decoded one frame only. The later proxy and V2 trials are distinct, and only the final guide trials include the pre-descent aperture check. See docs/REOBSERVATION.md for path mapping.

## 2026-12-14 · Destination inspection before the final approach

V2 now uses a high, offset inspection after Tag confirmation. The older trials
above did not check occupancy. The decision uses the wrist image, predicted
guide location and assumed camera pose. A visible stripe of the white shelf
through the opening is specific to this fixture. The simulated tube color is
also specific to this asset. An unknown patch blocks descent. The later
guide-only check remains in place. The 1.2 s simulated grip hold on rejection
does not implement recovery. Reproduction from the repository root with
fresh run names and the existing offline image and mounts:

```sh
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 PICK_FROM=2 python3 /code/trial.py reverse_slot nominal occupied
bash tools/pick/run.sh env ATOM_TOOL=v2 PARKED=1 PICK_FROM=1 python3 /code/trial.py forward_slot nominal occupied shift blind_shift late_shift inspection_blind inspection_stale
python3 tools/pick/check.py tmp/pick/{reverse_slot,forward_slot}/*/
bash tools/pick/run.sh python3 /code/inspection_tests.py reverse_slot/nominal reverse_slot/occupied forward_slot/nominal forward_slot/occupied
for case in nominal occupied; do
  bash tools/pick/run.sh env LP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=1 python3 -u /code/movie.py "reverse_slot/$case" --fast &&
  tmp/film_env/bin/python tools/pick/encode.py "tmp/pick/reverse_slot/$case" "output/video/reverse_slot_$case.mp4" || break
done
```

The fast replay disables shadows, scales from 640×480 views and inserts
the original annotated inspection frame. This option never alters the
experiment's camera rendering. Use distinct output paths for new trials.
