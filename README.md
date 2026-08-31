# Visual Localization PX4

This ROS 2 workspace fuses stereo ORB-SLAM3 with PX4/Gazebo SITL and evaluates
the resulting relative pose against Gazebo's simulated ground truth. The
pipeline is: Gazebo renders the `x500_stereo` vehicle's stereo cameras →
`orb_slam3_ros2` tracks them and publishes a pose → `visual_localization`
time-aligns that pose with Gazebo truth and reports position/attitude error.

## Components

| Package | Role |
| --- | --- |
| `px4-gazebo-models` | `x500_stereo` vehicle model (PX4 X500 + stereo rig) and the `simple_city` procedural urban world |
| `uav_description` | Reference URDF for the camera-to-`base_link` extrinsics |
| `uav_simulation` | Gazebo + `ros_gz_bridge` launch files, and `ground_truth_adapter` (Gazebo truth → `geometry_msgs/PoseStamped`) |
| `uav_control` | `keyboard_offboard`: manual PX4 Offboard velocity control from the terminal |
| `ORB_SLAM3_prebuilt` | Vendored pre-built ORB-SLAM3 library (headers, vocabulary, `lib/*.so`) — see "ORB-SLAM3 library" below |
| `orb_slam3_ros2` | ROS 2 node that runs ORB-SLAM3 on the stereo stream and publishes the vehicle's `base_link` pose, a live tracking-image debug view, and per-frame feature/timing stats |
| `visual_localization` | `pose_evaluator` (live error topic), `trajectory_recorder` + `offline_evaluator` (record a run, then score/plot it — a plain Python script, not just a ROS node) |

`visual_localization/pose_evaluator` accepts two `geometry_msgs/PoseStamped`
streams: ORB-SLAM3's vehicle pose and the Gazebo vehicle truth. The first
synchronized pair initializes the rigid transform between ORB's arbitrary map
frame and the Gazebo world. Later pairs produce:

`/visual_localization/errors` (`std_msgs/Float64MultiArray`):
`[position_error_m, attitude_error_deg, position_rmse_m, attitude_rmse_deg]`.

This initialization removes only the arbitrary origin/orientation; accumulated
SLAM drift remains visible in the error metrics. It also only removes a
*constant* offset, so `orb_slam3_ros2` converts ORB-SLAM3's left-camera pose to
the `base_link` pose itself (using the fixed camera extrinsic) rather than
leaving that to this alignment step — see "Accuracy notes" below for why that
distinction matters.

## Intended workspace layout

```text
Visual localization_PX4/
  src/
    px4_msgs/                 # PX4 ROS 2 message definitions
    ORB_SLAM3_prebuilt/       # vendored ORB-SLAM3 library (present, binary artifacts)
    orb_slam3_ros2/           # ROS 2 stereo wrapper around ORB_SLAM3 (present)
    px4-gazebo-models/        # vehicle and world assets
    uav_description/          # x500 stereo frame/extrinsics
    uav_control/              # keyboard Offboard controller
    uav_simulation/           # Gazebo + ros_gz_bridge launch files
    visual_localization/      # recorder + evaluators (present)
```

Keep PX4-Autopilot adjacent to this workspace, not inside `src`; use a pinned
PX4 release matching the Gazebo simulator integration.

## One-time setup

1. **ROS 2 Jazzy + Gazebo Harmonic**, including `ros-jazzy-ros-gz`.
2. **Fetch PX4-Autopilot and px4_msgs** (clones both at pinned versions
   without touching anything already checked out):
   ```bash
   cd 'Visual localization_PX4'
   ./scripts/bootstrap_sources.sh
   ```
3. **Micro XRCE-DDS Agent** (bridges PX4's internal DDS to ROS 2), built in a
   scratch directory — nothing from the source checkout is needed afterward,
   only the installed binary:
   ```bash
   git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/Micro-XRCE-DDS-Agent
   cd /tmp/Micro-XRCE-DDS-Agent && mkdir build && cd build
   cmake .. && make -j$(nproc) && sudo make install && sudo ldconfig
   ```
4. **Build PX4 SITL** (from the `PX4-Autopilot` directory adjacent to this
   workspace):
   ```bash
   cd PX4-Autopilot
   make px4_sitl
   ```
5. **Build this workspace** (`src/ORB_SLAM3_prebuilt/` ships pre-built, so
   `orb_slam3_ros2` needs no separate ORB-SLAM3 build step — see "ORB-SLAM3
   library" below):
   ```bash
   cd 'Visual localization_PX4'
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```
6. **Disable two PX4 arming checks that don't apply to this headless,
   GCS-less setup.** By default the `x500` airframe requires a MAVLink
   ground-control-station link to arm (`NAV_DLL_ACT`), and the simulated
   magnetometer can trip a strength/inclination check
   (`COM_ARM_MAG_STR`) that's a known false positive right after spawn in
   Gazebo SITL. Both are one-time param changes, saved to
   `PX4-Autopilot/build/px4_sitl_default/rootfs/parameters.bson` and
   reloaded on every future SITL start — you only do this once. You need a
   real interactive PX4 shell for it, which `ros2 launch` does **not**
   provide (its subprocess's `pxh>` prompt isn't connected to your
   terminal's stdin), so start PX4 directly this one time:
   ```bash
   cd PX4-Autopilot
   ./build/px4_sitl_default/bin/px4
   ```
   Once you see `pxh>` (after "home set" in the boot log), run:
   ```
   param set NAV_DLL_ACT 0
   param set COM_ARM_MAG_STR 0
   param save
   ```
   Then `Ctrl+C` to stop this standalone instance — from now on,
   `full_experiment.launch.py` (below) starts PX4 with these already applied.

## ORB-SLAM3 library

`src/ORB_SLAM3_prebuilt/` vendors a **pre-built** ORB-SLAM3 library
(`include/`, `Thirdparty/{Sophus,DBoW2,g2o}` headers, `Vocabulary/ORBvoc.txt`,
and `lib/lib{ORB_SLAM3,DBoW2,g2o}.so`) rather than cloning and building the
plain upstream library locally. That's a deliberate choice, not a shortcut:

- Plain upstream ORB-SLAM3 needs Pangolin, which this project has no other
  use for.
- Its `CMakeLists.txt` also builds ~40 unused example executables (`Examples/`
  and the deprecated `Examples_old/`) alongside the library itself, adding a
  lot of unnecessary compilation.
- On an 8 GB machine, that combination reliably drove the system into heavy
  swapping (multiple GB) during the build, to the point of becoming
  unresponsive.

The vendored library comes from a heavily modified ORB-SLAM3 fork with
Pangolin removed entirely, so it has no GUI viewer — fine for this project's
headless SITL evaluation use case, and `use_viewer` on `stereo_node` is a
no-op against it (see "Watching it track" below for the actual way to see
feature tracking live). Its public API (`System::TrackStereo`,
`System::GetTrackingState`, ...) is unchanged from plain ORB-SLAM3.

`lib/libORB_SLAM3.so` was itself built with an absolute `DT_RUNPATH` to its
private `libDBoW2.so`/`libg2o.so` from wherever it was originally compiled.
`orb_slam3_ros2/launch/stereo.launch.py` sets `LD_LIBRARY_PATH` to this
workspace's own `src/ORB_SLAM3_prebuilt/lib/` so the vendored DBoW2/g2o
copies are the ones actually used at run time (`LD_LIBRARY_PATH` takes
priority over `DT_RUNPATH`) — running `stereo_node` directly via `ros2 run`
instead of through the launch file needs the same variable set by hand:
```bash
export LD_LIBRARY_PATH="$PWD/src/ORB_SLAM3_prebuilt/lib:$LD_LIBRARY_PATH"
```

If `src/ORB_SLAM3_prebuilt/` is ever missing or needs to be rebuilt fresh
(e.g. on a different machine), any working ORB-SLAM3 build — plain upstream
or a fork — can be re-vendored the same way: copy its `include/` and
`Thirdparty/{Sophus,DBoW2,g2o}` **headers** (not the whole Thirdparty source
tree; a handful of headers like `g2o/config.h` are enough) and its
`Vocabulary/ORBvoc.txt` into `src/ORB_SLAM3_prebuilt/`, and copy
`libORB_SLAM3.so` plus its private `libDBoW2.so`/`libg2o.so` into
`src/ORB_SLAM3_prebuilt/lib/`. `orb_slam3_ros2/CMakeLists.txt`'s
`target_include_directories` lists exactly which header paths it expects.

## Running the full project

Once setup above is done, a normal session is just **two terminals** — the
first starts everything except keyboard input (which needs its own
interactive terminal and can't run inside a launch file):

**Terminal 1** — world, PX4 SITL, DDS agent, stereo SLAM node, ground-truth
bridge, and the CSV recorder, all in one command:
```bash
cd 'Visual localization_PX4'
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch uav_simulation full_experiment.launch.py
```
Wait for PX4's log to say `PX4 will attach to existing model`. It performs
preflight checks and reports the missing executable if PX4 SITL or
`MicroXRCEAgent` isn't installed. Pass `use_viewer:=true` to also try
ORB-SLAM3's own viewer (a no-op against this Pangolin-free build — use the
tracking-image topic below instead).

**Terminal 2** — keyboard flight control:
```bash
cd 'Visual localization_PX4'
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run uav_control keyboard_offboard
```
Wait for the warm-up warning to clear, then press `o` to arm and request
Offboard mode. See "Keyboard flight control" below for the rest of the keys.

**`simple_city` puts a small structure (`kiosk_wall`) 2.5m directly ahead of
the spawn point, with collision enabled** — steer around it (`a`/`d` left-
right, or `r` up) rather than flying straight into it. It's there
deliberately, so ORB-SLAM3 has enough close-range, high-contrast structure to
initialize from the first few frames; see "Accuracy notes" for the rest of
the world layout (ring road, buildings, trees).

That's it — recording starts automatically once ORB-SLAM3 initializes (see
"Evaluate the run" below). When you're done, close Gazebo and `Ctrl+C` both
terminals.

### Watching it track

`orb_slam3_ros2/stereo_node` prints a feature-count/timing line to its own
console once a second:
```
Tracking state=OK, keypoints=583, mapped=401, track_time_ms=8.42
```
`keypoints` is everything detected in the current frame; `mapped` is how many
are actually backed by a triangulated 3D point — the number that matters for
initialization and tracking quality, since a textured surface can produce
plenty of keypoints that still fail to stereo-match into real 3D points.

For a visual view (green = feature backed by a MapPoint, blue = detected but
not yet mapped — the same convention ORB-SLAM3's own viewer uses), open a
third terminal:
```bash
ros2 run rqt_image_view rqt_image_view
```
and select `/orb_slam3/tracking_image` from the topic dropdown.

### Manual startup (for debugging PX4/Gazebo attachment issues)

If you need to see PX4's own boot log and `pxh>` shell live (e.g. to run
`commander check` or `param` commands, which a `ros2 launch` subprocess
can't accept input for), start things one at a time instead of via
`full_experiment.launch.py`:

```bash
# Terminal 1: world + bridges + recorder (no PX4, no DDS agent yet)
ros2 launch uav_simulation experiment.launch.py
```
```bash
# Terminal 2: DDS agent
MicroXRCEAgent udp4 -p 8888
```
```bash
# Terminal 3: PX4, attaching to the vehicle experiment.launch.py already spawned
cd PX4-Autopilot
PX4_SIM_MODEL=gz_x500 PX4_GZ_STANDALONE=1 PX4_GZ_MODEL_NAME=x500_stereo \
  ./build/px4_sitl_default/bin/px4
```
PX4's startup log must say `PX4 will attach to existing model`; verify
`ros2 topic list` contains `/fmu/out/vehicle_status_v1` (PX4's uxrce_dds_client
appends `_v{MESSAGE_VERSION}` to a topic name whenever that message has been
through a breaking-change version bump — `VehicleStatus` is at version 1 in
this px4_msgs branch) before pressing `o` in the keyboard controller.
```bash
# Terminal 4 (optional): stereo SLAM node, once PX4 is attached
ros2 launch orb_slam3_ros2 stereo.launch.py use_viewer:=false
```

## Keyboard flight control

After PX4 SITL and the Micro XRCE-DDS agent are running, start
`ros2 run uav_control keyboard_offboard`. It continuously sends velocity
setpoints in PX4's local NED frame. Press `o` only after the warm-up warning
has cleared; it requests Offboard mode and arms. `space` stops, `l` lands, and
`x` disarms. The controller has a 0.35 s dead-man stop, but it is for SITL
only until its safety behavior has been validated on hardware.

### Autonomous flight (no keyboard) for repeatable drift tests

`ros2 run uav_control autonomous_offboard` needs no interactive terminal and
no keyboard input at all: it arms itself, climbs, flies a fixed circular
"roundabout" loop (default 5.0m radius, centered on the spawn point — about
as wide as a circle can go without clipping the tree ring from the inside;
see the comment at the top of `autonomous_offboard.py` for the clearance
numbers against every nearby obstacle) with altitude varying sinusoidally
once per lap (default 1.5m-4.0m AGL) for `duration_sec` seconds (default
300, i.e. 5 minutes of circling — about 9.5 laps at the default speed), then
lands — a long, reproducible trajectory for testing pose/orientation drift,
instead of a human flying differently every time. Tune it with parameters,
e.g. `-p duration_sec:=60.0 -p speed_m_s:=0.6` for a shorter, gentler run.
**Caveat found
while building this**: on a heavily loaded machine (this whole pipeline --
Gazebo rendering, PX4's lockstep SITL, and ORB-SLAM3 -- competing for CPU),
PX4's position controller can lose track of the commanded circle entirely;
confirmed directly by comparing PX4's own `vehicle_local_position_setpoint`
log against `vehicle_local_position` with `pyulog` after one run where the
vehicle drifted to ground level tens of meters from the intended path while
the setpoint stream itself stayed correctly bounded the whole time. This is a
simulation timing/performance issue, not a bug in the trajectory math --
watch for `[timesync] time jump detected` in PX4's log as a symptom, and
prefer a shorter/slower run (or a less loaded machine) if it recurs.

## Evaluate the run

`trajectory_recorder` (started automatically by `full_experiment.launch.py`,
or manually via `experiment.launch.py`) writes nothing until ORB-SLAM3
publishes `true` on `/orb_slam3/initialized`, then records synchronized SLAM
pose, Gazebo ground truth, and per-frame feature/timing stats to
`results/trajectory_input.csv` (a `results_dir.py` helper resolves `results/`
to the project root regardless of whether it's run via `ros2 run` or as a
plain script — see below). This is a fixed filename, not a timestamped one:
each new recording **overwrites** the previous one rather than piling up
files, so copy `results/trajectory_input.csv` elsewhere first if you want to
keep a specific run around (or pass `-p csv_path:=<path>` to record straight
to a custom location instead). Give the vehicle a few seconds of motion
before expecting a maneuver to matter — ORB-SLAM3 needs enough parallax and
feature matches to have triangulated a first map.

After closing Gazebo, score and plot the recording:
```bash
ros2 run visual_localization offline_evaluator
```
With no `--input`, it reads `results/trajectory_input.csv`, so this alone is
normally all you need. This is also a plain Python script with no ROS
dependency at runtime (only the standard library + matplotlib), so it runs
identically without `ros2 run` or any of this workspace built — useful for
scoring a CSV on a machine that never had ROS installed, or for scoring a
recording you copied elsewhere:
```bash
python3 src/visual_localization/visual_localization/offline_evaluator.py \
  --input results/<your_saved_recording>_input.csv
```
Either way, it writes into `results/` (same overwrite-in-place behavior as
the recorder — nothing accumulates, and nothing lands outside the repo):
- `results/trajectory_summary.json` — position/attitude error (mean, RMSE,
  max), separate roll/pitch/yaw error (mean, RMSE, max of each — which axis
  any orientation error is actually on, not just one combined angle), plus
  `keypoint_count`, `mapped_count`, and `track_time_ms` (mean/min/max each).
  Also `segments` and `dropped_short_segment_samples` — see below. Timing:
  `duration_sec`/`duration_formatted` (how long the recording ran) and
  `recording_completed_at`/`evaluated_at` (ISO 8601 real-world timestamps —
  the CSV itself only carries simulation-clock stamps, and the fixed
  filenames no longer have a timestamp of their own, so this is the only
  record of *when* a given `results/` snapshot was actually captured;
  `recording_completed_at` comes from the input file's own last-modified
  time, since that's the only real-world time anchor available without
  changing the recorder).
- `results/trajectory_output.csv` — per-sample scored data, including both the
  rotation-aligned SLAM estimate (`estimated_*`) and the translation-only,
  un-rotated raw SLAM estimate (`raw_*`) alongside ground truth
  (`ground_truth_*`), plus a `segment` column (see below)
- `results/plots/trajectory_2d.png` — top-down (X-Y): ground truth, the
  rotation-aligned SLAM estimate, and the raw (translation-only) SLAM estimate
- `results/plots/trajectory_3d.png` — the same three-way comparison in 3D
- `results/plots/error.png` — a 2x2 grid: position error, and roll/pitch/yaw
  error, all over time
- `results/plots/performance.png` — keypoint/mapped-point counts and
  `TrackStereo` time over time

**Segment-aware alignment.** A long recording can span more than one
tracking-loss-then-recovery cycle; each recovery is ORB-SLAM3 reinitializing
with a brand new map that has its own arbitrary origin/orientation, unrelated
to the one before the gap (nothing in the recording marks this directly, so
`offline_evaluator` infers it from any timestamp gap over 1 second). Treating
the whole file as one trajectory and computing a single alignment across a
gap like that produces a meaningless compromise transform — confirmed
directly: a real multi-segment recording that scored 7.8m position RMSE and
131° attitude error under one whole-file alignment scored 1.1m / 28° once
each continuous segment got its own alignment, without the underlying
tracking quality having changed at all. Segments shorter than 10 samples are
dropped from scoring entirely (`dropped_short_segment_samples` in the
summary) rather than aligned — too few, too-close-together points can't
constrain a 3D rotation reliably, and one bad fit from a nearly-degenerate
short segment can dominate the reported max error out of proportion to how
little of the recording it represents.

The world-only launch file is `src/uav_simulation/launch/simulation.launch.py`;
`experiment.launch.py` adds the recorder; `full_experiment.launch.py` adds
PX4, the DDS agent, and the SLAM node on top of that.

### Live error monitoring instead of record-then-evaluate

`pose_evaluator` reports the same position/attitude error as a live topic
instead of a CSV, if you'd rather watch numbers than plot a run afterward:

```bash
ros2 run visual_localization pose_evaluator --ros-args \
  --params-file src/visual_localization/config/evaluator.yaml \
  -p csv_path:=/tmp/orb_slam3_evaluation.csv
```

## Accuracy notes

- **Camera-to-`base_link` extrinsic.** `orb_slam3_ros2` converts ORB-SLAM3's
  left-camera pose to `base_link` internally, using a fixed rotation
  (confirmed by capturing a frame and checking a landmark's position against
  its known world coordinates — Gazebo's camera looks along its link's local
  +X axis, image-right is link -Y, image-down is link -Z) plus the
  `base_to_cam_xyz` translation parameter (default `[0.12, 0.06, -0.03]`,
  matching `uav_description`/`model.sdf`). If you change the camera mount,
  update `base_to_cam_xyz` in `orb_slam3_ros2/launch/stereo.launch.py` (or
  pass it as a launch argument) to match.
  **That rotation matrix was transposed for a while** (`BaseToOpticalRotation()`
  in `stereo_node.cpp`, fixed now): it correctly listed the empirical
  image-right/-down/forward mapping above in its comment, but the matrix
  literal encoded the opposite direction, so every published `/orb_slam3/pose`
  carried a fixed, wrong rotation. It didn't corrupt the tracked trajectory's
  *shape* — a single constant rotation applied to every frame is exactly what
  a whole-trajectory Kabsch/Umeyama alignment absorbs (see the next bullet),
  so `offline_evaluator`'s position RMSE looked fine regardless — but it did
  mean `/orb_slam3/pose`'s orientation wasn't the true `base_link` orientation.
  It showed up as a suspiciously *constant* ~120° attitude error across an
  entire otherwise-accurate run: comparing ORB's raw orientation directly
  against ground truth's (no alignment at all) gave the same 120° rotation
  about the same axis in every sample, which is the signature of a fixed
  wrong extrinsic rather than any kind of tracking drift (drift varies
  sample to sample; this didn't). If `/orb_slam3/pose` orientation ever looks
  wrong again by a large, *constant* amount, check this matrix against the
  comment's empirical mapping before suspecting the tracker itself.
- **A `<joint>`'s `<pose>` does not move its child `<link>`.** In
  `x500_stereo/model.sdf`, the left/right camera offsets must live on each
  `<link>` itself (with `relative_to="base_link"`), not on the fixed
  `<joint>` connecting it — a joint's `<pose>` places the joint frame only.
  This bit us once already: both links defaulted to the model origin with no
  `<pose>` of their own, so both cameras rendered byte-for-byte identical
  images (verified directly: captured both frames, zero difference, zero
  disparity everywhere). ORB-SLAM3 could still detect hundreds of keypoints
  on that, but stereo-matched none of them into real depth, so it endlessly
  reset instead of ever initializing. If you ever restructure this model and
  camera views look suspiciously identical, this is the first thing to check.
- **Ground truth comes from `gz-sim-odometry-publisher-system`, not
  `gz-sim-pose-publisher-system`, and that choice isn't cosmetic.** The
  obvious approach — the pose-publisher plugin, bridged to
  `tf2_msgs/msg/TFMessage` — silently never worked: `trajectory_recorder`
  logged "Recording started" the whole time, but every recorded CSV had
  zero data rows. Root cause, found by capturing the bridged topic directly:
  with `publish_link_pose=true` (needed — `publish_link_pose=false` crashes
  `gz sim` outright, `std::length_error` inside
  `PosePublisherPrivate::InitializeEntitiesToPublish`, reproduced twice), the
  topic multiplexes the model's own pose together with every link's pose,
  distinguishable only by a per-entry `name` field that every `ros_gz_bridge`
  conversion available (`Pose_V`→`TFMessage`, `Pose`→`PoseStamped`) silently
  drops, making it impossible to tell which message was the vehicle's own
  pose once it reached ROS. `gz-sim-odometry-publisher-system` is
  single-purpose instead (this model's own odometry, nothing multiplexed) and
  bridges cleanly to `nav_msgs/msg/Odometry`, which `ground_truth_adapter`
  unwraps into the `PoseStamped` everything else expects. Its default publish
  rate is also far too low for `trajectory_recorder`'s 50ms sync tolerance
  against the 30Hz camera stream — `model.sdf` sets
  `<odom_publish_frequency>30</odom_publish_frequency>` explicitly to match.
  If ground truth ever goes quiet again, checking the actual row count in a
  recorded CSV (not just the "Recording started" log line) is the fastest
  way to notice.
- **What the alignment step does and doesn't fix.** Both `pose_evaluator` and
  `offline_evaluator` remove a single *constant* rigid transform between
  ORB-SLAM3's arbitrary map frame and Gazebo world — that's inherent to any
  camera-only SLAM system with no compass/gravity reference tying its map to
  world axes, and is expected, not an error. It only ever cancels a fixed
  origin/heading offset — it does **not** correct a time-varying error (e.g.
  an uncorrected camera extrinsic, which would otherwise rotate into a
  different world-frame error every time the vehicle's attitude changes).
  That's why the extrinsic correction above happens in the wrapper itself,
  before publishing, rather than being left to this alignment step.
  `pose_evaluator` (live topic-based, no recording) computes that transform
  from just the first synchronized pose pair, since it has no other data to
  work with — fine most of the time, but a noisy or not-yet-settled first
  reading skews live numbers for the rest of the session.
  `offline_evaluator`, having the whole recording, instead fits the
  transform with Kabsch/Umeyama alignment (least-squares rotation +
  translation over every sample of a continuous tracking segment — the same
  method TUM RGB-D's `evaluate_ate.py` and `evo`'s `traj --align` use, done
  per-segment rather than once across the whole file — see "Evaluate the
  run") rather than trusting one sample. The difference is not cosmetic: on
  one real recording, first-pair alignment reported 5.15m position RMSE; the
  *same* recording, realigned with Kabsch/Umeyama, reported 0.061m — an
  accurate run that first-pair alignment made look like a near-total
  tracking failure, entirely because of a few degrees of error in one single
  orientation reading getting multiplied out across meters of trajectory. If
  a recorded run's numbers ever look catastrophic while the
  `trajectory_2d.png`/`trajectory_3d.png` plots show the aligned estimate
  visibly tracking ground truth's shape, suspect the alignment before
  suspecting the tracker.
- **The vendored ORB-SLAM3 binary can abort the whole `stereo_node` process**
  (`SIGABRT`, `Sophus ensure failed ... SO3::exp failed! omega: -nan -nan
  -nan`) reinitializing after a tracking loss, on a NaN that reaches its own
  internal optimization — a robustness bug inside the prebuilt library
  itself; there's no source here to patch it (see "ORB-SLAM3 library"
  above). `orb_slam3_ros2/launch/stereo.launch.py` sets `respawn=True` so a
  long recording survives this (trajectory_recorder is a separate node and
  keeps running across the restart — recording just pauses for a fresh
  vocabulary load, then resumes) instead of losing the rest of the flight.
  This is also exactly why `offline_evaluator` needs segment-aware alignment
  above: every respawn (or any tracking-loss recovery) starts a fresh map.
- **`simple_city` is a small procedural urban block**: a square ring road with
  lane-marking dashes, 8 buildings (varying height/color, window grids facing
  the road) set back along each side, 12 trees lining the road's inner edge,
  4 smaller corner buildings ~2.2m diagonally outward from each turn of the
  original rectangular test flight path (added after `keypoint_count`/
  `mapped_count` repeatedly collapsed to single digits at those corners —
  the nearest texture before this was 9m+ away, past the ~4.8m stereo depth
  range), and `kiosk_wall` 2.5m directly ahead of
  the spawn point (see "Running the full project" above). Everything is
  flat-colored box/cylinder/sphere primitives — no Fuel downloads or
  textured meshes — so it stays cheap to render. The bare ground plane alone
  still has almost no trackable texture, so tracking quality depends on
  keeping the road/buildings/trees in view, not flying out over open ground.
- Gazebo worlds that declare **any** `<plugin>` tag replace gz-sim's default
  plugin set outright rather than merging with it. `simple_city.sdf`
  therefore declares the full plugin list PX4 needs (IMU, magnetometer,
  barometer, GPS, and the camera Sensors system) explicitly — keep that in
  mind if you edit or replace the world file, since a trimmed-down plugin list
  silently produces a vehicle with no working sensors rather than an error.
  The NavSat/GPS plugin additionally needs a `<spherical_coordinates>`
  world-origin reference to compute a real fix at all; without it, the
  topic ticks but every message carries no coordinate data.
- **Verified live end to end**, not just built-and-waiting: with the camera
  fix above, a fresh `stereo_node` run against `simple_city` initializes
  within the first few frames (`Tracking state=OK, keypoints=583,
  mapped=401`) and holds tracking with zero resets. Real stereo tracking
  quality over a full flown trajectory will still vary with how you fly it —
  see "Evaluate the run" for scoring an actual run.
