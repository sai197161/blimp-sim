# Blimp simulation: documentation

Gazebo Fortress (ign gazebo 6) + ROS 2 Humble simulation of the VIP indoor blimp: the blimp model, a
competition-style arena, swappable sensor stacks, a flight controller, state estimation, and a SLAM
benchmark with scoring against ground truth.

> **Status (2026-11-30).** Run on the lab laptop: the arena, the full sensor stack, the waypoint
> controller and the headless demo (`scripts/demo.sh`). **Not yet run:** the EKF, the SLAM methods,
> AprilTag localization and the benchmark script. The scoring script was only checked on synthetic
> trajectories. Section 11 lists what is guessed rather than measured.

**Contents**
1. [Repository map](#1-repository-map)
2. [Blimp model](#2-blimp-model)
3. [Sensor stacks](#3-sensor-stacks)
4. [Arena and scenarios](#4-arena-and-scenarios)
5. [Running the simulation](#5-running-the-simulation)
6. [Sensor helper nodes](#6-sensor-helper-nodes)
7. [Flight controller](#7-flight-controller)
8. [State estimation (EKF)](#8-state-estimation-ekf)
9. [SLAM methods and benchmark](#9-slam-methods-and-benchmark)
10. [Testing and evaluation tools](#10-testing-and-evaluation-tools)
11. [Assumptions, guesses and known issues](#11-assumptions-guesses-and-known-issues)

---

## 1. Repository map

| Path | What it is |
|---|---|
| `models/blimp/model.sdf` | the original hand-written blimp (used by the original test room) |
| `models/arena_assets/` | arena textures: AprilTags, posters, floor, wall (made by `scripts/gen_textures.py`) |
| `models/demo_cameras/` | two fixed "spectator" cameras, spawned only by the demo |
| `worlds/blimp_test.sdf` | the original small test room |
| `config/scenarios/*.yaml` | scenarios: arena settings + which blimps, where, with which sensor stack |
| `config/sensor_stacks/*.yaml` | sensor stacks: which sensors, where they are mounted, their mass |
| `config/slam/` | SLAM method list (`methods.yaml`) and method configs |
| `config/bridge.yaml` | ROS–Gazebo topic bridge for the original test room |
| `launch/blimp_sim.launch.py` | original launch: test room + original blimp |
| `launch/scenario.launch.py` | generates a scenario and launches it (world, bridge, TFs, helper nodes, EKF) |
| `launch/slam.launch.py` | starts one SLAM / localization method against a running scenario |
| `scripts/build_scenario.py` | the generator: scenario YAML → world SDF + ROS configs |
| `scripts/*.py`, `scripts/*.sh` | helper nodes, flight controller, recording, scoring, demo, benchmark (sections 6–10) |
| `docs/SLAM_COMPARISON.md` | the SLAM test plan and how to pick a method |
| `generated/`, `results/`, `demo_out/` | outputs (git-ignored) |

Everything in the scene is built for this project from Gazebo's primitive shapes (boxes, cylinders,
spheres) plus generated textures. No models are downloaded from Gazebo Fuel.

---

## 2. Blimp model

The original model is `models/blimp/model.sdf`. The arena scenarios build their own copy of the same
design in `build_scenario.py` (`blimp_model()`); differences are in [2.5](#25-generated-blimp-arena-scenarios).

### 2.1 Structure

| Link | Shape | Mass | Position (relative to hull centre) |
|---|---|---|---|
| `hull` | cylinder collision r = 0.30 m, L = 1.00 m; nose/tail spheres and tail fins are visual only | 0.303 kg (envelope + helium) | origin (= `base_link`) |
| `gondola` | box 0.12 × 0.08 × 0.05 m, fixed joint to hull; carries all sensors | 0.040 kg | z = −0.36 m |
| `left_prop`, `right_prop` | forward thrusters, revolute joint, axis +x | 2 g each | y = ±0.27 m, z = −0.36 m |
| `vert_prop` | vertical thruster, axis +z | 2 g | x = −0.10 m, z = −0.40 m |

Hull inertia treats it as a solid cylinder: Ixx = ½mr² = 0.0136, Iyy = Izz = m(3r² + L²)/12 = 0.0321 kg·m².

### 2.2 Physics (one Gazebo system each)

| Effect | Gazebo system | Settings |
|---|---|---|
| Lift | `Buoyancy` (in the world file) | uniform fluid density 1.225 kg/m³ (air). Only collision shapes count: hull cylinder + gondola box |
| Thrust | `Thruster`, one per prop | command in newtons on `/model/<name>/joint/<joint>/cmd_thrust`; limit ±0.5 N; thrust coefficient 0.004, prop diameter 0.1 m |
| Air drag | `Hydrodynamics` (the underwater plugin, given air density) | linear + quadratic damping per axis, added mass = 0 (table below) |
| Ground truth | `OdometryPublisher` | true pose and velocity at 50 Hz, for evaluation and for the demo controller only |

Damping coefficients on the hull (force = linear·v + quadratic·v·|v|):

| Axis | Linear | Quadratic |
|---|---|---|
| surge x (`xU`, `xUabsU`) | −0.05 | −0.15 |
| sway y (`yV`, `yVabsV`) | −0.10 | −0.40 |
| heave z (`zW`, `zWabsW`) | −0.10 | −0.40 |
| roll (`kP`, `kPabsP`) | −0.005 | −0.005 |
| pitch (`mQ`, `mQabsQ`) | −0.01 | −0.02 |
| yaw (`nR`, `nRabsR`) | −0.01 | −0.02 |

### 2.3 Mass budget (original model)

| | kg |
|---|---|
| Displaced air: hull cylinder 0.2827 m³ + gondola 0.00048 m³, × 1.225 | 0.3469 |
| Model mass: hull 0.303 + gondola 0.040 + 3 props × 0.002 | 0.3490 |
| **Net** | **≈ −0.002** (slightly heavy, ≈ 0.02 N down) |

The vertical thruster holds altitude against this ≈ 0.02 N (the "trim" thrust).

### 2.4 Control and stability

- **Yaw:** differential left/right thrust (right > left turns left, +z). There are no control surfaces.
- **Altitude:** vertical thruster.
- **Roll/pitch:** not actuated. The centre of mass is below the centre of buoyancy (the gondola hangs
  low), which gives a righting moment.
- **Side effect:** the forward props are 0.36 m below the hull centre, so forward thrust also pitches
  the nose up.

### 2.5 Generated blimp (arena scenarios)

`build_scenario.py` rebuilds the same layout, thrusters and damping, with these changes:

- **Hull scaled to the payload.** For scale factor s: radius and length × s, envelope mass × s² (surface),
  helium mass × s³ (volume, helium at 0.1786 kg/m³), lift × s³. When the stack sets `auto_scale: true`,
  a bisection search finds the s that gives the target net mass (default −2 g).
- **Sensor masses counted.** Gondola mass = `gondola_base_mass` from the stack (25 g in `full_stack`) +
  each sensor's mass.
- **Mount points scale with the hull**; the gondola sits at z = −(r + 0.06). Prop positions stay at
  y = ±0.27 m.
- **Several blimps per world:** each model, topic and TF frame is prefixed with the agent's name; the fin
  and a band around the hull take the team colour.

### 2.6 Sensors on the original model (all on the gondola)

| Sensor | Gazebo type | Rate | Notes |
|---|---|---|---|
| IMU | `imu` | 200 Hz | gyro noise 0.002 rad/s, accel noise 0.02 m/s² |
| Front camera | `camera` | 30 Hz | 640×480, 80° FOV |
| Down camera | `camera` | 30 Hz | 160×160 grayscale, 42° FOV: stand-in for an optical-flow sensor |
| Down rangefinder | `gpu_lidar`, 1 beam | 50 Hz | 0.04–4 m |
| 3D lidar | `gpu_lidar` | 10 Hz | 16 channels × 900 samples, ±15°, 30 m |

The original 40 g gondola mass does not include these sensors; a real 16-channel 3D lidar alone weighs
250 g or more.

---

## 3. Sensor stacks

A sensor stack (`config/sensor_stacks/<name>.yaml`) lists the sensors on one blimp: type, mount point,
pose relative to the mount `[x y z roll pitch yaw]` (m, rad), settings and mass. Any field left out
takes its default from `SENSOR_DEFAULTS` in `build_scenario.py`. Downward-looking sensors use
pitch = +1.5708.

### 3.1 Sensor types

| Type | Simulated with | Defaults | ROS topic(s) |
|---|---|---|---|
| `imu` | Gazebo IMU | 200 Hz, gyro 0.002 rad/s, accel 0.02 m/s², optional bias random walk, 1 g | `/<agent>/imu` |
| `camera` | Gazebo camera | 30 Hz, 640×480, 80°, 3 g | `/<agent>/<name>/image_raw`, `.../camera_info` |
| `stereo_camera` | two Gazebo cameras + `camera_info_fix.py` | 20 Hz, 640×400, 90°, 6 cm baseline, 15 g | `/<agent>/<name>/{left,right}/{image_raw,camera_info}` |
| `optical_flow` | 64×64 grayscale down camera + `optical_flow_node.py` | 60 Hz, 42° FOV, 2 g | `/<agent>/flow/twist` |
| `tof` | `gpu_lidar` with `zones` beams | 50 Hz, 27° FOV, 0.04–4 m, 2 g | `/<agent>/<name>` (LaserScan) |
| `lidar_2d` | `gpu_lidar`, one ring | 10 Hz, 450 samples, 360°, 0.1–12 m, 42 g | `/<agent>/<name>` (LaserScan) |
| `lidar_3d` | `gpu_lidar`, several rings | 10 Hz, 16 × 900, 30° vertical, 0.3–30 m | `/<agent>/<name>/points` |
| `barometer` | Gazebo air pressure | 50 Hz, 1 Pa noise (≈ 8 cm), 1 g | `/<agent>/<name>` (FluidPressure) |

Mount points: `hull` (centre = `base_link`), `hull_nose`, `hull_tail`, `hull_top`, `hull_bottom`,
`gondola`, `gondola_front`, `gondola_bottom`.

### 3.2 The proposed stack: `full_stack`

| Sensor | Real part it stands in for | Mount | Notes |
|---|---|---|---|
| IMU | — | gondola | 200 Hz, with gyro and accel bias random walk |
| Stereo camera | — | gondola front | 6 cm baseline, 640×400 at 20 Hz, **pitched 20° down**: level cameras saw the hull underside in the top third of the image |
| 2D lidar | LD06 / LD19 class | under the gondola | 450 points, 12 m, 10 Hz, 42 g; mounted below the vertical prop and prop arm so the scan plane is clear |
| ToF (down) | VL53L1X class | gondola bottom | single zone, 27°, 4 m, 50 Hz |
| Barometer | BMP390 class | gondola | 50 Hz, 1 Pa noise |
| Optical flow | PMW3901 class | gondola bottom | 64×64 camera + node; uses the down ToF for height and the IMU gyro to remove rotation |

Sensor masses are rough figures for small breakout boards; replace them with weighed values.

### 3.3 Variants and their mass cost

Variants `extend` another stack and only list what they `modify`, `add` or `remove`. Numbers below are
the generator's report for each stack on the ego blimp.

| Stack | Change | Sensors | Hull scale | Total mass |
|---|---|---|---|---|
| `baseline` | the original model's sensors, no auto-scaling | 15 g | 1.000 | 349 g |
| `minimal` | IMU + low-res front camera (teammates) | 4 g | 0.970 | 319 g |
| `vision_only` | `full_stack` without the lidar | 21 g | 1.015 | 365 g |
| **`full_stack`** | **the proposed stack** | **63 g** | **1.106** | **471 g** |
| `full_stack_lidar_gondola` | lidar level with the gondola (prop arm in the scan plane) | 63 g | 1.106 | 471 g |
| `full_stack_wide_baseline` | 12 cm stereo baseline | 66 g | 1.112 | 478 g |
| `full_stack_stereo_nose` | stereo on the hull nose, level | 66 g | 1.112 | 478 g |
| `full_stack_multizone_tof` | adds a forward 8×8 multizone ToF | 66 g | 1.112 | 478 g |
| `full_stack_lidar_top` | lidar on top of the hull (+8 g mast and cable) | 71 g | 1.121 | 490 g |

The lidar is the expensive part: dropping it (`vision_only`) shrinks the hull from 1.106 to 1.015.
Opponents use stack `none` (no sensors, auto-scaled to stay neutral).

---

## 4. Arena and scenarios

### 4.1 Scenario files

A scenario (`config/scenarios/<name>.yaml`) sets the world type (`arena` or the original
`blimp_test` room), the arena options, and the agents: name, role (`ego`, `teammate`, `opponent`), team,
sensor stack and start pose `[x y z yaw]`. `arena_1v1.yaml` writes out every arena option with comments.

| Scenario | World | Agents |
|---|---|---|
| `arena_solo` | arena, defaults | ego with `full_stack` (the standard benchmark scenario) |
| `arena_1v1` | arena, every option written out | ego + one scripted opponent |
| `arena_2v2` | arena, defaults | ego + teammate (`minimal`) vs two opponents (no sensors) |
| `test_room_full_stack` | original test room | ego with `full_stack`, for a quick sensor check |

### 4.2 Arena geometry (defaults)

The size is a **guess**: set `length`, `width` and `wall_height` to the real venue.

| Element | Default |
|---|---|
| Floor and walls | 20 × 12 m floor (x × y, centred on the origin), 6 m walls, no ceiling. Textured floor tiles (2.5 m, random rotation), court lines and a centre circle |
| Goals | 3 per end: circle, square, triangle hoops on poles; 1 m openings at heights 2.5 / 3.5 / 3.0 m, at y = −3 / 0 / +3, 1.5 m in from the end walls. The +x goals are blue, the −x goals red: each team defends the end it spawns on |
| Balls | 4 green + 4 purple, r = 0.12 m, neutrally buoyant with damping, at heights 1.0–3.5 m, kept 3 m from the end walls and 2 m from blimp spawn points |
| AprilTags | 20 real tag36h11 markers on the walls (ids from 0), 0.6 m panels (black border 0.47 m), every 3 m, alternating at 1.4 m and 2.6 m height |
| Posters | textured panels between the tags, 1.2 m, at 2.0 m height: features for visual SLAM |
| Pillars | 2 textured columns, r = 0.25 m, at (−4, 4) and (4, −4) |
| Lighting | sun plus ceiling lamps (5 lights) |
| Physics | 4 ms step, real-time factor 1 |

Tag heights match the flight altitude (≈ 2 m): the 20°-down stereo camera misses tags much above 2.6 m.
If `apriltag_ros` detects nothing, set `tag_mirror: true` (Gazebo may flip the texture).

### 4.3 Textures (`scripts/gen_textures.py`, run once; outputs are committed)

| File | What |
|---|---|
| `tag36h11_<id>.png` | real AprilTag 36h11 markers drawn with OpenCV's ArUco module, with a white quiet zone; detectable by `apriltag_ros` |
| `tag36h11_<id>_m.png` | mirrored copies, used when `tag_mirror: true` |
| `poster_<k>.jpg` | random high-contrast shapes (features for stereo / visual SLAM; they depict nothing) |
| `floor_<k>.jpg` | multi-scale speckle "gym floor", so the optical-flow camera has texture |
| `wall.jpg` | low-contrast concrete-like wall |

### 4.4 What the generator writes (`generated/<scenario>[__<stack>]/`)

| File | Contents |
|---|---|
| `world.sdf` | the arena (or test room) with every blimp inlined as its own model |
| `bridge.yaml` | ROS–Gazebo topic bridge for all agents, plus `/clock` and `/sim/dynamic_poses` |
| `static_tf.yaml` | `<agent>/base_link` → every sensor frame, including camera optical frames |
| `scenario_info.yaml` | arena size, agents, trim thrust, mass budget, expected topics |
| `landmarks.yaml` | true position of every AprilTag, goal and pillar (for localization and checking) |
| `ekf_<agent>.yaml` | robot_localization config matching that agent's sensors |
| `<agent>_camchain.yaml`, `<agent>_imu.yaml` | Kalibr-format stereo + IMU calibration (for OpenVINS, ORB-SLAM3, VINS) |

It also prints the mass budget for each blimp. It needs only PyYAML, so it runs without Gazebo:

```bash
python3 scripts/build_scenario.py arena_1v1
python3 scripts/build_scenario.py arena_solo --ego-stack vision_only
```

---

## 5. Running the simulation

All of this runs on the lab machine (Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress), not on a Mac.

### 5.1 Scenario launch

```bash
ros2 launch launch/scenario.launch.py scenario:=arena_1v1
ros2 launch launch/scenario.launch.py scenario:=arena_solo ego_stack:=full_stack_lidar_top headless:=true
```

| Argument | Values | Default |
|---|---|---|
| `scenario` | a name in `config/scenarios/` or a YAML path | `arena_solo` |
| `ego_stack` | override the ego's sensor stack | as in the scenario |
| `headless` | `true` = no Gazebo GUI (still renders cameras; needs a GPU with EGL) | `false` |
| `odom_source` | `ekf` = robot_localization odometry; `gt` = ground truth as odometry; `none` = the SLAM method provides it | `ekf` |
| `others` | non-ego blimps: `patrol`, `hover`, `idle` | `patrol` |
| `flow_compare` | log optical flow vs ground truth every 5 s | `false` |

It generates the scenario, then starts Gazebo, the bridge, the static TFs, the helper nodes
(section 6), the EKF or ground-truth odometry, and a flight controller for each non-ego blimp. The ego
blimp does not move until something sends it thrust (for example `waypoint_flight.py`).

### 5.2 Headless demo (works over SSH)

```bash
bash scripts/demo.sh                          # arena_solo, 150 sim-seconds, rounded laps
bash scripts/demo.sh arena_1v1 120 track      # with an opponent
HEADLESS=false bash scripts/demo.sh           # also open the Gazebo GUI (needs a display)
```

Runs the scenario headless, spawns two spectator cameras, flies the ego blimp and records
(`scripts/demo_capture.py`) into `demo_out/<stamp>_<scenario>/`:

| File | Shows |
|---|---|
| `summary.png` | the four pictures below in one image |
| `overview.mp4`, `topdown.mp4` | the spectator cameras |
| `onboard.mp4` | the left stereo camera with the flow camera inset |
| `scan_map.png` | every 2D lidar scan placed with the true pose (no SLAM) |
| `altitude.png` | height from ground truth vs ToF vs barometer |
| `sensors.txt` | message count and rate per sensor |

It prints the `scp` line to copy the folder to a laptop. Measured on the lab laptop: 150 sim-seconds in
about 162 s; stereo 19 Hz, lidar 10 Hz, ToF and barometer 50 Hz, flow camera 62 Hz.

### 5.3 Live demo (at the lab machine's screen)

```bash
bash scripts/live_demo.sh                 # arena_solo, rounded laps until you stop it
bash scripts/live_demo.sh arena_1v1       # with an opponent blimp patrolling
```

Opens the Gazebo window (arena + blimp) and RViz (`config/live_demo.rviz`): the flight path, sensor
frames, 2D lidar scan, down ToF, stereo camera and optical-flow camera. It runs the scenario with
`odom_source:=gt` so RViz can place the sensors, and flies until you close RViz or press Ctrl-C. Needs a
desktop session; over SSH use `demo.sh`. Logs go to `demo_out/live_<stamp>_<scenario>/`.

### 5.4 Original setup

`launch/blimp_sim.launch.py` (or `scripts/run_sim.sh [headless]`) runs the original test room with the
original model and `config/bridge.yaml`, unchanged apart from the camera topic fix
([section 11](#113-fixed-bugs-worth-knowing-about)).

---

## 6. Sensor helper nodes

Started by `scenario.launch.py` for each blimp that has the matching sensors.

| Node | Input → output | How it works |
|---|---|---|
| `optical_flow_node.py` | flow camera + gyro + down ToF → `/<agent>/flow/twist` (vx, vy in `base_link`) | phase correlation between frames gives pixel shift → angular flow; subtract the gyro rotation; × height = m/s. Also publishes raw flow and a quality value on `<twist>_raw`. `compare_gt:=true` logs RMSE and correlation vs ground truth |
| `altitude_node.py` | barometer, down ToF, IMU → `/<agent>/altitude/baro`, `/<agent>/altitude/tof` (z only) | ToF: range × cos(tilt) − mount offset. Barometer: relative altitude from the first 50 readings, anchored to the first ToF height |
| `static_tf_node.py` | `static_tf.yaml` → `/tf_static` | publishes base_link → sensor frames |
| `camera_info_fix.py` | right camera_info → corrected camera_info | Gazebo leaves the stereo baseline term Tx = 0; this sets Tx = −fx·baseline so stereo nodes see the baseline |
| `odom_to_tf.py` | `/<agent>/odom_gt` → TF `odom → base_link` | used for `odom_source:=gt` |

Note the ToF measures height above whatever is below: in the demo it dipped to ≈ 0.4 m when the blimp
passed over a ball. The EKF config has a rejection threshold for this.

---

## 7. Flight controller

`scripts/waypoint_flight.py` flies a blimp through waypoints using **ground-truth** pose, on purpose: every
SLAM method then sees exactly the same trajectory, and the estimator under test is only observed.

```bash
python3 scripts/waypoint_flight.py --ros-args -p use_sim_time:=true \
    -p info_file:=generated/arena_solo/scenario_info.yaml -p agent:=blimp -p pattern:=track
```

**Patterns** (sized from the arena in `scenario_info.yaml`; turns stay `margin_x` = 3.5 m from the end
walls and `margin` = 3.0 m from the side walls, clear of goals and pillars):

| Pattern | Path |
|---|---|
| `track` | rounded laps: two straights joined by half circles, repeats until `timeout`. Demo default |
| `loop` | 2 laps of a rectangle |
| `loop3d` | rectangle lap with altitude changing between 1.5 and 3.5 m |
| `lawnmower` | rows along x covering the arena |
| `figure8` | two circles through the centre |
| `spin` | hover and yaw 2 turns each way (hard case for visual odometry) |
| `patrol` | back and forth between own half and centre forever (opponents) |
| `hover` | hold the spawn pose |

**Control law:**
- **Heading:** line-of-sight guidance aims at a point 1.5 m ahead on the current segment;
  yaw command = 0.05·heading error − 0.08·yaw rate (N per side, capped at ±0.04).
- **Speed:** cruise 0.45 m/s, slowing towards 0.12 m/s for turns of 60° or more and to a stop at the last
  waypoint. Thrust = drag feed-forward + 0.12·speed error; negative thrust brakes.
- **Waypoints** count as reached within 0.6 m, or once the blimp is past them along the path.
- **Altitude:** trim thrust + PID on height error.

The gains were tuned in a simple 2D model of the blimp (mass, inertia, damping and prop arm from the SDF),
which reproduced the lab runs closely. In that model, `track` stays ≥ 0.2 m clear of every obstacle
with drag ×0.5 to ×2, 0.5 s thrust lag and 2× yaw inertia. `lawnmower` and `figure8` pass close to a
pillar there.

---

## 8. State estimation (EKF)

With `odom_source:=ekf`, robot_localization's `ekf_node` runs per blimp with the generated
`ekf_<agent>.yaml` and publishes TF `<agent>/odom → <agent>/base_link`. For `full_stack` it fuses:

| Input | Topic | Fused fields |
|---|---|---|
| IMU | `/blimp/imu` | roll, pitch (absolute); roll, pitch and yaw rates. Not yaw: there is no magnetometer |
| Optical flow | `/blimp/flow/twist` | vx, vy (rejection threshold 5) |
| Barometer | `/blimp/altitude/baro` | z |
| Down ToF | `/blimp/altitude/tof` | z (rejection threshold 3, for balls and goals underneath) |

3D mode, 30 Hz. x, y and yaw are integrated from velocities only, so they drift without bound: this is
the dead-reckoning baseline every SLAM method must beat. The filter starts at the spawn pose
(`initial_state`), so `<agent>/odom` coincides with the world frame. **Not yet run.**

**Demo it live** (Gazebo + RViz with the EKF path in blue and the true path in orange; the lidar is drawn at
the EKF pose, so the walls smear as it drifts; the terminal prints the error every 5 s via
`scripts/ekf_error_monitor.py`):

```bash
bash scripts/live_demo.sh arena_solo track ekf
```

**Score it** (headless, ~4 min): record a run, then score it **without alignment**: the EKF starts at the true
pose, and SE3 alignment would hide part of the drift (on a synthetic drifting run it halved the error).

```bash
TIMEOUT=200 bash scripts/run_benchmark.sh ekf_only arena_solo track
python3 scripts/eval_traj.py results/<run>/gt.tum results/<run>/est.tum --label ekf_only --align none --plot
```

The plot (`traj_none.png`) shows both paths from above and the position error over time.

---

## 9. SLAM methods and benchmark

Full plan and selection criteria: [`docs/SLAM_COMPARISON.md`](SLAM_COMPARISON.md).

### 9.1 Methods (`config/slam/methods.yaml`, started by `launch/slam.launch.py`)

| Method | Uses | Odometry from |
|---|---|---|
| `ekf_only` | IMU, flow, baro, ToF | itself (no map): the baseline |
| `slam_toolbox` | 2D lidar | EKF |
| `cartographer_2d` | 2D lidar, IMU | EKF |
| `cartographer_2d_imu` | 2D lidar, IMU | none |
| `rtabmap_stereo` | stereo, IMU | its own stereo visual odometry |
| `rtabmap_stereo_ekf` | stereo | EKF |
| `rtabmap_stereo_scan` | stereo, 2D lidar | its own visual odometry |
| `rtabmap_scan` | 2D lidar | EKF |
| `apriltag` | one camera, IMU | none: localizes against the known tag positions (`tag_localizer.py`, needs ≥ 2 tags in view) |

Calibration for OpenVINS, ORB-SLAM3 and VINS-Fusion is generated (Kalibr format) but those are not wired
into the launch file.

### 9.2 Benchmark (`scripts/run_benchmark.sh`)

```bash
bash scripts/run_benchmark.sh <methods|all> [scenario] [pattern] [stacks]
bash scripts/run_benchmark.sh all arena_solo loop full_stack,vision_only
python3 scripts/eval_traj.py --table results/summary.csv
```

For each stack × method it launches the scenario headless with the method's odometry source, starts the
method, records ground truth and the estimate, flies the same pattern, scores the run and appends a row to
`results/summary.csv`. `all` skips methods whose sensors the stack lacks. Each run goes to
`results/<stamp>_<scenario>_<stack>_<method>_<pattern>/`. **Not yet run.**

---

## 10. Testing and evaluation tools

### 10.1 Checks

| Tool | Use |
|---|---|
| `scripts/check_env.sh` | checks the lab machine has ROS 2, Gazebo and the bridge |
| `scripts/check_sensors.py <scenario_info.yaml> [seconds]` | measures every expected topic's rate and flags missing or slow ones |
| `scripts/thrust_test.py` | scripted open-loop flight on the original setup: hold, trim, forward, yaw, climb, stop. Logs pose to CSV and sensor rates |
| `scenario.launch.py flow_compare:=true` | optical flow vs ground truth every 5 s: negative correlation means flip an axis |
| `scripts/demo.sh` | end-to-end smoke test with pictures (section 5.2) |

### 10.2 Recording (`scripts/traj_recorder.py`)

Writes `gt.tum` and `est.tum` (TUM format: `t x y z qx qy qz qw`) for any estimator:

| `est_mode` | Reads the estimate from |
|---|---|
| `tf` | TF `map_frame → base_frame`, polled at 20 Hz (any SLAM that publishes TF) |
| `odom` | a `nav_msgs/Odometry` topic |
| `pose` | a `PoseStamped` or `PoseWithCovarianceStamped` topic |

With `cpu_pattern` set (and `psutil` installed) it also logs CPU % and memory of matching processes to
`cpu.csv`.

### 10.3 Scoring (`scripts/eval_traj.py`, numpy only)

```bash
python3 scripts/eval_traj.py gt.tum est.tum --label slam_toolbox --stack full_stack --summary results/summary.csv
python3 scripts/eval_traj.py --table results/summary.csv
```

Estimates are matched to ground truth by timestamp (within 0.05 s), then aligned (`--align se3` by
default; also `sim3`, `yaw`, `none`).

| Metric | Meaning |
|---|---|
| `ate_rmse`, `ate_max` | absolute trajectory error after alignment (m) |
| `rpe_trans`, `rpe_yaw` | relative error over 1 s windows: drift rate, independent of alignment |
| `z_rmse` | height error (barometer / ToF quality) |
| `final_err` | position error at the last estimate |
| `coverage` | fraction of the run that has an estimate (tracking loss) |
| `cpu_mean`, `rss_max` | from `cpu.csv`, if recorded |

SE3 ATE matches what `evo_ape tum gt.tum est.tum -a` reports. Checked on a synthetic trajectory (it
recovered a known 0.7 rad rotation); not yet on simulator output.

---

## 11. Assumptions, guesses and known issues

### 11.1 Guessed, not measured

- **Drag coefficients** (section 2.2): placeholders. Replace with a coast-down test on the real blimp:
  reach steady speed, cut thrust, fit the speed decay (and the same for yaw).
- **Added mass = 0.** A blimp moves roughly its own mass of air with it, so the sim speeds up, stops and
  turns faster than the real blimp. Fortress's added-mass terms can be unstable; try small values.
- **Hull inertia** treats the hull as a solid cylinder; a thin envelope filled with helium is distributed
  differently.
- **Thrusters:** ±0.5 N command limit is likely far above small real props (the controller uses ≈ 0.06 N);
  no motor lag; reverse thrust as strong as forward.
- **Sensor masses** are rough breakout-board figures; **arena size and layout** are invented.

### 11.2 Not modelled

- Air drafts (HVAC), helium leakage, temperature effects on lift.
- Camera motion blur, rolling shutter, auto-exposure, lens distortion: visual methods will look better
  than on hardware.
- Lidar scan skew (a real spinning lidar takes ~0.1 s per scan while the blimp yaws).
- The optical-flow sensor's real internals: the emulator uses phase correlation on a rendered image of a
  generous floor texture.
- Barometer drift and door-slam pressure steps.

### 11.3 Fixed bugs worth knowing about

- **Camera info topic:** Fortress publishes `camera_info` next to the image topic, so image topics end in
  `/image` (e.g. `blimp/front_camera/image`) to get `blimp/front_camera/camera_info`.
- **Goal colours** were set so each team defends the end it spawns on.
- **Flight controller:** the first lab runs circled waypoints and overshot a corner into a goal pole; fixed
  with braking, line-of-sight guidance and the `track` pattern (section 7).
- **ROS parameter handling:** nodes accept `150` for a float parameter and tolerate reading a parameter
  twice.

### 11.4 Observations from the lab runs

- The ToF dipped to ≈ 0.4 m over a ball: altitude estimation must reject readings off objects below.
- An early run showed lidar points scattered across the open floor, most likely floor hits when the blimp
  pitched (forward thrust pitches the nose up). This matters for 2D lidar SLAM and for where the lidar is
  mounted. Not confirmed.
- The barometer is much noisier than the ToF (≈ ±0.2 m vs ≈ ±1 cm).

### 11.5 To check on first use

- `tag_mirror` if `apriltag_ros` detects no tags.
- Optical-flow signs with `flow_compare:=true`.
- RTAB-Map parameter names assume rtabmap_ros 0.21 or newer.
