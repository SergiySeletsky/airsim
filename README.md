# airsim — autonomous-UAV simulation + VIO lab

A from-scratch simulation lab for autonomous drones built on the **ProjectAirSim**
(iamaisim fork) UE5 simulator, **PX4 SITL**, **ROS 2 Lyrical Luth**, and
**OpenVINS** — running **natively on Ubuntu 26.04** (no containers at runtime).
It launches lockstep SITL experiments, and runs a full **visual-inertial odometry
(VIO)** lane where a drone flies itself over a photoreal world while OpenVINS
estimates its trajectory from the downward camera + IMU.

> Built and validated on a Dell Precision 5560 (RTX A2000 4 GB, hybrid Intel+NVIDIA),
> Ubuntu 26.04 "Resolute", ROS 2 Lyrical. Everything here runs host-native.

## What works

- **SITL lab** — `labctl` brings up sim + PX4 in lockstep and flies an
  arm/takeoff/land smoke test, headless or windowed, with per-run manifests.
- **Multiple worlds** — Blocks, Neighborhood, DynamicCity, LandscapeMountains
  (prebuilt UE 5.2), selectable with `--env`.
- **VIO pipeline (end-to-end)** — sim → Python bridge (camera + IMU + pose over
  ROS 2) → OpenVINS MSCKF → trajectory → `evo` ATE/RPE + a rendered result video.
  The estimator initializes and tracks; **accuracy still needs camera–IMU
  extrinsic / IMU-gravity calibration** (the estimate is coherent but drifts).
- **QGroundControl** autostart in the interactive mode.

See `vio/vio_result.mp4` (and `vio/vio_showcase.html`) for the VIO flight result.

## Layout

| Path | What |
|---|---|
| `labctl` | Unified SITL lab launcher: `up --mode {sitl-batch\|sitl-live} --env NAME`, `down`, `status`, `preflight`. systemd-supervised, per-run manifests. |
| `run_smoke_test.sh` | Lower-level PX4-lockstep arm/takeoff/land smoke test. |
| `smoke_test_px4.py` / `demo_flight.py` | Headless flight clients (asserts / box demo). |
| `ros/` | ProjectAirSim ROS 2 bridge run + topic-verify helpers. |
| `vio/` | The VIO lane — Python bridge, OpenVINS config, orchestration, video generator, result. |
| `vio/py_bridge.py` | **The key piece**: publishes sim DownCamera+IMU+pose to ROS 2 and flies the drone (the shipped C++ bridge hangs at LoadScene; this replaces it). |
| `vio/run_vio_py.sh` / `run_until_success.sh` | End-to-end VIO run (sim+PX4+bridge+OpenVINS+record+evo) with retry. |
| `vio/make_video.py` | Renders a run's rosbag into a camera + trajectory MP4. |
| `vio/openvins_config/` | OpenVINS estimator + kalibr chain configs tuned for the sim. |
| `vio/launch_visual.sh` | Launch the full sim in a visible 3D window and fly the drone. |
| `patches/` | Source patches to ProjectAirSim's ROS bridge and OpenVINS (Lyrical / Ubuntu 26.04 fixes). |

## External dependencies (not vendored here)

These are cloned/installed separately; this repo holds the glue, configs, and patches.

- **ProjectAirSim** — `github.com/iamaisim/ProjectAirSim`. Prebuilt Linux world
  binaries from release v0.2.0 (Blocks/Neighborhood/DynamicCity/LandscapeMountains).
  Python client installed into a `uv` py3.12 venv. Apply `patches/projectairsim-ros-bridge.patch`
  to build the ROS 2 bridge on Lyrical.
- **PX4-Autopilot v1.12.3** — built for SITL **off-host** in a `px4io/px4-dev-simulation-focal`
  container (a 2021 codebase won't compile on GCC 15 / Python 3.14); the native binary runs on-host.
- **ROS 2 Lyrical Luth** — apt-installed natively (official 26.04 binaries).
- **OpenVINS** — the `RikisuT/open_vins_ros2_jazzy` fork (Ceres-2.2 compatible),
  built with `patches/openvins-lyrical-26.04.patch` (ament macro shim, tf2/message_filters
  `.h`→`.hpp`, Boost 1.90, QoS API) and `vio/openvins_config/`.

## Quick start (once deps are in place)

```bash
# SITL smoke test (headless), pick a world
labctl up --mode sitl-batch --env neighborhood

# interactive windowed viewport + QGC
labctl up --mode sitl-live --env blocks-ue5.2

# full VIO lane over a textured world (retries until sim<->PX4 lockstep syncs)
ENVNAME=neighborhood vio/run_until_success.sh
# then render the result video:
airsim-venv/bin/python vio/make_video.py <run_dir>

# watch the full simulation live (windowed 3D + autonomous flight)
ENVNAME=neighborhood vio/launch_visual.sh
```

## Notes learned the hard way

- **Hybrid-GPU windowed present** needs `__NV_PRIME_RENDER_OFFLOAD=1 __VK_LAYER_NV_optimus=NVIDIA_only`
  and must **not** pin `VK_ICD_FILENAMES` (that breaks cross-GPU present); headless is the opposite.
- **PX4 lockstep** intermittently `poll timeout`s under sim load — hence the retry wrapper.
- OpenVINS publishes odometry on **`/odomimu`**, reads camera/IMU topics from the
  **kalibr chain YAMLs**, needs **dynamic init** + **ZUPT off** for smooth sim flight,
  and a **low-altitude, dynamic** trajectory for downward-camera disparity.
