# Project 003: ROS2 Perception Pipeline

Diagnostic RGB-D localization integrated with ROS2 Jazzy (Ubuntu 24.04 / WSL2). This learning project reuses the pinned Level 2 geometry implementation and uses Python, C++17, Eigen, TF2, Rosbag2 and RViz2. It does **not** authorize grasping or command hardware.

## Architecture

```mermaid
flowchart LR
  S[Four input topics] --> A[Exact RGB-D sync and watchdog]
  A --> B[Python freshness gate and Level 2 localization]
  B --> C[C++ TF2 and Eigen transform]
  A --> V[Diagnostic visualizer]
  C --> V
  V --> R[RViz2]
```

Inputs are `/l3/rgb`, `/l3/depth`, `/l3/mask`, `/l3/camera_info`. The synchronizer publishes `/l3/rgbd_frame` and `/l3/stream_health`. The perception and transformer nodes publish `/l3/localization_diagnostic` and `/l3/localization_diagnostic_base`; optional visualization publishes `/l3/candidate_cloud` and `/l3/diagnostic_marker`. Centroids are diagnostic only (`publishable=false`); the candidate cloud is not a grasp pose or filtered cluster.

## Setup

Use ROS2 Jazzy and a compatible Ubuntu 24.04 environment. Install declared package dependencies, including cv_bridge, Eigen, tf2, message_filters, sensor_msgs_py and visualization_msgs, and ROS2 bag CLI with SQLite3 storage. RViz2 and a working graphical session are optional for headless tests. The pinned Level 2 runtime uses commit `5f854126e171dbd9baaa1520577bee73c0f8c3c4` from Project_002_RGBD_Object_Localizer. Keep that repository beside Project_003, or set `L2_ROOT` to its path (the commit must exist locally). From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
bash scripts/prepare_level2_runtime.sh
colcon --log-base "$HOME/ai_lab_project003_colcon/log" build \
  --base-paths ros2_ws/src --build-base "$HOME/ai_lab_project003_colcon/build" \
  --install-base "$HOME/ai_lab_project003_colcon/install"
source "$HOME/ai_lab_project003_colcon/install/local_setup.bash"
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
```

Choose an unused isolated domain; never run the synthetic demo on a robot's live domain. The external-input launch defaults to no synthetic TF and no visualization. Inspect `ros2 launch l3_perception_py pipeline.launch.py --show-args` for options.

## Demo and regression

```bash
# One finite headless cycle (normal / stale / recovery)
python3 scripts/demo_perception.py live --cycles 1 --normal-seconds 2 --stale-seconds 1
# Continuous GUI demo; Ctrl+C is verified (window-close path not separately tested)
python3 scripts/demo_perception.py live --gui
# Record a new synthetic bag, then run both clock profiles headlessly
python3 scripts/demo_perception.py replay
# Or reuse a T17 evidence directory containing input_bag and manifest.json
python3 scripts/demo_perception.py replay --reuse-bag-from /path/to/t17-evidence
```

The live entry uses a bounded observer and isolated child sessions. The signal handler requests stop rather than interrupting cleanup. It checks the five launch child exits and reports unexpected RViz exit codes or escalation as failures. Logs and a shutdown summary are written to a new evidence directory. Replay delegates to T17: it preloads the exact recorded **static** TF payload before sensor playback and uses both wall and bag clocks. It deliberately changes static TF delivery order, does not edit the original bag, and is a finite headless regression, not an arbitrary-bag or dynamic-TF GUI player. Replay explicitly sets `sync_use_sim_time:=false` while perception and C++ TF use the selected wall or bag clock. The launch argument defaults to inheriting `use_sim_time`. Synchronization compares original header stamps and its watchdog uses steady time. T17 checks all 24 sensor messages, exact stamps, synchronizer counters, five complete outputs at each stage, and unchanged bag hashes. The observed replay delivery failure was mitigated by clock isolation; the underlying executor/RMW/DDS cause is not established.

```bash
# Each test gets its own new evidence directory; do not run them concurrently in one domain.
python3 tests/test_r6_launch_live.py --evidence "$(mktemp -d)"
python3 tests/test_r6_visualization_live.py --evidence "$(mktemp -d)"
python3 tests/test_r6_delivery_live.py --evidence "$(mktemp -d)"
```

T16 verifies typed launch parameters, T17 covers real recording and dual-clock replay, T18 covers XYZ cloud layout, marker and fault clearing, and T19 covers finite execution and requested signal shutdown. Current GitHub CI covers C++ build and math tests; live integration and GUI evidence are local. See `debug_log.md` for historical experiments, including EXP038 TF ordering and EXP039 GUI exit limitations.

## Limits

Synthetic tiny RGB-D samples and fixed calibration only. No real camera, DINO inference, dynamic-TF replay, motion planning, robot control, hard real-time or safety certification. GUI behavior requires actual human observation. The source is a learning implementation, not a production robotics stack.

### Shutdown evidence boundary
The formal GUI Ctrl+C run and T19 passed without Launch signal escalation. The final T18 regression completed its functional checks and all five children exited cleanly, but Launch needed a SIGTERM fallback for coordinate_transformer_cpp-3, diagnostic_visualizer-4, perception_node-2, rgbd_synchronizer-1, static_transform_publisher-5. This is a recorded lifecycle limitation, not evidence of direct SIGINT shutdown for every test.
