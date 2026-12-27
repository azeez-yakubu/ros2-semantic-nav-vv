# AI Semantic Navigation + Automated V&V (ROS 2 Jazzy / C++)

[![Automated ROS 2 V&V Regression Suite](https://github.com/azeez-yakubu/ros2-semantic-nav-vv/actions/workflows/main.yml/badge.svg)](https://github.com/azeez-yakubu/ros2-semantic-nav-vv/actions)

Production-grade autonomous navigation stack combining real-time C++ AI perception, dynamic Nav2 safety inflation, multi-stage Docker reproducibility, and automated CI/CD Verification & Validation (V&V).

## System Architecture

```mermaid
flowchart TD
    RGB[RGB Camera] --> P[semantic_perception_cpp: C++17 ONNX Runtime]
    LID[2D LiDAR / Depth] --> P
    P -->|/semantic_detections| CM[SemanticCostmapLayer: Nav2 Plugin]
    P -->|/semantic_detections| SS[SemanticSafetySupervisor: E-Stop < 0.50m]
    CM -->|Person: 0.85m Buffer| Nav2[Nav2 Planner & Controller]
    Nav2 -->|/cmd_vel_nav| SS
    SS -->|/cmd_vel| BOT[Mobile Robot / Gazebo]
    CI[GitHub Actions CI: gtest + launch_testing] -.->|Latency < 50ms| P
```


1. **AI Perception Layer (`semantic_perception_cpp`)**:
   - Real-time C++ YOLOv8-nano inference node powered by **ONNX Runtime** (`onnxruntime_cxx_api`).
   - Fuses RGB detections with 2D LiDAR / RGB-D depth telemetry to publish `/semantic_detections` (`SemanticDetections.msg`) with live `inference_latency_ms` metrics.
2. **Navigation & Control Layer (`semantic_nav_control`)**:
   - Custom C++ **Nav2 `Costmap2D` plugin (`SemanticCostmapLayer`)** dynamically adjusting safety inflation radii based on semantic class (`person`: `0.85 m`, `hazard`: `0.55 m`, `obstacle`: `0.35 m`).
   - **`SemanticSafetySupervisor` node** enforcing proportional velocity scaling and immediate zero-velocity emergency stops when a human enters close proximity (`< 0.50 m`).
3. **Automated V&V & CI/CD Layer (`semantic_nav_vv` + `.github/workflows/main.yml`)**:
   - Multi-stage **Docker** environment (`x86_64` for local/CI parity & `aarch64` for NVIDIA Jetson Orin Nano).
   - Automated **`gtest` & `launch_testing`** regression suite executed on every push via GitHub Actions to validate interface contracts, inference latency KPIs (`< 50 ms`), and human-proximity emergency stops.

## Quick Start (ROS 2 Jazzy)

```bash
# Build all packages
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Run automated V&V regression suite
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## Engineering Roadmap

Track upcoming milestones and hardware deployment progress in [ROADMAP.md](ROADMAP.md).
