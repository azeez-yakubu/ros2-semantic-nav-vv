# Engineering Roadmap: AI Semantic Navigation & Automated V&V

## Milestone 1: Core C++17 Architecture & Automated CI/CD V&V (Completed)
- [x] Custom ROS 2 interfaces (`SemanticDetection.msg`, `SemanticDetections.msg`) with live latency KPI tracking
- [x] C++17 `ONNX Runtime` perception node (`semantic_perception_cpp`) fusing RGB & 2D LiDAR telemetry
- [x] Custom Nav2 `Costmap2D` plugin (`SemanticCostmapLayer`) with class-aware safety inflation (`0.85 m` human buffer)
- [x] `SemanticSafetySupervisor` node enforcing proportional velocity scaling & emergency stop (`< 0.50 m`)
- [x] Multi-stage Dockerfiles (`x86_64` workstation/CI + `aarch64` NVIDIA Jetson Orin)
- [x] Automated GitHub Actions CI pipeline running `gtest` & `launch_testing` safety regression checks

## Milestone 2: Nav2 Behavior Tree Recovery & Headless Gazebo Edge-Case Suite (In Progress)
- [ ] Custom Nav2 Behavior Tree XML (`semantic_navigate_w_replanning.xml`) for dynamic human-yield & replanning behaviors
- [ ] CI artifact reporting for latency percentiles (P50 / P95 / P99) and minimum human clearance distance

## Milestone 3: Real-Time YOLOv8-Nano ONNX Model & Sensor Calibration (Next)
- [ ] Export quantized `yolov8n.onnx` (FP16/INT8) benchmarked under `< 30 ms` inference budget
- [ ] Camera-to-LiDAR extrinsic calibration & depth-projection verification node

## Milestone 4: Physical Edge Deployment on Hiwonder JetAuto (Jetson Orin Nano SUPER 8GB — Jan 2027)
- [ ] Deploy `aarch64` Docker container onto NVIDIA Jetson Orin Nano SUPER 8GB
- [ ] Live indoor `slam_toolbox` mapping & autonomous semantic navigation validation on physical AMR hardware
- [ ] Automated headless Gazebo scenario runner testing dynamic crossing pedestrians & narrow corridor clearance
- [ ] CI artifact reporting for latency percentiles (P50 / P95 / P99) and minimum human clearance distance

## Milestone 3: Real-Time YOLOv8-Nano ONNX Model & Sensor Calibration (Next)
- [ ] Export quantized `yolov8n.onnx` (FP16/INT8) benchmarked under `< 30 ms` inference budget
- [ ] Camera-to-LiDAR extrinsic calibration & depth-projection verification node

## Milestone 4: Physical Edge Deployment on Hiwonder JetAuto (Jetson Orin Nano SUPER 8GB — Jan 2027)
- [ ] Deploy `aarch64` Docker container onto NVIDIA Jetson Orin Nano SUPER 8GB
- [ ] Live indoor `slam_toolbox` mapping & autonomous semantic navigation validation on physical AMR hardware
- [ ] Automated headless Gazebo scenario runner testing dynamic crossing pedestrians & narrow corridor clearance
- [ ] CI artifact reporting for latency percentiles (P50 / P95 / P99) and minimum human clearance distance

## Milestone 3: Real-Time YOLOv8-Nano ONNX Model & Sensor Calibration (Next)
- [ ] Export quantized `yolov8n.onnx` (FP16/INT8) benchmarked under `< 30 ms` inference budget
- [ ] Camera-to-LiDAR extrinsic calibration & depth-projection verification node

## Milestone 4: Physical Edge Deployment on Hiwonder JetAuto (Jetson Orin Nano SUPER 8GB — Jan 2027)
- [ ] Deploy `aarch64` Docker container onto NVIDIA Jetson Orin Nano SUPER 8GB
- [ ] Live indoor `slam_toolbox` mapping & autonomous semantic navigation validation on physical AMR hardware
