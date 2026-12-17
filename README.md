# AI Semantic Navigation + Automated V&V (ROS 2 / C++)

Production-grade autonomous navigation stack combining:
- **AI Perception (`semantic_perception_cpp`)**: Real-time YOLOv8-nano C++ inference via ONNX Runtime publishing `/semantic_detections`.
- **Navigation & Control (`semantic_nav_control`)**: Dynamic Nav2 Costmap2D layer & Behavior Tree adjustments based on object class (`person`, `hazard`, `obstacle`).
- **Automated V&V (`semantic_nav_vv`)**: Multi-stage Docker environment + GitHub Actions CI running headless Gazebo regression tests (`launch_testing` & `gtest`).
