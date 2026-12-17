# ==============================================================================
# Stage 1: Builder (Compiles ROS 2 C++ packages & installs ONNX Runtime C++ SDK)
# ==============================================================================
FROM ros:jazzy-ros-base AS builder

ENV DEBIAN_FRONTEND=noninteractive
ARG ONNXRUNTIME_VERSION=1.19.2

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    curl \
    libopencv-dev \
    ros-jazzy-cv-bridge \
    ros-jazzy-image-transport \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

# Download architecture-appropriate ONNX Runtime C++ headers & shared libraries
RUN ARCH=$(uname -m) && \
    if [ "$ARCH" = "x86_64" ]; then ORT_ARCH="x64"; \
    elif [ "$ARCH" = "aarch64" ]; then ORT_ARCH="aarch64"; \
    else echo "Unsupported architecture: $ARCH" && exit 1; fi && \
    curl -L "https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRUNTIME_VERSION}/onnxruntime-linux-${ORT_ARCH}-${ONNXRUNTIME_VERSION}.tgz" \
    -o /tmp/onnxruntime.tgz && \
    tar -xzf /tmp/onnxruntime.tgz -C /opt && \
    mv /opt/onnxruntime-linux-${ORT_ARCH}-${ONNXRUNTIME_VERSION} /opt/onnxruntime && \
    rm -f /tmp/onnxruntime.tgz

WORKDIR /opt/ros2_ws
COPY . src/

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release

# ==============================================================================
# Stage 2: Runtime (Lean production & CI verification image)
# ==============================================================================
FROM ros:jazzy-ros-base AS runtime

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    libopencv-core406t64 \
    libopencv-imgproc406t64 \
    ros-jazzy-cv-bridge \
    ros-jazzy-image-transport \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-tf2-ros \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-launch-testing-ament-cmake \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /opt/onnxruntime /opt/onnxruntime
COPY --from=builder /opt/ros2_ws/install /opt/ros2_ws/install

ENV LD_LIBRARY_PATH="/opt/onnxruntime/lib:${LD_LIBRARY_PATH}"

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /opt/ros2_ws/install/setup.bash" >> /root/.bashrc

WORKDIR /opt/ros2_ws
CMD ["bash"]
