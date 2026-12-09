# Development image: ROS 2 Jazzy + Gazebo Harmonic, rendered on the CPU.
#
# Build and run with compose.yaml (see docker/README.md).

# Official multi-arch ROS 2 Jazzy image (Ubuntu 24.04). It runs natively on Apple
# Silicon (arm64); osrf/ros:*-desktop-full images are amd64-only and would need emulation.
FROM ros:jazzy-perception

ENV DEBIAN_FRONTEND=noninteractive

# Fast DDS (ROS 2's default middleware) over local UDP only, without shared memory. With
# shared memory, the bridge publishing the terrain camera's clouds stalled for about 0.3 s
# of real time now and then, and every topic it bridged, /clock included, stopped for
# 4 to 8 s of simulated time (ADR 0013, note of 2026-12-09).
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4

# ros-jazzy-ros-gz pulls in Gazebo Harmonic through the ROS gz-*-vendor packages, so the
# separate packages.osrfoundation.org repository is not needed.
# mesa-utils and xvfb provide software OpenGL and a virtual display for camera sensors.
RUN apt-get update && apt-get install -y --no-install-recommends \
        git \
        tmux \
        vim \
        mesa-utils \
        xvfb \
        ros-jazzy-ros-gz \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-grid-map \
        ros-jazzy-xacro \
        ros-jazzy-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*

# PyTorch (CPU) for running trained policies. It goes into a virtual environment, because
# installing it into the system Python would upgrade setuptools and sympy, which ROS and
# colcon depend on. --system-site-packages keeps rclpy and the other ROS packages visible.
# The version matches the macOS training environment (tools/ml_smoke/environment.yml).
RUN apt-get update && apt-get install -y --no-install-recommends python3-venv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv --system-site-packages /opt/ml \
    && /opt/ml/bin/pip install --no-cache-dir \
        --index-url https://download.pytorch.org/whl/cpu torch==2.14.1 \
    && /opt/ml/bin/python -c "import torch; print('torch', torch.__version__)"

# Fail the build early if the Gazebo CLI is missing. The vendor packages install gz under
# /opt/ros/jazzy/opt, so it is only on PATH after sourcing the ROS setup script.
RUN bash -c "source /opt/ros/jazzy/setup.bash && gz sim --version"

WORKDIR /root/ws

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /root/ws/install/setup.bash ]; then source /root/ws/install/setup.bash; fi" >> /root/.bashrc

CMD ["/bin/bash"]
