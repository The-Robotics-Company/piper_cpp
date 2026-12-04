# Headless Jazzy build/test image for local development and CI parity.
FROM ros:jazzy
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config git libsocketcan-dev libgtest-dev can-utils iproute2 \
      python3-colcon-common-extensions python3-pip \
      ros-jazzy-hardware-interface ros-jazzy-controller-manager ros-jazzy-ros2-control-test-assets \
      ros-jazzy-joint-state-broadcaster ros-jazzy-joint-trajectory-controller \
      ros-jazzy-forward-command-controller ros-jazzy-position-controllers \
      ros-jazzy-xacro ros-jazzy-pinocchio ros-jazzy-realtime-tools \
      ros-jazzy-robot-state-publisher liburdfdom-tools \
      ros-jazzy-ros2controlcli ros-jazzy-launch-ros ros-jazzy-ros2launch \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
