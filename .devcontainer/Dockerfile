# SPARROW traverse planner dev image: Ubuntu 22.04 + ROS 2 Humble + Nav2 + rosbridge + colcon.
# Multi-arch: the ros:humble-ros-base-jammy base publishes amd64 and arm64 (aarch64, Jetson), and every apt
# package below has an arm64 build. No GDAL/rasterio here: preprocessing is offline and stays outside the rover.
# NOT YET BUILT: the authoring machine (macOS) has no Docker. Build with: docker build -f .devcontainer/Dockerfile .
FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build gdb git curl ca-certificates sudo \
      python3-pip python3-colcon-common-extensions python3-rosdep python3-vcstool \
      iproute2 iputils-ping \
      ros-humble-navigation2 ros-humble-nav2-bringup \
      ros-humble-rosbridge-suite \
      ros-humble-tf2-ros ros-humble-nav2-core \
    && rm -rf /var/lib/apt/lists/*

# Non-root user matching a typical host uid so bind-mounted files stay editable.
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m -s /bin/bash $USERNAME \
    && echo "$USERNAME ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME && chmod 0440 /etc/sudoers.d/$USERNAME \
    && echo "source /opt/ros/humble/setup.bash" >> /home/$USERNAME/.bashrc

USER $USERNAME
WORKDIR /workspaces/Sparrow-Traversal
CMD ["bash"]
