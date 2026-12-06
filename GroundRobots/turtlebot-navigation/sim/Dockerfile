# ROS 2 Jazzy + foxglove_bridge + slam_toolbox for the fake Kobuki simulator.
# The ros:jazzy image is multi-arch, so this builds natively on Apple Silicon (arm64)
# and on Intel/Linux (amd64).
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-slam-toolbox \
        ros-jazzy-tf2-ros \
        python3-yaml \
        python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# The repo's turtlebot-navigation folder is mounted here by run.sh, so code edits on
# the Mac show up in the container without a rebuild.
WORKDIR /nav
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
EXPOSE 8765
CMD ["bash", "/nav/sim/start.sh"]
