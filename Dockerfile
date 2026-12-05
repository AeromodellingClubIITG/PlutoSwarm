FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# System, Gazebo Harmonic, ROS-Gazebo bridge, vision, and GCS GUI dependencies
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    gcc-multilib \
    g++-multilib \
    cmake \
    git \
    v4l-utils \
    ros-jazzy-ros-gz \
    ros-jazzy-cv-bridge \
    python3-colcon-common-extensions \
    python3-jinja2 \
    python3-matplotlib \
    python3-numpy \
    python3-opencv \
    python3-pyqt5 \
    python3-scipy \
    python3-yaml \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY . /ws

# Build all ROS 2 packages (swarm, control, localization, safety, monitoring, sim)
RUN bash -c "source /opt/ros/jazzy/setup.bash && \
    colcon build --symlink-install --build-base build-symlink --install-base install-symlink"

# Check that the installed ROS overlay exposes the Circle to Line Wave mission.
RUN bash -eo pipefail -c 'source /ws/install-symlink/setup.bash && \
    ros2 run pluto_swarm_planner swarm_mission_node --help | grep -F circle_to_line && \
    python3 -c "from pluto_rc_interface.gcs_config import MISSION_TASKS; assert MISSION_TASKS.get(\"circle_to_line\") == \"Circle to Line Wave\""'

COPY docker/entrypoint.sh /entrypoint.sh
RUN sed -i 's/\r$//' /entrypoint.sh && chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
