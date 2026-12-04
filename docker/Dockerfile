# ROS 2 Humble + the turret's dependencies. Same image on the laptop and the Pi 5.
#
# The image holds NO project code. compose.yaml mounts ros2_ws/ into /ws, and you
# build and run the nodes yourself inside the container. See DOCKER_RUNBOOK.md.
#
# Rebuild only when this file changes:
#   docker compose -f docker/compose.yaml build
FROM ros:humble

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-opencv \
        python3-numpy \
        python3-serial \
        python3-pytest \
        python3-yaml \
        ros-humble-cv-bridge \
        ros-humble-robot-state-publisher \
        ros-humble-launch-testing \
        ros-humble-realsense2-camera \
        usbutils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# Every shell sources ROS, plus the workspace once it has been built.
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc

CMD ["bash"]
