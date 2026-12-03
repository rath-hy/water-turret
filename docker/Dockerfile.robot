# Robot runtime image for the Raspberry Pi 5 (also builds on x86 and Apple silicon).
#
# Why Docker: the Pi 5 runs Raspberry Pi OS (Ubuntu 22.04 doesn't support it), but the
# project is on ROS 2 Humble, which is built for Ubuntu 22.04. This image is 22.04
# + Humble + the RealSense driver + our workspace, already built.
#
# Normally used through docker/compose.yaml:
#   docker compose -f docker/compose.yaml build
#   docker compose -f docker/compose.yaml up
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
COPY src /ws/src
RUN . /opt/ros/humble/setup.sh \
 && colcon build --symlink-install --event-handlers console_cohesion+

# Entrypoint: source ROS + our workspace, then run the given command.
RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/humble/setup.bash\nsource /ws/install/setup.bash\nexec "$@"\n' \
        > /entrypoint.sh && chmod +x /entrypoint.sh \
 && echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo 'source /ws/install/setup.bash' >> /root/.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "turret_bringup", "robot.launch.py"]
