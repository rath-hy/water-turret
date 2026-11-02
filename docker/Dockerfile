# Humble dev/test image. Works on a Mac (Docker Desktop) and as the Jetson Nano
# fallback runtime. GUI tools (RViz) aren't included; run RViz on a Linux host.
#
#   docker build -t turret-dev docker/
#   docker run --rm -it -v "$PWD/ros2_ws/src":/ws/src turret-dev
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
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
RUN echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc
CMD ["bash"]
