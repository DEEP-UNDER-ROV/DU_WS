FROM docker.io/osrf/ros:jazzy-desktop

ARG JOBS=2
SHELL ["/bin/bash", "-c"]
WORKDIR /DU_WS

COPY src src

RUN apt-get update \
 && rosdep update \
 && rosdep install --from-paths src --ignore-src -y --skip-keys "gz-cmake3 gz-sim8" \
 && apt-get install -y git libgsl-dev gstreamer1.0-plugins-ugly python3-pexpect python3-pip \
 && python3 -m pip install --break-system-packages "future>=1.0.0" \
 && ./src/thirdparty/mavros/mavros/scripts/install_geographiclib_datasets.sh \
 && rm -rf /var/lib/apt/lists/*

# ArduPilot reads its version from git, and .git is not copied into the image
RUN cd src/thirdparty/Ardusupri \
 && git init -q \
 && git -c user.name=docker -c user.email=docker@localhost commit -q --allow-empty -m docker \
 && python3 ./waf configure --board sitl --no-submodule-update

RUN source /opt/ros/jazzy/setup.bash \
 && touch src/rov_perception/thirdparty/ORB-SLAM3/COLCON_IGNORE \
 && JOBS=${JOBS} MAKEFLAGS=-j${JOBS} colcon build --executor sequential --cmake-args -DBUILD_PANGOLIN_REALSENSE2=OFF \
 && rm -rf build log

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/jazzy/setup.bash && source /DU_WS/install/setup.bash && exec \"$@\"", "--"]
CMD ["bash"]
