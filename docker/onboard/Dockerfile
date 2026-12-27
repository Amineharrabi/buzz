# Onboard layer: PX4 bridge (DDS agent), PX4 messages, buzz_core and the ROS nodes.
FROM ros:jazzy-ros-base@sha256:72ddfbf080e5aa3f12270626523dbfd8f38a2becb494ef19d40850196bf33adb AS base
SHELL ["/bin/bash", "-c"]

# DDS agent, built against the Fast DDS already in the ROS image instead of a second copy.
FROM base AS agent
ADD https://github.com/eProsima/Micro-XRCE-DDS-Agent/archive/refs/tags/v2.4.3.tar.gz /tmp/agent.tar.gz
RUN source /opt/ros/jazzy/setup.bash && mkdir -p /tmp/agent && tar xzf /tmp/agent.tar.gz -C /tmp/agent --strip-components=1 \
 && cmake -S /tmp/agent -B /tmp/agent/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/agent \
      -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON -DUAGENT_P2P_PROFILE=OFF \
      -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_BUILD_TESTS=OFF \
 && cmake --build /tmp/agent/build -j6 --target install

# PX4 messages: only the ones the onboard layer uses, which keeps the build short.
FROM base AS px4_msgs
ADD https://github.com/PX4/px4_msgs/archive/refs/tags/v1.18.0.tar.gz /tmp/px4_msgs.tar.gz
COPY docker/onboard/px4_msgs.txt /tmp/keep.txt
RUN source /opt/ros/jazzy/setup.bash && mkdir -p /ws/src/px4_msgs && tar xzf /tmp/px4_msgs.tar.gz -C /ws/src/px4_msgs --strip-components=1 \
 && cd /ws/src/px4_msgs && rm -rf srv/*.srv && find msg -name '*.msg' -printf '%f\n' | grep -vxFf /tmp/keep.txt | sed 's|^|msg/|' | xargs rm -f \
 && sed -i '/PX4_SRVS/d; /SRVS_DIR/d' CMakeLists.txt \
 && cd /ws && colcon build --install-base /opt/px4_msgs --merge-install --cmake-args -DBUILD_TESTING=OFF

# Visual-inertial odometry: OKVIS2-X (BSD-3) at a fixed commit, without its neural networks, LiDAR and ROS parts.
FROM base AS okvis
RUN apt-get update && apt-get install -y --no-install-recommends \
      libopencv-dev libgoogle-glog-dev libsuitesparse-dev libeigen3-dev libboost-dev libboost-filesystem-dev \
      libopenblas-serial-dev libgeographiclib-dev \
 && rm -rf /var/lib/apt/lists/*
RUN git config --global url."https://github.com/".insteadOf "git@github.com:" && git config --global advice.detachedHead false \
 && git init -q /okvis/okvis && cd /okvis/okvis && git remote add origin https://github.com/ethz-mrl/OKVIS2-X \
 && git fetch -q --depth 1 origin a255794ae0c758f2f55af0e12cf0089f86e79247 && git checkout -q FETCH_HEAD \
 && git submodule update --init --depth 1 external/ceres-solver external/brisk external/DBoW2 external/opengv supereight2 \
 && git -C supereight2 submodule update --init --depth 1 third_party/srl_projection \
 && rm -rf .git
# Any desktop processor since about 2013. On an ARM module, set this to its own type, for example armv8.2-a.
ARG CPU=x86-64-v3
COPY docker/onboard/okvis/CMakeLists.txt /okvis/
COPY docker/onboard/okvis/FindPCL.cmake docker/onboard/okvis/pcl /okvis/stub/
RUN mkdir -p /okvis/stub/pcl && mv /okvis/stub/io /okvis/stub/point_types.h /okvis/stub/pcl/ \
 && cmake -S /okvis -B /okvis/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
      -DCMAKE_C_FLAGS=-march=${CPU} -DCMAKE_CXX_FLAGS=-march=${CPU} \
      -DBUILD_ROS2=OFF -DUSE_NN=OFF -DUSE_COLIDMAP=OFF -DHAVE_LIBREALSENSE=OFF -DBUILD_APPS=OFF -DBUILD_TESTS=OFF \
 && cmake --build /okvis/build -j6 --target okvis_multisensor_processing

# Our small library in front of OKVIS2-X, plus the replay tool used for tuning.
FROM okvis AS vio
COPY onboard/buzz_vio /okvis/buzz_vio
COPY onboard/buzz_core/include/buzz/gyro_offset.hpp /okvis/buzz_core/include/buzz/
COPY onboard/buzz_core/src/gyro_offset.cpp /okvis/buzz_core/src/
RUN cmake -S /okvis -B /okvis/build -DWITH_BUZZ_VIO=ON -DCMAKE_INSTALL_PREFIX=/opt/buzz_vio > /tmp/configure.log || { cat /tmp/configure.log; exit 1; } \
 && cmake --build /okvis/build -j6 --target buzz_vio vio_replay && cmake --install /okvis/build/buzz_vio --strip \
 && mkdir -p /opt/buzz_vio/share && cp /okvis/okvis/resources/small_voc.yml.gz /opt/buzz_vio/share/
# Take along exactly the libraries it needs and the base image lacks. Installing the packages would add several hundred MB.
RUN --mount=type=bind,from=base,target=/base mkdir -p /opt/buzz_vio/deps \
 && ldd /opt/buzz_vio/lib/libbuzz_vio.so | awk '$3 ~ /^\// {print $3}' | sort -u | while read -r lib; do \
      [ -e "/base$lib" ] || cp -L "$lib" /opt/buzz_vio/deps/; done \
 && du -sh /opt/buzz_vio/deps && ls /opt/buzz_vio/deps

# Simulator side: turns Gazebo's perfect sensors into realistic ones. Not part of the drone.
FROM base AS sensors
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor python3-numpy \
 && rm -rf /var/lib/apt/lists/*
COPY --from=px4_msgs /opt/px4_msgs /opt/px4_msgs
COPY docker/onboard/sensors.sh /sensors.sh
ENV PYTHONPATH=/buzz PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
WORKDIR /buzz
ENTRYPOINT ["bash", "/sensors.sh"]

FROM base AS onboard
RUN apt-get update && apt-get install -y --no-install-recommends protobuf-compiler libprotobuf-dev zlib1g-dev libturbojpeg0-dev ros-jazzy-apriltag && rm -rf /var/lib/apt/lists/*
COPY --from=vio /opt/buzz_vio /opt/buzz_vio
COPY --from=agent /opt/agent /opt/agent
COPY --from=px4_msgs /opt/px4_msgs /opt/px4_msgs
WORKDIR /ws
COPY interfaces src/interfaces
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install --packages-select buzz_msgs
COPY onboard src/onboard
RUN source /opt/ros/jazzy/setup.bash && source /opt/px4_msgs/setup.bash && source install/setup.bash \
 && colcon build --merge-install --packages-select buzz_core buzz_onboard --cmake-args -DCMAKE_BUILD_TYPE=Release
COPY config/vio /opt/buzz_vio/share
COPY docker/onboard/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["bash", "/entrypoint.sh"]
CMD ["agent"]
