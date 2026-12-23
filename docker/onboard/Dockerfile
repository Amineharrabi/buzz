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

FROM base
COPY --from=agent /opt/agent /opt/agent
COPY --from=px4_msgs /opt/px4_msgs /opt/px4_msgs
WORKDIR /ws
COPY interfaces src/interfaces
RUN source /opt/ros/jazzy/setup.bash && colcon build --merge-install --packages-select buzz_msgs
COPY onboard src/onboard
RUN source /opt/ros/jazzy/setup.bash && source /opt/px4_msgs/setup.bash && source install/setup.bash \
 && colcon build --merge-install --packages-select buzz_core buzz_onboard --cmake-args -DCMAKE_BUILD_TYPE=Release
COPY docker/onboard/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["bash", "/entrypoint.sh"]
CMD ["agent"]
