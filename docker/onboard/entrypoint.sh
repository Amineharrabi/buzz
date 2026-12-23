#!/bin/bash
# agent            run only the PX4 bridge
# hover [args]     run the bridge and fly the hover mission
# test             run the C++ unit tests
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/px4_msgs/setup.bash
source /ws/install/setup.bash
export LD_LIBRARY_PATH="/opt/agent/lib:${LD_LIBRARY_PATH}"

mode="${1:-agent}"
shift || true
case "$mode" in
  agent) exec /opt/agent/bin/MicroXRCEAgent udp4 -p 8888 ;;
  hover)
    /opt/agent/bin/MicroXRCEAgent udp4 -p 8888 >/tmp/agent.log 2>&1 &
    exec ros2 run buzz_onboard hover_node --ros-args "$@" ;;
  test) exec ctest --test-dir /ws/build/buzz_core --output-on-failure -j4 ;;
  *) exec "$mode" "$@" ;;
esac
