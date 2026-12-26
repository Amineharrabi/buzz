#!/bin/bash
# agent            run only the PX4 bridge
# fly [args]       run the bridge, vision and the pilot. Ends when the pilot has landed.
# fly-blind [args] the same without cameras, for control tests on simulator truth
# fly-truth [args] vision runs and is measured, but the drone steers by simulator truth. For recordings.
# replay <args>    run visual odometry over a recording
# test             run the C++ unit tests
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/px4_msgs/setup.bash
source /ws/install/setup.bash
export LD_LIBRARY_PATH="/opt/agent/lib:/opt/buzz_vio/lib:/opt/buzz_vio/deps:${LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1

mode="${1:-agent}"
shift || true
case "$mode" in
  agent) exec /opt/agent/bin/MicroXRCEAgent udp4 -p 8888 ;;
  fly|fly-blind|fly-truth)
    /opt/agent/bin/MicroXRCEAgent udp4 -p 8888 >/tmp/agent.log 2>&1 &
    vision=""
    if [ "$mode" != "fly-blind" ]; then
      /ws/install/lib/buzz_onboard/vision_node --ros-args -p "feed:=$([ "$mode" = "fly" ] && echo true || echo false)" &
      vision=$!
    fi
    [ "$mode" = "fly" ] || set -- -p needs_vision:=false "$@"
    # Looks for the dock when the operator is near. Without it the drone lands in front of them.
    /ws/install/lib/buzz_onboard/marker_node &
    # Offers scans and status to the station. The flight does not depend on it.
    /ws/install/lib/buzz_onboard/link_node --ros-args -p record:=/run_out/link.bin &
    link=$!
    started=$(date +%s.%N) before=$(awk '/^usage_usec/ {print $2}' /sys/fs/cgroup/cpu.stat)
    code=0
    /ws/install/lib/buzz_onboard/pilot_node --ros-args "$@" || code=$?
    # What the flight cost, for docs/budgets.md. A process that is gone by now has crashed.
    vision_ticks=0
    [ -z "$vision" ] || vision_ticks=$(awk '{print $14 + $15}' "/proc/$vision/stat" 2>/dev/null || echo -1)
    awk -v before="$before" -v seconds="$(date +%s.%N)" -v started="$started" -v ticks="$vision_ticks" -v hz="$(getconf CLK_TCK)" \
        -v peak="$(cat /sys/fs/cgroup/memory.peak)" '
      /^usage_usec/ {used = $2 - before} /^throttled_usec/ {throttled = $2}
      END {t = seconds - started
           printf "{\"seconds\": %.1f, \"cores\": %.3f, \"vision_cores\": %.3f, \"throttled_s\": %.2f, \"peak_mb\": %.0f}\n",
                  t, used / 1e6 / t, ticks < 0 ? -1 : ticks / hz / t, throttled / 1e6, peak / 1048576}' /sys/fs/cgroup/cpu.stat > /run_out/onboard_usage.json || true
    # What the station does not have yet is still sent. That can take a while, and is not part of the flight.
    kill -TERM "$link" 2>/dev/null && wait "$link" || true
    exit "$code" ;;
  replay) exec /opt/buzz_vio/bin/vio_replay "$@" ;;
  test) exec ctest --test-dir /ws/build/buzz_core --output-on-failure -j4 ;;
  *) exec "$mode" "$@" ;;
esac
