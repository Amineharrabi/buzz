#!/bin/bash
# sim                 generate the world and drone, then run PX4 and Gazebo
# test                run the Python unit tests
# bench <mode> [s]    measure camera rendering speed (cpu, gpu-egl, gpu-glx), or bench probe
set -eo pipefail
gen=/tmp/buzz
mode="${1:-sim}"
shift || true
case "$mode" in
  test) cd /buzz && exec python3 -m pytest -q -p no:cacheprovider tests/unit "$@" ;;
  bench)
    render_mode="${1:?bench needs a mode}"
    [ "$render_mode" != "probe" ] || exec bash /buzz/sim/bench/gl_probe.sh
    python3 -m sim.bench.render_world "$gen/bench"
    exec python3 -m sim.bench.render_bench "$gen/bench/render_bench.sdf" --mode "$render_mode" --seconds "${2:-10}" --save /run_out ;;
  sim)
    airframe="${BUZZ_AIRFRAME:-buzz_100}"
    model="$airframe"
    [ "${BUZZ_CAMERAS:-1}" = "1" ] || model="${airframe}_blind"
    step="${BUZZ_STEP_S:-0.004}"
    imu_hz=$(python3 -c "print(round(1/$step))")
    python3 -m sim.worldgen.empty_room "$gen/worlds" --step "$step"
    python3 -m sim.airframes.generate "/buzz/config/airframes/$airframe.toml" \
      --models "$gen/models" --airframes "$gen/airframes" --imu-hz "$imu_hz"
    cp "$gen"/airframes/* /opt/px4-gazebo/etc/init.d-posix/airframes/
    export PX4_GZ_MODELS="$gen/models" PX4_GZ_WORLDS="$gen/worlds" PX4_GZ_WORLD=empty_room
    export PX4_SIM_MODEL="gz_$model" PX4_GZ_NO_FOLLOW=1 HEADLESS=1
    export GZ_SIM_RESOURCE_PATH="$gen/models:$gen/worlds:$GZ_SIM_RESOURCE_PATH"
    if [ "${BUZZ_CAMERAS:-1}" = "1" ]; then
      # PX4's launcher has no option for screenless rendering, but it passes this value on as arguments.
      export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
      # Gazebo renders a camera only while something listens. Real consumers replace these in M2.
      for topic in /drone/stereo/left /drone/stereo/right /drone/tof; do
        gz topic -e -t "$topic" >/dev/null 2>&1 &
      done
    fi
    if [ -n "${BUZZ_RUN_DIR:-}" ]; then
      python3 -m sim.truth.recorder "/model/${model}_0/odometry" "$BUZZ_RUN_DIR/truth.csv" &
    fi
    exec /opt/px4-gazebo/bin/px4 -d ;;
  *) exec "$mode" "$@" ;;
esac
