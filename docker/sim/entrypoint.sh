#!/bin/bash
# sim                 generate the world and drone, then run PX4 and Gazebo
# test                run the Python unit tests
# worlds <args>       generate damaged buildings into /worlds
# check-worlds <args> load generated worlds in Gazebo
# bench <mode> [s]    measure camera rendering speed (cpu, gpu-egl, gpu-glx), or bench probe
set -eo pipefail
gen=/tmp/buzz
mkdir -p "$gen"
mode="${1:-sim}"
shift || true
case "$mode" in
  test) cd /buzz && exec python3 -m pytest -q -p no:cacheprovider tests/unit "$@" ;;
  worlds) cd /buzz && exec python3 -m sim.worldgen.generate "$@" ;;
  check-worlds) cd /buzz && exec python3 -m sim.worldgen.load_check "$@" ;;
  bench)
    render_mode="${1:?bench needs a mode}"
    [ "$render_mode" != "probe" ] || exec bash /buzz/sim/bench/gl_probe.sh
    python3 -m sim.bench.render_world "$gen/bench"
    exec python3 -m sim.bench.render_bench "$gen/bench/render_bench.sdf" --mode "$render_mode" --seconds "${2:-10}" --save /run_out ;;
  sim)
    airframe="${BUZZ_AIRFRAME:-buzz_100}"
    model="$airframe" truth=/truth/odometry  # PX4 must not see this topic when it flies on vision
    [ "${BUZZ_CAMERAS:-1}" = "1" ] || model="${airframe}_blind"
    step="${BUZZ_STEP_S:-0.004}"
    imu_hz=$(python3 -c "print(round(1/$step))")
    if [ -n "${BUZZ_WORLD:-}" ]; then
      [ "$step" = "0.004" ] || { echo "generated worlds use a 0.004 s step"; exit 1; }
      cp -r "/buzz/sim/worlds/$BUZZ_WORLD" /buzz/sim/worlds/textures "$gen/"
      worlds="$gen/$BUZZ_WORLD" world="$BUZZ_WORLD"
      mv "$worlds/world.sdf" "$worlds/$world.sdf"  # PX4 expects the file to carry the world's name
      if [ -n "${BUZZ_OPERATOR:-}" ]; then  # somebody wears the dock, and the drone starts in it
        PX4_GZ_MODEL_POSE=$(python3 -m sim.person.gazebo "$worlds/$world.sdf" --script "$BUZZ_OPERATOR" --seed "${BUZZ_OPERATOR_SEED:-0}" --start "${BUZZ_OPERATOR_START_S:-60}")
      else  # on the ground, at the same place
        PX4_GZ_MODEL_POSE=$(python3 -c "import json; s=json.load(open('$worlds/meta.json'))['start']; print(*s['position'][:2], 0.02, 0, 0, s['yaw'], sep=',')")
      fi
      export PX4_GZ_MODEL_POSE
    else
      worlds="$gen/worlds" world=empty_room
      python3 -m sim.worldgen.empty_room "$worlds" --step "$step"
    fi
    sed -i "s|<real_time_factor>1.0<|<real_time_factor>${BUZZ_PACE:-1}<|" "$worlds/$world.sdf"
    python3 -m sim.airframes.generate "/buzz/config/airframes/$airframe.toml" \
      --models "$gen/models" --airframes "$gen/airframes" --imu-hz "$imu_hz"
    cp "$gen"/airframes/* /opt/px4-gazebo/etc/init.d-posix/airframes/
    export PX4_GZ_MODELS="$gen/models" PX4_GZ_WORLDS="$worlds" PX4_GZ_WORLD="$world"
    export PX4_SIM_MODEL="gz_$model" PX4_GZ_NO_FOLLOW=1 HEADLESS=1
    export GZ_SIM_RESOURCE_PATH="$gen/models:$worlds:$GZ_SIM_RESOURCE_PATH"
    if [ "${BUZZ_CAMERAS:-1}" = "1" ]; then
      # PX4's launcher has no option for screenless rendering, but it passes this value on as arguments.
      export PX4_GZ_SIM_RENDER_ENGINE="ogre2 --headless-rendering"
      # Gazebo renders a camera only while something listens. The sensor gateway does.
    fi
    if [ -n "${BUZZ_RUN_DIR:-}" ]; then
      python3 -m sim.truth.recorder "$truth" "$BUZZ_RUN_DIR/truth.csv" &
      [ -z "${BUZZ_OPERATOR:-}" ] || python3 -m sim.truth.recorder /truth/operator "$BUZZ_RUN_DIR/operator.csv" &
    fi
    exec /opt/px4-gazebo/bin/px4 -d ;;
  *) exec "$mode" "$@" ;;
esac
