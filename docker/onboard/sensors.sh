#!/bin/bash
# Starts the sensor gateway for the world and drone the simulator is running.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/px4_msgs/setup.bash
export OPENBLAS_NUM_THREADS=1 PYTHONPATH="/buzz:$PYTHONPATH"
args=(--airframe "/buzz/config/airframes/$BUZZ_AIRFRAME.toml" --model "${BUZZ_AIRFRAME}_0" --world "${BUZZ_WORLD:-empty_room}")
[ -z "$BUZZ_WORLD" ] || args+=(--meta "/buzz/sim/worlds/$BUZZ_WORLD/meta.json")
python3 -m sim.sensors.load_probe /run_out/load.csv &
exec python3 -m sim.sensors.gateway "${args[@]}" "$@"
