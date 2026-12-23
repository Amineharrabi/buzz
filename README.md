# Buzz

Software for a 10 cm indoor scout drone, developed in simulation first. The drone launches from a dock on the
operator's chest, explores a building without GPS, maps it, and comes back by itself.

Scouting, perception and navigation only. A heat marker on the map is the most the thermal camera does.

**Status: M3, mapping.** The drone flies on its own stereo cameras and motion sensor, with no GPS, no compass and
no radio link. It flies to a goal inside a damaged building, avoids what it sees, notices when vision fails, and retraces
its path home. The station turns the drone's depth pictures into a floor plan per storey and takes the drift out. The drone
does not explore by itself yet; that is M4.

## Requirements

- Docker Desktop on Windows 11 (WSL 2), or Docker on Linux
- Python 3.11 or newer
- About 12 GB of free disk and 8 GB of free memory
- An NVIDIA card helps but is not required

## Run it

```
python buzz.py build         # first time only: downloads about 2 GB and compiles visual odometry (about 15 minutes)
python buzz.py sim           # simulator with the drone in an empty room, Ctrl-C to stop
python buzz.py sim --fly     # take off, hold 1 m for 30 s, land, and judge the flight
                             # add --cameras to render what the drone sees
python buzz.py worlds        # generate 24 damaged buildings in sim/worlds/, with a preview.png each
                             # add --check to prove they are repeatable and load in Gazebo (about 1 minute)
python buzz.py sim --world 7 # start in front of building 7 instead of the empty room
python buzz.py go --world 7  # fly to a goal in building 7 and back, on the drone's own vision
                             # add --record to keep camera and IMU data for vio_replay
                             # add --level 1 for a goal upstairs
python buzz.py test unit     # unit tests
python buzz.py test maps     # map all 24 buildings without the simulator, with 1% drift (about 2 minutes, the first time 6)
python buzz.py test sim      # 18 simulated flights, two at a time except for the two that measure CPU (about 15 minutes)
                             # add hover, fail, go or up to fly only one group
python buzz.py bench         # camera rendering speed
```

Turn on the local checks once per clone, so every commit builds and tests first:

```
git config core.hooksPath .githooks
```

Each flight leaves its settings, logs, true path and verdict in `eval/runs/<time>-<name>/`. `VOID` in the output means
the simulator froze or the PC was too busy, and the flight was repeated. It says nothing about the drone. Close heavy
programs if you see it often: two flights at a time need about eight free processor threads.

### Maps

Every flight with cameras also runs the station, and its folder gets `map.npz` and `map.png`: the station's floor plans with
the true walls (blue) and the true path (red) on top. To rebuild maps from recorded flights after changing the mapping code:

```
docker run --rm -v .:/buzz:ro buzz/station -m eval.remap eval/runs/<run> eval/runs/<another run>
```

### Tuning visual odometry

A recorded flight can be replayed without the simulator, as often as needed:

```
docker run --rm -v ./eval/runs/<run>:/run -v ./build:/out buzz/onboard replay /opt/buzz_vio/share/buzz_100.yaml /opt/buzz_vio/share /run/recording /out/estimate.csv
docker run --rm -v .:/buzz:ro -w /buzz --entrypoint python3 buzz/sim -m eval.vio_report build/estimate.csv eval/runs/<run>/truth.csv
```

## Layout

| Folder | What it holds |
|---|---|
| `onboard/` | Runs on the drone. `buzz_core` holds the decisions in plain C++, `buzz_vio` wraps OKVIS2-X, `buzz_onboard` connects both to ROS 2 |
| `station/` | Runs on the operator's computer: mapping, later exploration and the phone server. Needs no ROS |
| `ui/` | Phone web app (from M7) |
| `interfaces/` | Messages between the layers |
| `sim/` | Building generator, sensor faults, drone model, truth recorder, benchmark |
| `eval/` | Judges flights using simulator truth |
| `runner/` | Starts and watches test flights |
| `config/` | Airframe specs, and the visual odometry settings generated from them |
| `docs/` | [Decisions](docs/decisions.md), [airframe](docs/airframe.md), [worlds](docs/worlds.md), [interfaces](docs/interfaces.md), [budgets](docs/budgets.md), [machine](docs/machine.md) |
