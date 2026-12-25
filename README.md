# Buzz

Software for a 10 cm indoor scout drone, developed in simulation first. The drone launches from a dock on the
operator's chest, explores a building without GPS, maps it, and comes back by itself.

Scouting, perception and navigation only. A heat marker on the map is the most the thermal camera does.

**Status: M5, a radio that fails.** The drone flies on its own stereo cameras and motion sensor, with no GPS and no
compass. The station turns its depth pictures into a floor plan per storey, takes the drift out, and sends it to where most is
still unseen. The drone comes home by itself: when the building is explored, when the operator recalls it, when just enough
battery is left, when the radio link or its vision fails, and also when the way it came is blocked. Drone and station talk over
a simulated radio that walls weaken. After a gap the drone sends what the station missed, and RECALL always goes first. The link is
**not encrypted yet**: [security.md](docs/security.md) is a design.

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
python buzz.py scout --world 8 # explore building 8 until the drone has to come home (5 to 8 minutes)
                             # add --recall-after 40 to call it back early
python buzz.py test unit     # unit tests
python buzz.py test fast     # 168 whole missions without the simulator: 24 buildings, 7 kinds of trouble (about 15 minutes)
                             # add --world 3 --fault blocked to fly only one
                             # add --radio-kbit 100 --radio-delay-ms 300 --radio-loss 0.3 for a bad radio. scout knows these too
python buzz.py test maps     # map all 24 buildings without the simulator, with 1% drift (about 2 minutes, the first time 6)
python buzz.py test sim      # 25 simulated flights, two at a time except for the three that measure CPU (30 to 45 minutes)
                             # add hover, fail, go, up or scout to fly only one group, or --flight go-04 for a single one
                             # add --pace 0.5 to simulate at half speed on a busy computer. go and scout know this too
python buzz.py bench         # camera rendering speed
```

Turn on the local checks once per clone, so every commit builds and tests first:

```
git config core.hooksPath .githooks
```

Each flight leaves its settings, logs, true path and verdict in `eval/runs/<time>-<name>/`. `VOID` in the output means
the simulator froze or the PC was too busy, and the flight was repeated. It says nothing about the drone. Close heavy
programs if you see it often, or simulate at half speed with `--pace 0.5`. A flight needs about five processor threads, and a second one only starts next to it while eight are idle.

### Maps

Every flight with cameras also runs the station, and its folder gets `map.npz` and `map.png`: the station's floor plans with
the true walls (blue) and the true path (red) on top. To rebuild maps from recorded flights after changing the mapping code:

```
docker run --rm -v .:/buzz:ro buzz/station -m eval.remap eval/runs/<run> eval/runs/<another run>
```

### Two tiers of simulation

| | Full tier | Fast tier |
|---|---|---|
| Command | `buzz.py go`, `scout`, `test sim` | `buzz.py test fast` |
| Flight controller | PX4 | none: the drone follows its commands with a delay |
| Position | OKVIS2-X on rendered cameras | the truth plus drift, fitted to flights of the full tier |
| Depth | rendered, then given sensor faults | ray-cast, then given the same sensor faults |
| Pilot and station | the real code | the same real code |
| Radio | the model in `sim/link`, between real network sockets | the same model, without sockets |
| Good for | everything | decisions: exploring, battery, coming home |

Results always say which tier they come from.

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
| `station/` | Runs on the operator's computer: mapping, exploration, and later the phone server. Needs no ROS |
| `ui/` | Phone web app (from M7) |
| `interfaces/` | Messages between the layers |
| `sim/` | Building generator, sensor faults, battery, drone model, truth recorder, benchmark, the radio in `link/`, and the fast tier in `fastsim/` |
| `eval/` | Judges flights using simulator truth |
| `runner/` | Starts and watches test flights |
| `config/` | Airframe specs, and the visual odometry settings generated from them |
| `docs/` | [Decisions](docs/decisions.md), [airframe](docs/airframe.md), [worlds](docs/worlds.md), [interfaces](docs/interfaces.md), [security](docs/security.md), [budgets](docs/budgets.md), [machine](docs/machine.md) |
