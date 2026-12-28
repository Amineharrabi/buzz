# Buzz

Software for a 10 cm drone that scouts a damaged building on its own. It starts from a dock on the operator's chest, explores without GPS, draws a map, and comes
back to the operator, wherever they have walked in the meantime. **Everything here is simulated.** No drone has been built yet.

![The design, 10 cm wide](docs/pictures/drone-front.png)

*The design, built from the numbers in [buzz_100.toml](config/airframes/buzz_100.toml) and rendered by the simulator, unretouched. The squares on the ruler are 1 cm wide.*

Buzz scouts, sees and finds its way, and nothing else. It carries no payload and does not identify people.

## What it does so far

| | |
|---|---|
| ![A flight in 3D](docs/pictures/flight-3d.png) | ![The map of the same flight](docs/pictures/flight-map.png) |
| A recorded flight, with the roof taken off. Dots: the true path, from blue to red | The map the station drew of it. Blue: true walls. Red: true path |

- **Flies on its own cameras.** Two small cameras and a motion sensor tell it where it is, usually to within 1 to 2% of the way.
- **Explores and draws a floor plan per storey**, and turns back while there is enough battery left to get home.
- **Comes home alone** when the radio fails, vision fails, the battery runs low, the way back is blocked, or the operator calls it.
- **Finds an operator who has walked on**, waits until they stand still, and lands on their chest: within 2 cm in 15 of 16 trials.
- **Is flown from a phone**, with a live map, pictures from its camera and four big buttons.
- **Marks what is warm** and where a group has room to stand. It does not know what the warm thing is.

![What the drone sees while it docks](docs/pictures/docking.png)

*Coming home, through the drone's own camera: from 1.2 m, half a metre and 10 cm in front of the operator's chest. The large marker shows the way, the small ones the last centimetres, and the specks give its
vision something to hold on to.*

![A flight that ends on an operator who has walked on](docs/pictures/dock-walking.png)

*Another recorded flight. It started outside (blue). Meanwhile the operator walked into the building, and the drone landed on their chest in the back room (red).*

## The phone page

| | | |
|---|---|---|
| ![Exploring](docs/pictures/phone-exploring.jpg) | ![The station lost the drone](docs/pictures/phone-drone-lost.jpg) | ![The phone lost the station](docs/pictures/phone-station-lost.jpg) |
| Exploring, with a warm thing found | The station has lost the drone | The phone has lost the station |

*Missions of the fast simulation at the size of a phone, 390 x 844. It has no renderer, so the picture shows how far away everything is.*

LAUNCH takes off and waits, SCOUT explores, PEEK takes one look behind the next opening, and RECALL brings the drone back. RECALL always works, also when a link is down. Try it in the browser with `python buzz.py phone`,
or on a real phone: [phone.md](docs/phone.md).

How well all this works, with numbers for darkness, dust, a failing radio and a walking operator: **[results](docs/results.md)**.

## What does not work yet

- **`dock-follow` still fails more often than not.** The operator walks away through a dusty building while the drone explores. It passed in 2 of the last 10 flights. The map asks for 90% of the walls within 15 cm and got them in 5 of the 10, because the
  heading is off by about 3°. In the dust the drone also loses sight of the dock, and three times it gave up docking.
- **Other test flights fail now and then.** In the last full round 32 of 33 passed, in the one before 27. Mostly it is something small, like stopping 36 cm from a goal, or coming down 20 mm off the middle of the dock.
- **The height can slip.** Vision alone keeps it. In 1 of 10 flights over several storeys the height was off by more than 40 cm after 5 s of bad sight, and in dust that can put a whole storey in the wrong place on the map.
- **Glass.** The depth camera does not see it. In one of 5 flights through building 17, in clean air, the drone leaned on a pane for 5 s and then brushed a wall.
- **Thick dust.** The drone explores little in it, and once touched a pane of glass.
- **It may touch the operator.** It does not make way for somebody who walks into it: in 4 of the last 39 flights with an operator it touched them while it was exploring, and twice that ended the flight. And if they step forward while the drone hovers right above the dock, its guards touch the board on their chest. The blade tips are fast enough to cut (see
  [docking numbers](docs/docking_numbers.md)). Nobody should try this on a person before it has worked on a dummy many times.
- **Exploring ends where the radio does**, because the station chooses the goals.
- **The radio link to the drone is not encrypted.** [security.md](docs/security.md) is a design. The link between phone and station is.
- **The phone page has not been on a real phone yet**, only in a browser window of that size. The phone has to be told once to trust the station.
- **Warm things are often missed**: 37 of 79 were marked in good light, because the drone does not get into every room and the thermal camera does not see the floor close by.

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
                             # add --operator follow to start from the chest of somebody who walks about, and dock there again
python buzz.py phone         # fly a mission by hand from the phone page. It prints the address to open
                             # add --full for the full simulator, --address <of this computer> for a real phone
python buzz.py test unit     # unit tests
python buzz.py test fast     # 168 whole missions without the simulator: 24 buildings, 7 kinds of trouble (about 15 minutes)
                             # add --world 3 --fault blocked to fly only one
                             # add --radio-kbit 100 --radio-delay-ms 300 --radio-loss 0.3 for a bad radio. scout knows these too
                             # add --operator stand follow tour leave for missions that end in the dock
python buzz.py test maps     # map all 24 buildings without the simulator, with 1% drift (about 2 minutes, the first time 6)
python buzz.py test sim      # 33 simulated flights, two at a time except for those that measure CPU (40 to 60 minutes, on a quiet computer)
                             # add hover, fail, go, up, scout, dock or phone to fly only one group, or --flight go-04 for a single one
                             # add --pace 0.5 to simulate at half speed on a busy computer. go and scout know this too
                             # test sim dock --repeat 20 works out how often it docks on somebody who stands
python buzz.py eval          # fly 240 missions under five conditions with two sizes of drone, and write docs/results.md (about 25 minutes)
                             # add --full for 15 flights of the full simulator as well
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

## Pictures

The pictures on this page come from the simulator that flies the drone. To make them again, or from a flight of your own (without an NVIDIA card leave out the GPU options and add `--mode cpu`):

```
docker run --rm --gpus all --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -v .:/buzz:ro -v ./build:/out -w /buzz --entrypoint python3 buzz/sim \
  -m sim.pictures flight eval/runs/<run> /out/flight.png --turn 28
```

`-m sim.pictures drone config/airframes/buzz_100.toml /out` draws the drone. The map of every flight is `map.png` in its folder.

## Layout

| Folder | What it holds |
|---|---|
| `onboard/` | Runs on the drone. `buzz_core` holds the decisions in plain C++, `buzz_vio` wraps OKVIS2-X, `buzz_onboard` connects both to ROS 2 |
| `station/` | Runs on the operator's computer: mapping, exploration, where the operator is, warm things, and the server for the phone. Needs no ROS |
| `ui/` | The phone page, in TypeScript |
| `interfaces/` | Messages between the layers |
| `sim/` | Building generator, sensor faults, battery, drone model, truth recorder, benchmark, the radio in `link/`, the walking operator with the dock in `person/`, and the fast tier in `fastsim/` |
| `eval/` | Judges flights using simulator truth |
| `runner/` | Starts and watches test flights |
| `config/` | Airframe specs, and the visual odometry settings generated from them |
| `docs/` | [Decisions](docs/decisions.md), [airframe](docs/airframe.md), [worlds](docs/worlds.md), [interfaces](docs/interfaces.md), [security](docs/security.md), [budgets](docs/budgets.md), [machine](docs/machine.md), [walking operator and dock](docs/moving_operator.md), [phone page](docs/phone.md), [results](docs/results.md) |

## Built on

[PX4](https://github.com/PX4/PX4-Autopilot), [Gazebo](https://gazebosim.org), [ROS 2](https://docs.ros.org), [OKVIS2-X](https://github.com/ethz-mrl/OKVIS2-X) for visual odometry,
[OctoMap](https://github.com/OctoMap/octomap) and [AprilTag](https://github.com/AprilRobotics/apriltag). They are fetched when the images are built and are not part of this repository.

## Licence

[MIT](LICENSE). The marker codes in [sim/person/markers.py](sim/person/markers.py) come from the AprilTag library and stay under its BSD licence, which is in that file.
The projects above have their own licences.
