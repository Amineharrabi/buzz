# Buzz

Software for a 10 cm indoor scout drone, developed in simulation first. The drone launches from a dock on the
operator's chest, explores a building without GPS, maps it, and comes back by itself.

Scouting, perception and navigation only. A heat marker on the map is the most the thermal camera does.

**Status: M1, hostile worlds.** Buildings with collapsed floors, rubble, wires, glass, mirrors, dust and darkness are
generated from seeds. The drone can hover in front of them but not explore them yet. Its position still comes from the
simulator, not from cameras; that changes in M2.

## Requirements

- Docker Desktop on Windows 11 (WSL 2), or Docker on Linux
- Python 3.11 or newer
- About 8 GB of free disk and 4 GB of free memory

## Run it

```
python buzz.py build         # first time only, downloads about 1.5 GB
python buzz.py sim           # simulator with the drone in an empty room, Ctrl-C to stop
python buzz.py sim --fly     # take off, hold 1 m for 30 s, land, and judge the flight
                             # add --cameras to render what the drone sees
python buzz.py worlds        # generate 24 damaged buildings in sim/worlds/, with a preview.png each
                             # add --check to prove they are repeatable and load in Gazebo (about 1 minute)
python buzz.py sim --world 7 # start in front of building 7 instead of the empty room
python buzz.py test unit     # unit tests
python buzz.py test sim      # simulated flight tests
python buzz.py bench         # camera rendering speed
```

Turn on the local checks once per clone, so every commit builds and tests first:

```
git config core.hooksPath .githooks
```

Each flight leaves its settings, logs, true path and verdict in `eval/runs/<time>-<name>/`.

## Layout

| Folder | What it holds |
|---|---|
| `onboard/` | Runs on the drone. `buzz_core` is plain C++, `buzz_onboard` wraps it for ROS 2 |
| `station/` | Runs on the operator's computer (from M3) |
| `ui/` | Phone web app (from M7) |
| `interfaces/` | Messages between the layers |
| `sim/` | Building generator, sensor faults, drone model, truth recorder, benchmark |
| `eval/` | Judges flights using simulator truth |
| `config/` | Airframe specs |
| `docs/` | [Decisions](docs/decisions.md), [airframe](docs/airframe.md), [worlds](docs/worlds.md), [interfaces](docs/interfaces.md), [budgets](docs/budgets.md), [machine](docs/machine.md) |
