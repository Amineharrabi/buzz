# Generated buildings

`python buzz.py worlds --first 0 --count 24` writes one folder per seed to `sim/worlds/`:

| File | For |
|---|---|
| `world.sdf`, `meshes/` | Gazebo |
| `meta.json` | Sensor models and the evaluator. The drone never sees it |
| `preview.png` | People. Green can be reached, grey cannot, orange is a hole in the floor, blue is stairs, cyan is glass, purple is a mirror, yellow is warm |

`overview.png` shows all of them and `index.json` lists the hazards, reachability and file hash of each.

## How a seed becomes a building
1. `params.py` draws the settings: 1-3 levels, footprint, light (lit, dim or dark), dust, amounts of damage.
2. `floorplan.py` splits each level into rooms joined by doorways.
3. `building.py` adds stairs, windows, broken walls, collapsed floors, rubble, wires, rebar, glass and mirrors.
4. `voxels.py` floods the free space from the start pose, keeping 10 cm from every surface. Buildings where less than
   60% of the floor can be reached, or less than 30% of any level, are drawn again.
5. `heat.py` puts two to five warm things into the finished building, with dice of its own. So everything else stays bit for bit the same.

Everything is one list of solids (`scene.py`). The Gazebo world, metadata, reachability and sensor models all come from it.

## Measured on seeds 0-23
- The same seed gives identical files in two separate builds.
- All 24 load without a Gazebo error or warning, and at least 99% of a depth picture taken inside matches `meta.json` to 3 cm.
- Reachable floor: 95% on average, 64% at worst.
- Worlds containing each hazard: glass, wires, rubble and missing doors 24, broken walls 23, plain rooms 21,
  collapsed floors 17, stairs 16, mirrors 14, dark rooms 12, rebar 11, dust 8, smoke 8.
- The heaviest world (seed 22) ran at real-time speed with cameras on, using 1.7 cores and 393 MB. That was with 418 solids,
  before the street added 44 more. It has not been measured again since.

## Sensor faults
Gazebo's depth camera gets glass, mirrors and dust wrong, so `sim/sensors/` corrects its output:

| Fault | Model |
|---|---|
| Glass | Invisible, except within 12 degrees of straight on |
| Mirror | Shows the reflected room at the length of the folded path |
| Dust and smoke | Signal fades with distance, returns get lost, false echoes appear close by |
| Low light | Automatic gain up to 12x, with the noise that brings |

## Heat
| Kind | Size | Warmer than the room by | Should it get a marker? |
|---|---|---|---|
| `ember` | 0.4 m cube | 60 K | yes |
| `machine` | 0.6 m cube | 25 K | yes |
| `warm_body` | 0.5 x 0.4 x 0.9 m, upright or lying | 9 K | yes |
| `sun_patch` | 1.2 x 0.8 m of a wall | 4 K | no |

All of these numbers are assumed. The kinds exist only in the simulator: drone and station learn where it is warm, and nothing else. Except for the sun patch they are
solids that stand with their backs to a wall, on floor that the drone can fly over, with 1 m of room around them. Doorways, holes in walls and stairs are
at least as far away. Measured on seeds 0-119: the drone reaches exactly the same places as without them.

`sim/sensors/thermal.py` makes the picture: 80 x 60 pixels, 57 degrees wide, noise 0.05 K, blurred by one pixel. Walls, glass, mirrors and
rubble that comes down during the flight hide heat. Dust and smoke dim it by a third of what they do to light. A picture takes 3 ms on one core as a rule, and 8 ms at worst.

## Limits to keep in mind
- The street outside is a simple stand-in: loose debris and one long wall, so the cameras have something to look at.
- The sensor constants are plausible values, **not fitted to a real sensor**. Replace them once hardware is chosen.
- Mirrors look plain grey to the stereo cameras, because Gazebo does not render reflections. Real mirrors are harder.
- Glass is not drawn at all, but it is solid: the drone collides with it.
- Lamps shine through walls, because shadows are off. Buildings marked dark have no lamps, so they are truly dark.
- Nothing moves, except for the one pile of rubble that comes down behind the drone in the tests with a blocked way (D53).
  No swinging doors and no people.
- Warm things have the same temperature all over and warm nothing around them. Everything else, outside too, is at 15 degrees Celsius.
- The thermal camera looks level and sees 22 degrees down. From 1 m height, an ember on the floor is out of its picture when it is closer than about 1.3 m.
- Rooms are rectangles on a 0.5 m grid. There are no corridors as such, no furniture and no sloping floors.
