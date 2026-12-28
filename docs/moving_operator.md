# The moving operator and the dock (M6)

How the drone finds somebody who has walked on, and gets back onto their chest. Began as the contract between the parts, and was corrected to what was built.
Numbers marked (assumed) are placeholders until measured on something real. Where the other numbers come from: [docking_numbers.md](docking_numbers.md).

## What must work

1. Drone and operator share one coordinate frame from launch on, and keep sharing it although both positions drift.
2. The drone returns to where the operator **is**, not to where it took off.
3. It meets a **walking** operator within 1.5 m, and follows at a distance.
4. It docks within 2 cm in at least 90% of the trials, and only when the operator **stands still**. Propellers do not go near a walking person.
5. Without a radio it goes to where the operator was last known to be, and lands there if nobody comes.

## Measured

Full simulator, 26 December, one trial per building, with the operator standing and swaying. Nobody was touched.

| Air | Trials | Docked within 2 cm | At the first try |
|---|---|---|---|
| clear | 10 | 10 | 5 |
| thick dust | 6 | 5 | 4 |
| **together** | **16** | **15 (94%)** | **9** |

Every drone in the dock was within 1 cm of the middle in the end, and within 2 cm already on the way down, before the guides could help. The goal was 90%. Sixteen trials are few: the true rate may be anything from about 70% to nearly 100%.
The one failure never found the markers in dust and landed 1.3 m in front of the operator.

- **Walking operator** (`dock-walking`): met to within 0.45 and 0.67 m in two flights, never more than 2.1 m behind, then docked.
- **Operator who has left** (`dock-leave`): found 10 m down the street, docked at the first try.
- **No radio** (`dock-link`): landed 1.2 m from where it last knew the operator.
- **Fast tier:** 22 of 23 missions with an operator who walks into the building ended within 2 cm ([results](results.md)). In an earlier batch the drone met the walking operator in all 32 missions that could show it, but lost them
  again for a while in 13.

**Known to go wrong:** if the operator steps forward while the drone hovers above the ledge, its guards touch the board nearly every time. If they set off in the last 0.3 s before touchdown, it still sits down.

## The dock

A small ledge in front of the chest with a magnetic plate on top, and an upright board with markers behind it, between the ledge and the chest.
The drone lands on the ledge from above. Gravity helps, the motors can stop at once, and the contacts for charging and for the radio keys sit in the plate.

- In the dock, the drone's centre is 1.35 m above the ground (`DOCK_HEIGHT` in `sim/worldgen/building.py`) and 12 cm in front of the chest (assumed).
- **Launch: nose away from the operator.** The cameras see the building, and the first move is forwards, away from the face.
- **Return: nose towards the operator**, because the only cameras look forwards and have to see the markers.
- So the drone sits the other way round after a flight. The operator turns it by hand, or the plate turns. The contacts are rings, so both ways charge.
- **Guides** on all four sides rise by 25 mm at 45 degrees and catch the drone if it comes down up to 25 mm beside its seat. The one towards the chest was added after a trial ended 3 cm off on that side.
- **Board:** 13 cm wide, up to 17.5 cm above the seat. One 9 cm marker (AprilTag 36h11, id 0) in the middle, 11.5 cm up, for the way from 1.1 m. Five of 2 cm (ids 1 to 5) in a row, 4.5 cm up, for the
  last bit above the ledge. Any lower, the cameras lose them just before the drone sinks between the guides. Around the small ones the board is printed with **specks**: right in front of it the cameras see
  nothing else, and without them the drone's vision lost its hold there in most approaches.

## Frames

- **Drone frame:** starts at takeoff, x along the nose, z up. Everything on the radio link is in it. It drifts.
- **Operator frame:** the same place and direction at launch, because the drone is in the dock then. After that the operator's own tracker (camera and motion sensor on the chest) carries it on. It drifts too, independently.
- The station keeps the small transform between the two (x, y, z and heading), and corrects it with radio ranges and with the operator's depth pictures laid over the drone's map.
- **As long as the drone sits in the dock, both move as one.** Every status in that time lines the two frames up again, so they start from the same place at the very moment it takes off.
- While it docks, the drone does not correct its own map: the markers alone tell it where the dock is, and a correction would look as if the dock had jumped.

## Messages

Station to drone, in every packet while the operator's place is known (`Operator` in `interfaces/link.proto`):

| Field | Meaning |
|---|---|
| `time_s` | when it was true, by the drone's clock as last heard |
| `position`, `yaw` | of the empty dock: the centre of a docked drone, and the direction the chest faces. Drone frame |
| `velocity` | of the dock |
| `sigma_m` | how far off the position may be, typically |
| `standing` | has stood still for at least 1.5 s |
| `trail` | newest places the operator walked through, every 0.5 m, oldest first, each with a running number |

## The way home

The drone goes home through a graph of places it has flown through (`FlownWeb`). The place of takeoff is one end of it. **Where a person has walked, a 10 cm drone fits through**, so the operator's trail is added to
the same graph at chest height. Home is then simply the newest place on the trail. That gives the length of the way home for the battery rule, and the way itself when the radio is gone.

## Who does what

| Part | Where | Depends on |
|---|---|---|
| Walking, swaying operator, the dock and its markers in Gazebo, radio ranges, the operator's own drifting tracker | `sim/person/` | scene data only |
| Where the operator is on the station's map | `station/person/` | plain numbers in, plain numbers out |
| Approach, alignment, touchdown, giving up and trying again | `buzz::Docking` in `onboard/buzz_core` | marker poses and the drone's state in, setpoints out |
| Finding the markers in the picture | `marker_node` onboard, with the AprilTag library | both cameras, only while the drone follows or docks |
| The sensors on the operator's chest, by wire to the station | `sim/person/chest.py`, `interfaces/chest.proto` | the simulator |
| Keeping both frames together | `station/companion.py` | the tracker, the drone's status and the map |
| Moving home, following, when to dock | `buzz::Navigator` | all of the above |

## Interfaces between the parts

All lengths in metres, times in seconds, angles in radians, ENU or the frame named. Every number that describes the real world is a field of a config
class with a comment on where it comes from, never a literal in the code.

**The dock pose** is the one pose everybody talks about: the centre of a drone that sits in the dock, and the direction the chest faces. The markers, the ledge and the body are fixed to it.
Its frame: x the way the chest faces, y to the operator's left, z up, origin at that centre. The operator's chest is at x = -0.12.

### `sim/person`: the truth, and what sensors make of it

```python
@dataclass(frozen=True)
class DockPose:            # true, in the world
    time_s: float
    position: tuple[float, float, float]
    yaw: float
    velocity: tuple[float, float, float]
    standing: bool         # the script says so. Sway goes on

class Walk:                # the same scene, script and seed always give the same walk
    def __init__(self, scene: Scene, script: str, seed: int, config: WalkConfig = ...) -> None
    def at(self, time_s: float) -> DockPose

class OwnTracker:          # the operator's own drifting tracker. Its frame is the dock frame at time 0
    def step(self, pose: DockPose) -> tuple[tuple[float, float, float], float]     # position and yaw as it believes them

class Ranger:              # radio ranging between two places. None: no answer
    def measure(self, a: np.ndarray, b: np.ndarray, now_s: float) -> float | None

def body(pose: DockPose) -> list[Solid]      # torso, head, legs, ledge and marker board, for ray casting
```

Scripts: `stand` (at the start), `follow` (after 20 s walks in through the front door to a room on the ground floor and stops there), `tour` (walks from room to room with stops), `leave` (walks
away along the street and stops 10 m off). In Gazebo a model does the same, with a solid ledge the drone can stand on.

### `station/person`: where the operator is

Everything is on the station's map, which has the drone's drift taken out as far as possible.

```python
@dataclass(frozen=True)
class Whereabouts:
    time_s: float
    position: tuple[float, float, float]   # of the dock
    yaw: float
    velocity: tuple[float, float, float]
    sigma_m: float                         # level, one standard deviation
    standing: bool

class OperatorTracker:
    def moved(self, time_s: float, position: Vec3, yaw: float) -> None              # from the operator's own tracker, in its own frame
    def ranged(self, time_s: float, drone: Vec3, drone_sigma_m: float, distance_m: float) -> bool        # False: not believed
    def saw(self, points: np.ndarray, normals: np.ndarray, surfaces: ...) -> bool   # the operator's depth picture against the map
    def whereabouts(self) -> Whereabouts | None
    def trail(self) -> list[tuple[int, Vec3]]                                      # every 0.5 m, with running numbers
```

### `buzz::Docking`: the last metre

```cpp
struct MarkerSeen { double time_s; int id; Vec3 position; Quaternion attitude; };  // of the marker, in the drone's body frame
struct DockPlace { double time_s; Vec3 position; double yaw; Vec3 velocity; double sigma_m; bool standing; };  // drone's map frame

enum class DockPhase { kApproach, kSearch, kAlign, kAbove, kDown, kDocked, kBackOff, kGaveUp };

struct DockCommand { DockPhase phase; Reference reference; bool request_land; };

class Docking {
 public:
  explicit Docking(DockConfig config);
  void start(const DockPlace& place, const VehicleState& state);
  void see(const MarkerSeen& marker, const VehicleState& state);   // any marker of the board
  void update_place(const DockPlace& place);                       // from the station, may stop coming
  DockCommand update(const VehicleState& state, Trust trust);
};
```

It starts about 1.2 m in front of the dock with a free line of sight, and only while `standing`. If the operator walks off, if no marker is seen for a while, or if no moment comes in which the drone would land in the middle of the ledge, it backs
off straight away from the chest, and tries again a limited number of times. It never flies higher than the marker board or closer to the body than the dock itself.
