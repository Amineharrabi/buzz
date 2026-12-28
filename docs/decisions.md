# Decisions

Newest last. Each entry says what was chosen, why, and what would change it.

## D1. PX4 v1.18.0, Gazebo Harmonic, ROS 2 Jazzy, Ubuntu 24.04 (2026-12-23)
PX4 v1.18.0 supports Harmonic on Ubuntu 24.04, and Gazebo recommends the Harmonic and Jazzy pairing.
Harmonic is supported until May 2029. We use PX4's prebuilt simulator image, so there is no PX4 source build.
*Revisit if* we need to change PX4 itself.

## D2. The size limit is total width, 10 cm (2026-12-23)
"10 cm max" is read as outer width including guards, the strictest reading.
Measured motor to motor instead, the drone could be about 12.6 cm wide and carry larger propellers.

## D3. VIO package: OKVIS2-X (2026-12-23)
Chosen by the project owner. It is BSD-3 licensed, while OpenVINS and VINS-Fusion are GPL-3.0, which brings
source-sharing duties if shipped in a product. It is the heavier option, so its cost is measured on every flight.
Pinned to commit `a255794`. Loop closure, neural networks, submaps and displays are switched off.

## D4. Simulator truth stands in for VIO until M2
In M0 the drone's position comes from Gazebo, not from cameras. PX4's own `x500_vision` model works the same way.
M0 hover accuracy therefore says something about control, and nothing about navigation.

## D5. No GPS and no compass, ever
The model has neither sensor. There is no GPS indoors, and the dock magnet and rebar would mislead a compass.
Unit tests check this.

## D6. Local CI only
The project must stay private and local, so CI is a git hook that runs `python buzz.py ci`.

## D7. Onboard logic is plain C++, wrapped by thin ROS nodes
`buzz_core` has no ROS dependency, takes time as an input, and can be built alone for the flight computer.

## D8. One place converts coordinate frames
Buzz uses ENU everywhere. Only `buzz/frames.hpp` converts to and from PX4's NED.

## D9. Flights are judged by an outside observer
The evaluator uses simulator truth recorded separately, never the drone's own estimate.

## D10. PX4 message times stay in simulation time
PX4's clock sync to the companion computer is off in simulation, so all logs share Gazebo's clock.
On real hardware it must be turned back on.

## D11. GPU rendering through Mesa d3d12, CPU as fallback
NVIDIA's own OpenGL driver does not exist inside WSL, but Mesa's `d3d12` driver reaches the card. It renders the
drone's cameras at 2.3-3.1x real time, against 1.5x on the CPU. Set `BUZZ_GPU=0` to force the CPU.

## D12. Physics step stays at 4 ms
A 75 g drone could need a finer step. The same shove (0.5 m/s sideways plus 5 rad/s of roll) at 4, 2 and 1 ms gave
the same result: 9.3-9.5 cm of movement, 9 degrees of tilt, settled in 1.0 s. A 1 ms step costs 2.5 times the CPU.

## D13. Flight tests run at real-time speed
At double speed the same shove moved the drone 16 cm instead of 9 cm and recovery took three times as long, because
message delays do not shrink with simulated time. Tests save time by running side by side instead.

## D14. Light-drone tuning
PX4's defaults made the 75 g drone sit for 6 s before lifting and creep into its final height. Takeoff ramp, height
gain and position gains are now part of the airframe spec. Hover starts 3 s after arming.

## D15. Our own building generator
Existing ones make intact offices or caves. We need collapsed floors, glass, wires and a truth file that matches the
world exactly, so the generator is ours. It uses only Python and NumPy. Details are in [worlds.md](worlds.md).

## D16. Glass is not rendered
Gazebo's depth camera sees glass as a wall and ignores visibility masks, which is the reverse of a real infrared
sensor. Glass is solid for collisions only, and `sim/sensors/` adds the few returns a real sensor gets.

## D17. Muted wall textures
The first textures had strong random patches, which would have made visual odometry look better than it is.
Walls now have stains, grain and cracks at the contrast of real plaster, and about one room in four is plain paint.

## D18. A thin library around OKVIS2-X, not its ROS node
`onboard/buzz_vio` hides OKVIS behind one small class, so the package can be replaced without touching the rest.
Its parts for lidar need PCL and its debug output needs OpenCV's image file support. We use neither, so small
stand-ins in `docker/onboard/okvis/` and `src/no_image_files.cpp` replace them. That keeps about 1 GB out of the image.

## D19. PX4 also gets a downward flow sensor and range finder
When the cameras fail, something must still stop the drone from drifting. A flow and range sensor of the kind used on
small drones weighs about a gram and does that for a while. It needs some light and texture, and the model fails
without them. PX4 fuses both all the time, so losing vision causes no jump.

## D20. What happens when vision gets worse
OKVIS grades every picture. Compared with the true path, well matched pictures misjudge level speed by at most
0.05 m/s. Weakly matched ones are off by up to 0.18 m/s, mostly in dust: the haze hardly moves in the picture, so the
drone seems slower than it is. So:

- **Weak:** fly on at 0.35 m/s with the lamp on. Vision still gives height and attitude, but the flow sensor says how
  far the drone moved over the floor.
- **Lost** means no matches for 0.4 s, a jump of 0.25 m, a speed no drone of this kind reaches, or more than 0.3 m of
  disagreement with the flow sensor within 1 s. PX4 stops getting vision at once. If the flow sensor works, the drone
  carries on slowly for up to 5 s, which is usually enough to get past the bad spot.
- **Still lost after that,** or at once if the cameras are silent for 0.6 s or the flow sensor sees nothing either:
  hover for up to 4 s and turn to where the map shows the most to look at, since an empty dusty room gives the cameras
  nothing. If vision returns, carry on, at most three times per goal.
- **Then** back out along the trail, since it was good enough to see there a moment ago, and wait 4 s. If the way back is
  blocked, do not wait longer than 4 s for it to clear.
- **Then** fly the whole trail home without vision.
- Land within 1 s if nothing measures movement any more. That happens in total darkness, when even the lamp shows nothing,
  because the flow sensor needs light too. PX4 still claims to know its position for another 5 s, but it only adds up
  accelerations. Waiting 4 s once let the drone slide a metre sideways into a wall. The flow sensor often misses a single
  reading, so only a gap of more than 0.5 s counts.
- If the drone has backed out once and stops again without vision, it goes home at once instead of waiting again.
- A short loss during takeoff only pauses the climb. After four of them the drone lands where it started.
- After touchdown vision is ignored. The cameras then look at nothing but floor, and the position would wander.

An estimator that lost its matches keeps adding up accelerations until it believes in speeds of hundreds of metres per
second. It is therefore restarted 1.5 s after a loss, and every 4 s after that until it is good again. Matches alone do
not prove it is right: before the comparison with the flow sensor existed, one flight ended 104 m off.

When vision returns, it is lined up with PX4's current position, so the drone does not jump.

## D21. The lamp
It is modelled as an LED that flashes only while the cameras expose: about 5 W at the peak, 0.4 W on average. That is
an assumption. The lamp follows the brightness the cameras report, so it stays off in lit rooms.

## D22. Glass
The depth camera sees glass only when it looks at it almost straight on, so an ordinary map loses a pane again as soon
as the view changes. Three rules, in the order they matter:

1. **Cross every narrow opening at a right angle, facing it.** The planner adds a 0.7 m straight run before it.
2. **Recognise the pane.** Glass returns a small flat spot exactly where the camera looks straight at it, with the room
   behind visible all around. Three such pictures mark the opening as solid for good, up to its frame.
3. **Feel it.** A drone that pushes and does not move for 1.2 s marks a patch in front of it as solid and plans again.
   After four such patches the goal counts as unreachable. Touching glass still counts as a collision in every test.

Where the drone has already flown, it never marks glass, so a mistake cannot cut off the way home.

## D23. The world's north is wherever the drone points at takeoff
PX4 refuses to control heading unless it is told where north is. Without a compass there is no north, so the heading at
start is declared to be north. Goals are given relative to that heading.

## D24. A frozen simulator voids the flight
Gazebo sometimes stops without a message when several start together. The runner notices when the true position stops
arriving for 12 s, saves what the simulator's threads were waiting for, prints `VOID`, and flies again, at most three
times. Failures of the drone itself are never repeated.

## D25. Stereo at 10 Hz
OKVIS needs about 72 ms per picture pair on a desktop core, one step after the other. At 15 Hz pictures queued up and
the position arrived 300 ms late, which is worse than having fewer pictures. Replays at 7.5 Hz drifted no more than at
15 Hz (0.5-0.8% against 0.6-1.9% of the distance), at half the CPU cost.

At most one picture waits while another is being worked on. Any more are dropped, because an old position is worse than
fewer of them. In building 5 a queue of three once made the drone believe it had lost its position.

## D26. PX4 must be told a larger thrust coefficient
PX4's motor mixer drops any axis whose entries are all below 0.05 (`ControlAllocator.cpp`, v1.18.0). With the default
thrust coefficient of 6.5 the small propellers' torque came to 0.033, so PX4 silently gave up turning the drone and it
flew home backwards, blind to what it was approaching. `CA_ROTORx_CT` is now 40. Only the proportions matter otherwise,
because PX4 normalises the mixer. Three things keep this from hiding again: a unit test on the mixer entries, the path
follower waits for the real nose instead of the commanded one, and the judge fails a flight that covers more than 15% of
its distance outside the depth camera's view.

## D27. The drone does not wait forever
If it moves less than 0.3 m in 8 s although it has a plan, the plan does not work. On the way out it then calls the goal
unreachable. On the way home it switches to its own trail, and if that does not work either, it follows the trail
slowly even where the map claims something is in the way, because it has flown there before. Moving less than 1 m in
25 s counts as well, because a drone that keeps changing its mind does move.

## D28. Two test flights at a time
Each needs about four processor threads. With three on a 16-thread PC, positions from vision arrived more than 0.4 s late
and the drone rightly treated that as lost tracking. The failure was the PC's, not the drone's.

## D29. Processor time counts only for flights that had the computer alone
The same flight through building 1 used 0.80 cores alone and 1.18 next to a second one, because they share caches and
cores with each other and with whatever else runs on the PC. The onboard computer of a real drone runs one drone. So the
hover flight and building 1, the most demanding of the ten, fly alone and are held to the budget. The others still print
what they used. Memory and crashes count for every flight.

## D30. Route planning in small portions
A search through the map takes up to 250 ms, and during that time the drone neither looked nor steered. The pilot now
examines at most 2000 cells per step and keeps following the old path until the new one is ready. In one test the pause
lasted 1.2 s, PX4 missed its commands and landed the drone blindly through a hole in the floor.

The search is steered strongly towards the goal, so a path may in theory cost up to twice the best one. With a weaker
pull it looked at 600,000 cells for a detour through building 4 and still found nothing in 5 s.

A new path replaces the old one only if the old one is blocked or costs at least a quarter more. Before that rule, two
ways of similar length took turns and the drone kept turning around between them.

## D31. A metre up counts as four
The first planner flew through a hole in the ceiling to reach a goal on its own floor, and then searched the floor above.
Height now costs four times as much, so the drone takes a detour on the same floor first. It still goes up when that is
the only way.

Unseen space counts 2.5 times on the way to a goal, because it may be a dead end. On the way home it counts ten times.
Without that, the drone tried to save distance on the way back and flew into a window it had not recognised.

## D32. Depth pictures in dust
Two rules keep dust out of the map without losing walls:

- Within 1.7 m, a cell only counts as hit if at least 15% of the rays that cross it end there. Dust stays below 7%. This
  applies only while many echoes stand alone, because it can also hide a thin wire.
- A pixel without an echo still proves that the first 1.5 m are free, so it clears leftovers from the map. It does not
  turn unknown cells into known ones, because glass gives no echo either.

## D33. A street in front of the building
The first worlds had nothing but flat ground outside, so a drone leaving through the door saw an empty picture. Every
building now has debris in front of it and a wall across the street. They are drawn with separate random numbers, so the
buildings themselves did not change. The dust model also drew the same faint blocks into every picture, which vision
tracked as if they were part of the world. It is now smooth.

## D34. The gyro offset is measured before launch
In long dusty flights the heading slowly turned away, by up to 10 degrees in two minutes and always at a steady rate.
Replaying the same recording could turn it the other way. The estimator had settled on a slightly wrong gyro offset in
its first seconds and kept it. The drone now averages its gyro over 2 s of standing still and starts vision with that.

| Replay of the same recording | Heading error, estimated offset | Heading error, measured offset |
|---|---|---|
| Building 1, 2 replays each | 5.5 and 7.1 degrees | 1.1 and 1.4 degrees |
| Building 4, 2 replays each | 8.6 and 2.4 degrees | 4.2 and 2.9 degrees |
| Building 5 | 11.1 degrees | 0.3 degrees |
| Building 8 | 0.4 degrees | 0.0 degrees |

If the drone does not stand still within 5 s, vision starts without it and the heading drifts as before. That will be the
normal case on the chest of somebody walking, so M6 has to get the offset from the dock instead.

The simulated motion sensor had no offset at all until then, which was too kind. It now gets a random one at every start
(0.17 degrees per second and 0.03 m/s2, one standard deviation) that also wanders slowly. These are typical figures for
a small sensor, not measured ones.

## D35. How exact a landing has to be
A flight passes if it lands within 0.5 m of its start, or within 2% of the distance flown if that is more. The 2% is the
drift target of the project, and it only matters for flights longer than 25 m. Goals must be reached to within 0.3 m,
or within 2% of the way flown to the goal if that is more (see D58 for why this was added later).

## D36. PX4 accepts vision up to 400 ms old
PX4 only uses measurements younger than `EKF2_DELAY_MAX`, 200 ms by default. Vision usually needs 70 to 200 ms and in dust
sometimes 300, so PX4 ignored part of it without a word. The limit is now 400 ms. The drone itself treats vision as lost
after 600 ms of silence.

## D37. No takeoff while the position moves
On an overloaded PC, PX4's position once ran 30 m away while the drone stood on the floor, and it took off anyway. The
position must now stay within 15 cm for 2 s before the motors start. If it moves more than 0.5 m sideways during the
climb, the drone lands again.

## D38. An overloaded computer voids a flight
On a busy PC vision comes too late and the drone fails for reasons it would never have in the air. A small program next to
the simulator times the same piece of work five times a second. If the PC is more than three times slower than at its
best for 5 s, the flight is void, whether it went well or not, and is repeated at most twice. A flight that is void every
time counts as failed. The probe knows nothing about the drone, and every report shows the measured slowdown.

## D39. OctoMap as a library, and no ROS on the station
The plan named the ROS package `octomap_mapping`. It publishes the whole map again after every scan and knows nothing
about storeys, so the station uses the same OctoMap library directly, through 100 lines of C++ that report only the cells
that changed. With that the station needs no ROS at all. The only thing it shares with the drone is
`interfaces/link.proto`, which keeps the layers apart more strictly than separate ROS domains.

## D40. The drone sends pictures, not maps
A depth picture is sent when the drone has moved 30 cm, turned 15 degrees, or waited 2 s, at most five times a second.
It is shrunk to 56x43 pixels of one byte (2 cm steps), 2.4 kB in all, and packed to about 1 kB since M5 (D60). A trip of 20 m takes 60 to 90 of them. Of the pixels
that are merged, the nearer side of an edge counts, because an average would invent a surface in between.

The link runs in a process of its own and keeps every scan of the flight, so a station that connects late gets them all.
If it crashes, the drone flies on.

## D41. The station takes the drift out of the map
Without correction the drone's drift ends up in the map. The station therefore fits every scan to the surfaces it has
mapped before and keeps one correction, a shift and a turn, with its uncertainty. Four things made it work:

- **Planes fitted to 5x5 pixels.** On a plane, one over the depth is linear across the picture, so a least-squares fit
  is exact and averages the noise away. Directions taken from neighbouring pixels alone were too noisy.
- **Surfaces keep the place where they were first seen,** when the drift was smallest.
- **Known floors give the height.** Before each fit, the floor in view is compared with the oldest floor mapped at the same
  spot. That catches errors of up to 60 cm, which are too large for the fit itself (see D45).
- **Walls as a compass.** Most walls meet at right angles. The direction of the first walls is remembered, and later
  walls correct the heading. Surfaces turned more than about 4 degrees away are ignored, and in a building whose walls do not
  agree on one direction the compass stays off.

| 24 buildings, fast tier | Walls within 15 cm, average | Buildings above 90% |
|---|---|---|
| No drift, no correction | 99.2% | 24 of 24 |
| 1% drift, no correction | 74.9% | 4 of 24 |
| 1% drift, corrected without the wall compass | 96.5% | 22 of 24 |
| 1% drift, corrected | 99.3% | 24 of 24 |
| 2% drift, corrected | 99.2% | 24 of 24 |

All generated buildings have right angles, so the third row is the honest expectation for a building without them.
The correction exists only on the station. The drone keeps flying in its own frame, and the station has to translate
goals back before it sends them.

## D42. How storeys and walls are found
A floor is a layer with at least 3 m2 of solid cells that have 60 cm of free space above, and floors are at least 2 m
apart. A column of the map is a wall if at least half of what is known between 0.3 and 1.9 m above the floor is solid, an
obstacle if only a little is, and a hole if there is nothing solid half a metre below the floor. Storeys get a permanent
number, because a cellar found later would otherwise shift all the others on the phone.

## D43. How a map is judged
In the frame the drone started in, without fitting the map to the truth afterwards. At least 90% of the wall cells must be
within 15 cm of something upright and real, every storey the drone flew on must be there, and no storey may be invented.
The judge also reports how many of the true walls next to seen space were found. `eval/remap.py` rebuilds maps from the
scans of earlier flights, so mapping can be improved without flying again.

## D44. Two faults of M2, found in M3
Building 10 passed the M2 tests by luck. Coming home through a dark, dusty street, the drone kept stopping, and in later
flights it landed 0.7 m short of its start with "no position left to hold on". There were two causes:

- **Restarting vision blocked the flow sensor.** The restart took half a second in the same thread. It now happens in the
  background.
- **The flow sensor went blind whenever the drone looked at something dark.** The simulated sensor judged the light on the
  floor by the picture of the forward camera. That was wrong, but it pointed at a real gap: such a sensor needs light, and
  the drone had none for it. It now has a small LED of its own (0.1 g, 0.1 W, assumed), good for about 2 m of height.

The test where every light fails is unchanged: then the flow sensor is blind too, and the drone lands.

## D45. What flights upstairs showed
The plan for M3 only asks for the right storeys on the map, but the drone has to get upstairs to map them. Eight buildings
were tried with a goal on the first storey (`python buzz.py go --world N --level 1`). The goal is reached in 10
and 22, and these two are now part of the flight tests. The others are open work for M4:

- **1, 5 and 16:** the drone knows where the goal is but not where the stairs are. It looks for a gap in the ceiling right
  below the goal, gives up when it makes no progress, and comes home. In 16 it found the stairs once in three attempts.
- **3:** the search for a path runs out of steps before the drone has moved, and it comes home.
- **13:** the drone climbs up the outside of the building to a first-floor window with intact glass, 4.4 m above the street.
  That is beyond the 3.5 m reach of the sensor that looks down, so when dust took vision away, nothing was left to measure
  movement. It landed at once, drifted 2 m and touched the glass. M4 has to keep the drone within reach of a floor
  whenever vision is weak.

- **4:** 5 of 10 flights reached the goal. The ceiling is closed, and the stairs are at the far end. The drones that got there had seen a
  broken window upstairs early on. The others looked for a hole below the goal and gave up.

These need exploration, which looks for stairs instead of flying straight at a goal. Since M4 the station does that. The flight
test `scout-upstairs` explores building 17 and has to map at least 30% of both storeys. That building was chosen with the fast tier, where
the drone did it in 5 of 5 missions. In building 15 it had found the stairs just when the battery called it home.

**The drone's own height jumps in stairwells.** When vision is lost above stairs, PX4 takes the height from the range
sensor that looks down, and takes every step and slab edge for a change of its own height. The error reached 0.5 m in
building 10. The station corrects its map as soon as it sees a known floor again. Since M4 the drone does too (D51), and the
cause is gone (D54).

## D46. The battery rule
The drone goes home when the energy it may use is no more than the way home needs. This runs on the drone, it is checked
50 times a second, and nobody can overrule it: while the battery is the reason to come home, goals and RESUME are refused.

- **May use:** what the gauge shows, minus the reserve of 20%, minus 2% because the gauge may be wrong by that much.
- **Needs:** 1.25 x measured power x (30 s + 3.5 s per metre of the way home). The pace is the slowest of 26 trips home
  measured in M2 and M3. The usual one took 2.8 s per metre.
- **The way home** is the shortest way through places it has flown through (D49), not the straight line.
- **If there is no way home,** the drone keeps looking for one until just enough is left to land where it is with the reserve
  untouched, and lands there.

PX4's simulated battery empties by the clock, so it says nothing about how the drone was flown. `sim/sensors/battery.py`
computes power from the real rotor speeds (to the third power), the lamp and the electronics, and shows the drone a gauge
that is up to 2% off.

## D47. Reasons to come home
In rising order: asked, link lost, vision lost, battery. A later one replaces an earlier one, never the other way round.
RESUME cancels only the first two, so the station can carry on after a short radio gap but cannot argue with a drone that
is blind or low on energy.

The link counts as lost after 8 s without any message. The station sends at least a heartbeat every 0.5 s. A drone that
never heard a station does not wait for one, so flights without a station still work.

## D48. Exploring
The station decides where to look next (`station/exploring`). It simulates the drone's camera at places it can fly to on the
3D map and counts the unseen space that would come into view, then takes the view with the most gain per second of flying
that still leaves enough battery to come home from there.

This is our own code: OctoMap for the map, SciPy for distances, and 250 lines of C++ for the camera. The ready-made explorers
were only compared afterwards, from their project pages and without running them:

| Explorer | Licence | ROS | Why not |
|---|---|---|---|
| [TARE](https://github.com/caochao39/tare_planner) | not checked | also ROS 2 (branch `humble-jazzy`) | made for ground vehicles, and the station has no ROS (D39) |
| [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros) | BSD-3 | built with ROS 1 tools, no ROS 2 version found | made for ROS 1, which this project does not use |
| [FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL) | GPL-3.0 | ROS 1, no official ROS 2 version | the licence would bind the whole station, and ROS 1 |

TARE is the one to try if our explorer turns out to be the weak spot.

- **Only the building counts.** Unseen space outside would attract the drone for ever. The building is taken to be
  everything under a ceiling it has seen, plus 1.5 m around it. Less than 1 m² of ceiling could be a lintel and does not count. That
  limit was 4 m² at first: in one of 25 missions the drone had seen 3.9 m² when it turned to the street, and explored that until the
  battery was low.
- **Space that stays unseen loses its attraction.** Glass, black surfaces and gaps behind furniture never show anything.
  Every look at such a spot that brings nothing halves its worth.
- **It looks around before it gives up.** With nothing worth flying to, the drone turns on the spot, a third of a circle at
  a time. Only when that shows nothing new either is the building called explored. In front of building 7 the first picture
  shows just a wall and no free place to fly to, and the station had ended the mission after 12 seconds.
- **The station suggests, the drone decides.** It may refuse a goal, give up on it, or go home at any time.

## D49. The way home
The drone keeps a web of places it has flown through (`flown_web`). Places it can see from each other are joined, so
loops become short cuts. On the way home it follows this web and needs no long search.

1. **Something small is in the way,** such as a wall that has moved on its map because the position drifted: it plans
   around it, back to the old way behind it.
2. **It may squeeze.** On the way out the drone keeps 20 cm from everything. On the way home it accepts gaps in which it
   nearly touches both sides, because it came in through one. Only through space it has seen to be free, though: next to
   every wall there are unseen cracks that lead nowhere.
3. **The way is blocked for good:** another flown way, and if there is none, any way the map allows, through unseen space too.
   But never below the floor it started from: with a wall in the way, the search once found the "free" unseen space under the
   building and sent the drone digging there.

Point 3 failed in 5 of 24 buildings at first. The search looks at 10 cm cells, and a detour that first leads away from home
made it look at millions of them. It ran out of steps, and the drone waited in front of the rubble until its battery was
low. Now a search that takes more than 60,000 cells starts again with an overview: rough costs on 20 cm blocks from
home outwards, which then guide the fine search. On the maps where it had failed, the fine search needs a few hundred
cells and both together about 0.1 s. The overview also proves when there is no way at all. Blocks of 30 cm did not work:
they reach past slanting walls and see ways that are not there.

## D50. The fast tier
One mission in the full simulator takes as long as in reality, and two fit on this computer at a time. A hundred missions
would take most of a day. The fast tier (`sim/fastsim`) needs about a minute of one processor thread per mission. It keeps the
drone's pilot and the station as they are and replaces what is around them:

- **Movement:** speed follows the pilot's wish with 0.25 s of lag. Walls stop the drone, and touches are counted.
- **Vision:** switches at random between good, shaky and lost, at the rates seen in the full tier for bright, dark, dusty
  and dark-and-dusty buildings. The position then drifts by 0.026, 0.06 or 0.25 m per square root of a metre flown. This was
  fitted to 33 flights of the full tier with about 600 m in total.
- **Depth pictures:** cast from the same building files, with the same faults as in the full tier.
- **Rubble:** blocks a passage the drone has come through, but only one that leaves another way home for a drone that needs 25 cm
  around its centre. A wall on one side only does not count as a passage, because that would be easy to avoid.

It leaves out PX4, OKVIS2-X, rendering, wind near walls and the time the software takes. It shows whether decisions are right, not
whether the drone can fly.

Measured for M4 with 144 missions, 24 buildings times 6 kinds of trouble, 5.0 km in total:

| Trouble | Came home | Of those in which it really happened |
|---|---|---|
| none | 24 of 24 | |
| operator RECALL | 24 of 24 | 23 of 23 |
| link lost | 24 of 24 | 23 of 23 |
| battery drops to 45% | 24 of 24 | 23 of 23 |
| cameras fail | 23 of 24 | 22 of 23 |
| way back blocked | 23 of 24 | 20 of 21 |
| all | 142 of 144 | |

The battery reserve was kept in all 144. "Came home" means it landed within 1 m of its start. In half of the missions it was within 9 cm.
The drone touched something in 13 missions, 37 times in all: 12 times while exploring, and 25 times on the way home with the way blocked.

The two that failed: in building 4 the drone flew home with dead cameras and landed 1.2 m from its start. In building 9 the way was blocked,
and it searched for another one until the battery rule made it land, 6 m away.

A version of the fast tier was too strict once: after a blind landing the simulated drone stood closer to a wall than its hull allows in flight,
and could not even move away. It counted as "no way home". Now it can always move away from what it is close to.

## D51. The drone corrects its position on its own map
In the first 144 missions, 8 of the 9 drones that did not get home had simply lost count of where they were. They landed 1.1 to 3.4 m
beside the start, and 6 of them had flown home with dead cameras. The station knows better (D41), but it cannot
help when the link is gone. So the drone now does the same for itself in a simpler way (`map_matcher`):

- Up to 250 points of every depth picture are compared with flat pieces of its own map. That gives a shift and a turn, weighed against
  how much drift is likely since the last picture. Where the surroundings say nothing, as along a bare corridor, the
  correction stays as it was.
- Every voxel remembers where inside it the surface was seen. With the voxel's centre alone the correction was
  up to 9 cm off, enough to miss a narrow door.
- Everything that enters or leaves the navigator is in the frame of PX4's position. Inside, it thinks in the frame of its map.

This works in the dark and with broken cameras, because the depth camera brings its own light. It does not work in
places the drone has not mapped, and thick dust blinds the depth camera too.

In the full simulator, a drone that had explored building 0 for four minutes came home with a position that was 2.9 m off, and
still landed 16 cm from its start. In the fast tier the position is off by 0.38 m on average at the end, and by 0.14 m after the
correction. It is not always an improvement: in 2 of 144 missions the correction made it worse by more than 15 cm, by 18 cm both times.

## D52. Vision sometimes comes back in the wrong place
In 2 of 38 cases in the recorded flights, the position jumped by more than 20 cm within two seconds of vision coming back
(by 0.46 m and by 2.3 m), and vision called itself fine. The first full exploring flight ran into this. The station trusted
the jump, and only 37% of the walls on its map were in the right place.

Now both the station and the drone notice it. If most points that lie close to a known wall do not lie *on* it, they look for a
better fit up to 30 cm further away, and accept it only if clearly more points agree. Floors do not count, because they fit after any
jump sideways, and new rooms do not count either. On the same recorded flight the map then has 98% of its walls in the right place.

Each scan also says how far the position may have drifted since the previous one. The drone adds that up from how
well it saw on the way.

The drone only looks for a jump within 3 m of flight after vision has come back. Before that rule, the wider search once
found a wrong place that happened to fit, on the stairs of building 4 with vision working well, and put the drone 1.2 m off.

A jump of 2.3 m, as once in building 13, is beyond this. The fast tier's drone jumps by 40 cm in 1 of 20 cases.

## D53. A fault test must prove its fault
Two of the five failure flights passed at first although nothing had gone wrong in them. The battery fault was written to the log
but never drained the battery, and in the rubble flight nothing came down. Both would have been reported as proof.

Now the judge fails a flight if its planned fault is missing, if the true charge did not drop, if the simulator refused the rubble,
or if the fault came only after the drone had already turned back. The output says what happened, where and when.

In the rubble flight the link is cut at the moment the rubble falls, so the drone finds its other way home without the station.

## D54. The range sensor must not give the height
PX4 v1.18 can take the height from several sensors, and vision is our reference. But within 5 m of the ground and below 1 m/s, which
is all of our flying, `EKF2_RNG_CTRL 1` makes the range sensor the reference instead (`isConditionalRangeAidSuitable` in PX4's
`range_height_control.cpp`). It assumes a flat floor. Over stairs that is wrong: a drone that sinks along a flight of steps keeps the same
distance to them, so PX4 believed that it hardly sank at all. In one flight down the stairs of building 10 the height
was off by up to 2.1 m, and the drone flew into the steps.

- `EKF2_RNG_A_HMAX` is now 1 cm, so the range sensor never steers the height. It still measures the distance to
  the floor, which the flow sensor needs to turn angles into speed.
- When vision is lost, the barometer holds the height. Its assumed noise is now 0.5 m instead of 3.5 m, which is meant for wind. The simulated
  barometer has noise of 3 Pa, about 25 cm, and no slow drift. A real one drifts with the weather and with doors that slam, so this has to
  be measured on the real drone.

## D55. Three ways out of a dead end
**It finds itself again while it sinks.** If nothing measures movement any more, the drone lands (D20). Above a stairwell a gap of
2.4 seconds was once enough for that, although vision was back before the floor was. Now it stops sinking and carries on home if the
position has been good for 1 s, matches the drone's own map, there is room below, and it had been blind for less than 4 s. It does
so at most three times per flight. After a longer gap the position can be metres off, and then landing is the safer choice: one
drone "recovered" while it lay on the stairs, and tried to fly on from a place it was not in.

**It does not know how far it slid.** While nothing measures movement, the uncertainty of the position grows by 15 cm per
second. After blind moments of 2.6 and 3.7 s it had been off by 0.3 and 0.6 m. Two more things were needed for the drone to find itself again:

- It draws nothing into its map while it lands blindly. In building 16 it slid 0.6 m along a wall, drew every picture in the
  wrong place, matched the next one with that copy, and was sure of itself all the way home.
- It then compares all places up to 1 m around on a 10 cm grid and takes the one where most of the picture fits, until its place is certain in
  both directions. That takes 1.2 ms per picture. In the same mission, the position was off by 1.0 m after the slide, and by 0.07 m on its map
  when it came home.

**It tries another way.** In front of the edge of a pane the drone sometimes had a path but did not move along it, because it kept
its distance from something the map does not show as a whole. After 8 s it used to give up the goal. Now it marks the place ahead as blocked and
looks for another way, twice per goal.

## D56. Pictures that come too late
PX4 throws away vision that is older than 0.4 s (`EKF2_DELAY_MAX`). On this computer a picture takes 60 to 90 ms to work out. With other programs
using ten of its 16 threads and two flights at once, it was up to 0.4 s. The drone then believed that vision was good, while PX4
flew without it. In the worst flight of M4, which ended on the stairs of building 10, 13% of the pictures came later than 0.39 s. In
another one only 77% of the walls on the map were in the right place, after a 40 cm slide with "good" vision.

- **On the drone:** a picture older than 0.35 s never counts as more than weak, so the drone slows down.
- **In the tests:** a flight in which more than 2% of the time had pictures older than 0.3 s is void and gets repeated, whether it went
  well or not. If it had the computer to itself, it fails instead, because then the drone's own software is too slow.
- **While testing:** a second flight only starts when at least 6 threads are idle (`runner/turns.py`).

**This matters for the hardware.** The cores of a VOXL 2 are slower than those of this desktop, so the time for one picture is the first thing to
measure there. It should stay below 0.2 s. It also grows during a flight, because OKVIS2-X remembers more and more places: from 60 to 90 ms in
three minutes on a quiet computer, and from 120 to 340 ms on a busy one.

## D57. The position jumps at the edge of a stair
Without vision, PX4 moves by its flow sensor: an angle times the distance to the floor. PX4 estimates that distance and the speed together,
and both sensors correct both. When the drone passed the edge of a flight of stairs in building 10, the distance went from 0.65 m to
3.4 m at once. For half a second PX4 blamed part of that on the speed, and its position moved by up to 0.7 m the wrong way. This
happened in 3 of 15 flights over these stairs. The drone put itself right on its own map (D51), but the station only searches
35 cm around (D52), and drew the rest of the building beside the first part.

- **The drone tells the station.** Every scan now also says where the drone is on its own map (`own_map`). If both disagree by
  more than 12 cm over the last three seconds, the station tries the drone's answer too, and takes it if 20% more of the points fit.
  Replayed on 32 recorded flights it was taken in two of them, whose walls went from 70% to 99% and from 90% to 100% in the right place. The
  other 30 maps did not change.
- **Vision can slide too.** At the top of the same stairs, vision called itself good while it moved 0.3 m/s too fast. It is now cut off
  if it disagrees with the flow sensor by more than 20 cm in one second or 35 cm in three (before: 30 cm in one second), and the size of
  the slide goes to both maps, so that they search far enough.

Nothing was changed in PX4. Giving it a speed that we work out from flow and distance ourselves would avoid the jump, and is the next
step if real flights show it often.

## D58. The heading drifts with the gyro offset, and what a goal may be off
In the final test run of M4, one of 24 flights failed: upstairs in building 22 the drone stopped 0.305 m from its goal, and the limit was
0.30 m. The error was a rotation. The heading had turned away by 4 degrees within a minute. Over 134 recorded flights the drift of the heading
follows the gyro offset measured on the ground (correlation -0.71): the simulated offset fades with a time constant of 300 s, because
Gazebo treats a constant offset and a slow wander as one thing. Vision holds on to the value from the ground.

That was not intended, but it is realistic, so it stays. Bosch gives +-0.015 degrees per second and kelvin for the BMI270. After a minute, the
typical simulated offset has changed by 0.03 degrees per second, as much as that sensor does over 2 K. In flight it will warm up at least that much.

Vision could adjust the offset more freely. Replays of recorded flights with different offsets, 2 to 5 of each, mean error of the heading at the end:

| `sigma_gw_c` | Offset constant | Fades as in the simulator | Sensor warms by 10 K |
|---|---|---|---|
| 2e-5, as it was then | **0.8** degrees | 1.4 | 2.6 |
| 1e-4 | 0.9 | 1.5 | 1.8 |
| 3e-4 | 1.3 | 1.4 | **0.5** |

The long recording from building 4 is left out: vision came apart in 2 of its 6 replays, whatever the setting.

So for now it makes no difference, and the setting stays. **If the real sensor warms up by more than a few kelvin in flight, set it to 3e-4.** These replays lasted about a minute. Over five minutes it does make a difference, so it is 3e-4 since D81.

**The limit for goals was changed after this flight.** A fixed 0.30 m was chosen for goals about 10 m away. This one was 19 m away, and the
error was 1.6% of the way, within the 2% drift target. Goals are now judged like landings: 0.30 m, or 2% of the way flown there if that is more.
Three more flights of the same trip were 0.14, 0.20 and 0.27 m off, which would have passed the old limit too.

## D59. How far the simulated radio reaches
`sim/link` weakens the signal with the distance and with everything on the straight line between station and drone:

- **Distance:** 40 dB in the first metre and an exponent of 3, as [Kang and Seo](https://arxiv.org/pdf/2009.11794) measured indoors at 2.45 GHz.
- **Walls:** from their thickness, with the constants of ITU-R P.2040-2. For 25 cm of concrete that gives 18 dB, and Kang and Seo measured 17.8.
- **Fading:** 4 dB up and down while the drone moves, because reflections add up differently every few centimetres.
- **The radio itself:** 18 dBm, half of the packets lost at -92 dBm, 1 Mbit/s. Typical for a small slow 2.4 GHz radio. **These are assumptions**, to be replaced by those of the real one.

What it leaves out: the way around a corner through open doors. A real radio will sometimes reach further than this one. Interference is left out too, and makes it worse.

The station stands where the drone took off, 1.3 m above the ground. In 24 buildings (fast tier) it heard nothing for 16% of the time while exploring, for up to 23 s at a stretch.

Rate, delay and extra loss can be set. With 100 kbit/s, 0.3 s delay and 30% of the transmissions lost on top of the walls, 47 of 48 missions came home, and all 48 maps were complete.
RECALL then took 0.4 s in half of the cases and 4.8 s at worst. With the normal radio it was 0.1 s, and 8.0 s for a drone that was behind walls at that moment.

**One rule changed after a failure.** The map had to be complete after every mission. In one of 168 the drone could not get past the rubble, had to land behind it, and 37 scans never
arrived. No software can send through a wall that the radio does not get through, so the map now has to be complete whenever the drone comes home. That it did not come home still counts as a failure of its own.

## D60. UDP, and the drone remembers what has arrived
Until M4 the link was a TCP connection. TCP repeats lost data in order, so after a gap a RECALL would have to wait behind everything sent before it, and a connection
that is cut has to notice that first. Now every message is a packet of its own. The drone keeps all scans and sends those again that the station has not confirmed.

Pictures became smaller for this: the difference to the pixel on the left, packed with zlib, is 1.0 kB on average instead of 2.4 and 1.4 at most, so a scan fits into one packet.
An exploring flight needs about 21 kbit/s in both directions together, and up to 78 for 5 s while it catches up after a gap.

**How fast the drone sends** follows from what it measures. It waits the usual round trip plus 0.3 s before it repeats a scan (as in RFC 6298). When round trips get longer, packets are queueing in the radio,
and it sends fewer at a time, because the status would have to wait in the same queue. A lost packet alone hardly slows it down: behind walls that is normal. At first it repeated after a fixed 0.5 s. On a radio
with 64 kbit/s that sent every scan more than twice, and 30 s after a gap it was still 30 scans behind.

**Restarts:** both ends choose a random number when they start. Without that, a station that restarted in flight would have waited for scan 0 for ever, and one that kept running would have taken the first scans
of the next flight for ones it already had.

Ready-made transports such as QUIC or reliable DDS were not tried. They deliver streams or topics, and would not know that only the newest status counts and that a
new request makes the old one worthless. Our two ends are 150 lines of C++ and 130 lines of Python without sockets or clocks, so they are tested without waiting.

## D61. The operator's RECALL goes first
Every packet to the drone carries the newest request, and there is only ever one. RECALL therefore overtakes everything by design, also a RESUME that is still on the air: the station sends
RECALL even if the drone is already coming home for another reason.

Inside the station RECALL does not wait for the map either. At first it did: with more than 5 scans waiting, nothing was decided at all, and after a gap that would have taken 2 to 3 s.
The fast tier now fails a mission if the drone does not turn back within 9 s of a RECALL.

A drone that cannot hear the RECALL has been without a station for a while and comes home by itself after 8 s. So the worst case is 8 s.

## D62. Somebody else reads the code before a milestone ends
Before M5 was committed, a reviewer that had not written the code read all of it, and found four serious mistakes that 240 tests had not shown: RECALL waiting for the map, a map that is lost when
either end restarts, a drone that stopped sending 10 s after landing, and a slow radio choked by repetitions. The tests missed them because the fast tier skipped just those parts: it asked the mission logic
directly, switched the radio back on after landing and gave it 60 s. Now the drone's own rule for the end of a flight is used in both tiers, a failed link only works again once the
drone has landed, and then the map has to be complete.

## D63. Flight tests on a computer that does other work too
On 24 December other programs used 6 to 16 of the 16 threads for hours. Half an hour of the suite gave 13 void attempts, and flights failed that had nothing wrong with them. So:

- **`--pace 0.5` simulates at half speed.** Every program gets twice the time for each simulated second. The simulator, the radio, both ends of the link, the station's clock and all time limits slow down
  together, so waiting times keep their meaning. Vision still has to be as fast as on a real drone: its real time per picture is held against the budget.
- **A further flight** starts only when all others are in the air, because before that nobody sees what they need, and only while 8 threads are idle (4 at half speed), measured over 10 s. It was 6 over 3 s.
  This also holds for repeated flights, which used to start again beside one that was just taking off.
- **The processor budget** now compares with an idle computer. The same hover used 0.53 cores on a quiet evening and 1.12 on this night. A small fixed piece of work is timed five times a second during every flight, and
  the processor time is divided by how much longer it took than in the best flight ever on this computer. The limit for that figure is 0.65 cores. With little else running, our own simulator alone makes the
  work take 1.55 times as long, so that is about the same as the old limit of 1.0 measured cores. The measured figure is still printed, and went up to 1.5 on this day. The correction is not perfect: the busier the
  computer, the higher the corrected figure still is. How much the real module needs can only be measured on it.
- **Late pictures** make every flight void, also the only one in the air, because other programs hold vision up as well. Vision that is always slow still fails: by its usual time per picture, compared with an idle
  computer (limit 130 ms, 35 to 95 in 28 flights), and because void three times is a failure.
- **Flights to a goal** use a radio that walls do not weaken. With walls, go-04 heard nothing for 8 s and came home before it reached its goal. That is what it should do, but it says nothing about
  flying to a goal. The same goes for the test that explores two storeys. All other exploring flights keep the real radio.
- **What the radio does to exploring:** the station chooses the goals, so the drone explores only as far as the radio reaches. In building 17 the signal upstairs sinks to -110 to -137 dBm, and below about -95 nothing gets through. With the real radio the drone lost
  the link five times, came back into reach each time and carried on, and then went home with 62% battery left and 49% of the building seen. That is safe, but short. Exploring on without a radio would need the
  planner on the drone.

## D64. When PX4 stands still, it loses its way, but only in the simulator
PX4's bridge to Gazebo stamps every motion sample with the time it arrives, not the time it was measured (`GZBridge::imuCallback`). If another program holds PX4 up, the samples that have piled up all get nearly the same time, and
PX4 adds up turns and accelerations wrongly. A real motion sensor is read with its own clock.

Tried on purpose, with trips through building 0 at half speed: with PX4 stopped for 50 ms of simulated time every second, the heading was 5.3 degrees off at worst instead of 0.8, and the drift 2.7% instead of 0.6 to 1.6%. With 150 ms it
could not take off. PX4 then writes `Accel #0 fail: TIMEOUT`. Ten of the 362 flights recorded so far have that line, and some of the drift blamed on vision was probably this.

So a flight is void if PX4 says so, or if every program on the computer stood still for more than 40 ms of simulated time. Patching the bridge would mean compiling PX4 ourselves. We use the published image.

## D65. A test has to be able to fail
Another reader went through the test rules before the commit and found that some of them could not fail:

- The test for dropouts passed if the drone just went home. In the fast tier that is what 19 of 24 did: after 20 s without a radio they were home before it came back. A dropout now lasts 13 to 14 s, and the drone has to turn round
  again and carry on.
- A crash of the vision program was written down as `-0.000` and never noticed.

## D66. What the last test flights of M5 showed
On a quiet computer, 21 of the 25 flights passed at the first try and none was void. The other four passed when repeated, two of them after their set-up was corrected (D63, D65). Not solved:

- **The map can be shifted.** In go-04 and go-10-up1 only 85% and 88% of the walls were within 15 cm, instead of 90%: the drone had drifted by 15 to 20 cm along a wall before it saw anything to line up with. The rooms had the
  right shape. The same flights gave 91 to 100% in the 15 other tries since M3. The limit stays as it is. Correcting old scans as well, once the drone is back at a place it knows, would remove this.
- **It flies too close to some things:** 1.1 cm from the edge of a floor slab on the way upstairs, and 1.9 cm from a pane of glass. Nothing was touched. Its position may be off by more than that.

## D67. One frame for drone and operator, from the dock on
As long as the drone sits in the dock, both move as one. Every status in that time lines their frames up again, so they start from the same place at the moment of takeoff. After that, the operator's own tracker drifts, and two things
correct it: radio ranges to the drone, and their depth pictures laid over the drone's map. The station sends the drone the operator's place with an honest error, and the drone looks for the dock only while that is below 0.6 m.

## D68. The dock: a funnel, five small markers, and specks
The first version followed the published numbers and failed in the full simulator. What changed, each after looking through the drone's own camera at the moment it failed:

| Seen | Change |
|---|---|
| Vision had nothing to hold on to in front of a white board and a smooth chest | Black specks printed around the markers, and a vest with pockets and straps on the simulated operator |
| A slip of 3 cm to the side, and both small markers were out of the picture | Five small markers in a row instead of two |
| The drone sat 3 cm off, towards the chest, the only side without a guide | Guides on all four sides |
| The markers were clear in the picture, but the detector took 30 ms for each and fell behind | It looks at two thirds of the resolution, which takes 11 ms. After that 15 instead of 14 of 16 trials ended in the seat, and 9 instead of 6 at the first try |
| The lamp at full power 10 cm in front of the board blinded the cameras. In dust it switched itself off, and the board vanished in the haze | While docking, the lamp follows the distance and not the brightness |

## D69. What the drone may believe in front of a chest
- **Vision that calls itself lost may still be right.** The markers cover a small part of the picture, and the estimator then reports too few matches although it is right to the centimetre. That passes as weak vision, but
  **only while markers are in sight**. The first version of this rule also held while the drone was still searching for them, and in one trial it flew 600 m away, sure that it stood still.
- **A gap of 0.7 s without vision** no longer ends an approach if the markers are in sight. Going down takes 0.3 s.
- **A dock that seems to jump by a few centimetres** is mostly the drone's own position being corrected. Somebody who walks is recognised by their speed.

## D70. A drone that starts from a chest never stands still
Up to M5 the drone measured the offset of its gyro on the floor before takeoff. On a swaying operator that never works, and with the setting for a known offset the heading was 5 degrees off after a flight. Now vision works the offset out in flight,
with the loose setting that D58 had already tried: 0 to 1 degree in most flights. Since D81 every flight uses this setting.

The station had the same blind spot. It took the takeoff point for the ground, so its floor plans were cut 1.4 m too high, every room was drawn as one obstacle, and the drone explored little. No test of the fast tier had noticed, because they only looked
at the docking. The station is now told the height of the dock, to within 0.3 m.

## D71. What counts as met, docked and touched
Both tiers use the same judge (`eval/dock_report.py`), and only the truth from the simulator:

- **Docked:** seated, and within 2 cm of the middle both when it came down between the guides and in the end. The 90% count standing trials with working radio and cameras. Trials that are void every time count as not docked.
- **Met:** within 1.5 m of the dock while the operator walked and the drone was on its way home. More than 3 m away for more than 5 s after that means it has lost them again.
- **Touched:** any contact with the operator's body or the board. Ledge and guides are meant to be touched while it seats itself.
- A flight in which nobody walked, or the drone never came near, proves nothing about meeting, and says so.

## D72. How the conditions are compared
`python buzz.py eval` flies the same 24 buildings lit, dark, dusty, with a radio that fails for good, and with an operator who walks about, each with a 10 cm and a 15 cm drone. Only the condition changes, not the building.
The 15 cm drone keeps 2.5 cm more distance and gets a dock of its size. It exists in the fast tier only: a second airframe in PX4 would have to be tuned first, and nobody plans to build it yet.

The two tiers are never added up. Where they differ, the page shows it: in dust the full simulator explored 12% of three buildings, the fast tier 34% of all 24.

## D73. Pictures travel last
The phone shows what the drone's left camera sees, at half size, or its thermal camera. A picture is a JPEG of about 5 kB (thermal: 0.4 kB) in parts of 1100 bytes, so a lost packet costs one picture and not the radio.
- **Status, then scans, then pictures.** A picture never makes the map or RECALL wait. The drone finds out how much room the radio has, and never uses more than 480 kbit/s, half of what a good one carries.
- **Nothing is sent again.** By the time a lost part had arrived a second time, there would be a newer picture.
- **Nobody looks, nothing is sent.** The page asks for one picture at a time and stops when it is hidden. Then the drone does not even compress one.

A video codec would need less radio per picture, but loses everything up to the next key picture whenever a packet is missing. Behind walls that is most of the time.

## D74. "Heat signature here"
The drone only reports which pixels of a scan are more than 6 K warmer than most of the thermal picture. The station turns them into places, and into a marker once it has seen the same place from three spots at least 30 cm apart. A marker says where it is
warm. It does not say what is there, and nothing in the software tries to find out.

| Problem | Answer |
|---|---|
| Two of 31 markers were on a wall in front of the warm thing. One pixel of a scan covers 2 x 2 depths and keeps the nearest one, so heat seen through a hole counted as being on its edge | The drone leaves out warm pixels with depths more than 0.6 m apart, and the station wants a third of **all** warm pixels at one distance, also counting those without a depth. After that: 0 wrong of 29 |
| Mirrors and glass show rooms that are not there | What lies behind a known wall is not believed |
| Dust gives false echoes | Something solid has to be on the map within 30 cm of a marker |
| Something warm that moves would leave a row of markers | Its marker stays where it was, and only follows once it has been at rest for 10 s |

In all 24 buildings with their own light and dust the drone marked 29 of 79 warm things, in good light and clean air 37. It saw 52% and 65% of the floor there. The rest was in rooms that it did not get to, in dust, or below the thermal camera, which
only sees 22 degrees down.

## D75. What PEEK does
The brief names the button but not what it does. It is now: through the next opening, 3 m at most, one look all the way round, and straight home. An opening is a place with walls close by on both sides that gets wider in front of it and behind it
(`station/exploring/openings.py`). If there is none, the page says "found no opening" and the drone comes back.

## D76. A web page with its own authority
The page is TypeScript without a framework and comes from the station. The phone needs no app and no internet. What we had planned cannot work, though: no browser accepts a certificate from a QR code. So the station has a small authority of its own that
can only vouch for private addresses, and the operator installs it once. The secret in the QR code then decides who may press buttons. See [phone.md](phone.md).

## D77. Called back in the dock
RECALL during takeoff made the drone turn round between the guides of the dock, and it brushed one of them. Now it accepts at once, and the page says so, but it flies the 0.8 m out of the dock first. That takes about 3 s. It holds for every reason to come home.

The scripted phone found this by accident. No test had pressed two buttons that quickly.

## D78. A press during takeoff
SCOUT pressed while the drone climbed was confirmed only once it hovered and took its first goal: after 1.6 and 2.7 s in two test flights. Pressed right after LAUNCH it could even have said "no answer" after 6 s, although the drone did go scouting later.
In the dock, SCOUT and PEEK have always been confirmed by the launch they lead to. Now the same holds during takeoff, unless the drone has already been called back.

## D79. What the last test flights of M7 showed
33 flights of the full simulator, on 27 December, while other programs used the PC for part of the time. All those that failed were flown again:

| Round | Flown | Passed |
|---|---|---|
| All flights | 33 | 21. Four of the other 12 were void every time, because the computer was too busy |
| The 12 again, after two corrections (D78, and a time limit of the runner that did not know a drone can come home without ever hovering) | 12 | 8 |
| The 4 again, `dock-follow` without a second flight beside it | 4 | 2 |

So 31 of 33 have passed at least once, and two have not. The older recordings of the same flights were judged again by the same rules, to see whether M7 had made anything worse. It had not, as far as so few flights can tell:

- **`dock-link` and `dock-follow` fail by their map.** Before M7, 0 of 2 and 2 of 6 recordings pass. So this was open when M6 was finished, and should have been written down then. In both, vision drifts by 2 to 8% of the way instead of about 1%. The cause was found later, see D80.
- **`scout-upstairs` leaned on a pane of glass** for 5 s, once in 5 flights through building 17. The drone does not notice yet that it is pushing against something it cannot see.
- **`scout-blind` landed 0.71 m off**, once in 5 flights. With dead cameras its odometry was right to 2 cm for 45 s, but the map had been matched 0.7 m too far along a wall before (see D66).
- **`dock-stand` found nothing to hold on to** with its cameras once, went home by itself and docked.

## D80. Why the maps were bent: vision forgot the gyro offset
In `dock-link` the drone's heading turned away by 12 to 46 degrees, and 12 to 46% of the walls were drawn in the wrong place. Suspected and ruled out by looking at the recordings:

- **Somebody walking through the picture.** They stood still until 60 s. The heading was off by 8 degrees before that, mostly while they were out of sight.
- **The building.** Flights from the floor in the same building ended about 1 degree off.
- **Working the offset out in flight as such (D70).** Replayed without interruption, the same recording stayed within 2 degrees, three times out of three.

What it was: after 3 s without a usable picture, vision starts again in flight. On a flight from a chest nothing had been measured at rest, so the new estimator began with an unknown offset, and it was thrown into the poor view that had stopped the last one.
A recording of `dock-link`, replayed from its restart at 58 s on:

| The new estimator starts with | Offset it settles on, true is 0.7 mrad/s | Heading after 42 s |
|---|---|---|
| nothing, as before | -17 to -25 | 45 and 52 degrees off |
| what the last one had learned, trusted to 0.3 mrad/s, as now | 0.5 to 0.9 | 0.0 to 0.8 |
| the same, trusted to 1 mrad/s | 0.4 to 0.8 | 0.1 to 1.5 |
| the same, trusted to 3 mrad/s | -1 to -6 | 5 to 19 |
| the true offset | 0.65 | 0.0 and 0.1 |

It called its own tracking good all the time. Now the drone remembers what vision has worked out (`onboard/buzz_core/src/learned_offset.cpp`) and hands it to the next estimator. An offset beyond 15 mrad/s is not believed.

| `dock-link` in flight | Before, 27 December | Now |
|---|---|---|
| Passed, not counting void ones | 0 of 3 | 5 of 5 |
| Walls within 15 cm | 54 to 88% | 92 to 97% |
| Heading at the end | 12 to 46 degrees off | 2 to 10 |

`dock-follow` had another cause as well, see D82.

## D81. An offset measured before takeoff goes out of date
Looking for D80 showed a second, slower error. A flight from the floor measured the gyro offset at rest and then held on to it, but the offset changes as the sensor warms up. In 11 of 59 kept flights from the floor the heading ended more than
10 degrees off, in the worst one 30. The maps hardly suffered, because the drone keeps lining itself up with the walls it has already mapped.

`sigma_gw_c` says how quickly the offset may change. A recorded flight of 5 minutes, replayed as a whole, twice for each setting. In the first column an offset of 5 mrad/s, fading like the one of the simulated sensor, was added to the recording:

| `sigma_gw_c` | Heading at the end, offset about 5 mrad/s | Heading at the end, offset about 0.8 mrad/s as recorded |
|---|---|---|
| 2e-5, as before | 22.3 and 22.9 degrees off | 3.1 and 2.9 |
| 1e-4 | 5.5 and 6.2 | 2.4 and 2.9 |
| 3e-4, as now | 1.2 and 0.5 | 2.0 and 1.8 |

So there is one setting for all flights now, and a restart takes what vision has learned in flight before what was measured at rest.

It has a price. Replays of 60 to 72 s with an offset that was right to begin with ended up to 2 degrees worse with the loose setting, as vision follows its own errors a little.

All 33 flights with D80 and D81: 30 passed. In the 23 of them that measure the offset at rest, the heading ended 1.5 degrees off on average. Older flights of the same names: 2.2. The long ones gain most: `scout-00` 3 degrees instead of 2 to 24,
`scout-upstairs` 4 instead of 3 to 28. Not all do: `go-22-up1` ended 9.2 degrees off, and 0.4 to 7.0 before. Each was flown once with the new setting, so this is a hint and not a proof. The three that failed:

- **`dock-follow`** by its map, 69% of the walls within 15 cm (D82).
- **`dock-stand`** came down 26 mm off the middle of the seat instead of 20, and the guides put it right. That happened before as well.
- **`darkness`** by its map, 89%. It fails like this now and then since M7: with dead cameras the drone lies on the floor, believes that it slides on, and does not notice that it has landed.

## D82. The map pulled the drone away from a position that was right
In one `dock-follow` the position from vision was never more than 0.2 m off while its map was being bent. The error came from the drone lining itself up with its own map: within 2 s, while vision was starting again, the correction moved
by 0.5 m to a place that fitted better and was wrong. The drone then flew 0.4 m the other way to "hold" its position, and drew the next rooms there.

Over 115 kept flights of 27 December the correction does help. On flights from a chest the drone is 0.12 m off on average, and 0.16 m without it. But it made only about half of the flights better.

To see why, nine flights were recorded with everything the correction gets, and replayed 3 times for each setting, shaken by 3 mm each time. The same recording can end 0.1 or 0.5 m off, so a single replay says little. Average error of the position:

| Setting | Mean | Worst |
|---|---|---|
| as before | 0.117 m | 0.56 m |
| a picture only counts if half, or 70%, of it fits | 0.122, 0.118 | 0.64, 0.56 |
| a step away from the last sure place has to fit better | 0.116 | 0.56 |
| no search for a jump when vision comes back | 0.117 | 0.56 |
| twice the usual drift of vision allowed for | 0.143 | 1.27 |
| half of it | 0.094 | 0.47 |
| a quarter of it | 0.085 | 0.36 |
| **half of it while vision works, all of it while it is lost, as now** | **0.090** | **0.36** |

So stricter rules for a good fit did not help, although that was the first idea. What helps is to believe vision more. The gentlest of the good settings was taken: while vision is lost the drone needs its map, and nothing changes there.
A test flies past a cupboard that was pushed 20 cm aside. It pulls the drone along by 1 cm now, and by 20 cm before.

In the full simulator, all 33 test flights were flown before and after, `dock-follow` and `dock-link` several times more. Average error of the position on the drone's own map:

| Flight | Before | Now |
|---|---|---|
| `dock-follow` (4 and 5 flights) | 0.19 m | 0.06 m |
| `dock-link` (6 and 12 flights) | 0.15 m | 0.15 m |
| all 30 kinds of flight that can be compared | 0.063 m | 0.062 m |

So it helps where the map had pulled the drone away, and changes nothing elsewhere. The heading does not depend on it: 1.55 and 1.60° in the replays.

Two weaknesses are left:

- **While vision is lost the map can still pull the drone away.** In `20261227-202901-dock-link` it moved the drone 0.4 m within 3 s, although the floor sensor had measured the movement to 8 cm. Of 24 such jumps in 313 kept flights 9 made the
  position worse and 2 better. The replays could not tell the settings for this moment apart (half the drift there too: 0.094 m), so it was left as it is.
- **`dock-follow` is now spoiled by the heading**, 3.3° off on average, and not by the position any more. Its map is right for 88 to 94% of the walls, and 90% are asked for.

## D83. The drone comes down by where it swings, not by its own speed
Before publishing D80 to D82, the new version was compared with the published one on 97 dockings of `phone-peek`, in alternating blocks so that the computer was equally busy for both. The new one came down 13.2 mm off the middle on average, the old
one 9.8, about a 1 in 100 chance if nothing had changed. No cause was found in the flying: the error of the speed, the drift of the heading, the swing and the error of the markers were the same for both.

But the same 96 landings that can be judged showed what spoils a landing in either version. When it decides to come down, the drone knows where the dock is to 3 or 4 mm. It takes 0.2 s until it is between the guides, and there it slides on. In the
worst landings it moved at 4 to 14 cm/s and believed it was 1 to 6. Over all moments above the dock its speed is off by 6.5 cm/s, while it swings at 10. The error is noise and not a delay: no shift in time makes it smaller.

The markers tell more. Where the drone will be over the dock 0.2 s later follows from the way it has moved over the dock in the last 0.12 s and 0.24 s, and from its setpoint, which already knows where a swaying dock is about to be.

**A first version did not work.** It left the setpoint out and asked for this on top of the old conditions. It landed more exactly, at 8.9 mm on average, but good moments became so rare that 7 of 24 dockings of `phone-peek` failed (published version: 3 of 24 next to them), and
4 of 12 other flights gave up after six tries.

**So the new condition now replaces the old ones** instead of being added to them. The long waits of that version were good for something: 1771 s above the dock are on record now, in 156 flights. The three numbers were fitted on the older flights and
tried on the newer ones, and the other way round, and came out nearly the same (1.65, 0.51 and 0.24 against 1.62, 0.47 and 0.24). Each line below is for flights that the numbers were not fitted on, old / new:

| It comes down when | Good moments per 100 s of waiting | Average miss at the first one | More than 2 cm off |
|---|---|---|---|
| its place and its own speed are right for 0.15 s (published) | 7.6 / 10.9 | 14.5 / 16.3 mm | 17% / 30% |
| and it swings to a place within 11 mm (first version) | 4.6 / 6.6 | 13.4 / 15.2 | 10% / 25% |
| **it swings to a place within 8 mm, seen with the setpoint (now)** | **17.6 / 18.6** | **11.3 / 11.0** | **8% / 9%** |
| the same, and that for 0.15 s | 6.7 / 7.1 | 13.1 / 12.1 | 17% / 10% |
| the same, and its own speed is below 6 cm/s | 11.6 / 10.5 | 11.3 / 10.6 | 6% / 5% |

The error of the prediction falls from 11 to 7 mm sideways and from 15 to 11 mm lengthwise with the setpoint. Waiting for the good moment to last makes it worse: by then it is over. The misses in the table are larger than in flight, where the drone still
steers on the way down.

**If the operator sets off** just when the drone is about to come down, the drone cannot know. It decides sooner now, so that happens more often: it sat down on somebody who had just set off in 578 instead of 465 of 3000 simulated tries. What counts is the harm in
that. Bad seats on somebody walking: 102 instead of 92, the same within chance. Touches of the board: 298 instead of 441, because the drone spends less time in front of the chest. Two unit tests had limits on how often it sits down, not on the
harm. One limit now is on bad seats (at most 1 in 15 of those who set off; it is 1 in 20), the other went from 1 in 5 to 1 in 4 of 25 tries, and the latest moment after setting off from 0.75 to 0.9 s.

**In the full simulator**, `phone-peek`, all rounds of these two days together. The first three versions flew in alternating blocks, the last one on its own afterwards:

| Version | Docked | Tries | Average miss | More than 2 cm off | Touched the operator |
|---|---|---|---|---|---|
| Published | 66 of 72 | 2.0 | 10.7 mm | 5 of 71 | 8 |
| With D80 to D82 | 43 of 49 | 1.8 | 13.2 | 6 of 49 | 5 |
| And the first version of this rule | 17 of 24 | 3.3 | 8.9 | 1 of 18 | 2 |
| **And this rule** | **24 of 24** | **1.2** | **8.6** | **0 of 24** | **1** |

2 mm between the first and the last line may be chance (1 in 6), but six failed dockings in 72 against none in 24, and 2.0 tries against 1.2, point the same way. Of 12 flights of `dock-stand`, `dock-leave`, `dock-walking`, `phone-buttons` and `phone-recall`, all
docked, 11 of them in the first try. One came down 20 mm off, which is the limit. `dock-follow` failed twice more: in its dust the drone loses sight of the markers and gave up after six tries, and once its height slipped by a metre in 5 s
while it climbed, so that the second storey was drawn in the wrong place. Such slips are old: 27 of 277 flights with several storeys had one before D80, and 2 of 38 since. Vision alone keeps the height, and nothing checks it.

The full round of the 33 test flights with this version: 32 passed, `dock-follow` among them with 95% of the map right. `go-22-up1` stopped 36 cm from its goal. With D80 to D82 alone it had been 27.
