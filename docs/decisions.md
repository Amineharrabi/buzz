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
drift target of the project, and it only matters for flights longer than 25 m. Goals must be reached to within 0.3 m.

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
