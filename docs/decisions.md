# Decisions

Newest last. Each entry says what was chosen, why, and what would change it.

## D1. PX4 v1.18.0, Gazebo Harmonic, ROS 2 Jazzy, Ubuntu 24.04 (2026-12-23)
PX4 v1.18.0 supports Harmonic on Ubuntu 24.04, and Gazebo recommends the Harmonic and Jazzy pairing.
Harmonic is supported until May 2029. We use PX4's prebuilt simulator image, so there is no PX4 source build.
*Revisit if* we need to change PX4 itself.

## D2. The size limit is total width, 10 cm (2026-12-23)
"10 cm max" is read as outer width including guards, the strictest reading.
Measured motor to motor instead, the drone could be about 12.6 cm wide and carry larger propellers.

## D3. VIO package: open
OpenVINS and VINS-Fusion are GPL-3.0, which brings source-sharing duties if shipped in a product.
OKVIS2-X is BSD-3 but heavier. Nothing before M2 depends on the choice.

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
