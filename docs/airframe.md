# Airframe: 10 cm target

The drone must fit in 10 cm, propeller guards included. That one number drives everything else.
All values live in `config/airframes/buzz_100.toml`. Nothing here has been measured on hardware.

## Weight budget (75 g)

| Part | Grams | Basis |
|---|---|---|
| Flight and vision computer | 11 | VOXL 2 Mini, manufacturer figure (42 x 42 mm) |
| Battery | 25 | assumed, 3.5 Wh at 140 Wh/kg |
| Motors and propellers | 13 | assumed |
| Motor controller | 4 | assumed |
| Frame and guards | 10 | assumed |
| Stereo cameras, ToF camera, flow and range sensor | 5 | assumed |
| Thermal camera | 2 | assumed |
| Radio, lamp, wiring, dock plate | 5 | assumed |
| **Total** | **75** | |

The lamp is assumed to be an LED that flashes only while the cameras expose: 5 W at the peak, 0.4 W on average.
The flow sensor has its own small LED, about 0.1 g and 0.1 W. Without it the sensor would be blind in a dark building. It
lights the floor well up to 1 m below and usably up to 2 m. That is an assumption too.

There is no spare weight. Any part that comes in heavier costs flight time.

## Power and flight time

Hover power comes from momentum theory with an assumed 25% overall efficiency, plus 5 W for electronics.

- Hover: about 25 W
- Usable energy: 2.8 Wh (80% of the pack)
- Hover time: **about 6.6 minutes**

Efficiency is the weakest assumption: 20% gives 5.5 minutes and 33% gives 8.2 minutes. As a sanity check, Bitcraze quotes 10 minutes for the 34 g Crazyflie Brushless, which carries
no cameras or vision computer.

## What this means for the software

- A search has to turn back after roughly two minutes outbound, so the energy model matters more than the planner.
- Onboard compute is a weight problem as much as a speed problem. See `budgets.md`.
- The drone is about four times quicker to rotate than PX4's x500 per unit of motor command,
  so PX4's default gains are too high. Ours start from PX4's Crazyflie airframe.

## The 15 cm alternative

`config/airframes/buzz_150.toml` is the same design with 6.35 cm propellers, twice the battery and the same computer and cameras. Same assumptions, so only the size differs:

| | 10 cm | 15 cm |
|---|---|---|
| Weight | 75 g | 120 g |
| Battery | 3.5 Wh | 7.0 Wh |
| Hover power | 25 W | 34 W |
| Hover time | 6.6 min | 9.8 min |
| Blade tips in hover | 77 m/s | 69 m/s |

What that buys in the buildings is in [results](results.md): about a minute and a half more in the air, but only a few percent more of the floor. The radio's reach stops the exploring before the battery does, and a wider drone
keeps out of some gaps. **5 cm more are worth it for the spare weight, not for the exploring.** It was only flown in the fast tier.
