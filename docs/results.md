# Results

Written by `python buzz.py eval`. Everything here is simulated, no drone has been built.

- **Coming home:** the 10 cm drone came home in 118 of 119 missions of the fast simulation (99%), the 15 cm drone in 116 of 119 (97%).
- **Exploring:** with good light and a working radio the 10 cm drone saw 68% of the floor it could reach, the 15 cm drone 72%.
- **Battery:** the last 20% were touched in 0 of 238 missions.

## Fast simulation, 24 buildings per row

![What the drone explores, how long it flies and what battery is left](results/conditions.svg)

The real pilot and station software, on a simplified drone. Its position errors were fitted to flights of the full simulator. Every building was flown under every condition.

| Condition | Drone | Flights | Came home | Explored | Time | Battery left | Reserve kept | Touched something |
|---|---|---|---|---|---|---|---|---|
| normal | 10 cm | 24 | 24 of 24 | 68% | 4.7 min | 43% | 24 of 24 | 3 of 24 |
| normal | 15 cm | 24 | 24 of 24 | 72% | 6.2 min | 50% | 24 of 24 | 4 of 24 |
| dark | 10 cm | 24 | 24 of 24 | 67% | 4.8 min | 42% | 24 of 24 | 3 of 24 |
| dark | 15 cm | 24 | 24 of 24 | 73% | 6.3 min | 49% | 24 of 24 | 7 of 24 |
| dust | 10 cm | 24 | 23 of 24 | 34% | 4.4 min | 47% | 24 of 24 | 8 of 24 |
| dust | 15 cm | 24 | 22 of 24 | 44% | 6.4 min | 48% | 24 of 24 | 5 of 24 |
| link loss | 10 cm | 24 | 24 of 24 | 31% | 1.4 min | 84% | 24 of 24 | 1 of 24 |
| link loss | 15 cm | 24 | 24 of 24 | 32% | 1.4 min | 89% | 24 of 24 | 2 of 24 |
| moving operator | 10 cm | 23 | 23 of 23, 22 docked within 2 cm | 35% | 1.8 min | 79% | 23 of 23 | 3 of 23 |
| moving operator | 15 cm | 23 | 22 of 23, 21 docked within 2 cm | 35% | 2.2 min | 82% | 23 of 23 | 4 of 23 |

In 2 missions the building has no way for the walking operator, so they were not flown.

## Full simulation, 10 cm drone

PX4, Gazebo and rendered cameras with real visual odometry. Few flights, because each one takes minutes.

| Condition | Drone | Flights | Came home | Explored | Time | Battery left | Reserve kept | Touched something |
|---|---|---|---|---|---|---|---|---|
| normal | 10 cm | 3 | 3 of 3 | 100% | 5.2 min | 35% | 3 of 3 | 0 of 3 |
| dark | 10 cm | 3 | 3 of 3 | 87% | 5.2 min | 34% | 3 of 3 | 0 of 3 |
| dust | 10 cm | 3 | 3 of 3 | 12% | 3.5 min | 55% | 3 of 3 | 1 of 3 |
| link loss | 10 cm | 3 | 3 of 3 | 44% | 1.2 min | 84% | 3 of 3 | 0 of 3 |
| moving operator | 10 cm | 3 | 3 of 3, 3 docked within 2 cm | 41% | 1.5 min | 81% | 3 of 3 | 0 of 3 |

## How to read this

- *Explored* counts floor that the drone could have reached. The station chooses the goals, so exploring ends where the radio does.
- *Link loss*: the radio fails for good after 15 m of flight. The drone comes home by itself, so it explores less.
- *Moving operator*: they walk into the building while the drone is away, and it is called back after 15 m. *Came home* then means in or beside the dock on their chest.
- *Touched something* counts any contact of the guards with the building or the operator's body.
