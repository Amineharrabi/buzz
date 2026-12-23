# Compute budgets

Limits are enforced on the containers in `compose.yaml`. They are measured on a desktop Ryzen 7 5700, so they are
a proxy. The flight computer's cores are slower, and the real check needs a real module.

| Layer | CPU | Memory | Latency |
|---|---|---|---|
| Onboard | 1.0 desktop core | 1 GB | 50 ms, depth image to avoidance command |
| Station | 4.0 desktop cores | 6 GB | 500 ms per map update |

## Measured

| Milestone | Layer | CPU | Memory | Note |
|---|---|---|---|---|
| M0 | Onboard | 0.10-0.15 core | 44 MB | PX4 bridge and hover logic only, no vision yet |
| M2 | Onboard, hovering | 0.72 core | 272 MB | 0.52 of it is vision. Depth picture to command: 4 ms |
| M2 | Onboard, trip through building 1 | 0.80 core | 444 MB | 0.58 of it is vision. Depth picture to command: 13 ms in 99% of cases |

Both M2 flights had the simulator to themselves, but other programs on the PC used about 10 of its 16 threads. Flights that
share the PC with a second flight show up to 1.3 cores for the same work, so they are not held to the budget. The longest
flight so far (45 m through building 4) needed the most memory, 576 MB.
