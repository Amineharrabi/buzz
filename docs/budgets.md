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
| M3 | Onboard, hovering | 0.53 core | 287 MB | Now also sends scans. Less than in M2 because the PC was less busy |
| M3 | Onboard, trip through building 1 | 0.59 core | 445 MB | 0.41 of it is vision. Depth picture to command: 5 ms |
| M3 | Station, 17 flights | up to 0.06 core | 75 MB | Map update: 30 to 70 ms in the flights, 143 ms at worst in the fast tier (a whole building, 6 at a time) |
| M4 | Onboard, hovering | 0.73 core | 320 MB | 0.51 of it is vision. Depth picture to command: 5 ms. The PC was up to 1.9 times slower than idle |
| M4 | Onboard, exploring building 0 for 5 minutes | 0.95 core | 537 MB | 0.69 of it is vision. Depth picture to command: 11 ms. The PC was up to 2.1 times slower than idle. On a quieter evening the same flight used 0.64 core |
| M4 | Station, exploring for 5 minutes | up to 0.36 core | 156 MB | Map update: up to 194 ms |

The onboard flights in this table had the simulator to themselves, but other programs on the PC used about 10 of its 16 threads. Flights that
share the PC with a second flight show up to 1.3 cores for the same work, so they are not held to the budget. The longest
flights so far (33 to 45 m through building 4) needed the most memory, up to 587 MB.
