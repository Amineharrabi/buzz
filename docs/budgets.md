# Compute budgets

Memory limits are enforced on the containers in `compose.yaml`. The rest is measured on a desktop Ryzen 7 5700, so it is
a proxy. The flight computer's cores are slower, and the real check needs a real module.

| Layer | CPU | Memory | Latency |
|---|---|---|---|
| Onboard | 0.65 of an idle desktop core, which is about 1.0 while the simulator runs beside it (D63) | 1 GB | 50 ms, depth image to avoidance command. 130 ms per pair of pictures for vision, on an idle core |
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
| M5 | Onboard, hovering | 0.64 core, 0.48 on an idle computer | 385 MB | 0.44 of it is vision. Depth picture to command: 3 ms. The PC was quiet |
| M5 | Onboard, trip through building 1 | 0.60 core, 0.44 on an idle computer | 488 MB | 0.40 of it is vision. Depth picture to command: 7 ms |
| M5 | Onboard, exploring building 0 for 4 minutes | 0.68 core, 0.50 on an idle computer | 478 MB | 0.47 of it is vision. Depth picture to command: 7 ms |
| M5 | Station, exploring for 4 minutes | 0.16 core | 147 MB | Map update: 81 ms. The radio carried 27 kbit/s both ways together |
| M6 | Onboard, exploring building 12, following and docking | 1.14 core, 0.62 on an idle computer | 480 MB | 0.74 of it is vision. Next to a second flight. Depth picture to command: 8 ms |
| M7 | Onboard, exploring building 0 for 5 minutes | 0.76 core, 0.52 on an idle computer | 524 MB | 0.53 of it is vision. Nobody looks at pictures. Depth picture to command: 9 ms |
| M7 | Onboard, exploring building 0 with a phone that looks | 0.67 to 0.80 core, 0.48 to 0.52 on an idle computer | 455 to 545 MB | Up to 5 pictures per second for the phone. In 3 flights |
| M7 | Station, the same flights | 0.12 to 0.14 core | 124 to 127 MB | Map update: 55 to 58 ms. The radio carried 122 kbit/s, nearly all of it pictures |

The onboard flights in this table had the simulator to themselves. Up to M4, other programs on the PC used about 10 of its 16 threads. "On an idle computer" is what the budget counts, see D63. Flights that
share the PC with a second flight show up to 1.3 cores for the same work, so they are not held to the budget. The memory
grows with the way flown: five minutes over two storeys (`scout-upstairs`) took 571 to 921 MB in 6 flights, before M7 as well as now. That is close to the limit of 1 GB, and a bigger building may not fit.
