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
