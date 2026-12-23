# Interfaces between layers

| From | To | Carrier | Defined in |
|---|---|---|---|
| PX4 | onboard | uXRCE-DDS, ROS domain 10 | `px4_msgs` v1.18.0, trimmed list in `docker/onboard/px4_msgs.txt` |
| onboard | onboard | ROS 2, domain 10 | `interfaces/buzz_msgs` |
| onboard | station | radio link, through the link simulator | `interfaces/link.proto` (M5) |
| station | phone | WebSocket | M7 |
| simulator | evaluator | files in `eval/runs/` | `sim/truth/recorder.py` |
| world generator | sensor models, evaluator | `sim/worlds/*/meta.json`, schema version 1 | `sim/worldgen/metadata.py` |

Units are metres, seconds and radians. Positions are ENU. Simulator truth never enters domain 10 or 20.

**M0 exception:** PX4 receives its position from the simulator through its Gazebo bridge, until VIO replaces it in M2.
