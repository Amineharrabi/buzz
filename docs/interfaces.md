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

## Inside the drone (domain 10)

| Topic | From | To | What |
|---|---|---|---|
| `/drone/stereo/left`, `/right` | cameras | vision | 640x400 grey, 10 Hz |
| `/drone/imu` | motion sensor | vision | 250 Hz |
| `/drone/tof` | depth camera | pilot | 112x86 metres, 15 Hz, NaN where nothing came back |
| `/fmu/in/vehicle_visual_odometry` | vision | PX4 | position, only while vision can be trusted |
| `/fmu/in/sensor_optical_flow`, `/fmu/in/distance_sensor` | flow and range sensor | PX4, vision | 50 Hz |
| `/onboard/vision` | vision | pilot | `VisionStatus`: good, shaky or lost |
| `/onboard/request` | station (from M4) | pilot | `PilotRequest`: launch, go to, go home, land |
| `/onboard/flight_status` | pilot | station | `FlightStatus` |
| `/drone/lamp` | pilot | lamp | 0 to 1 |

In simulation `sim/sensors/gateway.py` publishes the sensor topics, after adding the faults of real sensors.

**Exception:** airframes ending in `_blind` have no cameras and get their position from the simulator. They exist only to
test flight control on its own. So does `buzz.py go --truth`, which makes clean recordings.
