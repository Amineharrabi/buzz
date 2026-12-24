# Interfaces between layers

| From | To | Carrier | Defined in |
|---|---|---|---|
| PX4 | onboard | uXRCE-DDS, ROS domain 10 | `px4_msgs` v1.18.0, trimmed list in `docker/onboard/px4_msgs.txt` |
| onboard | onboard | ROS 2, domain 10 | `interfaces/buzz_msgs` |
| onboard | station, and back | TCP, from M5 through the link simulator | `interfaces/link.proto` |
| station | phone | WebSocket (M7) | floor plans: `Layout.changes_since` in `station/mapping/layout.py` |
| station | evaluator | `map.npz`, `station.jsonl`, `requests.jsonl` in `eval/runs/` | `station/mapping/layout.py`, `station/serve.py` |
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
| `/onboard/vision` | vision | pilot | `VisionStatus`: good, shaky or lost, and how far the position has slid away unnoticed |
| `/onboard/request` | link | pilot | `PilotRequest`: launch, go to, go home, land, resume, heartbeat |
| `/drone/battery` | battery gauge | pilot | voltage, current and charge, 10 Hz |
| `/onboard/flight_status` | pilot | link | `FlightStatus` |
| `/onboard/scan` | pilot | link | `Scan`: a small depth picture with its pose, every 30 cm or 15 degrees |
| `/drone/lamp` | pilot | lamp | 0 to 1 |

In simulation `sim/sensors/gateway.py` publishes the sensor topics, after adding the faults of real sensors.

**Exception:** airframes ending in `_blind` have no cameras and get their position from the simulator. They exist only to
test flight control on its own. So does `buzz.py go --truth`, which makes clean recordings.

## From the drone to the station

The drone listens on TCP port 5600. Every message is a `ToStation` from `interfaces/link.proto`, preceded by its length as
4 bytes, lowest first. A new connection gets the newest status and then every scan of the flight from the beginning, so the
station skips the ones it already has. The same bytes are saved as `link.bin` with every test flight.

Positions are in the drone's own frame, which drifts. The station keeps the correction (`Mapper.correction`): it turns a
drone position into a map position with `point`, and a goal on the map into the drone's frame with `back`.

Every scan carries `drift_m`: how far the position may typically have drifted since the scan before. The drone adds it up from
the distance flown and how well it saw on the way. The station uses it to decide how far to trust the position.

## From the station to the drone

On the same connection, in the same format, the station sends `ToDrone` messages. Each holds one `Request` with a number that
counts up. The drone answers in its next `Status` with that number and whether it accepts. It ignores requests older than the
newest one it has answered, so a delayed goal cannot undo a RECALL. A request without an answer is sent again with a new
number after 1.5 s.

| Request | The drone refuses if |
|---|---|
| LAUNCH | it is already flying, or its position is not ready yet |
| GO_TO, with a place and optionally a heading | it is on its way home, or not flying |
| GO_HOME (the RECALL button) | it is not flying |
| LAND, where it is | it is not flying |
| RESUME, carry on exploring | it has a reason of its own to come home: vision or battery |
| HEARTBEAT | never. Without any message for 8 s the drone comes home |

## Floor plans

One grid of 10 cm cells per storey: unknown, free, wall, obstacle, hole. The layout has a version that goes up with every
change, and every cell remembers the version it last changed in. `changes_since(version)` returns only the changed cells as
runs, ready for JSON. A storey keeps its number for good, even if another one is found below it later.
