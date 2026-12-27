# Interfaces between layers

| From | To | Carrier | Defined in |
|---|---|---|---|
| PX4 | onboard | uXRCE-DDS, ROS domain 10 | `px4_msgs` v1.18.0, trimmed list in `docker/onboard/px4_msgs.txt` |
| onboard | onboard | ROS 2, domain 10 | `interfaces/buzz_msgs` |
| onboard | station, and back | UDP, in tests through the simulated radio | `interfaces/link.proto` |
| chest sensors | station | UDP by wire, port 5700 | `interfaces/chest.proto`: the operator's own tracker, radio range to the drone, a depth picture every second |
| station | phone | HTTPS and two WebSockets, port 8443 | [phone.md](phone.md), types in `ui/src/messages.ts` |
| station | evaluator | `map.npz`, `station.jsonl`, `requests.jsonl` in `eval/runs/` | `station/mapping/layout.py`, `station/serve.py` |
| simulator | evaluator | files in `eval/runs/` | `sim/truth/recorder.py`, `sim/link/relay.py` |
| world generator | sensor models, evaluator | `sim/worlds/*/meta.json`, schema version 1 | `sim/worldgen/metadata.py` |

Units are metres, seconds and radians. Positions are ENU. Simulator truth never enters domain 10 or 20.

## Inside the drone (domain 10)

| Topic | From | To | What |
|---|---|---|---|
| `/drone/stereo/left`, `/right` | cameras | vision | 640x400 grey, 10 Hz |
| `/drone/imu` | motion sensor | vision | 250 Hz |
| `/drone/thermal` | thermal camera | pilot, link | 80x60, hundredths of a degree Celsius, about 9 Hz |
| `/drone/tof` | depth camera | pilot | 112x86 metres, 15 Hz, NaN where nothing came back |
| `/fmu/in/vehicle_visual_odometry` | vision | PX4 | position, only while vision can be trusted |
| `/fmu/in/sensor_optical_flow`, `/fmu/in/distance_sensor` | flow and range sensor | PX4, vision | 50 Hz |
| `/onboard/vision` | vision | pilot | `VisionStatus`: good, shaky or lost, and how far the position has slid away unnoticed |
| `/onboard/request` | link | pilot | `PilotRequest`: launch, go to, go home, land, resume, heartbeat |
| `/drone/battery` | battery gauge | pilot | voltage, current and charge, 10 Hz |
| `/onboard/flight_status` | pilot | link | `FlightStatus` |
| `/onboard/scan` | pilot | link | `Scan`: a small depth picture with its pose, every 30 cm or 15 degrees, and which of its pixels are warmer than their surroundings |
| `/drone/lamp` | pilot | lamp | 0 to 1 |
| `/onboard/operator` | link | pilot | `Operator`: where the operator's empty dock is, how sure that is, whether they stand, and places they walked through |
| `/onboard/marker` | marker | pilot, vision | `Marker`: one marker on the operator's chest, in the drone's body frame. Only while the drone follows or docks |

In simulation `sim/sensors/gateway.py` publishes the sensor topics, after adding the faults of real sensors.

**Exception:** airframes ending in `_blind` have no cameras and get their position from the simulator. They exist only to
test flight control on its own. So does `buzz.py go --truth`, which makes clean recordings.

## The radio link

UDP, one port on the drone (5600), nothing encrypted yet (see `security.md`). Every packet is one message of `interfaces/link.proto` and stands on its own,
so packets may get lost or overtake each other, and after a gap everything goes on where it stopped.

**From the drone** (`ToStation`), to wherever the last packet of the station came from:

1. The newest `Status` always goes first: every 0.5 s, and at once when something changes.
2. Then every `Scan` that the station has not confirmed, the oldest first. The drone keeps all scans of the flight, about 1 MB. It sends more at a
   time while they arrive quickly, and fewer as soon as they queue up in the radio or get lost (`buzz/outbox.hpp`). How long it waits for a confirmation follows from the
   round trips it has measured. While it hears no station it only sends its status.
   A scan also names its warm pixels, as runs of 4 bytes. The station makes markers from them (`station/watching/heat.py`), the drone does nothing with them.
3. After landing it keeps offering what is missing, for up to 2 minutes (`goodbye_s`). It may have come down behind a wall or during a dropout.

4. A `Picture` for the phone comes last, and only while somebody looks (`ToDrone.show`): the left camera at half size, or the thermal camera, as a JPEG in parts of 1100 bytes. The next one goes out when the station has
   the last one (`have.picture`), 5 per second at most. Nothing of a picture is ever sent again. The drone finds out how much room the radio has, and never uses more than 480 kbit/s.

**From the station** (`ToDrone`), at least every 0.5 s (`station/radio.py`):

- `have`: which scans it has. The next one it is missing, and one bit for each of the 64 after that.
- `request`: the newest one, in every packet, about 7 times a second until the drone's status answers it. A newer request replaces an older one, so nothing ever waits
  in front of a RECALL. RECALL and LAND are also repeated while the drone cannot be heard. Any other request is dropped after 2 s of silence, because by then another goal may be better.

Both ends choose a random number when they start, and every packet carries it (`drone`, `have.station`). If the station restarts in flight, the drone notices and sends every scan again. If the
drone starts again, its scans count from 0, and the station begins a new map. Packets from before a restart are ignored.

RECALL never waits: neither for the map, nor for an older request, nor behind scans in the radio's queue, which the drone keeps short.

The station puts scans on the map strictly in the order they were taken. So the map after a dropout is the same as without one, only later.

Positions are in the drone's own frame, which drifts. The station keeps the correction (`Mapper.correction`): it turns a
drone position into a map position with `point`, and a goal on the map into the drone's frame with `back`.

Every scan carries `drift_m`: how far the position may typically have drifted since the scan before. The drone adds it up from
the distance flown and how well it saw on the way. The station uses it to decide how far to trust the position.

Every request has a number that counts up. The drone answers in its next `Status` with that number and whether it accepts. It ignores requests that are not
newer than the last one it has answered, so a delayed goal cannot undo a RECALL. A restarted station starts with the time of day as its number.

With every test flight the drone's messages are saved as `link.bin`, each preceded by its length as 4 bytes, lowest first.

| Request | The drone refuses if |
|---|---|
| LAUNCH | it is already flying, or its position is not ready yet |
| GO_TO, with a place and optionally a heading | it is on its way home, or not flying |
| GO_HOME (the RECALL button) | it is not flying |
| LAND, where it is | it is not flying |
| RESUME, carry on exploring | it has a reason of its own to come home: vision or battery |
| HEARTBEAT | never |

Without any packet from the station for 8 s the drone comes home.

## Floor plans

One grid of 10 cm cells per storey: unknown, free, wall, obstacle, hole. The layout has a version that goes up with every
change, and every cell remembers the version it last changed in. `changes_since(version)` returns only the changed cells as
runs, ready for JSON. A storey keeps its number for good, even if another one is found below it later.
