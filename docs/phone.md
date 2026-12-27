# The phone

The station serves one web page over the operator's own Wi-Fi. The page shows the mission and has four buttons. It needs no app and no internet.

| Part | Where |
|---|---|
| Page: TypeScript without a framework, about 45 kB, 14 kB on the way | `ui/` |
| Server: page, sockets, TLS | `station/phone/server.py`, on its own thread |
| What is new for a phone | `station/phone/news.py` |
| Buttons and answers, trail, storey of the drone | `station/phone/desk.py` |
| Certificate, secret and QR code | `station/phone/pairing.py` |

## What it shows

- **Floor plan** of one storey at a time, with the drone's nose at takeoff pointing up. It follows the drone from storey to storey until the operator chooses another one.
  Light: wall. Grey: obstacle one can pass above or below. Yellow and black stripes: the floor is missing.
- **Drone** with trail, **operator** ("You"), and two kinds of markers: "Heat signature here" and "Open space". There is no other kind, and a marker carries
  nothing else than its place.
- **Camera**, battery and the time until the drone turns back. Tap the picture to enlarge it. There a button changes between the camera and the thermal camera, in which bright is warm.

**The buttons**

| Button | What the drone does |
|---|---|
| LAUNCH | takes off from the dock, flies 0.8 m away from the operator and waits |
| SCOUT | explores until its battery is just enough for the way home. Takes off first if it has to |
| PEEK | flies through the next opening, 3 m at most, looks all the way round and comes straight back. Takes off first if it has to |
| RECALL | comes back to the operator and docks. Pressed during takeoff, it first gets clear of the dock |

**Two links can be lost, and they look different:**

| Lost | What the page does |
|---|---|
| Phone to station, noticed after 2.5 s | red bar "Phone lost the station" with the age, everything grey, connects again by itself |
| Station to drone, noticed after 2 s | dashed frame "Station lost the drone" with the age, the drone becomes hollow with its age beside it. The map stays as it is |

**Buttons** say how far an order got: "Sending…" (the station does not have it yet), "Asking drone…", then "Drone confirmed" or "Refused" with the reason. LAUNCH, SCOUT and
PEEK are switched off when they make no sense or a link is lost, and are dropped if they do not get through within 3 s: an order must not come true long after. SCOUT and PEEK
pressed in the dock or during takeoff are confirmed by the launch. The first goal follows once the drone hovers.
**RECALL is never switched off and never dropped.** It counts as soon as it is touched, goes out first after a gap, and replaces every other order.

## Messages

JSON over one WebSocket, `/live`. Times are the station's clock in seconds, positions are metres on the map. The types are in `ui/src/messages.ts`.
`ui/test/messages.json` holds two real messages: the station's tests check that the server still sends exactly these, and the page's tests read them.

**From the phone**

| Message | When |
|---|---|
| `{"hello": secret}` | first, within 5 s. A wrong secret closes the socket with code 4401 |
| `{"got": n}` | for every message with an `n`. The station never has more than two on the way, so a slow phone skips states instead of falling behind |
| `{"press": {"id": "…", "button": "recall"}}` | every 0.5 s until the station has it. The same id counts once |

**From the station**

The first message has `"full": true` and holds everything. After that only the parts that have changed, at most 5 times a second, and at least `n` and `t` every second.

| Part | Content |
|---|---|
| `n`, `t` | number of the message, time |
| `full`, `contract` | forget everything before. The page loads itself again if the contract is not its own |
| `map` | `Layout.changes_since`: changed cells as `[first, count, value]` for every storey. `since: 0` means everything. Storeys that are not listed are gone |
| `trail` | new points at the end, `[x, y, storey]` |
| `drone`, `operator` | place, heading and storey, or `null` if unknown |
| `markers` | all of them: `id`, `kind` (`heat` or `open_space`), place, storey |
| `battery` | `charge` 0 to 1, `seconds_left` until it turns back, in steps of 5 s |
| `mission` | `state` and `why` |
| `drone_link` | `up`, and while it is down `heard`: when the drone was last heard |
| `can` | the buttons that make sense now |
| `buttons` | for each button its last press: `press` (id), `progress` (`asked`, `confirmed`, `refused`, `no_answer`), `at`, `why` |
| `took` | on its own: the station has the press with this id |

**Video** has a socket of its own, `/video`, so that it can never stand in front of a RECALL. After `hello` the phone sends `{"next": "camera"}` or
`{"next": "thermal"}` whenever it is ready for a picture and gets the newest one: 4 bytes with its age in ms (lowest first), 1 byte with its kind (0 camera, 1 thermal), then a JPEG.
So there is one picture on the way at most, and a slow link means fewer pictures, not older ones. The drone only films while somebody looks, and one kind at a time (`interfaces.md`).

**Traffic without video**, measured with recorded flights played at their real speed, over TLS, both directions, with all headers:

| | |
|---|---|
| Flight of 283 s through two storeys, 521 scans | 6.3 kbit/s on average, 9.9 in the busiest 5 s. The limit is 100 |
| Everything at once, for a phone that connects at the end of that flight | 28 kB, 8 kB packed |
| Flight of 150 s that ends on the chest of an operator who has walked on | 7.1 kbit/s, 13.2 in the busiest 5 s |
| Test flights of the full simulator, counted by the scripted phone | 4.9 to 8.0 kbit/s on average in 7 flights |
| Pictures in the same flights | camera 3.7 to 4.5 per second, 135 to 149 kbit/s, 0.2 s old. Thermal 5 per second, 16 kbit/s, 0.1 to 0.3 s old. Behind several walls nothing came for 5 s once, while 98% of the radio packets were lost |
| From the finger to the drone's answer, same flights | 0.1 to 0.4 s, and 1.1 s for a RECALL in the moment the radio dropped out. SCOUT pressed during takeoff took 1.6 and 2.7 s, until the launch counted as its answer (D78) |

At the end the phone's map and trail were the same as the station's, cell by cell.

## Who is let in

- **TLS 1.3 only**, with a certificate from the station's own small authority. The authority may only vouch for private addresses (name constraints), so a stolen station cannot pretend
  to be a website towards the phone. A new address gets a new certificate from the same authority.
- **A secret of 32 random bytes in the QR code**, behind the `#` of the address. A browser never sends that part when it loads a page. The page keeps it, removes it from the address bar and says it
  as its first message. `pairing.new_phone` makes a new one and locks the old phone out.
- **No cookies**, connections from other websites are refused, and the page may only load its own files (Content-Security-Policy).

**What a QR code cannot do:** make a browser trust a certificate. On its first visit the phone therefore warns about an unknown certificate. The safe way is
to do this once, at home: open `https://<station>:8443/station.crt`, compare the fingerprint with the one the station prints, and install it as a trusted authority. From
then on there is no warning, and a warning in the field means that somebody else is answering. Whoever clicks the warning away instead is only safe if nobody else was on the Wi-Fi at that moment.
A small app that reads the certificate from the QR code would not need this step.

## Try it

```
python buzz.py phone                          # a mission in the fast tier, for the browser of this computer. It prints the address
python buzz.py phone --world 8 --operator follow
python buzz.py phone --address 192.168.1.20   # for a real phone: the address of this computer on the Wi-Fi
python buzz.py phone --full                   # the full simulator, with pictures from its cameras
```

The fast tier has no renderer, so its "camera" shows how far away everything is: bright is close. With an address, or `--full`, the page uses TLS and its files are kept in `build/identity/`:
the QR code `phone.svg`, and the authority `root.crt` that the phone has to trust once. **Whoever sees the QR code can fly the drone**, so do not share a picture of it.

## Test it

- `ui/test/` runs whenever the image is built, `tests/station/test_phone.py` checks the server, and `tests/fast/test_live.py` flies whole missions with a finger that presses the buttons.
- `python buzz.py test sim phone` flies the full simulator with a scripted phone (`eval/phone_client.py`). It pairs over TLS like the page, presses the buttons, counts pictures and traffic, and saves some of
  the pictures in the folder of the flight.
- A recorded flight can be played to the page, without a drone or simulator. The markers and the answers to the buttons are made up then:

```
docker run --rm -p 127.0.0.1:8444:8443 -v .:/buzz:ro buzz/fast -m station.phone.demo eval/runs/<run> --page /opt/buzz_ui --key demo
```

Then open `http://127.0.0.1:8444/#demo`. With `--measure` instead of `--key demo` it counts the traffic of the whole flight.
