# Security of the radio link

This is the design for the link between drone and station. **None of it is implemented yet:** in Phase 0 the link is simulated on one computer and is not encrypted.
It has to be finished before the first flight with a real radio.

## What must not happen

| Somebody nearby could | Damage | Answer |
|---|---|---|
| listen | sees the building, the operator's place and the video | everything is encrypted |
| send commands | lands the drone or sends it away | every packet carries proof that it comes from the paired station |
| record packets and send them again | an old "go home" ends a mission | every packet has a number that is accepted once |
| jam the radio, record what the station says meanwhile, and let one old packet through every few seconds | the drone thinks that the station is still there: it neither comes home nor hears RECALL | packets of the station carry the newest packet number it has heard from the drone. Only a fresh one counts as contact (see below) |
| pretend to be the drone | draws a false map, for example an open way where there is none | the same proof in the other direction |
| jam the radio | the link is gone | cannot be prevented. The drone comes home without the link after 8 s (D47) |
| find a drone that did not come back | reads the map from its memory | the map is only kept in working memory, which is empty without power. As long as its battery lasts, it is still there: after landing away from the operator the drone should erase it once the goodbye time is over. The log files of the test flights must be off |
| steal the phone or the station | sees all maps on it | disk encryption and lock screen of those devices. Outside of this project |

A radio can always be located while it sends. Encryption does not change that. While the drone hears no station, it only sends a short status twice a second.

## Keys: the dock is the introduction

Before every launch the drone sits in the dock and touches its charging contacts. Whoever holds both has them in hand, so that is the
moment to agree on a key, over the contacts and never over the radio:

1. The station makes 32 random bytes and sends them to the drone over the contacts, together with a flight number.
2. Both derive two keys from them with HKDF-SHA-256, one for each direction.
3. Both overwrite the 32 bytes. On the drone the keys exist only in working memory, and are erased when it is docked again or loses power.
4. The station also keeps its keys in a file that only its own service can read, until the drone is docked again. **A station that restarts in flight must be able to
   recall its drone.** With the keys it saves the packet number, always 10,000 ahead of the one in use, and after a restart it goes on from the saved one. Counting from 1
   again would use the same number twice with the same key, and that breaks ChaCha20-Poly1305 completely.

There is no password, no pairing menu, and no key that lasts longer than one flight. A stolen drone says nothing about earlier flights.

*Alternative:* the Noise protocol (`NNpsk0`) over the contacts would also protect against somebody who records what the contacts carry. That needs
access to the inside of the dock, so it is not worth the extra code now.

## Packets

Every UDP packet is sealed on its own, because packets get lost and overtake each other:

| Bytes | Content |
|---|---|
| 1 | version |
| 3 | flight number |
| 8 | packet number, counts up from 1 for each direction |
| n | the message of `interfaces/link.proto`, encrypted with ChaCha20-Poly1305 |
| 16 | tag. Covers the message and the 12 bytes before it |

- **ChaCha20-Poly1305** (RFC 8439) needs no special hardware to be fast and safe, unlike AES. The 12-byte nonce is the direction, 3 zero bytes and
  the packet number, so it never repeats under one key.
- **Replay:** the receiver keeps the highest number it has seen and a window of the 64 before it. Anything older or already seen is dropped. The window only moves after the tag has
  proved to be right. Otherwise one forged packet with a very high number would lock the real station out.
- **Fresh:** every packet from the station also carries the highest packet number it has received from the drone. The drone counts it as contact, and carries out what it asks, only if it has
  sent that packet less than 4 s ago. So packets that somebody held back cannot stand in for the station: after 8 s the drone comes home as it does without a radio. An exception is
  RECALL, which is always obeyed if it is new, because coming home is the safe thing to do.
- **Anything that does not fit is dropped without an answer** and without a log entry per packet, so nobody can fill the memory.
- **Library:** libsodium on the drone, and the same through PyNaCl on the station. No cryptography of our own.

Cost: 28 bytes per packet. In a test flight of 5 minutes the two sides sent 5.8 packets per second, so that is 1.3 kbit/s on top of 21. The largest
scan was 1417 bytes. With the seal and the headers of IP and UDP it still fits into one frame of 1500 bytes.

## What else is reachable

- **The drone** must have one open port, and it belongs to this link. **That is not so yet:** the uXRCE-DDS agent listens on every network of the board (`docker/onboard/entrypoint.sh`), and nothing
  limits ROS 2 to the board either. Whoever reaches these ports steers the drone without any key. In the simulator only containers of the same flight can reach them.
- **The phone** talks to the station over the operator's Wi-Fi. That link **is** protected: TLS 1.3 with a certificate from the station's own authority, and a secret from the QR code. A QR code cannot make a
  browser trust a certificate, so the authority has to be installed on the phone once, at home. See [phone.md](phone.md).
- **Limits hold for the paired station too:** the drone checks every goal itself, and nobody can overrule its battery rule (D46).

## Before the first real flight

1. Implement sealing in `Outbox` and `station/radio.py`, with tests for replayed, changed, reordered and foreign packets.
2. Let somebody who did not write it review it.
3. Check that a drone without power holds no key and no map.
4. Let the uXRCE-DDS agent, ROS 2 and MAVLink listen on the board only, close every other port in the firewall, and check that from outside with a port scan.
