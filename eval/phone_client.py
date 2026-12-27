"""A phone for test flights: pairs with the station like the page does, presses the buttons it is told to, and notes what it sees.

  python -m eval.phone_client /run_out launch "wait 8" thermal scout "wait 40" recall

Runs beside the station, in the same container, because the certificate there is for 127.0.0.1.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import ssl
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import aiohttp

from station.phone.pairing import Identity, secret

ADDRESS = "127.0.0.1:8443"
PACE = float(os.environ.get("BUZZ_PACE") or 1)
SCREENS = ("camera", "thermal")
AROUND_BYTES = 100      # headers of TLS, TCP and IP around a message, and the confirmation (assumed). Measured in docs/phone.md
OVER = ("back", "landed")
OVER_S = 4.0
KEEP_EVERY = 40         # of the pictures, one is saved for people to look at


@dataclass
class Seen:
    """What one kind of picture was like."""

    count: int = 0
    kbytes: float = 0.0
    seconds: float = 0.0     # somebody looked
    longest_gap_s: float = 0.0
    ages_ms: list[int] = field(default_factory=list)

    def report(self) -> dict[str, float]:
        ages = sorted(self.ages_ms) or [0]
        return {"pictures": self.count, "per_s": round(self.count / max(self.seconds, 0.1), 2), "kbit_s": round(self.kbytes * 8 / max(self.seconds, 0.1), 1),
                "longest_gap_s": round(self.longest_gap_s, 2), "age_ms": ages[len(ages) // 2], "worst_age_ms": ages[int(0.95 * (len(ages) - 1))]}


class PhoneClient:
    def __init__(self, folder: Path, key: str, trust: ssl.SSLContext) -> None:
        self.folder, self.key, self.trust = folder, key, trust
        self.now: dict[str, Any] = {}
        self.states: list[str] = []
        self.answers: list[dict[str, Any]] = []
        self.kinds: set[str] = set()          # of markers
        self.took: set[str] = set()
        self.screen = "camera"
        self.seen = {name: Seen() for name in SCREENS}
        self.bytes = self.points = 0
        self.began_s = self.last_s = time.monotonic()
        self.live: aiohttp.ClientWebSocketResponse | None = None

    async def run(self, script: list[str]) -> None:
        async with aiohttp.ClientSession() as session:
            async with session.ws_connect(f"wss://{ADDRESS}/live", ssl=self.trust) as self.live, session.ws_connect(f"wss://{ADDRESS}/video", ssl=self.trust) as video:
                for socket in (self.live, video):
                    await socket.send_json({"hello": self.key})
                film, act = asyncio.create_task(self._watch(video)), asyncio.create_task(self._act(script))
                try:
                    await self._listen(self.live)
                finally:
                    act.cancel()
                    film.cancel()
                    results = await asyncio.gather(act, film, return_exceptions=True)
        for error in results:
            if isinstance(error, Exception):
                raise error

    async def _listen(self, socket: aiohttp.ClientWebSocketResponse) -> None:
        """Until the flight is over or the station has gone."""
        over_s = math.inf
        async for message in socket:
            if message.type is not aiohttp.WSMsgType.TEXT:
                return
            news, self.last_s = json.loads(message.data), time.monotonic()
            self.bytes += len(message.data) + AROUND_BYTES
            if "took" in news:
                self.took.add(news["took"])
                continue
            await socket.send_json({"got": news["n"]})
            self.now.update(news)
            self.points += len(news.get("trail", []))
            self.kinds |= {marker["kind"] for marker in news.get("markers", [])}
            state = self.now["mission"]["state"]
            if not self.states or self.states[-1] != state:
                self.states.append(state)
            over_s = min(over_s, self.last_s) if state in OVER else math.inf
            if self.last_s - over_s > OVER_S:
                return

    async def _act(self, script: list[str]) -> None:
        for step in script:
            if step.startswith("wait "):
                await asyncio.sleep(float(step[5:]) / PACE)
            elif step in SCREENS:
                self.screen = step
            else:
                self.answers.append({"button": step, **await self._press(step)})
        await asyncio.Event().wait()

    async def _press(self, button: str) -> dict[str, Any]:
        """Like ui/src/presses.ts: again and again until the station has it. Then wait for the drone's answer."""
        while button != "recall" and button not in self.now.get("can", []):
            await asyncio.sleep(0.05)
        name, pressed = f"test-{button}-{time.monotonic()}", time.monotonic()
        assert self.live
        while name not in self.took:
            await self.live.send_json({"press": {"id": name, "button": button}})
            await asyncio.sleep(0.1)
        while True:
            answer = self.now.get("buttons", {}).get(button, {})
            if answer.get("press") == name and answer["progress"] != "asked":
                return {"progress": answer["progress"], "why": answer["why"], "after_s": round((time.monotonic() - pressed) * PACE, 2)}
            await asyncio.sleep(0.02)

    async def _watch(self, socket: aiohttp.ClientWebSocketResponse) -> None:
        """One picture at a time, like ui/src/video.ts."""
        await asyncio.sleep(0.5)
        before, asked = time.monotonic(), ""
        while True:
            if asked != self.screen:
                before = time.monotonic()
            asked = self.screen
            await socket.send_json({"next": asked})
            message = await socket.receive()
            if message.type is not aiohttp.WSMsgType.BINARY:
                return
            now, name = time.monotonic(), SCREENS[message.data[4]]
            if name != asked or asked != self.screen:
                continue
            seen, gap = self.seen[name], now - before
            if seen.count:
                seen.seconds += gap
                seen.longest_gap_s = max(seen.longest_gap_s, gap)
            seen.count, seen.kbytes, before = seen.count + 1, seen.kbytes + len(message.data) / 1000, now
            seen.ages_ms.append(int.from_bytes(message.data[:4], "little"))
            if seen.count % KEEP_EVERY == 1:
                (self.folder / f"{name}-{seen.count:04d}.jpg").write_bytes(message.data[5:])

    def report(self) -> dict[str, Any]:
        seconds = max(self.last_s - self.began_s, 0.1)
        return {"seconds": round(seconds, 1), "states": self.states, "answers": self.answers, "markers": sorted(self.kinds), "trail_points": self.points,
                "kbit_s_without_pictures": round(self.bytes * 8 / 1000 / seconds, 1), "screens": {name: seen.report() for name, seen in self.seen.items()}}


async def _connect(client: PhoneClient, script: list[str], patience_s: float = 60.0) -> None:
    """The station may still be starting."""
    until = time.monotonic() + patience_s
    while True:
        try:
            return await client.run(script)
        except aiohttp.ClientConnectorError:
            if time.monotonic() > until:
                raise
            await asyncio.sleep(0.5)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    parser.add_argument("script", nargs="+", help='buttons, "wait SECONDS", camera or thermal')
    parser.add_argument("--identity", type=Path, help="folder with the station's certificate and secret, if it is not in the first folder")
    args = parser.parse_args()
    me = Identity(args.identity or args.folder / "identity")
    while not me.secret_file.exists() or not me.chain.exists():
        time.sleep(0.2)
    (args.folder / "phone").mkdir(exist_ok=True)
    client = PhoneClient(args.folder / "phone", secret(me), ssl.create_default_context(cafile=str(me.root)))
    try:
        asyncio.run(_connect(client, args.script))
    finally:
        (args.folder / "phone.json").write_text(json.dumps(client.report(), indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
