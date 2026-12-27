"""Serves the phone: the page, one socket for everything it shows and for its buttons, and a second one for the video.

Runs on its own thread, so neither a slow map update nor a slow phone holds up the other. The station calls publish() and show(), and is
called back with every button press.
"""

from __future__ import annotations

import asyncio
import json
import struct
import threading
import time
from collections import deque
from collections.abc import Callable, Coroutine
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

from aiohttp import WSCloseCode, WSMessage, WSMsgType, web

from station.phone.news import Reader
from station.phone.pairing import Identity, same
from station.phone.view import Button, Press, Screen, View

TYPES = {".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml"}
SAFE = {
    "Content-Security-Policy": "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' blob:; connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer", "Cache-Control": "no-cache",
}
NOT_PAIRED = 4401  # close code
LOOK_S = 0.2       # how often to look for something new
MOST_ON_THE_WAY = 2  # messages the phone has not confirmed yet
MOST_SOCKETS = 16
LARGEST = 1000     # bytes in a message from the phone
HELLO_S = 5.0
STALE_S = 3.0      # without a new view for so long, the station itself has stopped. Then the phone must not think that all is well

Tell = Callable[[web.WebSocketResponse], Coroutine[Any, Any, None]]
Hear = Callable[[web.WebSocketResponse, dict[str, Any]], Coroutine[Any, Any, None]]


class PhoneServer:
    def __init__(self, page: Path, key: str, on_press: Callable[[Press], None], host: str = "0.0.0.0", port: int = 8443, identity: Identity | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        """Without an identity there is no TLS, which is only good for a test on one computer. on_press is called on the server's thread.
        clock: what the times in a View mean."""
        self.key, self.on_press, self.host, self.port, self.identity, self.clock = key, on_press, host, port, identity, clock
        self.files = {f"/{p.relative_to(page).as_posix()}": (p.read_bytes(), TYPES[p.suffix]) for p in sorted(page.rglob("*")) if p.suffix in TYPES}
        if "/index.html" not in self.files:
            raise FileNotFoundError(f"no phone page in {page}")
        self.view, self.published_s = View(), float("-inf")
        self.picture: tuple[bytes, float, Screen] | None = None
        self.screens: dict[int, Screen] = {}  # what each open screen shows, the one that changed last at the end
        self.taken: deque[str] = deque(maxlen=100)  # ids of presses
        self.sockets = 0
        self.loop = asyncio.new_event_loop()
        self.stopping = asyncio.Event()
        self.new_picture = asyncio.Event()
        self.ready = threading.Event()
        self.error: BaseException | None = None
        self.thread = threading.Thread(target=self._run, name="phone", daemon=True)

    # For the station, from any thread

    def start(self) -> None:
        self.thread.start()
        self.ready.wait()
        if self.error:
            raise self.error

    def publish(self, view: View) -> None:
        """Call this several times a second, also when nothing has changed: it shows that the station is alive."""
        self.view, self.published_s = view, time.monotonic()

    @property
    def looking(self) -> Screen | None:
        """What somebody is looking at right now. With several phones, whoever chose last decides."""
        screens = tuple(self.screens.values())
        return screens[-1] if screens else None

    def show(self, jpeg: bytes, taken_s: float, screen: Screen = Screen.CAMERA) -> None:
        """The drone's newest picture, and when it was taken (time.monotonic()). It replaces the one before."""
        self.picture = (jpeg, taken_s, screen)
        self.loop.call_soon_threadsafe(self.new_picture.set)

    def close(self) -> None:
        self.loop.call_soon_threadsafe(self.stopping.set)
        self.thread.join()

    # On the server's thread

    def _run(self) -> None:
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._serve())
        except BaseException as error:  # start() raises it on the station's thread
            self.error = error
        finally:
            self.ready.set()
            self.loop.close()

    async def _serve(self) -> None:
        app = web.Application()
        app.router.add_get("/live", self._live)
        app.router.add_get("/video", self._video)
        app.router.add_get("/{name:.*}", self._file)
        runner = web.AppRunner(app, access_log=None, handle_signals=False, shutdown_timeout=1.0)
        await runner.setup()
        try:
            site = web.TCPSite(runner, self.host, self.port, ssl_context=self.identity.tls() if self.identity else None)
            await site.start()
            self.port = runner.addresses[0][1]  # port 0 means any free one
            self.ready.set()
            await self.stopping.wait()
        finally:
            await runner.cleanup()

    async def _file(self, request: web.Request) -> web.Response:
        """Only files that were there at the start, so no request can reach any others."""
        if request.path == "/station.crt" and self.identity:
            return web.Response(body=self.identity.root.read_bytes(), content_type="application/x-x509-ca-cert", headers=SAFE)
        found = self.files.get("/index.html" if request.path == "/" else request.path)
        if not found:
            return web.Response(status=404, headers=SAFE)
        response = web.Response(body=found[0], content_type=found[1], charset="utf-8", headers=SAFE)
        response.enable_compression()
        return response

    async def _paired(self, request: web.Request) -> tuple[web.WebSocketResponse, bool]:
        """Open a socket. The first thing the phone says has to be the secret from the QR code. If it is not, the socket is closed again."""
        origin = request.headers.get("Origin")
        if self.sockets > MOST_SOCKETS or (origin and urlsplit(origin).netloc != request.host):
            raise web.HTTPForbidden(headers=SAFE)
        socket = web.WebSocketResponse(heartbeat=5.0, max_msg_size=LARGEST)
        await socket.prepare(request)
        try:
            hello = _read(await socket.receive(timeout=HELLO_S))
        except asyncio.TimeoutError:
            hello = {}
        if same(hello.get("hello"), self.key):
            return socket, True
        await asyncio.sleep(1.0)  # no quick guessing
        await socket.close(code=NOT_PAIRED, message=b"not paired")
        return socket, False

    async def _live(self, request: web.Request) -> web.StreamResponse:
        reader, got = Reader(), [0]
        return await self._attend(request, lambda socket: self._tell(socket, reader, got), lambda socket, said: self._hear(socket, said, got))

    async def _video(self, request: web.Request) -> web.StreamResponse:
        wanted, me = asyncio.Event(), id(request)

        async def hear(_socket: web.WebSocketResponse, said: dict[str, Any]) -> None:
            screen = Screen.THERMAL if said.get("next") == Screen.THERMAL.value else Screen.CAMERA
            if self.screens.get(me) is not screen:
                self.screens.pop(me, None)
                self.screens[me] = screen
            wanted.set()
        try:
            return await self._attend(request, lambda socket: self._film(socket, wanted, me), hear)
        finally:
            self.screens.pop(me, None)

    async def _attend(self, request: web.Request, tell: Tell, hear: Hear) -> web.StreamResponse:
        """Look after one socket until it closes, or until the station stops."""
        self.sockets += 1
        try:
            socket, paired = await self._paired(request)
            if not paired:
                return socket
            tasks = [asyncio.create_task(c) for c in (tell(socket), _listen(socket, hear), self._until_stopped())]
            done, others = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in others:
                task.cancel()
            await asyncio.gather(*others, return_exceptions=True)
            await socket.close(code=WSCloseCode.GOING_AWAY)
            for task in done:
                if (error := task.exception()) and not isinstance(error, ConnectionError):  # a phone that is gone is no error
                    raise error
            return socket
        except ConnectionError:  # gone before the greeting was over
            return web.Response()
        finally:
            self.sockets -= 1

    async def _until_stopped(self) -> None:
        await self.stopping.wait()

    async def _film(self, socket: web.WebSocketResponse, wanted: asyncio.Event, me: int) -> None:
        """The phone asks for one picture at a time, so there is never more than one on the way, and it is always the newest."""
        shown: tuple[bytes, float, Screen] | None = None
        while True:
            await wanted.wait()
            wanted.clear()
            while self.picture is None or self.picture is shown or self.picture[2] is not self.screens.get(me):
                self.new_picture.clear()
                await self.new_picture.wait()
            shown = self.picture
            age_ms = max(0, round(1000 * (time.monotonic() - shown[1])))
            await socket.send_bytes(struct.pack("<IB", age_ms, shown[2] is Screen.THERMAL) + shown[0], compress=False)

    async def _tell(self, socket: web.WebSocketResponse, reader: Reader, got: list[int]) -> None:
        while True:
            now, alive = self.clock(), time.monotonic() - self.published_s < STALE_S
            if alive and reader.count - got[0] < MOST_ON_THE_WAY and (message := reader.message(self.view, now)):
                await socket.send_str(json.dumps(message, separators=(",", ":")))
            await asyncio.sleep(LOOK_S)

    async def _hear(self, socket: web.WebSocketResponse, said: dict[str, Any], got: list[int]) -> None:
        if isinstance(said.get("got"), int):
            got[0] = said["got"]
        press = _press(said.get("press"))
        if press:
            if press.id not in self.taken:  # it repeats itself until it is told that we have it
                self.taken.append(press.id)
                self.on_press(press)
            await socket.send_str(json.dumps({"took": press.id}))


async def _listen(socket: web.WebSocketResponse, hear: Hear) -> None:
    async for message in socket:
        await hear(socket, _read(message))


def _read(message: WSMessage) -> dict[str, Any]:
    """Whatever arrives, the result is a dictionary."""
    if message.type is not WSMsgType.TEXT:
        return {}
    try:
        said = json.loads(message.data)
    except ValueError:
        return {}
    return said if isinstance(said, dict) else {}


def _press(said: object) -> Press | None:
    if not isinstance(said, dict) or not isinstance(said.get("id"), str) or not 1 <= len(said["id"]) <= 40:
        return None
    try:
        return Press(said["id"], Button(said.get("button")))
    except ValueError:
        return None
