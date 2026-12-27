"""The phone's server: what a phone is told, what its buttons do, and who is let in."""

from __future__ import annotations

import asyncio
import json
import os
import queue
import ssl
import time
from collections.abc import Awaitable, Callable, Iterator
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest

aiohttp = pytest.importorskip("aiohttp")

from station.commander import Aim, Commander, Kind, Request  # noqa: E402
from station.mapping.layout import Cell, Layout, apply_changes  # noqa: E402
from station.mapping.mapper import Mapper  # noqa: E402
from station.phone import pairing  # noqa: E402
from station.phone.desk import NO_ANSWER_S, Desk  # noqa: E402
from station.phone.news import BEAT_S, Reader  # noqa: E402
from station.phone.server import NOT_PAIRED, STALE_S, PhoneServer  # noqa: E402
from station.phone.view import Answer, Battery, Button, Drone, Marker, MarkerKind, Mission, Operator, Press, Progress, Screen, View, still, storey_at  # noqa: E402

KEY = "a-secret-for-this-test"
MESSAGES = Path(__file__).parents[2] / "ui" / "test" / "messages.json"


# What a phone is told


def two_views() -> tuple[View, View]:
    """A small mission, and the same one a moment later with a second storey."""
    layout = Layout(0.1, (-0.2, -0.2), (4, 5))
    cells = np.zeros((4, 5), dtype=np.uint8)
    cells[1, 1:4] = Cell.FREE, Cell.WALL, Cell.WALL
    layout.update([(-0.1, cells)])
    first = View(1, still(layout), ((0.0, 0.0, 0), (0.5, 0.0, 0)), Drone((0.51234, 0.0, 1.0), 0.1, 0), Operator((-0.6, 0.0), 0), (Marker(1, MarkerKind.HEAT, (0.2, 0.1), 0),),
                 Battery(0.634, 143.0), Mission("scouting"), 99.9, True, (Button.SCOUT, Button.PEEK), {Button.SCOUT: Answer("p1", Progress.CONFIRMED, 98.0)})
    more = cells.copy()
    more[2, 2] = Cell.FREE
    layout.update([(-0.1, more), (2.9, cells)])
    second = replace(first, layout=still(layout), trail=(*first.trail, (0.9, 0.0, 0)), drone=Drone((0.9, 0.0, 1.0), 0.1, 0))
    return first, second


def test_the_page_is_tested_with_what_the_server_really_sends() -> None:
    """Run with BUZZ_WRITE_MESSAGES=1 to write the file again after changing the contract."""
    reader, (first, second) = Reader(), two_views()
    sent = [reader.message(first, 100.0), reader.message(second, 100.2)]
    if os.environ.get("BUZZ_WRITE_MESSAGES"):
        MESSAGES.write_text("[\n" + ",\n".join(json.dumps(message) for message in sent) + "\n]\n", encoding="utf-8", newline="\n")
    assert json.loads(MESSAGES.read_text(encoding="utf-8")) == json.loads(json.dumps(sent))


def test_first_everything_then_only_what_is_new() -> None:
    reader, (first, second) = Reader(), two_views()
    full, news = reader.message(first, 100.0), reader.message(second, 100.2)
    assert full and full["full"] and full["map"]["since"] == 0 and len(full["trail"]) == 2
    assert news and "full" not in news and news["trail"] == [[0.9, 0.0, 0]]
    assert not {"battery", "mission", "markers", "operator", "buttons"} & set(news)


def test_nothing_new_is_only_said_once_a_second() -> None:
    reader, (first, _) = Reader(), two_views()
    reader.message(first, 100.0)
    assert reader.message(first, 100.0 + BEAT_S - 0.1) is None
    beat = reader.message(first, 100.0 + BEAT_S)
    assert beat == {"n": 2, "t": 101.0}


def test_a_phone_that_missed_states_still_ends_up_with_the_same_map() -> None:
    rng, layout, reader = np.random.default_rng(1), Layout(0.1, (0.0, 0.0), (30, 40)), Reader()
    plans = [np.zeros((30, 40), dtype=np.uint8), np.zeros((30, 40), dtype=np.uint8)]
    seen: dict[int, np.ndarray] = {}
    for step in range(40):
        for plan in plans:
            plan[rng.integers(30, size=9), rng.integers(40, size=9)] = rng.integers(5, size=9)
        layout.update([(-0.1, plans[0].copy()), (2.9, plans[1].copy())][: 1 if step < 20 else 2])
        if step % 7 == 6 or step == 39:  # a slow phone
            message = reader.message(View(1, still(layout)), float(step))
            assert message
            seen = apply_changes(seen, message["map"])
    assert all(np.array_equal(seen[s.number], s.cells) for s in layout.storeys) and len(seen) == 2


def test_a_new_flight_starts_over() -> None:
    reader, (first, second) = Reader(), two_views()
    reader.message(second, 100.0)
    again = reader.message(replace(first, flight=2), 100.2)
    assert again and again["full"] and again["map"]["since"] == 0 and len(again["trail"]) == 2


def test_the_time_of_the_last_word_is_only_told_when_the_drone_is_lost() -> None:
    reader, (first, _) = Reader(), two_views()
    reader.message(first, 100.0)
    assert reader.message(replace(first, drone_heard_s=100.1), 100.2) is None
    lost = reader.message(replace(first, drone_connected=False), 102.5)
    assert lost and lost["drone_link"] == {"up": False, "heard": 99.9}


def test_a_marker_can_only_say_two_things() -> None:
    assert {kind.value for kind in MarkerKind} == {"heat", "open_space"}
    reader, (first, _) = Reader(), two_views()
    message = reader.message(first, 100.0)
    assert message and set(message["markers"][0]) == {"id", "kind", "at", "storey"}


def test_the_storey_below_the_drone() -> None:
    layout = Layout(0.1, (0.0, 0.0), (2, 2))
    assert storey_at(layout, 1.0) is None
    flat = np.ones((2, 2), dtype=np.uint8)
    layout.update([(-0.1, flat)])
    layout.update([(-3.1, flat), (-0.1, flat), (2.9, flat)])
    names = {s.floor_z: s.number for s in layout.storeys}
    assert [storey_at(layout, z) for z in (1.0, 2.0, 2.7, 4.0, -1.0, -9.0)] == [names[-0.1], names[-0.1], names[2.9], names[2.9], names[-3.1], names[-3.1]]


# Buttons


class Drone_:
    """A drone's status that answers what it is asked."""

    def __init__(self, phase: str = "going") -> None:
        self.status = SimpleNamespace(phase=phase, home_cause="none", reason="", request_id=0, accepted=True, charge=0.6, seconds_left=100.0, way_home_m=3.0,
                                      position=SimpleNamespace(x=1.0, y=0.0, z=1.0), yaw=0.0, goal_result="active", dock_phase="")

    def answer(self, request: Request, accepted: bool = True) -> None:
        self.status.request_id, self.status.accepted = request.id, accepted


def at_the_desk(phase: str = "going") -> tuple[Desk, Commander, Drone_]:
    commander = Commander(Mapper())
    return Desk(commander, {Button.SCOUT: commander.start_scouting, Button.RECALL: commander.recall}), commander, Drone_(phase)


def progress(desk: Desk, drone: Drone_, now_s: float, connected: bool = True) -> dict[Button, Progress]:
    view = desk.look(drone.status, connected, now_s, now_s)
    return {button: answer.progress for button, answer in view.answers.items()}


def test_recall_is_asked_until_the_drone_confirms_it() -> None:
    desk, commander, drone = at_the_desk()
    desk.take(Press("p1", Button.RECALL), 0.0)
    request = commander.step(0.1, drone.status)
    assert request and request.kind is Kind.GO_HOME
    desk.sent(request)
    assert progress(desk, drone, 60.0) == {Button.RECALL: Progress.ASKED}
    drone.answer(request)
    assert progress(desk, drone, 60.1) == {Button.RECALL: Progress.CONFIRMED}


def test_an_answer_from_a_drone_that_is_not_heard_does_not_count() -> None:
    desk, commander, drone = at_the_desk()
    desk.take(Press("p1", Button.RECALL), 0.0)
    request = commander.step(0.1, drone.status)
    assert request
    desk.sent(request)
    drone.answer(request)
    assert progress(desk, drone, 1.0, connected=False) == {Button.RECALL: Progress.ASKED}


def test_recall_overrules_the_other_buttons() -> None:
    desk, commander, drone = at_the_desk("idle")
    desk.take(Press("p1", Button.SCOUT), 0.0)
    desk.take(Press("p2", Button.RECALL), 0.1)
    assert commander.aim is Aim.COME_HOME
    assert progress(desk, drone, 0.2) == {Button.RECALL: Progress.ASKED}


def test_a_drone_on_the_ground_cannot_be_recalled_but_one_that_is_just_starting_can() -> None:
    desk, _, drone = at_the_desk("wait_estimate")
    desk.take(Press("p1", Button.RECALL), 0.0)
    assert progress(desk, drone, 1.0) == {Button.RECALL: Progress.ASKED}
    drone.status.phase = "arming"
    assert progress(desk, drone, 3.0) == {Button.RECALL: Progress.ASKED}
    drone.status.phase = "done"
    assert progress(desk, drone, 4.0) == {Button.RECALL: Progress.REFUSED}


def test_a_refusal_says_why_and_silence_ends() -> None:
    desk, _, drone = at_the_desk("returning")
    drone.status.home_cause = "battery"
    desk.take(Press("p1", Button.SCOUT), 0.0)
    request = Request(7, Kind.RESUME)
    desk.sent(request)
    drone.answer(request, accepted=False)
    answer = desk.look(drone.status, True, 1.0, 1.0).answers[Button.SCOUT]
    assert (answer.progress, answer.why) == (Progress.REFUSED, "battery")
    desk.take(Press("p2", Button.SCOUT), 2.0)
    assert progress(desk, drone, 2.0 + NO_ANSWER_S + 0.1) == {Button.SCOUT: Progress.NO_ANSWER}


def test_a_press_during_takeoff_is_answered_by_the_launch() -> None:
    """As in the dock, where SCOUT leads to a launch. The first goal can only follow once it hovers, seconds later."""
    desk, _, drone = at_the_desk("climbing")
    desk.take(Press("p1", Button.SCOUT), 0.0)
    assert progress(desk, drone, 0.2, connected=False) == {Button.SCOUT: Progress.ASKED}
    assert progress(desk, drone, 0.3) == {Button.SCOUT: Progress.CONFIRMED}


def test_a_drone_called_back_during_takeoff_has_not_agreed_to_scout() -> None:
    desk, _, drone = at_the_desk("climbing")
    drone.status.home_cause = "battery"
    desk.take(Press("p1", Button.SCOUT), 0.0)
    assert progress(desk, drone, 0.3) == {Button.SCOUT: Progress.ASKED}


def test_a_button_nobody_looks_after_is_refused() -> None:
    desk, _, drone = at_the_desk()
    desk.take(Press("p1", Button.PEEK), 0.0)
    assert progress(desk, drone, 0.0) == {Button.PEEK: Progress.REFUSED}
    assert desk.view.can == (Button.SCOUT,)  # and the page switches it off


def test_a_peek_that_finds_no_opening_is_refused_and_says_so() -> None:
    commander = Commander(Mapper())
    desk, drone = Desk(commander, {Button.PEEK: commander.peek}), Drone_("idle")
    desk.take(Press("p", Button.PEEK), 10.0)
    commander.outcome, commander.aim = "found no opening", Aim.COME_HOME
    drone.status.phase, drone.status.home_cause = "returning", "asked"
    view = desk.look(drone.status, True, 10.2, 10.2)
    assert (view.answers[Button.PEEK].progress, view.answers[Button.PEEK].why) == (Progress.REFUSED, "found no opening")
    assert (view.mission.state, view.mission.why) == ("coming_home", "found no opening")  # and not "you called it back"


def test_called_back_during_takeoff_it_is_coming_home_although_it_first_gets_clear_of_the_dock() -> None:
    desk, drone = Desk(Commander(Mapper()), {}), Drone_("climbing")
    assert desk.look(drone.status, True, 1.0, 1.0).mission.state == "launching"
    drone.status.home_cause = "asked"
    assert desk.look(drone.status, True, 1.2, 1.2).mission == Mission("coming_home", "asked")


def test_a_new_map_means_a_new_flight() -> None:
    desk, commander, drone = at_the_desk()
    desk.trail.append((0.0, 0.0, 0))
    before = desk.look(drone.status, True, 0.0, 0.0)
    commander.mapper = Mapper()
    after = desk.look(drone.status, True, 1.0, 1.0)
    assert before.trail and not after.trail and after.flight != before.flight


# The server


@pytest.fixture
def page(tmp_path: Path) -> Path:
    folder = tmp_path / "page"
    folder.mkdir()
    (folder / "index.html").write_text("<!doctype html>hello", encoding="utf-8")
    (folder / "main.js").write_text("1;", encoding="utf-8")
    (tmp_path / "private.html").write_text("no", encoding="utf-8")
    return folder


@pytest.fixture
def server(page: Path) -> Iterator[tuple[PhoneServer, str, "queue.Queue[Press]"]]:
    presses: queue.Queue[Press] = queue.Queue()
    phone = PhoneServer(page, KEY, presses.put, host="127.0.0.1", port=0)
    phone.start()
    phone.publish(View())
    try:
        yield phone, f"http://127.0.0.1:{phone.port}", presses
    finally:
        phone.close()


def visit(url: str, what: Callable[[Any], Awaitable[Any]], path: str = "/live", hello: str = KEY, **options: Any) -> Any:
    """Connect like the page does, and do something with the socket."""

    async def go() -> Any:
        async with aiohttp.ClientSession() as session, session.ws_connect(url + path, **options) as socket:
            await socket.send_json({"hello": hello})
            return await asyncio.wait_for(what(socket), 10.0)

    return asyncio.run(go())


def test_it_serves_the_page_and_nothing_else(server: Any) -> None:
    async def go() -> list[Any]:
        async with aiohttp.ClientSession() as session:
            out = []
            for path in ("/", "/main.js", "/private.html", "/station.crt"):
                async with session.get(server[1] + path) as answer:
                    out.append((answer.status, answer.content_type, "script-src 'self'" in answer.headers["Content-Security-Policy"]))
            return out

    answers = asyncio.run(go())
    assert answers[:2] == [(200, "text/html", True), (200, "text/javascript", True)]
    assert [status for status, _, _ in answers[2:]] == [404] * 2


@pytest.mark.parametrize("path", ["/../private.html", "/%2e%2e/private.html", "/x/../../private.html", "//private.html"])
def test_no_path_leads_out_of_the_page(server: Any, path: str) -> None:
    """Written by hand, because a proper client would tidy up the path first."""

    async def go() -> bytes:
        reader, writer = await asyncio.open_connection("127.0.0.1", server[0].port)
        writer.write(f"GET {path} HTTP/1.1\r\nHost: x\r\nConnection: close\r\n\r\n".encode())
        answer = await reader.read()
        writer.close()
        return answer

    assert asyncio.run(go()).split()[1] in (b"400", b"404")


def test_a_phone_gets_everything_then_the_changes(server: Any) -> None:
    phone, url, _ = server
    first, second = two_views()
    phone.publish(first)

    async def look(socket: Any) -> tuple[Any, Any]:
        full = await socket.receive_json()
        await socket.send_json({"got": full["n"]})
        phone.publish(second)
        return full, await socket.receive_json()

    full, news = visit(url, look)
    assert full["full"] and full["mission"]["state"] == "scouting"
    assert set(news) == {"n", "t", "map", "trail", "drone"}


def test_a_phone_that_does_not_answer_gets_no_more(server: Any) -> None:
    async def listen(socket: Any) -> int:
        count = 0
        try:
            while True:
                await asyncio.wait_for(socket.receive_json(), 1.6)
                count += 1
        except asyncio.TimeoutError:
            return count

    assert visit(server[1], listen) == 2


def test_a_station_that_hangs_does_not_look_alive(server: Any) -> None:
    async def listen(socket: Any) -> float:
        started = time.monotonic()
        try:
            while True:
                await socket.send_json({"got": (await asyncio.wait_for(socket.receive_json(), 1.6))["n"]})
        except asyncio.TimeoutError:
            return time.monotonic() - started

    assert visit(server[1], listen) < STALE_S + 1.7


def test_a_phone_that_leaves_in_the_middle_leaves_no_trace(server: Any, capfd: Any) -> None:
    async def go() -> None:
        for greeting in (b"", b"\x81\x02{}"):
            _, writer = await asyncio.open_connection("127.0.0.1", server[0].port)
            writer.write(b"GET /live HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\n"
                         b"Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n" + greeting)
            writer.transport.abort()
        await asyncio.sleep(1.5)

    asyncio.run(go())
    assert server[0].sockets == 0 and "Traceback" not in capfd.readouterr().err


def test_a_press_arrives_once_however_often_it_is_repeated(server: Any) -> None:
    async def tap(socket: Any) -> list[str]:
        for _ in range(3):
            await socket.send_json({"press": {"id": "p1", "button": "recall"}})
        took: list[str] = []
        while len(took) < 3:
            took += [m["took"] for m in [await socket.receive_json()] if "took" in m]
        return took

    assert visit(server[1], tap) == ["p1"] * 3
    assert visit(server[1], tap) == ["p1"] * 3, "also after connecting again"
    assert server[2].get_nowait() == Press("p1", Button.RECALL) and server[2].empty()


def test_nonsense_from_the_phone_does_no_harm(server: Any) -> None:
    async def babble(socket: Any) -> Any:
        for text in ("", "[]", "{", '{"press":1}', '{"press":{"id":"x","button":"fire"}}', '{"press":{"id":"","button":"scout"}}', '{"got":"a"}'):
            await socket.send_str(text)
        await socket.send_json({"press": {"id": "ok", "button": "scout"}})
        while "took" not in (message := await socket.receive_json()):
            pass
        return message

    assert visit(server[1], babble) == {"took": "ok"}
    assert server[2].get_nowait().id == "ok" and server[2].empty()


@pytest.mark.parametrize("path", ["/live", "/video"])
def test_without_the_secret_there_is_nothing(server: Any, path: str) -> None:
    phone, url, presses = server
    phone.publish(two_views()[0])
    phone.show(b"picture", time.monotonic())

    async def try_(socket: Any) -> tuple[Any, int | None]:
        await socket.send_json({"press": {"id": "p1", "button": "launch"}})
        return (await socket.receive()).type, socket.close_code

    kind, code = visit(url, try_, path, hello="wrong")
    assert kind is aiohttp.WSMsgType.CLOSE and code == NOT_PAIRED and presses.empty()


def test_other_websites_cannot_connect(server: Any) -> None:
    async def nothing(_: Any) -> None:
        return None

    with pytest.raises(aiohttp.WSServerHandshakeError):
        visit(server[1], nothing, headers={"Origin": "https://somewhere.else"})
    visit(server[1], nothing, headers={"Origin": server[1]})


def test_the_video_is_always_the_newest_picture_and_only_on_request(server: Any) -> None:
    phone, url, _ = server
    phone.show(b"old", time.monotonic())

    async def watch(socket: Any) -> list[bytes]:
        await socket.send_json({"next": "camera"})
        first = await socket.receive_bytes()
        for i in range(5):
            phone.show(b"picture %d" % i, time.monotonic() - 2.0)
        await asyncio.sleep(0.3)
        await socket.send_json({"next": "camera"})
        second = await socket.receive_bytes()
        await socket.send_json({"next": "camera"})
        with pytest.raises(asyncio.TimeoutError):
            await asyncio.wait_for(socket.receive_bytes(), 0.5)  # nothing new, so nothing is sent
        return [first, second]

    first, second = visit(url, watch, "/video")
    assert first[5:] == b"old" and second[5:] == b"picture 4"
    assert 2000 <= int.from_bytes(second[:4], "little") < 3000  # its age


def test_the_phone_chooses_between_camera_and_thermal(server: Any) -> None:
    phone, url, _ = server
    assert phone.looking is None  # nobody looks, so the drone sends nothing

    async def watch(socket: Any) -> tuple[bytes, Screen | None]:
        await socket.send_json({"next": "thermal"})
        await asyncio.sleep(0.2)
        looking = phone.looking
        phone.show(b"camera", time.monotonic(), Screen.CAMERA)  # was still on its way
        with pytest.raises(asyncio.TimeoutError):
            await asyncio.wait_for(asyncio.shield(receive := asyncio.ensure_future(socket.receive_bytes())), 0.3)
        phone.show(b"warmth", time.monotonic(), Screen.THERMAL)
        return await receive, looking

    picture, looking = visit(url, watch, "/video")
    assert looking is Screen.THERMAL and picture[4:] == b"\x01warmth"
    time.sleep(0.3)
    assert phone.looking is None  # the phone is gone


def test_a_port_that_is_taken_is_reported(server: Any, page: Path) -> None:
    with pytest.raises(OSError):
        PhoneServer(page, KEY, print, host="127.0.0.1", port=server[0].port).start()


# Pairing


def test_the_phone_trusts_the_station_and_only_the_station(page: Path, tmp_path: Path) -> None:
    me = pairing.identity(tmp_path / "me", "127.0.0.1")
    stranger = pairing.identity(tmp_path / "stranger", "127.0.0.1")
    phone = PhoneServer(page, pairing.secret(me), print, host="127.0.0.1", port=0, identity=me)
    phone.start()
    phone.publish(View())

    async def full(socket: Any) -> Any:
        return await socket.receive_json()

    url = f"https://127.0.0.1:{phone.port}"
    try:
        assert visit(url, full, hello=pairing.secret(me), ssl=ssl.create_default_context(cafile=str(me.root)))["full"]
        with pytest.raises(aiohttp.ClientConnectorCertificateError):
            visit(url, full, hello=pairing.secret(me), ssl=ssl.create_default_context(cafile=str(stranger.root)))
    finally:
        phone.close()


def test_the_station_can_only_vouch_for_private_addresses(page: Path, tmp_path: Path) -> None:
    """Somebody who steals the station must not be able to pretend to be a website towards the phone."""
    me = pairing.identity(tmp_path, "127.0.0.1")
    pairing._make_server(me, "example.com")
    phone = PhoneServer(page, KEY, print, host="127.0.0.1", port=0, identity=me)
    phone.start()

    try:
        with pytest.raises(ssl.SSLCertVerificationError, match="permitted subtree violation"):
            asyncio.run(asyncio.open_connection("127.0.0.1", phone.port, ssl=ssl.create_default_context(cafile=str(me.root)), server_hostname="example.com"))
    finally:
        phone.close()


def test_the_identity_stays_and_a_new_address_only_changes_the_certificate(tmp_path: Path) -> None:
    me = pairing.identity(tmp_path, "192.168.1.5")
    root, chain, key = me.root.read_bytes(), me.chain.read_bytes(), pairing.secret(me)
    pairing.identity(tmp_path, "192.168.1.5")
    assert (me.root.read_bytes(), me.chain.read_bytes(), pairing.secret(me)) == (root, chain, key)
    pairing.identity(tmp_path, "10.0.0.9")
    assert me.root.read_bytes() == root and me.chain.read_bytes() != chain and pairing.secret(me) == key
    pairing.new_phone(me)
    assert pairing.secret(me) != key
    assert all((path.stat().st_mode & 0o077) == 0 for path in (me.chain, me.secret_file, tmp_path / "root.key"))


def test_the_qr_code_holds_the_address_and_the_secret(tmp_path: Path) -> None:
    text = pairing.link("192.168.1.5", 8443, "abc")
    assert text == "https://192.168.1.5:8443/#abc"
    pairing.qr_svg(text, tmp_path / "phone.svg")
    assert (tmp_path / "phone.svg").read_text(encoding="utf-8").count("<path") >= 1
