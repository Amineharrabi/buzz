import assert from "node:assert/strict";
import { test } from "node:test";
import { Video } from "../dist/video.js";

// Drawing takes until finish() is called, or fails with fail().
function setup() {
  const sockets = [], drawn = [], clock = { now: 10 };
  let finish, fail;
  const open = () => {
    const s = { sent: [], closed: false, onopen: null, onmessage: null, onclose: null, send(t) { this.sent.push(JSON.parse(t)); }, close() { this.closed = true; } };
    sockets.push(s);
    return s;
  };
  const draw = (jpeg) => { drawn.push(jpeg.size); return new Promise((yes, no) => { finish = yes; fail = no; }); };
  const video = new Video(open, "key", draw, () => clock.now);
  video.tick(true);
  sockets[0].onopen();
  return { video, sockets, drawn, clock, socket: sockets[0], finish: () => { finish(); return settled(); }, fail: () => { fail(new Error("damaged")); return settled(); } };
}

const settled = () => new Promise((done) => setTimeout(done, 0));
const CAMERA = 0, THERMAL = 1;
function picture(kind, ageMs = 200, bytes = 3) {
  const data = new DataView(new ArrayBuffer(5 + bytes));
  data.setUint32(0, ageMs, true);
  data.setUint8(4, kind);
  return { data: data.buffer };
}

test("it says the secret, and asks for the next picture only when this one is drawn", async () => {
  const { video, socket, drawn, clock, finish } = setup();
  assert.deepEqual(socket.sent, [{ hello: "key" }, { next: "camera" }]);
  assert.equal(video.age(clock.now), null);
  socket.onmessage(picture(CAMERA));
  assert.equal(socket.sent.length, 2);
  await finish();
  assert.deepEqual(drawn, [3]);
  assert.deepEqual(socket.sent.slice(2), [{ next: "camera" }]);
  assert.equal(video.age(clock.now + 1).toFixed(1), "1.2");
});

test("after a change nothing old is taken for a thermal picture", async () => {
  const { video, socket, drawn, clock, finish } = setup();
  socket.onmessage(picture(CAMERA));
  await finish();
  video.change();
  assert.equal(video.age(clock.now), null);
  assert.deepEqual(socket.sent.slice(3), [{ next: "thermal" }]);
  socket.onmessage(picture(CAMERA)); // was on its way
  assert.equal(drawn.length, 1);
  assert.equal(socket.sent.length, 4);
  socket.onmessage(picture(THERMAL));
  await finish();
  assert.equal(drawn.length, 2);
  assert.notEqual(video.age(clock.now), null);
});

test("a change while a picture is being drawn leaves only one request open", async () => {
  const { video, socket, clock, finish } = setup();
  socket.onmessage(picture(CAMERA));
  video.change();
  await finish();
  assert.equal(video.age(clock.now), null);
  assert.deepEqual(socket.sent.slice(2), [{ next: "thermal" }]);
});

test("a damaged picture does not stop the others", async () => {
  const { video, socket, clock, fail } = setup();
  socket.onmessage(picture(CAMERA));
  await fail();
  assert.equal(video.age(clock.now), null);
  assert.deepEqual(socket.sent.at(-1), { next: "camera" });
});

test("it gives up its socket with the main connection and opens a new one later", () => {
  const { video, sockets, clock } = setup();
  video.tick(false);
  assert.equal(sockets[0].closed, true);
  clock.now += 2;
  video.tick(true);
  assert.equal(sockets.length, 2);
});
