import assert from "node:assert/strict";
import { test } from "node:test";
import { Link, SILENT_S } from "../dist/link.js";
import { Presses } from "../dist/presses.js";

function setup() {
  const sockets = [], news = [], clock = { now: 0 };
  let id = 0;
  const open = () => {
    const s = { sent: [], closed: false, onopen: null, onmessage: null, onclose: null, send(t) { this.sent.push(JSON.parse(t)); }, close() { this.closed = true; } };
    sockets.push(s);
    return s;
  };
  const link = new Link(open, "key", new Presses(() => `p${++id}`), (n) => news.push(n));
  link.now = () => clock.now;
  const at = (t) => { clock.now = t; link.tick(t); };
  const connect = (t) => { at(t); const s = sockets.at(-1); s.onopen(); s.onmessage({ data: '{"n":1,"t":5,"full":true,"contract":1}' }); return s; };
  return { link, sockets, news, clock, at, connect };
}

test("it says the secret first, then confirms what arrives", () => {
  const { link, connect, news } = setup(), s = connect(0);
  assert.deepEqual(s.sent, [{ hello: "key" }, { got: 1 }]);
  assert.equal(link.state, "connected");
  assert.equal(news.length, 1);
});

test("silence means the station is lost, even if the socket still looks open", () => {
  const { link, sockets, at, connect } = setup(), s = connect(0);
  at(SILENT_S - 0.1);
  assert.equal(link.state, "connected");
  at(SILENT_S + 0.1);
  assert.equal(link.state, "lost");
  assert.equal(s.closed, true);
  at(SILENT_S + 0.5);
  assert.equal(sockets.length, 2, "and it tries again by itself");
});

test("a RECALL pressed without a connection goes out first thing after it", () => {
  const { link, sockets, clock, at, connect } = setup();
  connect(0).onclose({ code: 1006 });
  clock.now = 1;
  link.press("recall", 1);
  at(1.1);
  const s = sockets.at(-1);
  s.onopen();
  assert.deepEqual(s.sent, [{ hello: "key" }]);
  s.onmessage({ data: '{"n":1,"t":9,"full":true,"contract":1}' });
  assert.deepEqual(s.sent[2], { press: { id: "p1", button: "recall" } });
  s.onmessage({ data: '{"took":"p1"}' });
  at(5);
  assert.equal(s.sent.length, 3);
});

test("it keeps trying for ever, a little slower", () => {
  const { sockets, at } = setup();
  for (let t = 0; t < 120; t += 0.2) {
    at(t);
    sockets.at(-1).onclose?.({ code: 1006 });
  }
  assert.ok(sockets.length > 50 && sockets.length < 70, `${sockets.length}`);
});

test("an attempt that hangs is given up", () => {
  const { sockets, at } = setup();
  at(0);
  at(4.5);
  at(5);
  assert.equal(sockets.length, 2);
});

test("a wrong secret is not tried again and again", () => {
  const { link, sockets, at } = setup();
  at(0);
  sockets[0].onclose({ code: 4401 });
  at(60);
  assert.equal(link.state, "not_paired");
  assert.equal(sockets.length, 1);
});

test("a station that speaks another version is noticed", () => {
  const { link, sockets, at, news } = setup();
  at(0);
  sockets[0].onopen();
  sockets[0].onmessage({ data: '{"n":1,"t":5,"full":true,"contract":99}' });
  assert.equal(link.state, "old_page");
  assert.equal(news.length, 0);
});

test("messages from a socket that was given up are ignored", () => {
  const { news, at, connect } = setup(), s = connect(0), late = s.onmessage;
  at(3);
  late({ data: '{"n":2,"t":6}' });
  assert.equal(news.length, 1);
});
