import assert from "node:assert/strict";
import { test } from "node:test";
import { Presses } from "../dist/presses.js";

const fresh = () => { let i = 0; return new Presses(() => `p${++i}`); };
const say = (p, button, answer, at = 10, more = {}) =>
  p.label(button, answer, { state: more.state ?? "scouting", why: "" }, more.now ?? 10, at, more.connected ?? true, more.heard ?? true);

test("a press is repeated with the same id until the station has it", () => {
  const p = fresh();
  p.press("scout", 0);
  assert.equal(p.due(0, true)[0].id, "p1");
  assert.equal(p.due(0.2, true).length, 0);
  assert.equal(p.due(0.6, true)[0].id, "p1");
  p.took("p1");
  assert.equal(p.due(5, true).length, 0);
});

test("RECALL drops everything that waits, and never gives up", () => {
  const p = fresh();
  p.press("scout", 0);
  p.press("recall", 0.1);
  assert.deepEqual(p.due(0.1, true).map((x) => x.button), ["recall"]);
  assert.deepEqual(p.due(600, true).map((x) => x.button), ["recall"]);
});

test("a second tap on a RECALL that is on its way changes nothing", () => {
  const p = fresh();
  assert.equal(p.press("recall", 0), true);
  assert.equal(p.press("recall", 1), false);
  assert.equal(p.waiting.length, 1);
});

test("RECALL goes out first even if something is pressed after it", () => {
  const p = fresh();
  p.press("recall", 0);
  p.press("scout", 0);
  assert.deepEqual(p.due(0, true).map((x) => x.button), ["recall", "scout"]);
});

test("without the station other orders are given up, so they do not happen long after", () => {
  const p = fresh();
  p.press("launch", 0);
  assert.equal(p.due(1, false).length, 0);
  assert.equal(p.due(3.5, true).length, 0);
  assert.equal(say(p, "launch", undefined, 4, { now: 4 }).text, "Not sent");
});

test("a button tells sent, asked and confirmed apart", () => {
  const p = fresh(), answer = (progress, why = "") => ({ press: "x", progress, at: 9, why });
  assert.equal(say(p, "recall").tone, "idle");
  assert.equal(say(p, "recall", answer("asked")).text, "Asking drone…");
  assert.equal(say(p, "recall", answer("asked"), 10, { heard: false }).text, "Drone not heard, repeating");
  assert.equal(say(p, "recall", answer("confirmed")).text, "Drone confirmed");
  assert.equal(say(p, "scout", answer("refused", "battery")).text, "Refused: battery");
  assert.equal(say(p, "scout", answer("no_answer")).tone, "bad");
  p.press("recall", 10);
  assert.equal(say(p, "recall", answer("confirmed")).text, "Sending…", "the new press counts, not the old answer");
  assert.equal(say(p, "recall", undefined, 10, { connected: false }).text, "Waiting for station");
});

test("answers fade, but a confirmed RECALL stays while the drone comes home", () => {
  const p = fresh(), answer = { press: "x", progress: "confirmed", at: 0, why: "" };
  assert.equal(say(p, "scout", answer, 60).tone, "idle");
  assert.equal(say(p, "recall", answer, 60, { state: "coming_home" }).tone, "good");
  assert.equal(say(p, "recall", answer, 60, { state: "landed" }).tone, "idle");
});
