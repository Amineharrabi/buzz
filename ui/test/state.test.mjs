// Putting the state together. messages.json holds what the real server sends, written and checked by tests/station/test_phone.py.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import { FREE, HOLE, WALL, apply, droneSilence, empty, storeyLabel } from "../dist/state.js";

const [first, second] = JSON.parse(readFileSync(new URL("messages.json", import.meta.url), "utf8"));

test("the first message of the real server holds everything", () => {
  const s = apply(empty(), first);
  assert.equal(s.plan.storeys.length, 1);
  assert.equal(s.plan.storeys[0].cells[1 * 5 + 2], WALL);
  assert.deepEqual(s.trail, [[0, 0, 0], [0.5, 0, 0]]);
  assert.equal(s.markers[0].kind, "heat");
  assert.equal(s.mission.state, "scouting");
  assert.equal(s.droneLink.up, true);
});

test("the second one only holds what is new, and the rest stays", () => {
  const before = apply(empty(), first), s = apply(before, second);
  assert.equal(second.battery, undefined);
  assert.deepEqual(s.battery, before.battery);
  assert.equal(s.plan.storeys.length, 2);
  assert.equal(s.plan.storeys.find((x) => x.number === 0).cells[1 * 5 + 2], WALL);
  assert.equal(s.plan.storeys.find((x) => x.number === 0).cells[2 * 5 + 2], FREE);
  assert.equal(s.trail.length, 3);
  assert.equal(before.trail.length, 2, "the old state must not change");
});

test("a storey without news is the same object, so it is not drawn again", () => {
  const a = apply(empty(), first), b = apply(a, { n: 2, t: 2, map: { ...first.map, since: 1, version: 2, storeys: [{ ...first.map.storeys[0], runs: [] }] } });
  assert.equal(a.plan.storeys[0], b.plan.storeys[0]);
});

test("a full message forgets everything before", () => {
  const s = apply(apply(empty(), first), { n: 1, t: 9, full: true });
  assert.equal(s.plan, null);
  assert.equal(s.trail.length, 0);
});

test("null means no longer known", () => {
  assert.equal(apply(apply(empty(), first), { n: 2, t: 9, drone: null }).drone, null);
});

test("storeys are named from the ground floor", () => {
  const cells = new Uint8Array(1), at = (number, floorZ) => ({ number, floorZ, cells });
  const plan = { version: 1, resolution: 0.1, origin: [0, 0], shape: [1, 1], storeys: [at(2, -3.1), at(0, -0.1), at(1, 2.9)] };
  assert.deepEqual(plan.storeys.map((s) => storeyLabel(plan, s)), ["−1", "G", "+1"]);
});

test("the silence of the drone goes on counting between two messages", () => {
  const s = apply(empty(), { n: 1, t: 100, drone_link: { up: false, heard: 90 } });
  assert.equal(droneSilence(s, 0.5), 10.5);
  assert.equal(droneSilence(apply(s, { n: 2, t: 101, drone_link: { up: true, heard: null } }), 0), null);
  assert.equal(droneSilence(apply(empty(), { n: 1, t: 1, drone_link: { up: false, heard: null } }), 0), null, "never heard is not lost");
});

test("cells without a floor are kept apart from free ones", () => assert.notEqual(HOLE, FREE));
