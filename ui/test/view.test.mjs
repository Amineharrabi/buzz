import assert from "node:assert/strict";
import { test } from "node:test";
import { place } from "../dist/labels.js";
import { fit, include, refit, scaleBar, seen, toMap, toScreen, zoom } from "../dist/view.js";
import { alarm, batteryText, clock, duration, missionText } from "../dist/words.js";
import { empty } from "../dist/state.js";

const size = { width: 374, height: 500 }, insets = { top: 10, right: 76, bottom: 30, left: 10 };
const near = (a, b) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < 1e-6, `${a} is not ${b}`));

test("forward is up and left is left", () => {
  const view = { x: 0, y: 0, scale: 10 };
  near(toScreen(view, size, 5, 0), [187, 200]);
  near(toScreen(view, size, 0, 5), [137, 250]);
  near(toMap(view, size, ...toScreen(view, size, 3, -2)), [3, -2]);
});

test("everything seen fits beside the storey buttons", () => {
  const box = { x0: -1, y0: -8, x1: 14, y1: 6 }, view = fit(box, size, insets);
  const [left, top] = toScreen(view, size, 14, 6), [right, bottom] = toScreen(view, size, -1, -8);
  assert.ok(left >= 10 && top >= 10 && right <= 374 - 76 && bottom <= 470);
});

test("the picture keeps still while the map grows inside it", () => {
  const view = fit({ x0: 0, y0: 0, x1: 10, y1: 10 }, size, insets);
  assert.equal(refit(view, { x0: 0, y0: 0, x1: 10.2, y1: 9 }, size, insets), view);
  assert.notEqual(refit(view, { x0: 0, y0: 0, x1: 10, y1: 13 }, size, insets), view);
});

test("zooming keeps the point under the finger", () => {
  const view = { x: 2, y: 1, scale: 20 }, at = [100, 120], under = toMap(view, size, ...at);
  near(toMap(zoom(view, size, at, at, 2), size, ...at), under);
  assert.equal(zoom(view, size, at, at, 1000).scale, 120);
});

test("the seen part of a storey", () => {
  const cells = new Uint8Array(20 * 10);
  cells[5 * 10 + 3] = 1;
  cells[7 * 10 + 6] = 2;
  const plan = { version: 1, resolution: 0.5, origin: [-5, 0], shape: [20, 10], storeys: [] };
  assert.deepEqual(seen(plan, { number: 0, floorZ: 0, cells }), { x0: -2.5, y0: 1.5, x1: -1, y1: 3.5 });
  assert.equal(seen(plan, { number: 0, floorZ: 0, cells: new Uint8Array(200) }), null);
  assert.deepEqual(include(null, 1, 2), { x0: 1, y0: 2, x1: 1, y1: 2 });
});

test("the scale bar has a round length", () => {
  assert.equal(scaleBar(20, 90), 2);
  assert.equal(scaleBar(4, 90), 20);
});

test("the two lost links read differently, and the station comes first", () => {
  const s = { ...empty(), stationTime: 100, droneLink: { up: false, heard: 88 }, mission: { state: "scouting", why: "" } };
  assert.equal(alarm("connected", 0, s).kind, "drone");
  assert.match(alarm("connected", 0, s).text, /12 s ago\. After 8 s alone it comes home/);
  assert.equal(alarm("lost", 7, s).kind, "station");
  assert.match(alarm("lost", 7, s).text, /7 s old/);
  assert.equal(alarm("connected", 0, { ...s, droneLink: { up: true, heard: null } }), null);
  assert.doesNotMatch(alarm("connected", 0, { ...s, mission: { state: "docked", why: "" } }).text, /comes home/);
});

test("texts on the map do not cover each other", () => {
  const at = (text, x, y) => ({ text, x, y, gap: 18, colour: "" }), wide = (text) => 7 * text.length;
  const [drone, heat, edge] = place([at("Drone 8 s ago", 150, 200), at("Heat signature here", 140, 196), at("Open space", 360, 100)], size, 60, wide);
  assert.deepEqual([drone.left, drone.middle], [168, 200], "the first one gets the best place");
  assert.ok(Math.abs(heat.middle - drone.middle) >= 18 || heat.left + wide(heat.text) <= drone.left);
  assert.ok(edge.left + wide(edge.text) <= size.width);
  assert.ok(place([at("You", 100, 62)], size, 60, wide)[0].middle >= 69, "nor what lies over the map");
});

test("times and battery", () => {
  assert.equal(clock(140), "2:20");
  assert.equal(duration(59.9), "59 s");
  assert.equal(duration(65), "1:05 min");
  assert.deepEqual(batteryText({ charge: 0.634, seconds_left: 140 }, { state: "scouting", why: "" }), ["63%", "2:20 until it turns back"]);
  assert.equal(batteryText({ charge: 1, seconds_left: 300 }, { state: "docked", why: "" })[1], "", "on the dock nothing runs out");
  assert.deepEqual(missionText({ state: "coming_home", why: "battery" }), ["Coming home", "Just enough battery to get back"]);
});
