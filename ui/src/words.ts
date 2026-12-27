// Every sentence the page says about the state of things.

import type { Battery, Mission } from "./messages.js";
import type { LinkState } from "./link.js";
import { droneSilence } from "./state.js";
import type { State } from "./state.js";

const STATES: Record<Mission["state"], string> = {
  waiting: "Looking for the drone", docked: "Ready on the dock", launching: "Taking off", hovering: "Hovering", flying: "Flying", scouting: "Exploring",
  peeking: "Taking a peek", coming_home: "Coming home", beside_you: "Close to you", docking: "Docking", back: "Back on the dock", vision_lost: "Cannot see, waiting", landing: "Landing", landed: "Landed",
};
const REASONS: Record<string, string> = {
  asked: "You called it back", link_lost: "It lost the station", vision: "Its vision failed", battery: "Just enough battery to get back",
  explored: "It has seen all it can reach", looked: "It has had its look", "found no opening": "It found no opening to look through",
};
// What the operator has to do now. That is worth more than why it came home.
const DO_THIS: Partial<Record<Mission["state"], string>> = { beside_you: "Stand still, then it docks", docking: "Stand still" };
const ON_THE_GROUND = ["waiting", "docked", "landed", "back"], HOMEWARD = ["coming_home", "beside_you", "docking", "landing"];

export interface Alarm { kind: "station" | "drone"; title: string; text: string }

export function missionText(m: Mission): [title: string, why: string] {
  return [STATES[m.state] ?? m.state, DO_THIS[m.state] ?? REASONS[m.why] ?? capital(m.why)];
}

export function duration(seconds: number): string {
  const s = Math.floor(seconds);
  return s < 60 ? `${s} s` : `${clock(s)} min`;
}

export function clock(seconds: number): string {
  const s = Math.max(0, Math.floor(seconds));
  return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`;
}

export function batteryText(b: Battery, m: Mission): [charge: string, left: string] {
  const flying = !ON_THE_GROUND.includes(m.state) && !HOMEWARD.includes(m.state);
  return [`${Math.round(b.charge * 100)}%`, flying ? `${clock(b.seconds_left)} until it turns back` : ""];
}

// The most important thing that is wrong. Without the station nobody knows about the drone, so that comes first.
export function alarm(link: LinkState, silentS: number | null, s: State): Alarm | null {
  if (link === "lost") return { kind: "station", title: "Phone lost the station", text: `Everything here is ${duration(silentS ?? 0)} old. Trying again.` };
  const drone = droneSilence(s, silentS ?? 0);
  if (link !== "connected" || drone === null) return null;
  const flying = !ON_THE_GROUND.includes(s.mission.state) && !HOMEWARD.includes(s.mission.state);
  return { kind: "drone", title: "Station lost the drone", text: `Last heard ${duration(drone)} ago.${flying ? " After 8 s alone it comes home." : ""}` };
}

function capital(text: string): string {
  return text.charAt(0).toUpperCase() + text.slice(1);
}
