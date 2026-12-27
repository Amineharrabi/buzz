// Everything the phone knows, put together from the station's messages. No screen and no network in here.

import type { Answer, Battery, ButtonName, Drone, DroneLink, MapNews, Marker, Mission, News, Operator, TrailPoint } from "./messages.js";

export const UNKNOWN = 0, FREE = 1, WALL = 2, OBSTACLE = 3, HOLE = 4;

export interface Storey {
  number: number;
  floorZ: number;
  cells: Uint8Array; // [ix * shape[1] + iy], x along the nose at takeoff, y left
}

export interface Plan {
  version: number;
  resolution: number;
  origin: [number, number];
  shape: [number, number];
  storeys: Storey[]; // from the bottom up
}

export interface State {
  plan: Plan | null;
  trail: TrailPoint[];
  drone: Drone | null;
  operator: Operator | null;
  markers: Marker[];
  battery: Battery | null;
  mission: Mission;
  droneLink: DroneLink;
  can: ButtonName[];
  buttons: Partial<Record<ButtonName, Answer>>;
  stationTime: number; // at the newest message
}

export function empty(): State {
  return {
    plan: null, trail: [], drone: null, operator: null, markers: [], battery: null, mission: { state: "waiting", why: "" },
    droneLink: { up: false, heard: null }, can: [], buttons: {}, stationTime: 0,
  };
}

export function apply(before: State, news: News): State {
  const s = news.full ? empty() : { ...before };
  s.stationTime = news.t;
  if (news.map) s.plan = redraw(s.plan, news.map);
  if (news.trail) s.trail = s.trail.concat(news.trail);
  if (news.drone !== undefined) s.drone = news.drone;
  if (news.operator !== undefined) s.operator = news.operator;
  if (news.markers) s.markers = news.markers;
  if (news.battery !== undefined) s.battery = news.battery;
  if (news.mission) s.mission = news.mission;
  if (news.drone_link) s.droneLink = news.drone_link;
  if (news.can) s.can = news.can;
  if (news.buttons) s.buttons = news.buttons;
  return s;
}

function redraw(old: Plan | null, news: MapNews): Plan {
  const size = news.shape[0] * news.shape[1];
  const storeys = news.storeys.map((floor): Storey => {
    const known = news.since > 0 ? old?.storeys.find((s) => s.number === floor.number) : undefined;
    if (known && !floor.runs.length && known.floorZ === floor.floor_z) return known; // the same object: nothing to draw again
    const cells = known ? known.cells.slice() : new Uint8Array(size);
    for (const [first, count, value] of floor.runs) cells.fill(value, first, first + count);
    return { number: floor.number, floorZ: floor.floor_z, cells };
  });
  storeys.sort((a, b) => a.floorZ - b.floorZ);
  return { version: news.version, resolution: news.resolution, origin: news.origin, shape: news.shape, storeys };
}

// The drone took off at height 0, so the storey closest to that is the ground floor.
export function storeyLabel(plan: Plan, storey: Storey): string {
  const heights = plan.storeys.map((s) => Math.abs(s.floorZ));
  const level = plan.storeys.indexOf(storey) - heights.indexOf(Math.min(...heights));
  return level === 0 ? "G" : level > 0 ? `+${level}` : `−${-level}`;
}

// Seconds since the station last heard the drone, or null if it hears it now or never has.
export function droneSilence(s: State, sinceNewsS: number): number | null {
  return s.droneLink.up || s.droneLink.heard === null ? null : Math.max(0, s.stationTime - s.droneLink.heard + sinceNewsS);
}
