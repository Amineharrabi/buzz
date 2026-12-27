// What crosses the socket between the station and the phone. The same as in docs/phone.md and station/phone/news.py.

export const CONTRACT = 1;
export const NOT_PAIRED = 4401; // close code

export type ButtonName = "launch" | "scout" | "peek" | "recall";
export type Progress = "asked" | "confirmed" | "refused" | "no_answer";
export type MissionState =
  | "waiting" | "docked" | "launching" | "hovering" | "flying" | "scouting" | "peeking" | "coming_home" | "beside_you" | "docking" | "back"
  | "vision_lost" | "landing" | "landed";

export interface Floor {
  number: number;
  floor_z: number;
  runs: [first: number, count: number, value: number][];
}

export interface MapNews {
  version: number;
  since: number; // 0: everything
  resolution: number;
  origin: [number, number];
  shape: [number, number];
  storeys: Floor[]; // all there are, also those without changes
}

export interface Drone { at: [number, number, number]; yaw: number; storey: number | null }
export interface Operator { at: [number, number]; storey: number }
export interface Marker { id: number; kind: "heat" | "open_space"; at: [number, number]; storey: number }
export interface Battery { charge: number; seconds_left: number }
export interface Mission { state: MissionState; why: string }
export interface DroneLink { up: boolean; heard: number | null } // heard: station time, only while it is down
export interface Answer { press: string; progress: Progress; at: number; why: string }
export type TrailPoint = [x: number, y: number, storey: number];

// Only what has changed is there. null means that it is no longer known.
export interface News {
  n: number;      // to be confirmed with {"got": n}
  t: number;      // station time, seconds
  full?: true;    // forget everything before
  contract?: number;
  map?: MapNews;
  trail?: TrailPoint[]; // new points at the end
  drone?: Drone | null;
  operator?: Operator | null;
  markers?: Marker[];
  battery?: Battery | null;
  mission?: Mission;
  drone_link?: DroneLink;
  can?: ButtonName[];
  buttons?: Partial<Record<ButtonName, Answer>>;
}

export interface Took { took: string } // the station has this press
export type FromStation = News | Took;

export type ToStation = { hello: string } | { got: number } | { press: { id: string; button: ButtonName } };
