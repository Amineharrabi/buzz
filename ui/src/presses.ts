// Button presses on their way to the station, and what each button says about its last one.
// The station repeats nothing back that it has not got, so a press is sent again until it says "took".

import type { Answer, ButtonName, Mission } from "./messages.js";

export const REPEAT_S = 0.5;   // send again after this long
export const GIVE_UP_S = 3;    // an order that got stuck is no longer what the operator wants. RECALL always is
export const SHOW_S = 6;       // how long a button shows its answer

export interface OnItsWay { id: string; button: ButtonName; since: number; sent: number }
export type Tone = "idle" | "busy" | "good" | "bad";
export interface Label { tone: Tone; text: string }

export class Presses {
  waiting: OnItsWay[] = [];
  private stuck = new Map<ButtonName, number>(); // given up at

  constructor(private readonly newId: () => string) {}

  // Returns false if the same RECALL is already on its way: tapping again must not start over.
  press(button: ButtonName, now: number): boolean {
    this.stuck.delete(button);
    if (this.waiting.some((p) => p.button === button)) return false;
    if (button === "recall") {
      this.waiting = [];
      this.stuck.clear();
    }
    this.waiting.push({ id: this.newId(), button, since: now, sent: -Infinity });
    return true;
  }

  took(id: string): void {
    this.waiting = this.waiting.filter((p) => p.id !== id);
  }

  // What to send now. RECALL first.
  due(now: number, connected: boolean): OnItsWay[] {
    for (const p of this.waiting) if (p.button !== "recall" && now - p.since > GIVE_UP_S) this.stuck.set(p.button, now);
    this.waiting = this.waiting.filter((p) => p.button === "recall" || now - p.since <= GIVE_UP_S);
    if (!connected) return [];
    const due = this.waiting.filter((p) => now - p.sent >= REPEAT_S);
    due.sort((a, b) => Number(b.button === "recall") - Number(a.button === "recall"));
    for (const p of due) p.sent = now;
    return due;
  }

  // After a new connection everything that is still waiting goes out at once.
  reconnected(): void {
    for (const p of this.waiting) p.sent = -Infinity;
  }

  label(button: ButtonName, answer: Answer | undefined, mission: Mission, now: number, stationNow: number, connected: boolean, droneHeard: boolean): Label {
    if (this.waiting.some((p) => p.button === button)) return { tone: "busy", text: connected ? "Sending…" : "Waiting for station" };
    if (now - (this.stuck.get(button) ?? -Infinity) < SHOW_S) return { tone: "bad", text: "Not sent" };
    if (answer) {
      const fresh = stationNow - answer.at < SHOW_S;
      if (answer.progress === "asked") return { tone: "busy", text: droneHeard ? "Asking drone…" : "Drone not heard, repeating" };
      if (answer.progress === "confirmed" && (fresh || (button === "recall" && ["coming_home", "beside_you", "docking"].includes(mission.state)))) return { tone: "good", text: "Drone confirmed" };
      if (answer.progress === "refused" && fresh) return { tone: "bad", text: `Refused: ${refusal(answer.why)}` };
      if (answer.progress === "no_answer" && fresh) return { tone: "bad", text: "Drone did not answer" };
    }
    return { tone: "idle", text: HINTS[button] };
  }
}

const HINTS: Record<ButtonName, string> = { launch: "Take off", scout: "Explore", peek: "Look ahead", recall: "Come back to me" };

function refusal(why: string): string {
  const known: Record<string, string> = { battery: "battery", vision: "poor vision", link_lost: "link was lost", asked: "coming home", "found no opening": "no opening here", "": "not now" };
  return known[why] ?? why;
}
