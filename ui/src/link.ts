// The connection to the station: says hello, confirms what arrives, notices silence, and connects again by itself.
// The socket and the clock come from outside, so all of it can be tested without a network.

import { CONTRACT, NOT_PAIRED } from "./messages.js";
import type { ButtonName, FromStation, News, ToStation } from "./messages.js";
import type { Presses } from "./presses.js";

export const SILENT_S = 2.5;          // the station says something every second
export const CONNECT_S = 4;           // for one attempt
export const RETRY_S = [0.3, 0.7, 1.5, 2]; // pause before the next one, the last from then on

export interface Socket {
  send(text: string): void;
  close(): void;
  onopen: (() => void) | null;
  onmessage: ((event: { data: unknown }) => void) | null;
  onclose: ((event: { code: number }) => void) | null;
}

export type LinkState = "connecting" | "connected" | "lost" | "not_paired" | "old_page";

export class Link {
  state: LinkState = "connecting";
  heardS: number | null = null; // when the station was last heard
  private socket: Socket | null = null;
  private triedS = -Infinity;
  private retryAt = -Infinity;
  private failures = 0;

  constructor(private readonly open: () => Socket, private readonly secret: string, private readonly presses: Presses, private readonly onNews: (news: News) => void) {}

  press(button: ButtonName, now: number): void {
    this.presses.press(button, now);
    this.sendPresses(now);
  }

  // Call this a few times a second.
  tick(now: number): void {
    if (this.state === "not_paired" || this.state === "old_page") return;
    if (this.socket && this.state === "connected" && now - (this.heardS ?? now) > SILENT_S) this.drop(now);
    else if (this.socket && this.state !== "connected" && now - this.triedS > CONNECT_S) this.drop(now);
    if (!this.socket && now >= this.retryAt) this.connect(now);
    this.sendPresses(now);
  }

  // The phone was in the pocket or changed its network: do not wait for the next attempt.
  hurry(now: number): void {
    this.retryAt = now;
    this.failures = 0;
    this.tick(now);
  }

  private connect(now: number): void {
    const socket = this.open();
    this.socket = socket;
    this.triedS = now;
    socket.onopen = () => this.say(socket, { hello: this.secret });
    socket.onmessage = (event) => { if (socket === this.socket) this.hear(String(event.data)); };
    socket.onclose = (event) => {
      if (socket !== this.socket) return;
      if (event.code === NOT_PAIRED) this.state = "not_paired";
      this.drop(this.now());
    };
  }

  now: () => number = () => performance.now() / 1000;

  // Gives up on this socket without waiting for it to close: on a dead network that can take a minute.
  private drop(now: number): void {
    const socket = this.socket;
    this.socket = null;
    if (socket) {
      socket.onopen = socket.onmessage = socket.onclose = null;
      socket.close();
    }
    if (this.state === "connected") this.state = "lost";
    this.retryAt = now + (RETRY_S[Math.min(this.failures, RETRY_S.length - 1)] ?? 2);
    this.failures += 1;
  }

  private hear(text: string): void {
    const message = JSON.parse(text) as FromStation;
    this.heardS = this.now();
    if ("took" in message) {
      this.presses.took(message.took);
      return;
    }
    if (message.contract !== undefined && message.contract !== CONTRACT) {
      this.state = "old_page";
      this.drop(this.heardS);
      return;
    }
    if (this.state !== "connected") {
      this.state = "connected";
      this.failures = 0;
      this.presses.reconnected();
    }
    if (this.socket) this.say(this.socket, { got: message.n });
    this.onNews(message);
    this.sendPresses(this.heardS);
  }

  private sendPresses(now: number): void {
    const socket = this.socket;
    for (const p of this.presses.due(now, this.state === "connected" && socket !== null)) {
      if (socket) this.say(socket, { press: { id: p.id, button: p.button } });
    }
  }

  private say(socket: Socket, message: ToStation): void {
    try {
      socket.send(JSON.stringify(message));
    } catch {
      // It is closing. The next attempt will say it again.
    }
  }
}
