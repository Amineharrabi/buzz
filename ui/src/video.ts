// The drone's camera. A socket of its own, and one picture at a time: the next one is only asked for when this one has arrived,
// so on a slow link there are fewer pictures and never old ones.

import type { Socket } from "./link.js";

const RETRY_S = 1;

export type Kind = "camera" | "thermal"; // what the drone sends pictures of
const KINDS: Kind[] = ["camera", "thermal"]; // as numbered in the picture's fifth byte
export interface Shown { ageS: number; at: number } // how old the picture was when it arrived, and when that was

export class Video {
  shown: Shown | null = null;
  kind: Kind = "camera";
  private socket: Socket | null = null;
  private triedS = -Infinity;

  constructor(private readonly open: () => Socket, private readonly secret: string, private readonly draw: (jpeg: Blob) => Promise<void>, private readonly now: () => number) {}

  // Follows the main connection: that one notices quickly when the network is gone.
  tick(connected: boolean): void {
    if (connected && !this.socket && this.now() - this.triedS > RETRY_S) this.connect();
    if (!connected && this.socket) this.drop();
  }

  // The drone sends one kind at a time. A picture of the other one would be mistaken for it, so nothing is shown until the first new one.
  change(): void {
    this.kind = this.kind === "camera" ? "thermal" : "camera";
    this.shown = null;
    if (this.socket) this.ask(this.socket);
  }

  age(now: number): number | null {
    return this.shown ? this.shown.ageS + now - this.shown.at : null;
  }

  private connect(): void {
    const socket = this.open();
    this.socket = socket;
    this.triedS = this.now();
    socket.onopen = () => {
      socket.send(JSON.stringify({ hello: this.secret }));
      this.ask(socket);
    };
    socket.onmessage = (event) => { void this.take(socket, event.data as ArrayBuffer); };
    socket.onclose = () => { if (socket === this.socket) this.socket = null; };
  }

  private async take(socket: Socket, data: ArrayBuffer): Promise<void> {
    const at = this.now(), head = new DataView(data), ageS = head.getUint32(0, true) / 1000;
    const current = (): boolean => KINDS[head.getUint8(4)] === this.kind;
    if (!current()) return; // from before the change, and the next one has already been asked for
    try {
      await this.draw(new Blob([new Uint8Array(data, 5)], { type: "image/jpeg" }));
      if (current()) this.shown = { ageS, at };
    } catch {
      // A damaged picture. The next one will do.
    }
    if (socket === this.socket && current()) this.ask(socket);
  }

  private ask(socket: Socket): void {
    try {
      socket.send(JSON.stringify({ next: this.kind }));
    } catch {
      // Not open yet. It asks as soon as it is.
    }
  }

  private drop(): void {
    const socket = this.socket;
    this.socket = null;
    if (socket) {
      socket.onmessage = socket.onclose = null;
      socket.close();
    }
  }
}
