// Finds a place for each text on the map, so that none covers another or a marker. The most important one comes first.

import type { Size } from "./view.js";

export interface Label { text: string; x: number; y: number; gap: number; colour: string } // beside the point x, y
export interface Placed extends Label { left: number; middle: number }
interface Rect { x0: number; y0: number; x1: number; y1: number }

const HEIGHT = 18, EDGE = 4;

export function place(labels: Label[], size: Size, top: number, long: (text: string) => number): Placed[] {
  const taken: Rect[] = labels.map((l) => ({ x0: l.x - l.gap, y0: l.y - l.gap, x1: l.x + l.gap, y1: l.y + l.gap }));
  return labels.map((label, i) => {
    const width = long(label.text), { x, y, gap } = label, beside = HEIGHT / 2 + gap;
    const spots: [number, number][] = [[x + gap, y], [x - gap - width, y], [x - width / 2, y - beside], [x - width / 2, y + beside], [x + gap, y - beside], [x + gap, y + beside]];
    const rect = ([left, middle]: [number, number]): Rect => ({ x0: left, y0: middle - HEIGHT / 2, x1: left + width, y1: middle + HEIGHT / 2 });
    const free = (spot: [number, number]): boolean => {
      const r = rect(spot);
      const inside = r.x0 >= EDGE && r.x1 <= size.width - EDGE && r.y0 >= top && r.y1 <= size.height - EDGE;
      return inside && taken.every((t, k) => k === i || r.x1 <= t.x0 || r.x0 >= t.x1 || r.y1 <= t.y0 || r.y0 >= t.y1);
    };
    const spot = spots.find(free) ?? [Math.max(EDGE, Math.min(x + gap, size.width - EDGE - width)), y];
    taken.push(rect(spot));
    return { ...label, left: spot[0], middle: spot[1] };
  });
}
