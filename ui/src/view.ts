// Which part of the map is on the screen. The drone's nose at takeoff points up, so the operator sees the building as it lies ahead.

import { UNKNOWN } from "./state.js";
import type { Plan, Storey } from "./state.js";

export interface View { x: number; y: number; scale: number } // the map position in the middle, and pixels per metre
export interface Size { width: number; height: number }
export interface Box { x0: number; y0: number; x1: number; y1: number } // metres on the map
export interface Insets { top: number; right: number; bottom: number; left: number }

const MOST = 120, LEAST = 4;   // pixels per metre
const SMALLEST_M = 6;          // do not zoom in further than this by itself
const MARGIN_M = 0.8;

export function toScreen(view: View, size: Size, x: number, y: number): [number, number] {
  return [size.width / 2 - (y - view.y) * view.scale, size.height / 2 - (x - view.x) * view.scale];
}

export function toMap(view: View, size: Size, sx: number, sy: number): [number, number] {
  return [view.x - (sy - size.height / 2) / view.scale, view.y - (sx - size.width / 2) / view.scale];
}

// What has been seen of this storey, or null if nothing has.
export function seen(plan: Plan, storey: Storey): Box | null {
  const [nx, ny] = plan.shape;
  let x0 = nx, x1 = -1, y0 = ny, y1 = -1;
  for (let ix = 0; ix < nx; ix++) {
    for (let iy = 0; iy < ny; iy++) {
      if (storey.cells[ix * ny + iy] === UNKNOWN) continue;
      if (ix < x0) x0 = ix;
      if (ix > x1) x1 = ix;
      if (iy < y0) y0 = iy;
      if (iy > y1) y1 = iy;
    }
  }
  if (x1 < 0) return null;
  const r = plan.resolution;
  return { x0: plan.origin[0] + x0 * r, y0: plan.origin[1] + y0 * r, x1: plan.origin[0] + (x1 + 1) * r, y1: plan.origin[1] + (y1 + 1) * r };
}

export function include(box: Box | null, x: number, y: number): Box {
  return box ? { x0: Math.min(box.x0, x), y0: Math.min(box.y0, y), x1: Math.max(box.x1, x), y1: Math.max(box.y1, y) } : { x0: x, y0: y, x1: x, y1: y };
}

export function fit(box: Box, size: Size, insets: Insets): View {
  const width = Math.max(1, size.width - insets.left - insets.right), height = Math.max(1, size.height - insets.top - insets.bottom);
  const across = Math.max(SMALLEST_M, box.y1 - box.y0 + 2 * MARGIN_M), along = Math.max(SMALLEST_M, box.x1 - box.x0 + 2 * MARGIN_M);
  const scale = clamp(Math.min(width / across, height / along));
  return {
    x: (box.x0 + box.x1) / 2 + (insets.top - insets.bottom) / 2 / scale,
    y: (box.y0 + box.y1) / 2 + (insets.left - insets.right) / 2 / scale,
    scale,
  };
}

// The map grows a little every second. Only move the picture when something would be outside, or when it has become far too small.
export function refit(now: View | null, box: Box, size: Size, insets: Insets): View {
  const best = fit(box, size, insets);
  if (!now || best.scale > now.scale * 1.4) return best;
  const [left, top] = toScreen(now, size, box.x1, box.y1), [right, bottom] = toScreen(now, size, box.x0, box.y0);
  const inside = left >= insets.left && top >= insets.top && right <= size.width - insets.right && bottom <= size.height - insets.bottom;
  return inside ? now : best;
}

// Two fingers or the wheel: what was under the point `from` is now under `to`, and everything is `factor` times larger.
export function zoom(view: View, size: Size, from: [number, number], to: [number, number], factor: number): View {
  const [x, y] = toMap(view, size, from[0], from[1]);
  const scale = clamp(view.scale * factor);
  return { x: x + (to[1] - size.height / 2) / scale, y: y + (to[0] - size.width / 2) / scale, scale };
}

function clamp(scale: number): number {
  return Math.min(MOST, Math.max(LEAST, scale));
}

// The longest round length that fits into so many pixels.
export function scaleBar(scale: number, most: number): number {
  return [50, 20, 10, 5, 2, 1, 0.5].find((m) => m * scale <= most) ?? 0.5;
}
