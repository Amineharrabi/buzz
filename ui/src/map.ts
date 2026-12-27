// Draws the floor plan with everything on it, and lets fingers move it.

import { FREE, HOLE, OBSTACLE, WALL, storeyLabel } from "./state.js";
import type { Plan, State, Storey } from "./state.js";
import { place } from "./labels.js";
import type { Label } from "./labels.js";
import { fit, include, refit, scaleBar, seen, toScreen, zoom } from "./view.js";
import type { Box, Insets, Size, View } from "./view.js";

type Rgb = [number, number, number];
const COLOURS: Record<number, Rgb> = { [FREE]: [38, 49, 56], [WALL]: [226, 232, 235], [OBSTACLE]: [124, 139, 148] };
const HOLE_STRIPES: [Rgb, Rgb] = [[16, 19, 21], [214, 170, 40]]; // like hazard tape: the floor is missing here
const DRONE = "#46c8ff", OPERATOR = "#8ee59a", HEAT = "#ff7a45", OPEN = "#c9b6ff", INK = "#eef2f4", HALO = "rgba(10,13,15,.85)";
const FONT = "600 13px system-ui, sans-serif";
const MARKER_TEXT = { heat: "Heat signature here", open_space: "Open space" };
const GLIDE_S = 0.4;     // the drone's place arrives in steps, so let it glide
const BROKEN_M = 1.5;    // no line between points of the trail that are further apart

export interface Scene {
  state: State;
  storey: Storey | null;  // the one to show
  droneAge: string | null;  // set if the place is old
}

export class MapView {
  follow = true;           // keep everything in the picture
  private view: View | null = null;
  private scene: Scene | null = null;
  private readonly pictures = new WeakMap<Storey, HTMLCanvasElement>();
  private readonly boxes = new WeakMap<Storey, { box: Box | null }>();
  private readonly fingers = new Map<number, [number, number]>();
  private glide: { from: [number, number]; to: [number, number]; since: number } | null = null;
  private asked = false;

  constructor(private readonly canvas: HTMLCanvasElement, private readonly insets: () => Insets, private readonly onMoved: () => void) {
    canvas.addEventListener("pointerdown", (e) => this.touch(e));
    canvas.addEventListener("pointermove", (e) => this.move(e));
    for (const end of ["pointerup", "pointercancel"] as const) canvas.addEventListener(end, (e) => this.fingers.delete(e.pointerId));
    canvas.addEventListener("wheel", (e) => this.wheel(e), { passive: false });
    new ResizeObserver(() => this.redraw()).observe(canvas);
  }

  show(scene: Scene): void {
    if (scene.storey?.number !== this.scene?.storey?.number) this.centre();
    this.steer(scene.state);
    this.scene = scene;
    this.redraw();
  }

  centre(): void {
    this.follow = true;
    this.view = null;
    this.redraw();
  }

  private redraw(): void {
    if (this.asked) return;
    this.asked = true;
    requestAnimationFrame(() => {
      this.asked = false;
      this.draw();
    });
  }

  private steer(state: State): void {
    const at = state.drone?.at;
    if (!at) {
      this.glide = null;
      return;
    }
    const to: [number, number] = [at[0], at[1]];
    if (this.glide && this.glide.to[0] === to[0] && this.glide.to[1] === to[1]) return;
    this.glide = { from: this.glide ? this.dronePlace() : to, to, since: performance.now() / 1000 };
  }

  private dronePlace(): [number, number] {
    const g = this.glide;
    if (!g) return [0, 0];
    const share = Math.min(1, (performance.now() / 1000 - g.since) / GLIDE_S);
    return [g.from[0] + (g.to[0] - g.from[0]) * share, g.from[1] + (g.to[1] - g.from[1]) * share];
  }

  private gliding(): boolean {
    return this.glide !== null && performance.now() / 1000 - this.glide.since < GLIDE_S;
  }

  private size(): Size {
    return { width: this.canvas.clientWidth, height: this.canvas.clientHeight };
  }

  private draw(): void {
    const size = this.size(), dpr = window.devicePixelRatio || 1, g = this.canvas.getContext("2d");
    if (!g || !size.width || !size.height) return;
    const width = Math.round(size.width * dpr), height = Math.round(size.height * dpr);
    if (this.canvas.width !== width || this.canvas.height !== height) {
      this.canvas.width = width;
      this.canvas.height = height;
    }
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, size.width, size.height);
    const { state, storey } = this.scene ?? {};
    if (!state?.plan || !storey) return;
    if (this.follow || !this.view) this.view = this.wholePicture(state, state.plan, storey, size);
    this.drawPlan(g, state.plan, storey, this.view, size);
    this.drawTrail(g, state, storey, this.view, size);
    const heat: Label[] = [], open: Label[] = [];
    for (const m of state.markers) {
      if (m.storey === storey.number) (m.kind === "heat" ? heat : open).push(this.drawMarker(g, m.kind, ...toScreen(this.view, size, m.at[0], m.at[1])));
    }
    const operator = this.drawOperator(g, state, storey, this.view, size), drone = this.drawDrone(g, state, state.plan, storey, this.view, size);
    g.font = FONT;
    const labels = place([...drone, ...heat, ...operator, ...open], size, this.insets().top - 8, (text) => (text ? g.measureText(text).width : 0));
    for (const label of labels) write(g, label.text, label.left, label.middle, label.colour);
    this.drawScale(g, this.view, size);
    if (this.gliding()) this.redraw();
  }

  private wholePicture(state: State, plan: Plan, storey: Storey, size: Size): View {
    let known = this.boxes.get(storey);
    if (!known) this.boxes.set(storey, known = { box: seen(plan, storey) });
    let box = known.box;
    if (state.operator?.storey === storey.number) box = include(box, ...state.operator.at);
    if (state.drone?.storey === storey.number) box = include(box, state.drone.at[0], state.drone.at[1]);
    if (!box) return this.view ?? fit({ x0: 0, y0: 0, x1: 0, y1: 0 }, size, this.insets());
    return refit(this.view, box, size, this.insets());
  }

  private drawPlan(g: CanvasRenderingContext2D, plan: Plan, storey: Storey, view: View, size: Size): void {
    let picture = this.pictures.get(storey);
    if (!picture) this.pictures.set(storey, picture = paint(plan, storey));
    const [nx, ny] = plan.shape, r = plan.resolution;
    const [left, top] = toScreen(view, size, plan.origin[0] + nx * r, plan.origin[1] + ny * r);
    g.imageSmoothingEnabled = false;
    g.drawImage(picture, left, top, ny * r * view.scale, nx * r * view.scale);
  }

  private drawTrail(g: CanvasRenderingContext2D, state: State, storey: Storey, view: View, size: Size): void {
    g.beginPath();
    let before: [number, number] | null = null;
    for (const [x, y, number] of state.trail) {
      if (number !== storey.number) {
        before = null;
        continue;
      }
      const [sx, sy] = toScreen(view, size, x, y);
      if (before && Math.hypot(x - before[0], y - before[1]) < BROKEN_M) g.lineTo(sx, sy);
      else g.moveTo(sx, sy);
      before = [x, y];
    }
    const at = this.dronePlace();
    if (before && state.drone?.storey === storey.number && Math.hypot(at[0] - before[0], at[1] - before[1]) < BROKEN_M) g.lineTo(...toScreen(view, size, ...at));
    g.strokeStyle = DRONE;
    g.globalAlpha = 0.65;
    g.lineWidth = 2.5;
    g.lineJoin = g.lineCap = "round";
    g.stroke();
    g.globalAlpha = 1;
  }

  private drawMarker(g: CanvasRenderingContext2D, kind: "heat" | "open_space", x: number, y: number): Label {
    g.lineWidth = 3;
    g.strokeStyle = g.fillStyle = kind === "heat" ? HEAT : OPEN;
    g.beginPath();
    if (kind === "heat") {
      g.arc(x, y, 5, 0, 7);
      g.fill();
      g.beginPath();
      g.arc(x, y, 11, 0, 7);
    } else {
      g.rect(x - 9, y - 9, 18, 18);
    }
    g.stroke();
    return { text: MARKER_TEXT[kind], x, y, gap: 17, colour: kind === "heat" ? HEAT : OPEN };
  }

  private drawOperator(g: CanvasRenderingContext2D, state: State, storey: Storey, view: View, size: Size): Label[] {
    if (!state.operator || state.operator.storey !== storey.number) return [];
    const [x, y] = toScreen(view, size, ...state.operator.at);
    g.beginPath();
    g.arc(x, y, 9, 0, 7);
    g.fillStyle = OPERATOR;
    g.strokeStyle = HALO;
    g.lineWidth = 4;
    g.stroke();
    g.fill();
    return [{ text: "You", x, y, gap: 14, colour: OPERATOR }];
  }

  private drawDrone(g: CanvasRenderingContext2D, state: State, plan: Plan, storey: Storey, view: View, size: Size): Label[] {
    if (!state.drone) return [];
    const [x, y] = toScreen(view, size, ...this.dronePlace());
    const here = state.drone.storey === storey.number, age = this.scene?.droneAge ?? null;
    g.save();
    g.translate(x, y);
    g.rotate(-state.drone.yaw);
    g.beginPath();
    g.moveTo(0, -15);
    g.lineTo(11, 12);
    g.lineTo(0, 6);
    g.lineTo(-11, 12);
    g.closePath();
    g.lineJoin = "round";
    g.lineWidth = 6;
    g.strokeStyle = HALO;
    g.stroke();
    g.lineWidth = 2.5;
    g.strokeStyle = g.fillStyle = DRONE;
    if (here && !age) g.fill(); // hollow: it was here, or it is above or below
    g.stroke();
    g.restore();
    const other = plan.storeys.find((s) => s.number === state.drone?.storey);
    const text = [here || !other ? "" : `on ${storeyLabel(plan, other)}`, age ? `${age} ago` : ""].filter(Boolean).join(", ");
    return [{ text: text && `Drone ${text}`, x, y, gap: 19, colour: DRONE }]; // also without a text: nothing else may cover the drone
  }

  private drawScale(g: CanvasRenderingContext2D, view: View, size: Size): void {
    const metres = scaleBar(view.scale, 90), long = metres * view.scale, y = size.height - 12;
    g.strokeStyle = INK;
    g.lineWidth = 2;
    g.beginPath();
    g.moveTo(12, y - 5);
    g.lineTo(12, y);
    g.lineTo(12 + long, y);
    g.lineTo(12 + long, y - 5);
    g.stroke();
    write(g, `${metres} m`, 12, y - 14, INK);
  }

  private touch(e: PointerEvent): void {
    this.canvas.setPointerCapture(e.pointerId);
    this.fingers.set(e.pointerId, [e.offsetX, e.offsetY]);
  }

  private move(e: PointerEvent): void {
    const before = this.fingers.get(e.pointerId);
    if (!before || !this.view) return;
    const others = [...this.fingers].filter(([id]) => id !== e.pointerId).map(([, at]) => at);
    const now: [number, number] = [e.offsetX, e.offsetY], other = others[0];
    if (!other && Math.hypot(now[0] - before[0], now[1] - before[1]) < 2) return; // a finger is never quite still
    this.fingers.set(e.pointerId, now);
    const middle = (at: [number, number]): [number, number] => (other ? [(at[0] + other[0]) / 2, (at[1] + other[1]) / 2] : at);
    const apart = (at: [number, number]): number => (other ? Math.max(20, Math.hypot(at[0] - other[0], at[1] - other[1])) : 1);
    this.moved(zoom(this.view, this.size(), middle(before), middle(now), apart(now) / apart(before)));
  }

  private wheel(e: WheelEvent): void {
    e.preventDefault();
    const at: [number, number] = [e.offsetX, e.offsetY];
    if (this.view) this.moved(zoom(this.view, this.size(), at, at, Math.exp(-e.deltaY / 400)));
  }

  private moved(view: View): void {
    this.view = view;
    this.follow = false;
    this.redraw();
    this.onMoved();
  }
}

// One pixel per cell. Up is along the nose, left is left.
function paint(plan: Plan, storey: Storey): HTMLCanvasElement {
  const [nx, ny] = plan.shape, canvas = document.createElement("canvas");
  canvas.width = ny;
  canvas.height = nx;
  const g = canvas.getContext("2d");
  if (!g) return canvas;
  const image = g.createImageData(ny, nx);
  for (let ix = 0; ix < nx; ix++) {
    for (let iy = 0; iy < ny; iy++) {
      const value = storey.cells[ix * ny + iy] ?? 0;
      const colour = value === HOLE ? HOLE_STRIPES[(ix + iy) % 4 < 2 ? 0 : 1] : COLOURS[value];
      if (colour) image.data.set([...colour, 255], 4 * ((nx - 1 - ix) * ny + (ny - 1 - iy)));
    }
  }
  g.putImageData(image, 0, 0);
  return canvas;
}

function write(g: CanvasRenderingContext2D, text: string, left: number, middle: number, colour: string): void {
  g.font = FONT;
  g.textBaseline = "middle";
  g.lineJoin = "round";
  g.lineWidth = 4;
  g.strokeStyle = HALO;
  g.strokeText(text, left, middle);
  g.fillStyle = colour;
  g.fillText(text, left, middle);
}
