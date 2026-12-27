// The page: puts the state on the screen and turns taps into orders.

import { Link } from "./link.js";
import type { Socket } from "./link.js";
import { MapView } from "./map.js";
import type { ButtonName } from "./messages.js";
import { Presses } from "./presses.js";
import { apply, droneSilence, empty, storeyLabel } from "./state.js";
import type { Storey } from "./state.js";
import { Video } from "./video.js";
import type { Insets } from "./view.js";
import { alarm, batteryText, duration, missionText } from "./words.js";

const TICK_MS = 200, PATIENCE_S = 5, OLD_PICTURE_S = 2, LOW_CHARGE = 0.3, SECRET = "buzz-secret", RELOADED = "buzz-reloaded";
const BUTTONS: ButtonName[] = ["launch", "scout", "peek", "recall"];

const now = (): number => performance.now() / 1000;
const byId = <T extends HTMLElement = HTMLElement>(id: string): T => document.getElementById(id) as T;
const write = (element: Element | null, text: string): void => { if (element && element.textContent !== text) element.textContent = text; };

let state = empty();
let pinned: number | null = null; // the storey the operator wants to see. Otherwise the drone's
const presses = new Presses(() => Array.from(crypto.getRandomValues(new Uint8Array(9)), (b) => b.toString(16).padStart(2, "0")).join(""));
const secret = readSecret();
const link = new Link(() => socketTo("/live"), secret, presses, (news) => {
  state = apply(state, news);
  render();
});
const map = new MapView(byId<HTMLCanvasElement>("plan"), roomForTheRest, render);
const video = new Video(() => socketTo("/video"), secret, drawPicture, now);

// The QR code carries the secret behind the #. It is kept for the next visit and taken out of the address bar.
function readSecret(): string {
  const fromCode = location.hash.slice(1);
  if (fromCode) {
    localStorage.setItem(SECRET, fromCode);
    history.replaceState(null, "", "/");
  }
  return fromCode || localStorage.getItem(SECRET) || "";
}

// What lies on top of the map must not hide anything on it.
function roomForTheRest(): Insets {
  return { top: 12 + byId("alarm").offsetHeight, left: 12, bottom: 34, right: (state.plan?.storeys.length ?? 0) > 1 ? 76 : 12 };
}

function socketTo(path: string): Socket {
  const socket = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}${path}`);
  socket.binaryType = "arraybuffer";
  return socket as Socket;
}

async function drawPicture(jpeg: Blob): Promise<void> {
  const picture = await createImageBitmap(jpeg), canvas = byId<HTMLCanvasElement>("picture");
  canvas.width = picture.width;
  canvas.height = picture.height;
  canvas.getContext("2d")?.drawImage(picture, 0, 0);
  picture.close();
}

function render(): void {
  const silent = link.heardS === null ? null : now() - link.heardS;
  document.body.classList.toggle("station-lost", link.state === "lost");
  document.body.classList.toggle("drone-lost", droneSilence(state, 0) !== null);
  renderFacts();
  renderPicture();
  renderAlarm(silent);
  renderMap(silent);
  renderButtons(silent);
}

function renderFacts(): void {
  const [title, why] = missionText(state.mission);
  write(byId("mission"), link.heardS !== null ? title : link.state === "not_paired" ? "Not paired" : now() < PATIENCE_S ? "Connecting to the station" : "The station does not answer");
  write(byId("why"), why);
  byId("battery").hidden = !state.battery;
  if (!state.battery) return;
  const [charge, left] = batteryText(state.battery, state.mission);
  write(byId("percent"), charge);
  write(byId("left"), left);
  byId("charge").style.width = charge;
  byId("battery").classList.toggle("low", state.battery.charge < LOW_CHARGE);
}

function renderPicture(): void {
  const age = video.age(now()), old = age !== null && age > OLD_PICTURE_S;
  byId("picture").hidden = age === null;
  byId("picture").classList.toggle("old", old);
  const thermal = video.kind === "thermal";
  byId("picture-note").hidden = age !== null && !old && !thermal;
  write(byId("picture-note"), age === null ? (thermal ? "No thermal picture yet" : "No picture yet") : old ? `Picture ${duration(age)} old` : "Thermal: bright is warm");
  write(byId("kind"), thermal ? "Camera" : "Thermal");
}

function renderAlarm(silent: number | null): void {
  const wrong = alarm(link.state, silent, state), box = byId("alarm");
  box.hidden = !wrong;
  if (wrong) {
    box.className = wrong.kind;
    write(box.querySelector("strong"), wrong.title);
    write(box.querySelector("span"), wrong.text);
  }
  const stop = link.state === "not_paired" ? ["This phone is not paired", "Scan the QR code on the station with the camera."]
    : link.state === "old_page" ? ["This page is out of date", "Close it and open it again."] : null;
  byId("stop").hidden = !stop;
  write(byId("stop").querySelector("h2"), stop?.[0] ?? "");
  write(byId("stop").querySelector("p"), stop?.[1] ?? "");
}

function shownStorey(): Storey | null {
  const all = state.plan?.storeys ?? [];
  return all.find((s) => s.number === pinned) ?? all.find((s) => s.number === state.drone?.storey) ?? all[0] ?? null;
}

function renderMap(silent: number | null): void {
  const storey = shownStorey(), drone = droneSilence(state, silent ?? 0);
  const age = link.state === "lost" ? (silent ?? 0) + (drone ? drone - (silent ?? 0) : 0) : drone;
  map.show({ state, storey, droneAge: age === null ? null : duration(age) });
  byId("centre").hidden = map.follow;
  renderStoreys(storey);
}

function renderStoreys(shown: Storey | null): void {
  const nav = byId("storeys"), plan = state.plan, storeys = plan && plan.storeys.length > 1 ? plan.storeys : [];
  while (nav.children.length > storeys.length) nav.lastChild?.remove();
  while (nav.children.length < storeys.length) {
    const button = document.createElement("button");
    button.type = "button";
    button.append(document.createElement("span"));
    button.addEventListener("click", () => {
      const number = Number(button.dataset["number"]);
      pinned = number === state.drone?.storey ? null : number; // on the drone's storey, follow the drone again
      render();
    });
    nav.append(button);
  }
  storeys.forEach((storey, i) => {
    const button = nav.children[i] as HTMLButtonElement, drone = storey.number === state.drone?.storey;
    button.dataset["number"] = String(storey.number);
    button.classList.toggle("drone", drone);
    button.setAttribute("aria-pressed", String(storey === shown));
    const label = plan ? storeyLabel(plan, storey) : "";
    button.setAttribute("aria-label", `Storey ${label}${drone ? ", the drone is here" : ""}`);
    write(button.firstElementChild, label);
  });
}

function renderButtons(silent: number | null): void {
  const connected = link.state === "connected", stationNow = state.stationTime + (silent ?? 0);
  for (const name of BUTTONS) {
    const button = byId<HTMLButtonElement>(name), label = presses.label(name, state.buttons[name], state.mission, now(), stationNow, connected, state.droneLink.up);
    button.className = label.tone;
    button.disabled = name !== "recall" && !(connected && state.droneLink.up && state.can.includes(name)); // RECALL never is
    write(button.querySelector("small"), link.state === "not_paired" ? "Phone is not paired" : label.text);
  }
}

function order(name: ButtonName): void {
  link.press(name, now());
  render();
}

function listen(): void {
  for (const name of BUTTONS) if (name !== "recall") byId(name).addEventListener("click", () => order(name));
  // RECALL counts as soon as it is touched: a gloved finger that slips off would not make a click. The keyboard still does.
  byId("recall").addEventListener("pointerdown", () => order("recall"));
  byId("recall").addEventListener("click", (e) => { if (e.detail === 0) order("recall"); });
  byId("video").addEventListener("click", () => document.body.classList.toggle("big-picture"));
  byId("kind").addEventListener("click", () => { video.change(); render(); });
  byId("centre").addEventListener("click", () => { map.centre(); render(); });
  document.addEventListener("visibilitychange", () => { if (!document.hidden) awake(); });
  window.addEventListener("hashchange", () => { if (readSecret()) location.reload(); }); // the code was scanned while the page was open
  window.addEventListener("online", () => link.hurry(now()));
  document.addEventListener("contextmenu", (e) => e.preventDefault()); // a long press is still a press
}

// Back from the pocket: connect at once, and keep the screen on.
function awake(): void {
  if (link.state !== "connected") link.hurry(now());
  void navigator.wakeLock?.request("screen").catch(() => undefined); // not every phone can
}

// The station has been updated. Load the page that belongs to it, but only try once.
function reloadIfOld(): void {
  if (link.state === "connected") sessionStorage.removeItem(RELOADED);
  if (link.state !== "old_page" || sessionStorage.getItem(RELOADED)) return;
  sessionStorage.setItem(RELOADED, "yes");
  location.reload();
}

listen();
awake();
setInterval(() => {
  link.tick(now());
  video.tick(link.state === "connected" && !document.hidden); // nobody looks into a pocket, and the drone then sends none
  reloadIfOld();
  render();
}, TICK_MS);
