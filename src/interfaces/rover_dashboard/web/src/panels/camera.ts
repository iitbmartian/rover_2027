// One camera: pick which one, aim it if it is on servos. The driving camera also carries the HUD.
import type { App, CameraSlot, Panel } from "../app";
import { config } from "../config";
import type { CameraAims, Odometry, Text } from "../data/types";
import { button, cameraView, el, text } from "../ui/dom";
import { compass } from "../ui/format";

/** "Left 40 %" and so on, from an aim of -1 to 1. */
function describe(axis: "pan" | "tilt", aim: number): string {
  const percent = Math.round(Math.abs(aim) * 100);
  if (!percent) return axis === "pan" ? "Centre" : "Front";
  const side = axis === "pan" ? (aim < 0 ? "Left" : "Right") : aim < 0 ? "Down" : "Up";
  return `${side} ${percent} %`;
}

const capital = (word: string) => word.charAt(0).toUpperCase() + word.slice(1);

export function cameraPanel(app: App, slot: CameraSlot): Panel {
  const { store, source } = app;
  const t = config.topics;
  const view = cameraView("");
  const choose = el("select", { "aria-label": "Camera shown here" },
    ...config.cameras.map((c) => el("option", { value: c.id }, c.name)));
  choose.addEventListener("change", () => {
    slot.camera = choose.value;
    choose.blur();
  });
  view.label.replaceChildren(choose, " no video yet");
  // servo sliders for the camera in the main view; they rest where the rover reports the camera
  const aimed = () => store.get<CameraAims>(t.camera_aim)?.aims.find((a) => a.camera === slot.camera);
  const aim = (change: { pan?: number; tilt?: number }) =>
    source.publish(t.camera_aim_request, { camera: slot.camera, ...change });
  let dragging: HTMLInputElement | undefined;
  const slider = (axis: "pan" | "tilt", label: string) => {
    const input = el("input", { type: "range", min: "-1", max: "1", step: "0.02", class: axis, "aria-label": label });
    input.addEventListener("input", () => {
      dragging = input;
      aim({ [axis]: Number(input.value) });
    });
    // give the keys back to driving once the mouse lets go
    for (const done of ["change", "pointerup", "pointercancel", "blur"])
      input.addEventListener(done, () => (dragging = undefined));
    input.addEventListener("pointerup", () => input.blur());
    return { axis, input, value: el("span", { class: "num" }) };
  };
  const sliders = [slider("tilt", "Camera tilt, down to up"), slider("pan", "Camera pan, left to right")];
  const aimBox = el("div", { class: "chip aim" },
    sliders[0].input, sliders[1].input,
    el("div", { class: "aim-values" }, sliders[0].value, sliders[1].value),
    button("Centre", () => aim({ pan: 0, tilt: 0 })));
  const speed = el("b"), yaw = el("b"), scale = el("b");
  const input = el("span", { class: "chip top-right" });
  const heading = el("span", { class: "chip top-center num live" });
  const modes = config.modes.map((mode, i) =>
    button(`${i + 1} ${capital(mode)}`, () => source.publish(t.steer_mode, { data: mode }), "chip-button"));
  const hud = [
    heading, input,
    el("div", { class: "chip bottom-left speed live" },
      el("span", {}, "Speed"), speed, el("span", {}, "m/s"),
      el("span", {}, "Yaw rate"), yaw, el("span", {}, "rad/s"),
      el("span", {}, "Scale"), scale, el("span", {}, "%")),
    el("div", { class: "chip bottom-right buttons" }, ...modes),
  ];
  view.root.append(aimBox, ...(slot.hud ? hud : []));
  app.cameras.add(slot);

  function renderHud(lost: boolean) {
    const odom = store.get<Odometry>(t.wheel_odom);
    text(speed, odom && !lost ? Math.hypot(odom.twist.linear.x, odom.twist.linear.y).toFixed(2) : "—");
    text(yaw, odom && !lost ? odom.twist.angular.z.toFixed(2) : "—");
    text(scale, String(Math.round(app.drive.scale * 100)));
    text(heading, odom ? `Heading ${compass(odom.pose.yaw)}°` : "Heading —");
    text(input, `Input: ${app.drive.input}`);
    const mode = store.get<Text>(t.steer_mode)?.data;
    config.modes.forEach((m, i) => modes[i].setAttribute("aria-pressed", String(m === mode)));
  }

  function render() {
    const lost = app.linkLost();
    if (slot.hud) renderHud(lost);
    const camera = config.cameras.find((c) => c.id === slot.camera)!;
    choose.value = camera.id;
    aimBox.hidden = !camera.pan && !camera.tilt;
    const now = aimed();
    for (const { axis, input, value } of sliders) {
      input.hidden = value.hidden = !camera[axis];
      input.disabled = lost || !now;
      if (input !== dragging && now) input.value = String(now[axis]);
      text(value, now ? describe(axis, now[axis]) : "—");
    }
  }

  return { root: view.root, render, dispose: () => app.cameras.delete(slot) };
}

/** The camera the camera list and Tab act on: the driving one if shown, else any shown one. */
export function mainCamera(app: App): CameraSlot | undefined {
  const shown = [...app.cameras].filter((slot) => slot.visible());
  return shown.find((slot) => slot.hud) ?? shown[0];
}

export function cameraListPanel(app: App): Panel {
  const tiles = config.cameras.map((camera) => button(camera.name, () => {
    const slot = mainCamera(app);
    if (slot) slot.camera = camera.id;
  }));
  return {
    root: el("div", { class: "row tiles" }, ...tiles),
    render() {
      const shown = mainCamera(app)?.camera;
      config.cameras.forEach((c, i) => tiles[i].setAttribute("aria-pressed", String(c.id === shown)));
    },
  };
}
