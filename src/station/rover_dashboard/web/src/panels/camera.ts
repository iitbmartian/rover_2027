// One camera: pick which one, aim it if it is on servos. The driving camera also carries the HUD. The camera
// boards share one picture: a click on it chooses which is shown large, arrows turn that one.
import type { App, CameraSlot, Panel } from "../app";
import { config } from "../config";
import { onPicture, PAN, TILT } from "../data/cameras";
import type { CameraAims, CompressedImage, Odometry, Text } from "../data/types";
import { keyName } from "../ui/bindings";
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
  const status = el("span", {}, " no video yet");
  view.label.replaceChildren(choose, status);
  const picture = el("canvas", { class: "picture" });
  view.root.prepend(picture);
  let drawn: CompressedImage | undefined;
  let decoding = false;
  /** Draws the newest frame; while one is decoding, later ones replace each other. */
  function renderPicture(topic: string | undefined) {
    const image = topic ? store.get<CompressedImage>(topic) : undefined;
    picture.hidden = !image;
    const hint = shownCamera().tiled && !app.boards.large ? " click a camera to enlarge and turn it" : "";
    text(status, !image ? " no video yet" : store.age(topic!) > config.stale_after ? " video stopped" : hint);
    if (!image || image === drawn || decoding) return;
    drawn = image;
    decoding = true;
    createImageBitmap(new Blob([image.data.slice()], { type: "image/jpeg" }))
      .then((bitmap) => {
        if (picture.width !== bitmap.width) picture.width = bitmap.width;
        if (picture.height !== bitmap.height) picture.height = bitmap.height;
        picture.getContext("2d")!.drawImage(bitmap, 0, 0);
        bitmap.close();
      })
      .finally(() => (decoding = false));
  }
  // servo sliders for the camera in the main view; they rest where the rover reports the camera
  const aimed = () => store.get<CameraAims>(t.camera_aim)?.aims.find((a) => a.camera === slot.camera);
  const aim = (change: { pan?: number; tilt?: number }) =>
    source.publish(t.camera_aim_request, { camera: slot.camera, ...change });
  let dragging: HTMLInputElement | undefined;
  const slider = (axis: "pan" | "tilt", label: string) => {
    const input = el("input", { type: "range", min: "-1", max: "1", step: "0.02", value: "0", class: axis, "aria-label": label });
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
  // a mirrored L along the right and bottom edges, so that the middle of the picture stays clear
  const centre = button("◎", () => aim({ pan: 0, tilt: 0 }), "aim-centre");
  centre.setAttribute("aria-label", "Centre the camera");
  centre.title = "Centre the camera";
  const arms = sliders.map(({ axis, input, value }) => el("div", { class: `aim-arm aim-${axis}` }, value, input));
  const aimBox = el("div", { class: "aim" }, ...arms, centre);
  const speed = el("b"), yaw = el("b"), scale = el("b");
  const input = el("span", { class: "chip top-right" });
  const heading = el("span", { class: "chip top-center num live" });
  const modes = config.modes.map((mode) =>
    button("", () => source.publish(t.mode_request, { data: mode }), "chip-button"));
  const hud = [
    heading, input,
    el("div", { class: "chip bottom-left speed live" },
      el("span", {}, "Speed"), speed, el("span", {}, "m/s"),
      el("span", {}, "Yaw rate"), yaw, el("span", {}, "rad/s"),
      el("span", {}, "Scale"), scale, el("span", {}, "%")),
  ];
  // the aim and the mode buttons share the bottom right corner, one above the other, so they never overlap
  const corner = el("div", { class: "corner" }, aimBox,
    ...(slot.hud ? [el("div", { class: "chip buttons modes" }, ...modes)] : []));
  if (slot.hud) view.root.classList.add("with-hud");
  view.root.append(corner, ...(slot.hud ? hud : []));
  app.cameras.add(slot);

  function renderHud(lost: boolean) {
    const odom = store.get<Odometry>(t.wheel_odom);
    text(speed, odom && !lost ? Math.hypot(odom.twist.linear.x, odom.twist.linear.y).toFixed(2) : "—");
    // adding 0 turns -0 into 0, so a still rover does not flicker between "0.00" and "-0.00"
    text(yaw, odom && !lost ? (Math.round(odom.twist.angular.z * 100) / 100 + 0).toFixed(2) : "—");
    text(scale, String(Math.round(app.drive.scale * 100)));
    text(heading, odom ? `Heading ${compass(odom.pose.yaw)}°` : "Heading —");
    text(input, `Input: ${app.navigation.autonomous ? "autonomous" : app.drive.input}`);
    const mode = store.get<Text>(t.steer_mode)?.data;
    config.modes.forEach((m, i) => {
      text(modes[i], `${keyName(app.bindings.get(`mode_${i + 1}`))} ${capital(m)}`);
      modes[i].setAttribute("aria-pressed", String(m === mode));
    });
  }

  // the camera boards
  const shownCamera = () => config.cameras.find((c) => c.id === slot.camera)!;
  picture.addEventListener("click", (event) => {
    if (!shownCamera().tiled || app.linkLost()) return;
    const box = picture.getBoundingClientRect();
    const point = onPicture(box, picture, event.clientX - box.left, event.clientY - box.top);
    if (point) void app.boards.click(point);
  });
  const arrows = ([["◀", "Turn left", PAN, -1], ["▲", "Tilt up", TILT, 1], ["▼", "Tilt down", TILT, -1],
    ["▶", "Turn right", PAN, 1]] as const).map(([label, name, servo, sign]) => {
    const arrow = button(label, () => void app.boards.turn(servo, sign));
    arrow.setAttribute("aria-label", name);
    arrow.title = name;
    return arrow;
  });
  const turned = el("span", { class: "num" });
  const jog = el("div", { class: "chip buttons jog" }, turned, ...arrows);
  corner.prepend(jog);

  function renderBoards(tiled: boolean, lost: boolean) {
    const large = tiled ? app.boards.large : undefined;
    picture.classList.toggle("pick", tiled);
    jog.hidden = !large;
    if (!large) return;
    const { pan, tilt } = app.boards.angles(large);
    const degrees = (value: number | undefined) => (value === undefined ? "—" : `${value}°`);
    text(turned, `${large}  pan ${degrees(pan)}  tilt ${degrees(tilt)}`);
    for (const arrow of arrows) arrow.disabled = lost;
  }

  function render() {
    const lost = app.linkLost();
    if (slot.hud) renderHud(lost);
    const camera = config.cameras.find((c) => c.id === slot.camera)!;
    choose.value = camera.id;
    renderPicture(camera.image);
    renderBoards(!!camera.tiled, lost);
    aimBox.hidden = !camera.pan && !camera.tilt;
    const now = aimed();
    centre.disabled = lost || !now;
    for (const { axis, input, value } of sliders) {
      input.parentElement!.hidden = !camera[axis];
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
