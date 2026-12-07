// Every panel an operator can put on a screen, and the layout each screen starts with.
import type { App, CameraSlot, Panel } from "../app";
import { config } from "../config";
import { armCommandPanel, armStatusPanel } from "./arm";
import { navigationPanel, waypointMapPanel } from "./autonomy";
import { cameraListPanel, cameraPanel } from "./camera";
import { eventsPanel, mapPanel, wheelsPanel } from "./drive";
import { sciencePanel } from "./science";
import { boardsPanel, healthPanel } from "./systems";

export interface Params { camera?: string; hud?: boolean }
export interface Context { params: Params; visible(): boolean; save(params: Params): void; rename(title: string): void }

type Make = (app: App, context: Context) => Panel;

export const PANELS: Record<string, { title: string; make: Make }> = {
  camera: {
    title: "Camera",
    make: (app, { params, visible, save, rename }) => {
      const known = config.cameras.some((c) => c.id === params.camera);
      let shown = known ? params.camera! : config.cameras[0].id;
      const name = () => config.cameras.find((c) => c.id === shown)!.name;
      rename(name());
      const slot: CameraSlot = {
        hud: !!params.hud,
        visible,
        get camera() { return shown; },
        set camera(id: string) {
          shown = id;
          save({ camera: id, hud: params.hud });
          rename(name());
        },
      };
      return cameraPanel(app, slot);
    },
  },
  cameras: { title: "Camera list", make: cameraListPanel },
  wheels: { title: "Wheels", make: wheelsPanel },
  map: { title: "Map", make: mapPanel },
  events: { title: "Events", make: eventsPanel },
  waypoints: { title: "Waypoint map", make: waypointMapPanel },
  navigation: { title: "Navigation", make: navigationPanel },
  armStatus: { title: "Arm status", make: armStatusPanel },
  armCommand: { title: "Arm command", make: armCommandPanel },
  boards: { title: "CAN boards", make: boardsPanel },
  health: { title: "Bus and radio", make: healthPanel },
  science: { title: "Science", make: sciencePanel },
};

/** What "Add panel" offers: one entry per camera, then the other panels. */
export const CHOICES: { label: string; type: string; params: Params }[] = [
  { label: "Driving camera with speed and modes", type: "camera", params: { camera: config.cameras[0].id, hud: true } },
  ...config.cameras.map((c) => ({ label: `Camera: ${c.name}`, type: "camera", params: { camera: c.id } })),
  ...Object.entries(PANELS)
    .filter(([type]) => type !== "camera")
    .map(([type, { title }]) => ({ label: title, type, params: {} })),
];

/** One step of a default layout: a panel placed next to an earlier one. */
export interface Place {
  id: string;
  type: string;
  params?: Params;
  at?: [string, "right" | "below"];
  width?: number;
  height?: number;
}

const camera = (id: string, camera: string, rest: Partial<Place> = {}): Place =>
  ({ id, type: "camera", params: { camera }, ...rest });

export const SCREENS: Record<string, Place[]> = {
  Drive: [
    { id: "main", type: "camera", params: { camera: "zed", hud: true } },
    { id: "wheels", type: "wheels", at: ["main", "right"], width: 372 },
    { id: "cameras", type: "cameras", at: ["main", "below"], height: 130 },
    { id: "map", type: "map", at: ["wheels", "below"], height: 400 },
    { id: "events", type: "events", at: ["map", "below"], height: 200 },
  ],
  Autonomy: [
    { id: "waypoints", type: "waypoints" },
    { id: "navigation", type: "navigation", at: ["waypoints", "right"], width: 372 },
    camera("front", "zed", { at: ["navigation", "below"], height: 220 }),
  ],
  Arm: [
    camera("arm1", "arm_1"),
    { id: "status", type: "armStatus", at: ["arm1", "right"], width: 372 },
    camera("arm2", "arm_2", { at: ["arm1", "below"], height: 230 }),
    camera("front", "zed", { at: ["arm2", "right"] }),
    { id: "command", type: "armCommand", at: ["front", "right"] },
  ],
  Science: [{ id: "science", type: "science" }],
  Systems: [
    { id: "boards", type: "boards" },
    { id: "health", type: "health", at: ["boards", "right"], width: 372 },
  ],
};
