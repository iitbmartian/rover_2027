// Every panel an operator can put on a screen, and the layout each screen starts with.
import type { App, CameraSlot, Panel } from "../app";
import { config } from "../config";
import { benchPanel } from "./bench";
import { armCommandPanel, armStatusPanel } from "./arm";
import { goalPanel, navigationPanel, positionPanel, waypointListPanel, waypointMapPanel } from "./autonomy";
import { cameraListPanel, cameraPanel } from "./camera";
import { eventsPanel, mapPanel, wheelsPanel } from "./drive";
import { launchPanel } from "./launch";
import { computersPanel, healthSummaryPanel, powerPanel } from "./health";
import { livePanel } from "./live";
import { paramsPanel } from "./params";
import { sciencePanel } from "./science";
import { boardsPanel, busPanel, cameraStatusPanel, healthPanel, radioPanel } from "./systems";
import { topicPanel } from "./topic";

export interface Params { camera?: string; hud?: boolean; topic?: string }
export interface Context {
  params: Params;
  visible(): boolean;
  save(params: Params): void;
  rename(title: string): void;
  close(): void;
}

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
  goal: { title: "Goal", make: goalPanel },
  waypointList: { title: "Waypoints", make: waypointListPanel },
  position: { title: "Position", make: positionPanel },
  navigation: { title: "Goal, waypoints and position", make: navigationPanel },
  armStatus: { title: "Arm status", make: armStatusPanel },
  armCommand: { title: "Arm command", make: armCommandPanel },
  boards: { title: "CAN boards", make: boardsPanel },
  bus: { title: "CAN bus", make: busPanel },
  radio: { title: "Radio", make: radioPanel },
  cameraStatus: { title: "Camera status", make: cameraStatusPanel },
  health: { title: "Bus, radio and cameras", make: healthPanel },
  power: { title: "Power", make: powerPanel },
  computers: { title: "Computers", make: computersPanel },
  healthSummary: { title: "Whole rover", make: healthSummaryPanel },
  live: { title: "Live parameters", make: livePanel },
  params: { title: "Every parameter", make: paramsPanel },
  science: { title: "Science", make: sciencePanel },
  launch: { title: "Launch", make: launchPanel },
  bench: { title: "Bench", make: benchPanel },
  topic: {
    title: "Topic",
    make: (app, { params, save, rename, close }) => {
      if (params.topic) rename(params.topic);
      const slot = {
        topic: params.topic ?? "",
        choose(topic: string) {
          slot.topic = topic;
          save({ topic });
          rename(topic || "Topic");
        },
        close,
      };
      return topicPanel(app, slot);
    },
  },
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
    { id: "goal", type: "goal", at: ["waypoints", "right"], width: 340, height: 440 },
    { id: "list", type: "waypointList", at: ["goal", "below"] },
    { id: "position", type: "position", at: ["list", "below"], height: 215 },
    camera("front", "zed", { at: ["waypoints", "below"], height: 260 }),
    camera("rearLeft", "rear_left", { at: ["front", "right"] }),
    camera("rearRight", "rear_right", { at: ["rearLeft", "right"] }),
    camera("back", "back", { at: ["rearRight", "right"] }),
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
    { id: "bus", type: "bus", at: ["boards", "right"], width: 372, height: 320 },
    { id: "radio", type: "radio", at: ["bus", "below"] },
    { id: "cameraStatus", type: "cameraStatus", at: ["radio", "below"], height: 290 },
  ],
  Launch: [
    { id: "launch", type: "launch" },
    { id: "live", type: "live", at: ["launch", "right"], width: 560 },
  ],
  Bench: [{ id: "bench", type: "bench" }],
  Health: [
    { id: "power", type: "power" },
    { id: "summary", type: "healthSummary", at: ["power", "right"], width: 760, height: 300 },
    { id: "computers", type: "computers", at: ["summary", "below"] },
  ],
  Parameters: [{ id: "params", type: "params" }],
};
