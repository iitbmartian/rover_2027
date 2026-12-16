// What every panel gets, and what a panel is.
import type { Launcher } from "./data/launcher";
import type { Navigation } from "./data/navigation";
import type { DataSource } from "./data/source";
import type { Store } from "./data/store";
import type { Bindings } from "./ui/bindings";

export interface DriveState { input: "keyboard" | "joystick"; scale: number }

/** A camera panel on screen, so that the camera list and Tab can change what it shows. */
export interface CameraSlot { hud: boolean; camera: string; visible(): boolean }

export interface App {
  source: DataSource;
  store: Store;
  drive: DriveState;
  bindings: Bindings;
  navigation: Navigation;
  /** The server of `rover up`; not available when the page was opened without it. */
  launcher: Launcher;
  /** The made up rover: its services answer in the page itself. */
  mock: boolean;
  cameras: Set<CameraSlot>;
  /** Seconds without any message: the link is considered lost. */
  linkLost(): boolean;
  /** Ask for a steering mode; the rover answers on its topic. */
  chooseMode(name: string): void;
  /** Call a service and put its reply in the event log. */
  request(service: string, request: unknown): Promise<void>;
}

export interface Panel {
  root: HTMLElement;
  /** Called once per animation frame while the panel is shown. Reads app.store. */
  render(): void;
  dispose?(): void;
}
