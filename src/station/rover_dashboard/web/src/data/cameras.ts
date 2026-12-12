// The camera boards of rover_cameras: one picture of them all, a click on it to choose which is shown large, and
// jogs of that camera's pan and tilt.
import { config } from "../config";
import type { DataSource } from "./source";
import type { Store } from "./store";
import type { Int, JointState, ServiceReply, Text } from "./types";

export const PAN = 1, TILT = 2; // as in rover_msgs/action/JogCameraServo

interface Size { width: number; height: number }

/**
 * Where a point of a box falls on the picture in it, as fractions of the picture, or nothing beside the picture.
 * The picture is drawn as large as fits, centred (object-fit: contain).
 */
export function onPicture(box: Size, picture: Size, x: number, y: number) {
  const scale = Math.min(box.width / picture.width, box.height / picture.height);
  const x_norm = (x - (box.width - picture.width * scale) / 2) / (picture.width * scale);
  const y_norm = (y - (box.height - picture.height * scale) / 2) / (picture.height * scale);
  const inside = (value: number) => value >= 0 && value <= 1;
  return inside(x_norm) && inside(y_norm) ? { x_norm, y_norm } : undefined;
}

export class CameraBoards {
  private moving = false;

  constructor(private source: DataSource, private store: Store, private log: (text: string) => void) {}

  /** The name of the camera shown large, nothing while all are shown in a grid. */
  get large(): string | undefined {
    const mode = this.store.get<Int>(config.topics.camera_mode)?.data ?? 0;
    return mode > 0 ? this.store.get<Text>(config.topics.camera_names)?.data.split(",")[mode - 1] : undefined;
  }

  /** Pan and tilt of a camera in degrees, as far as the rover has reported them. */
  angles(camera: string): { pan?: number; tilt?: number } {
    const joints = this.store.get<JointState>(config.topics.camera_joints);
    const angle = (axis: string) => {
      const i = joints?.name.indexOf(`${camera}_${axis}`) ?? -1;
      return i < 0 ? undefined : Math.round((joints!.position[i] * 180) / Math.PI);
    };
    return { pan: angle("pan"), tilt: angle("tilt") };
  }

  /** A click on the picture: the rover works out which camera is there. */
  async click(point: { x_norm: number; y_norm: number }): Promise<void> {
    const reply = await this.source.call(config.services.camera_select, point);
    if (!reply.success) this.log(reply.message);
  }

  /** One step of the large camera. A press while it still moves is dropped, so a held key cannot queue up moves. */
  async turn(servo: number, sign: 1 | -1): Promise<void> {
    const camera = this.large;
    if (!camera || this.moving) return;
    this.moving = true;
    try {
      const reply = await this.jog(camera, servo, sign * config.jog_step);
      if (!reply.success) this.log(`${camera}: ${reply.message}`);
    } finally {
      this.moving = false;
    }
  }

  /** The jog action, through its two services: send the goal, then wait for its result. */
  private async jog(camera: string, servo: number, delta: number): Promise<ServiceReply> {
    const goal_id = { uuid: Array.from(crypto.getRandomValues(new Uint8Array(16))) };
    const sent = (await this.source.call(config.services.camera_jog, { goal_id, camera, servo, delta })) as
      ServiceReply & { accepted?: boolean };
    if (!sent.accepted) return { success: false, message: sent.message ?? "The rover refused the jog" };
    return this.source.call(config.services.camera_jog_result, { goal_id });
  }
}
