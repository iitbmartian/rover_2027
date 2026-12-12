// The ROS messages the dashboard reads, with the field names of the .msg files (only the fields used).

export interface Bool { data: boolean }
export interface Text { data: string }
export interface Int { data: number }
export interface JointState { name: string[]; position: ArrayLike<number> } // rad
export interface Twist { linear: { x: number; y: number }; angular: { z: number } }
export interface TwistStamped { twist: Twist }
export interface Odometry {
  pose: { x: number; y: number; yaw: number }; // flattened by the data source: m, m, rad
  twist: Twist;
}

export const STEER_VALID = 1;
export const DRIVE_VALID = 2;
export interface WheelModuleState {
  wheel: "fl" | "fr" | "bl" | "br";
  steer_position: number; // rad
  drive_velocity: number; // rad/s
  drive_current: number; // A
  flags: number;
}
export interface WheelFeedback { modules: WheelModuleState[] }

export const BOARD_STATES = ["Unknown", "Healthy", "Unhealthy", "Lost", "Stopped"] as const;
export interface BoardHealth {
  name: string;
  node_id: number;
  state: number; // index into BOARD_STATES
  reason: string;
  rx_rate: number; // frames/s
  last_age: number; // s, -1: none yet
  longest_gap: number; // s
  heartbeat_delay: number; // s, -1: no measurement
}
export interface CanHealth {
  connected: boolean;
  bus_state: string;
  bus_load: number; // 0 to 1
  error_frames: number;
  kernel_dropped: number;
  unknown_ids: number;
  driver_alive: boolean;
  boards: BoardHealth[];
}

export interface OdriveStatus {
  axis: string;
  axis_error: number;
  axis_state: number;
  ready: boolean;
  heartbeat_lost: boolean;
}
export interface ArmCommand { pos_vel: boolean; pos1: number; pos2: number; vel1: number; vel2: number }
export interface WristReadings { quad_1: number; quad_2: number; current_1: number; current_2: number }
export interface BaseReadings { quad_1: number; quad_2: number; current: number }
export type GripperReadings = WristReadings;

export interface ServiceReply { success: boolean; message: string }
export interface CompressedImage { format: string; data: Uint8Array }
export interface OccupancyGrid {
  header?: { frame_id: string };
  info: { resolution: number; width: number; height: number; origin: { position: { x: number; y: number } } };
  data: Int8Array; // -1 unknown, 0 free to 100 occupied, row 0 at the origin
}
export interface Path { poses: { pose: { position: { x: number; y: number } } }[] }
export interface LinkStats { latency: number; loss: number; use: number; rated: number } // ms, 0 to 1, Mbit/s
/** WASD as held, on teleop/keys: axes [forward, left, speed scale], buttons [boost]. */
export interface Joy { axes: number[]; buttons: number[] }
export interface CameraAim { camera: string; pan: number; tilt: number } // pan and tilt from -1 to 1
/** Only the axis being moved is set, so that one slider never resets the other. */
export interface CameraAimRequest { camera: string; pan?: number; tilt?: number }
export interface CameraAims { aims: CameraAim[] }
