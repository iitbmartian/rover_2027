// The ROS messages the dashboard reads, with the field names of the .msg files (only the fields used).

export interface Bool { data: boolean }
export interface Text { data: string }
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
  heartbeat_delay?: number; // s, -1: no measurement. Newer rovers send it in BoardHeartbeat
}
export interface BoardHeartbeat { board: string; ready: boolean; reason: string; heartbeat_delay: number; flags: string[] }
export interface CanHealth {
  connected: boolean;
  bus_state: string;
  bus_load: number; // 0 to 1
  error_frames: number;
  kernel_dropped: number;
  unknown_ids: number;
  driver_alive: boolean;
  driver_status: string;
  driver_send_failed: number;
  boards: BoardHealth[];
}

export interface OdriveAxisState {
  board: string;
  axis_error: number; // -1: not heard
  axis_state: number; // 1 idle, 8 closed loop, -1: not heard
  position_estimate: number; // turns of the motor
  velocity_estimate: number; // turn/s
}
export interface Stm32Motor { angle: number; velocity: number; current: number; limit1: number; limit2: number }
export interface Stm32BoardState { board: string; motor1: Stm32Motor; motor2: Stm32Motor }
export interface JointState { name: string[]; position: ArrayLike<number>; velocity: ArrayLike<number> }
export interface ArmStatus { mode: string; brake: boolean; ready_boards: string[]; waiting: string[] }

export interface DiagnosticStatus { level: number; name: string; message: string; values: { key: string; value: string }[] }
export interface DiagnosticArray { status: DiagnosticStatus[] } // the whole domain first
export interface BatteryReadings {
  voltage: number; current: number; soc: number; remaining_capacity: number; cycles: number;
  cell_voltages: ArrayLike<number>; cell_temperatures: ArrayLike<number>;
  charge_mos: number; discharge_mos: number; bms_age: number; // s, -1: never heard
}
export interface PowerBoxReadings {
  rail_names: string[]; rail_voltages: ArrayLike<number>; rail_currents: ArrayLike<number>;
  temperature: number; humidity: number; buzzer_alarm: number; uptime: number; wifi_rssi: number; link_loss: number;
}
export interface ComputerReadings {
  name: string; cpu_temperature: number; cpu_frequency: number; throttled: boolean; under_voltage: boolean;
  under_voltage_since_boot: boolean; load_1m: number; memory_used: number; disk_used: number; uptime: number;
  voltage_names: string[]; voltages: ArrayLike<number>;
}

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
