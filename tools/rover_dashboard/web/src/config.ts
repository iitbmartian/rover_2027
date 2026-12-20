import { parse } from "yaml";
import dashboardText from "../../config/dashboard.yaml?raw";
import limitsText from "../../../../configs/mobility/limits.yaml?raw";

export interface Camera { id: string; name: string; pan?: boolean; tilt?: boolean; image?: string }

export interface Config {
  topics: Record<
    | "brake" | "steer_mode" | "joint_states" | "wheel_odom" | "cmd_vel"
    | "can_health" | "can_health_old" | "can_health_arm" | "shoulder" | "elbow" | "arm_command" | "arm_joint_command" | "arm_joint_health" | "arm_state" | "wrist" | "base"
    | "health_computers" | "health_mobility" | "drive_state" | "power_box"
    | "computer_pi" | "computer_jetson" | "computer_nuc"
    | "keys" | "mode_request" | "link"
    | "map" | "plan" | "tf" | "goal_pose" | "nav_status" | "nav_feedback" | "route_status" | "route_feedback" | "local_costmap" | "global_costmap" | "camera_aim" | "camera_aim_request",
    string
  >;
  board_heartbeat: string;
  boards: string[];
  services: Record<"brake_request" | "can_control" | "can_boards" | "nav_cancel" | "route_start" | "route_cancel", string>;
  frames: Record<"map" | "odom" | "base", string>;
  bridge_port: number;
  stale_after: number;
  can_stale_after: number;
  health_stale_after: number;
  link_lost_after: number;
  timer_minutes: number;
  cameras: Camera[];
  modes: string[];
  bindings: Record<string, string>;
  speed_scale: number;
  speed_scale_step: number;
  boost: number;
}

export const config = parse(dashboardText) as Config;
/** Topic of the board's own report. */
export const heartbeatTopic = (board: string) => config.board_heartbeat.replace("{board}", board);
export const limits = parse(limitsText)["/**"].ros__parameters as {
  max_speed: number;
  max_yaw_rate: number;
  max_spin_rate: number;
};
