import { parse } from "yaml";
import dashboardText from "../../config/dashboard.yaml?raw";
import limitsText from "../../../../../configs/mobility/limits.yaml?raw";

/** tiled: the picture of the camera boards, which takes clicks and arrows. */
export interface Camera { id: string; name: string; pan?: boolean; tilt?: boolean; image?: string; tiled?: boolean }

export interface Config {
  topics: Record<
    | "brake" | "steer_mode" | "wheel_feedback" | "wheel_odom" | "cmd_vel"
    | "can_health" | "odrive_status" | "arm_command" | "wrist" | "base" | "gripper"
    | "keys" | "mode_request" | "link"
    | "map" | "plan" | "tf" | "goal_pose" | "nav_status" | "nav_feedback" | "route_status" | "route_feedback" | "local_costmap" | "global_costmap" | "camera_aim" | "camera_aim_request"
    | "camera_mode" | "camera_names" | "camera_joints",
    string
  >;
  services: Record<"brake_request" | "can_control" | "can_boards" | "nav_cancel" | "route_start" | "route_cancel"
    | "camera_select" | "camera_jog" | "camera_jog_result", string>;
  frames: Record<"map" | "odom" | "base", string>;
  bridge_port: number;
  stale_after: number;
  link_lost_after: number;
  timer_minutes: number;
  cameras: Camera[];
  modes: string[];
  bindings: Record<string, string>;
  speed_scale: number;
  speed_scale_step: number;
  boost: number;
  jog_step: number;
}

export const config = parse(dashboardText) as Config;
export const limits = parse(limitsText)["/**"].ros__parameters as {
  max_speed: number;
  max_yaw_rate: number;
  max_spin_rate: number;
};
