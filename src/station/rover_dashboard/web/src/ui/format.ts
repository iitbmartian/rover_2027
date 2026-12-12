/** Compass heading in degrees, clockwise from north, from a yaw that is counter clockwise from east. */
export function compass(yaw: number): number {
  return Math.round(((90 - (yaw * 180) / Math.PI) % 360 + 360) % 360) % 360;
}
