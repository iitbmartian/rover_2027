/** Compass heading in degrees, clockwise from north, from a yaw that is counter clockwise from east. */
export function compass(yaw: number): number {
  return Math.round(((90 - (yaw * 180) / Math.PI) % 360 + 360) % 360) % 360;
}

/** A measured value with its unit, "—" when the rover does not know it (NaN). */
export function number(value: number | undefined, digits: number, unit = ""): string {
  if (value === undefined || !Number.isFinite(value)) return "—";
  return `${value.toFixed(digits)}${unit && ` ${unit}`}`;
}

/** Seconds as "3 d 4 h", "2 h 5 min", "12 min" or "40 s". */
export function duration(seconds: number | undefined): string {
  if (seconds === undefined || !(seconds >= 0)) return "—";
  const [d, h, m] = [Math.floor(seconds / 86400), Math.floor(seconds / 3600) % 24, Math.floor(seconds / 60) % 60];
  return d ? `${d} d ${h} h` : h ? `${h} h ${m} min` : m ? `${m} min` : `${Math.round(seconds)} s`;
}
