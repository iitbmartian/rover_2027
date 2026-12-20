// How low the battery is. The panel has the same rule in tools/panel/data/battery.py.
import { parse } from "yaml";
import limitsText from "../../../../../configs/health/battery.yaml?raw";

export interface BatteryLimits { warn: number; error: number; margin: number } // V
export const batteryLimits = parse(limitsText) as BatteryLimits;

/** Remembers its level, so that a voltage around a limit does not make it blink. */
export class BatteryJudge {
  private level: "ok" | "warn" | "bad" = "ok";

  constructor(private limits = batteryLimits) {}

  judge(volts: number): "ok" | "warn" | "bad" {
    const { warn, error, margin } = this.limits;
    const under = (limit: number, already: boolean) => volts < limit + (already ? margin : 0);
    if (under(error, this.level === "bad")) this.level = "bad";
    else this.level = under(warn, this.level !== "ok") ? "warn" : "ok";
    return this.level;
  }
}
