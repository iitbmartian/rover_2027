// Which key does what. The defaults are in config/dashboard.yaml; what an operator changes is kept in the browser.

export interface Action { id: string; label: string; group: string }
type Keep = Pick<Storage, "getItem" | "setItem" | "removeItem">;

const SAVED = "bindings";
// a key typed with and without Shift on the same cap
const ALIASES: Record<string, string> = { "=": "+", _: "-" };
// Escape closes the list; the others never reach the page on their own or are used by the system
const REFUSED = new Set(["Escape", "Control", "Alt", "AltGraph", "Meta", "CapsLock", "Dead", "Unidentified"]);

export const normalise = (key: string) => (key.length === 1 ? key.toLowerCase() : key);
export const keyName = (key: string) => (key === " " ? "Space" : key.length === 1 ? key.toUpperCase() : key);

export class Bindings {
  private keys: Record<string, string>;
  private listeners: (() => void)[] = [];

  constructor(readonly actions: Action[], private defaults: Record<string, string>, private keep?: Keep) {
    this.keys = { ...defaults, ...this.saved() };
    // two actions on one key, say after a default changed: start again rather than guess
    if (new Set(Object.values(this.keys)).size !== Object.keys(this.keys).length) this.keys = { ...defaults };
  }

  private saved(): Record<string, string> {
    try {
      const stored = JSON.parse(this.keep?.getItem(SAVED) ?? "{}") as Record<string, unknown>;
      return Object.fromEntries(Object.entries(stored)
        .filter((e): e is [string, string] => e[0] in this.defaults && typeof e[1] === "string"));
    } catch {
      return {};
    }
  }

  get(action: string): string {
    return this.keys[action];
  }

  actionFor(key: string): string | undefined {
    const find = (k: string) => this.actions.find((a) => this.keys[a.id] === k)?.id;
    return find(key) ?? find(ALIASES[key] ?? key);
  }

  /** Returns why not, or nothing when the key now does the action. */
  set(action: string, key: string): string | undefined {
    if (REFUSED.has(key)) return `${keyName(key)} cannot be used`;
    if (key === "Shift" && action !== "boost") return "Shift is for boost only";
    const other = this.actions.find((a) => a.id !== action && this.keys[a.id] === key);
    if (other) return `${keyName(key)} is already used for "${other.label}"`;
    this.keys[action] = key;
    const changed = Object.fromEntries(Object.entries(this.keys).filter(([a, k]) => this.defaults[a] !== k));
    this.keep?.setItem(SAVED, JSON.stringify(changed));
    this.changed();
    return undefined;
  }

  /** Another window changed them. */
  reload(): void {
    this.keys = { ...this.defaults, ...this.saved() };
    this.changed();
  }

  reset(): void {
    this.keys = { ...this.defaults };
    this.keep?.removeItem(SAVED);
    this.changed();
  }

  onChange(listener: () => void): void {
    this.listeners.push(listener);
  }

  private changed(): void {
    for (const listener of this.listeners) listener();
  }
}
