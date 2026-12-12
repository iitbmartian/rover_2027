// A ROS message as indented text, short enough to redraw: long arrays and strings are cut.
const ITEMS = 12;
const LETTERS = 300;

const isList = (value: unknown): value is ArrayLike<unknown> => Array.isArray(value) || ArrayBuffer.isView(value);
const isNested = (value: unknown): boolean => typeof value === "object" && value !== null;

function scalar(value: unknown): string {
  if (typeof value === "number") return Number.isInteger(value) ? String(value) : String(Number(value.toFixed(4)));
  if (typeof value === "string")
    return JSON.stringify(value.length > LETTERS ? `${value.slice(0, LETTERS)}…` : value);
  return String(value);
}

export function format(value: unknown, indent = ""): string {
  if (!isNested(value)) return indent + scalar(value);
  if (isList(value)) {
    const shown = Array.from({ length: Math.min(value.length, ITEMS) }, (_, i) => value[i]);
    const cut = value.length > ITEMS ? `… (${value.length} items)` : "";
    if (!shown.some(isNested))
      return `${indent}[${[...shown.map(scalar), ...(cut ? [cut] : [])].join(", ")}]`;
    const lines = shown.map((item) => `${indent}-\n${format(item, `${indent}  `)}`);
    return [...lines, ...(cut ? [indent + cut] : [])].join("\n");
  }
  return Object.entries(value as object)
    .map(([name, item]) => {
      if (!isNested(item)) return `${indent}${name}: ${scalar(item)}`;
      if (isList(item) && !Array.from(item).slice(0, ITEMS).some(isNested))
        return `${indent}${name}: ${format(item)}`;
      return `${indent}${name}:\n${format(item, `${indent}  `)}`;
    })
    .join("\n");
}
