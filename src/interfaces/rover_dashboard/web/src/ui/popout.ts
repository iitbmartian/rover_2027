// A second browser window of the dashboard, to put on another monitor. It is a whole dashboard (top bar, E-stop,
// keys, its own connection), showing either a screen or one panel.

// how this window was told to get its data: the new one is told the same
const INHERITED = ["bridge", "source", "scenario"];

export function popoutAddress(search: string, query: Record<string, string>): string {
  const here = new URLSearchParams(search);
  const next = new URLSearchParams(query);
  for (const name of INHERITED) if (here.has(name)) next.set(name, here.get(name)!);
  return `?${next}`;
}

/** Opens the window, or brings forward the one of that name. False if the browser blocked it. */
export function openWindow(query: Record<string, string>): boolean {
  const name = `rover ${Object.values(query).join(" ")}`;
  const address = location.pathname + popoutAddress(location.search, query);
  const opened = window.open(address, name, "popup,width=1280,height=720");
  opened?.focus();
  return !!opened;
}
