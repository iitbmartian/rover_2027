import { expect, it } from "vitest";
import { Launcher, NOT_RUNNING, readNumber, takeKey, withoutKey } from "../src/data/launcher";

const memory = () => {
  const data = new Map<string, string>();
  return { getItem: (k: string) => data.get(k) ?? null, setItem: (k: string, v: string) => void data.set(k, v) };
};
const answer = (status: number, body: unknown) => async () => new Response(JSON.stringify(body), { status });

it("takes the key from the address and keeps it for reloads and other windows", () => {
  const keep = memory();
  expect(takeKey("#launcher=8123:abc-DEF_9", keep)).toBe("8123:abc-DEF_9");
  expect(takeKey("", keep)).toBe("8123:abc-DEF_9");
  expect(takeKey("#launcher=9000:new", keep)).toBe("9000:new");
  expect(takeKey("", keep)).toBe("9000:new");
});

it("has no key without one, or with a bad one", () => {
  expect(takeKey("", memory())).toBeNull();
  expect(takeKey("#launcher=nonsense", memory())).toBeNull();
  expect(new Launcher(null).available).toBe(false);
});

it("takes the key off the address and leaves the rest", () => {
  expect(withoutKey("#launcher=8123:abc")).toBe("");
  expect(withoutKey("#x=1&launcher=8123:abc")).toBe("#x=1");
});

it("sends the token and JSON to the local server", async () => {
  let seen: [string, RequestInit] | undefined;
  const launcher = new Launcher("8123:tok", async (url, init) => {
    seen = [String(url), init!];
    return new Response("{}");
  });
  await launcher.post("/api/action", { action: "stop" });
  expect(seen![0]).toBe("http://127.0.0.1:8123/api/action");
  expect(seen![1].method).toBe("POST");
  expect(seen![1].body).toBe('{"action":"stop"}');
  expect(seen![1].headers).toMatchObject({ "X-Rover-Token": "tok", "Content-Type": "application/json" });
});

it("passes on the words of an error", async () => {
  const launcher = new Launcher("1:t", answer(409, { error: "A job is running" }));
  await expect(launcher.post("/api/action", {})).rejects.toThrow("A job is running");
  await expect(new Launcher("1:t", answer(500, "x")).get("/api/state")).rejects.toThrow("The server answered 500");
});

it("asks for rover up when there is no key or no server", async () => {
  await expect(new Launcher(null).get("/api/state")).rejects.toThrow(NOT_RUNNING);
  const down = new Launcher("1:t", async () => {
    throw new TypeError("Failed to fetch");
  });
  await down.refresh();
  expect(down.error).toBe(NOT_RUNNING);
  expect(down.state).toBeNull();
});

it("keeps the state and does not overlap polls", async () => {
  let calls = 0;
  const launcher = new Launcher("1:t", async () => {
    calls++;
    return new Response('{"host":"a@b"}');
  });
  await Promise.all([launcher.refresh(), launcher.refresh()]);
  expect(calls).toBe(1);
  expect(launcher.state?.host).toBe("a@b");
});

it("reads numbers and names the field when it is not one", () => {
  expect(readNumber("drive", " 0.25 ")).toBe(0.25);
  expect(() => readNumber("theta deg", "abc")).toThrow("theta deg: 'abc' is not a number");
  expect(() => readNumber("s", "")).toThrow("s: '' is not a number");
});
