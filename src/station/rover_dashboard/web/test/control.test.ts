import { describe, expect, it, vi } from "vitest";
import { type Held, KeySender } from "../src/data/control";

const held = (keys: Held["keys"], stop = false): Held => ({ keys, boost: false, scale: 0.5, stop });

function slow() {
  const sent: Held[] = [], open: (() => void)[] = [];
  const post = vi.fn((_path: string, body: unknown) => {
    sent.push(body as Held);
    return new Promise<never>((done) => open.push(done as () => void));
  });
  const next = async () => {
    open.shift()!();
    await new Promise((r) => setTimeout(r));
  };
  return { sent, post, next };
}

describe("the keys on their way to the rover", () => {
  it("sends one at a time and the release last", async () => {
    const { sent, post, next } = slow();
    const sender = new KeySender({ post } as never, () => {});
    sender.send(held(["forward"]));
    sender.send(held(["forward", "left"]));
    sender.send(held([]));
    expect(sent).toHaveLength(1);
    await next();
    expect(sent.map((h) => h.keys)).toEqual([["forward"], []]); // the state between is skipped
  });

  it("never loses a stop that waits", async () => {
    const { sent, post, next } = slow();
    const sender = new KeySender({ post } as never, () => {});
    sender.send(held(["forward"]));
    sender.send(held([], true));
    sender.send(held([]));
    await next();
    expect(sent.at(-1)).toMatchObject({ keys: [], stop: true });
  });

  it("says a reason once, not twenty times a second", async () => {
    const said: string[] = [];
    const sender = new KeySender({ post: () => Promise.reject(new Error("the joystick is on")) } as never, (r) => said.push(r));
    for (let i = 0; i < 5; i++) {
      sender.send(held(["forward"]));
      await new Promise((r) => setTimeout(r));
    }
    expect(said).toEqual(["the joystick is on"]);
  });
});
