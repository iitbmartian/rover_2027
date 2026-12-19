// All data goes through this. The mock implements it now, a foxglove_bridge client later.
import type { ServiceReply } from "./types";

export interface TopicInfo { name: string; type: string }

export interface DataSource {
  /** Returns the way to stop listening. */
  subscribe(topic: string, onMessage: (msg: unknown) => void): () => void;
  /** Every topic that can be listened to right now. */
  topics(): TopicInfo[];
  publish(topic: string, msg: unknown): void;
  call(service: string, request: unknown): Promise<ServiceReply>;
}
