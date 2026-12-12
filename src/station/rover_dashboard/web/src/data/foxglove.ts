// The live data source: foxglove_bridge on the base station, binary CDR over a WebSocket. Message layouts
// of what is read come from the bridge; only what the dashboard sends is written out here.
import { parse } from "@foxglove/rosmsg";
import { MessageReader, MessageWriter } from "@foxglove/rosmsg2-serialization";
import { FoxgloveClient, type Channel, type IWebSocket, type Service } from "@foxglove/ws-protocol";
import type { DataSource, TopicInfo } from "./source";
import type { ServiceReply } from "./types";

const SENT: Record<string, string> = {
  "std_msgs/msg/Bool": "bool data",
  "std_msgs/msg/String": "string data",
  "geometry_msgs/msg/PoseStamped": `std_msgs/Header header
geometry_msgs/Pose pose
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
================================================================================
MSG: geometry_msgs/Point
float64 x
float64 y
float64 z
================================================================================
MSG: geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w`,
  "sensor_msgs/msg/Joy": `std_msgs/Header header
float32[] axes
int32[] buttons
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec`,
};
const RETRY_MS = 1000;
const SERVICE_TIMEOUT_MS = 5000;

const definitions = (schema: string) => parse(schema, { ros2: true });
const absolute = (name: string) => (name.startsWith("/") ? name : `/${name}`);

interface RosOdometry {
  pose: { pose: { position: { x: number; y: number }; orientation: { x: number; y: number; z: number; w: number } } };
  twist: { twist: unknown };
}

/** nav_msgs/Odometry flattened to what the screens read. */
export function flatten(msg: RosOdometry) {
  const { position, orientation: q } = msg.pose.pose;
  const yaw = Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  return { pose: { x: position.x, y: position.y, yaw }, twist: msg.twist.twist };
}

export class FoxgloveSource implements DataSource {
  private client?: FoxgloveClient;
  private open = false;
  private listeners = new Map<string, ((msg: unknown) => void)[]>();
  private channels = new Map<number, Channel>();
  private subscriptions = new Map<number, { topic: string; decode: (data: DataView) => unknown }>();
  private subscribed = new Map<number, number>(); // channel id -> subscription id
  private services = new Map<number, Service>();
  private publishers = new Map<string, { id: number; writer: MessageWriter }>();
  private calls = new Map<number, (reply: ServiceReply) => void>();
  private callId = 0;
  private latest = new Map<string, unknown>(); // for a listener that joins a subscribed topic

  /** `publishes` is every topic the dashboard sends, with its type. */
  constructor(private url: string, private publishes: Record<string, string>) {
    this.connect();
  }

  private connect(): void {
    // newer bridges speak the sdk name of the same protocol
    const ws = new WebSocket(this.url, ["foxglove.sdk.v1", FoxgloveClient.SUPPORTED_SUBPROTOCOL]);
    const client = new FoxgloveClient({ ws: ws as unknown as IWebSocket });
    this.client = client;
    client.on("open", () => {
      this.open = true;
      for (const [topic, schemaName] of Object.entries(this.publishes)) {
        const id = client.advertise({ topic: absolute(topic), encoding: "cdr", schemaName });
        this.publishers.set(topic, { id, writer: new MessageWriter(definitions(SENT[schemaName])) });
      }
    });
    client.on("advertise", (channels) => {
      for (const channel of channels) {
        this.channels.set(channel.id, channel);
        this.attach(channel);
      }
    });
    client.on("unadvertise", (ids) => {
      for (const id of ids) {
        this.channels.delete(id);
        const subscription = this.subscribed.get(id);
        if (subscription !== undefined) this.subscriptions.delete(subscription);
        this.subscribed.delete(id);
      }
    });
    client.on("message", ({ subscriptionId, data }) => {
      const subscription = this.subscriptions.get(subscriptionId);
      if (!subscription) return;
      const msg = subscription.decode(new DataView(data.buffer, data.byteOffset, data.byteLength));
      this.latest.set(subscription.topic, msg);
      for (const listener of this.listeners.get(subscription.topic) ?? []) listener(msg);
    });
    client.on("advertiseServices", (services) => services.forEach((s) => this.services.set(s.id, s)));
    client.on("unadvertiseServices", (ids) => ids.forEach((id) => this.services.delete(id)));
    client.on("serviceCallResponse", (response) => {
      const service = this.services.get(response.serviceId);
      const schema = service?.response?.schema ?? service?.responseSchema;
      if (schema === undefined) return;
      const reply = new MessageReader(definitions(schema)).readMessage<ServiceReply>(response.data);
      this.calls.get(response.callId)?.(reply);
    });
    client.on("serviceCallFailure", ({ callId, message }) => this.calls.get(callId)?.({ success: false, message }));
    client.on("close", () => {
      this.open = false;
      this.channels.clear();
      this.latest.clear();
      this.subscriptions.clear();
      this.subscribed.clear();
      this.services.clear();
      this.publishers.clear();
      setTimeout(() => this.connect(), RETRY_MS);
    });
    client.on("error", () => {}); // "close" follows and reconnects
  }

  private attach(channel: Channel): void {
    const topic = [...this.listeners.keys()].find((t) => absolute(t) === channel.topic);
    if (topic === undefined || this.subscribed.has(channel.id) || channel.encoding !== "cdr") return;
    const reader = new MessageReader(definitions(channel.schema));
    const odometry = channel.schemaName === "nav_msgs/msg/Odometry";
    const decode = (data: DataView) => {
      const msg = reader.readMessage(data);
      return odometry ? flatten(msg as RosOdometry) : msg;
    };
    const id = this.client!.subscribe(channel.id);
    this.subscribed.set(channel.id, id);
    this.subscriptions.set(id, { topic, decode });
  }

  subscribe(topic: string, onMessage: (msg: unknown) => void): () => void {
    this.listeners.set(topic, [...(this.listeners.get(topic) ?? []), onMessage]);
    for (const channel of this.channels.values()) this.attach(channel);
    if (this.latest.has(topic)) onMessage(this.latest.get(topic));
    return () => {
      const left = (this.listeners.get(topic) ?? []).filter((l) => l !== onMessage);
      if (left.length) this.listeners.set(topic, left);
      else this.detach(topic);
    };
  }

  /** Nobody listens any more: stop the bridge sending it over the link. */
  private detach(topic: string): void {
    this.listeners.delete(topic);
    this.latest.delete(topic);
    for (const [channelId, id] of this.subscribed) {
      if (this.subscriptions.get(id)?.topic !== topic) continue;
      this.client!.unsubscribe(id);
      this.subscriptions.delete(id);
      this.subscribed.delete(channelId);
    }
  }

  topics(): TopicInfo[] {
    return [...this.channels.values()].map((c) => ({ name: c.topic, type: c.schemaName }));
  }

  /** Dropped while not connected: an old command must never be sent late. */
  publish(topic: string, msg: unknown): void {
    const publisher = this.publishers.get(topic);
    if (!this.open || !publisher) return;
    this.client!.sendMessage(publisher.id, publisher.writer.writeMessage(msg));
  }

  call(name: string, request: unknown): Promise<ServiceReply> {
    const service = [...this.services.values()].find((s) => s.name === absolute(name));
    const schema = service?.request?.schema ?? service?.requestSchema;
    if (!this.open || !service || schema === undefined)
      return Promise.resolve({ success: false, message: `Service ${name} is not available` });
    const callId = ++this.callId;
    const data = new MessageWriter(definitions(schema)).writeMessage(request);
    return new Promise((resolve) => {
      const done = (reply: ServiceReply) => {
        clearTimeout(timer);
        this.calls.delete(callId);
        resolve(reply);
      };
      const timer = setTimeout(() => done({ success: false, message: `No reply from ${name}` }), SERVICE_TIMEOUT_MS);
      this.calls.set(callId, done);
      this.client!.sendServiceCallRequest({ serviceId: service.id, callId, encoding: "cdr", data: new DataView(data.buffer, data.byteOffset, data.byteLength) });
    });
  }
}
