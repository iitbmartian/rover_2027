# ROS-TCP link

```
Unity (ROS-TCP-Connector, client) <-- TCP --> ros_tcp_endpoint (server, ROS 2 node) <--> topics
```

Pin the connector in `Packages/manifest.json` and the endpoint in
[third_party.repos](../../../../../../deps/third_party.repos). Change them as a pair.

## Setup

1. Start the endpoint first. The [package README](../../../../../../src/simulation/rover_unity/README.md) has
   the launch commands.
2. In Unity open **Robotics > ROS Settings**, set the protocol to **ROS2**, and set the IP address and port to the
   endpoint's. The settings are stored in `Assets/Resources/ROSConnectionPrefab.prefab`.
3. Press Play and read the connection arrows in the on-screen HUD and the Console.

The endpoint binds one address. Use `127.0.0.1` on one machine, and the ROS machine's address from another.

## Publish and subscribe

```csharp
var ros = ROSConnection.GetOrCreateInstance();
ros.RegisterPublisher<BoolMsg>(settings.SimReadyTopic);   // once, before the first Publish
ros.Subscribe<BoolMsg>(settings.DriveEnableTopic, m => enable = m.data);
ros.Publish(settings.SimReadyTopic, new BoolMsg(true));
```

- Subscriber callbacks run on the main thread in the connector's `Update`: once per rendered frame. Loop delay
  therefore follows the frame rate. Run fast loops inside Unity, or use lockstep
  ([time-parity](time-parity.md#lockstep)).
- `Publish` queues the object and a sender thread serialises it later. Give each message its own arrays.
- Check every incoming array length and value (`double.IsFinite`) before it reaches a joint.
- Give each command stream a timeout that zeroes the actuators.
- Topic names in Unity come from the [YAML settings](scripts.md#settings-from-yaml). Remappings stop at the ROS side,
  so give Unity the exact names and keep `contract.yaml` equal. Unverified in Unity.

## QoS

A connector publisher takes a queue size and a latch flag, which is the whole of its QoS choice. Where a topic needs
reliability or durability settings, such as a latched stop, handle it on the ROS side. Use the endpoint or a relay
node, and test that a message sent before Play arrives.

## Message generation

Standard messages ship with the connector under `RosMessageTypes.<Package>`, with an `Msg` suffix. For your own
interfaces:

1. Open **Robotics > Generate ROS Messages...**.
2. Set the message path to the folder that holds the package, with its `package.xml`. Check this path: the saved
   browser settings may name another machine or ROS distribution.
3. Press **Build** for the package or file. Output goes to `Assets/RosMessages/<Package>/`.
4. Commit the generated files with their `.meta` files, in the same change as the `.msg` edit.

Regenerate after every field change: both sides read the bytes by the definition, and a stale class gives wrong
values or deserialisation errors. Interface design: [ros2:interfaces](../../../../ros2/skills/interfaces/SKILL.md).
Generation steps are unverified in this project's editor.

## Frames and units

Unity is left-handed (x right, y up, z forward). ROS is right-handed (x forward, y left, z up).

| Quantity | ROS from Unity |
|---|---|
| position, linear velocity | `(z, -x, y)` |
| angular velocity | `(-z, x, -y)`: the rotation sense flips too |
| quaternion, vector helpers | `Unity.Robotics.ROSTCPConnector.ROSGeometry`, `.To<FLU>()` |

Convert once, where the message is built. An imported model can have its own axes, so check which transform axis
is "forward" before converting. Images start at the bottom row in Unity and the top row in ROS. Camera optical
frames use z forward, x right, y down.

## Sources

- [ROS-TCP-Connector](https://github.com/Unity-Technologies/ROS-TCP-Connector)
- [ROS-Unity setup](https://github.com/Unity-Technologies/Unity-Robotics-Hub/blob/main/tutorials/ros_unity_integration/setup.md)
- [ROS-TCP-Endpoint](https://github.com/Unity-Technologies/ROS-TCP-Endpoint)
