# Usage polls

Ask in plain usage words, before naming any ROS thing. One `AskUserQuestion` call holds up to 4 questions.
[plan:work questions](../../../../plan/skills/work/references/questions.md) gives the rules for polls. Reword each
question with the real thing's name, put your recommendation first, and drop topics the files already settle.

## Round 1: shape

| Header | Question | Option | Leads to |
|---|---|---|---|
| Starter | What starts it in normal use? | a person's press | service or action, with a client in the operator tool |
| | | another node | service or action; state who retries |
| | | runs all the time | timer or subscription, topics |
| | | a device delivers data | driver node that owns the device, topic |
| Answer | What does the user need back? | a stream or state | topic |
| | | one answer at once | service |
| | | progress, then a result | action |
| | | only the effect | command topic with a timeout, or a service when refusal matters |
| Cancel | May it need stopping or replacing halfway? | yes, cancel or new goal | action with a goal policy |
| | | done within a second | service |
| | | runs until shutdown | node or lifecycle node |
| Silence | What should the robot do when this input goes quiet? | stop | receiver timeout that commands zero |
| | | hold | receiver timeout that keeps the position, with a brake or hold loop |
| | | carry on | state the reason it is safe; report age |
| | | report only | diagnostics entry with an age limit |

## Round 2: load and operation

| Header | Question | Option | Leads to |
|---|---|---|---|
| Readers | Who else needs to see it? | one caller | service or action reply |
| | | several, some starting late | topic, reliable and transient local |
| | | also logs and dashboard | topic or diagnostics beside the reply |
| Load | How often and how large? | on demand | service or action |
| | | up to 10 Hz, small | topic, default QoS, Python fits |
| | | control rate | C++ where jitter matters; measure |
| | | images or clouds | C++ components in one container, best effort |
| Settings | When does a person change values? | at start | read-only parameters |
| | | tuned while running | parameters with a validating callback |
| | | switched during a mission | service or topic for the mode |
| Device | Does it open a device or connection? | yes, with checks before use | lifecycle node, with a fake device for tests |
| | | yes, plain open and close | plain node that fails at start with the reason |
| | | no | plain node |

## Language poll

Ask for every new node.

> **Language**: Which language for `battery_monitor`? It reads one value at 5 Hz.
> 1. Python (Recommended): quick to write and change; timing at this rate is easy to meet.
> 2. C++: tighter timing and component loading, with more code and a compile step.

Recommend C++ instead when a late cycle moves hardware wrongly or the data rate is high, and quote the rate.

## Playing it back

Write the story with the answers in it:

> The operator presses "stow". The arm moves for up to 20 s and shows progress. A second press replaces the goal.
> If joint feedback stops for 0.2 s, the arm holds and the action aborts with that reason.

## Sources

These polls are the team's own procedure. The interface kinds they lead to follow
[Interfaces: topics, services, actions](https://docs.ros.org/en/jazzy/Concepts/Basic/Interfaces-Topics-Services-Actions.html)
(ROS 2 documentation, Open Robotics and contributors,
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)), rewritten. Checked 2026-12-07 for Jazzy.
