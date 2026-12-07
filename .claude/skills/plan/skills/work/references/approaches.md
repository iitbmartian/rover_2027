# Comparing approaches

The person picks how the work gets built. Give them two to four real approaches, side by side, before any
skeleton.

## Build the options

- Make the options differ in something that matters: where the logic lives, which ROS pattern carries the data,
  or what is reused versus written.
- Search the repository for code to reuse, and check which maintained ROS packages already do the job.
- Keep only options that could ship. When one option survives, name the others you ruled out, give the reason for
  each, and still ask.

## Show them

Post a comparison table in chat, then one line naming your recommendation and why.

| Row | Says |
|---|---|
| Idea | how it works, in one sentence |
| Uses | packages, libraries, ROS features, existing code reused |
| Adds | new files, nodes, interfaces and dependencies |
| Gains | what gets easier or safer |
| Costs | what gets harder, slower or riskier |
| Test | how it is proven, and what only hardware can show |

## Ask

Poll with one option per approach, the recommended one first. End the question with "Or describe a better
approach". A `preview` on each option can hold its outline.

When the person proposes their own approach, put it in the same table beside the others, say honestly where it is
stronger and where it is weaker, and poll again.

## Example

Request: "warn the operator when the battery runs low".

| | Own monitor node | `diagnostic_aggregator` package | Check inside the motor driver |
|---|---|---|---|
| Idea | a node compares the voltage with a limit and publishes a warning | a stock node groups reported statuses (unverified) | the driver checks the voltage it reads |
| Uses | `rclpy`, the voltage topic | the package, a YAML file | existing driver |
| Adds | one node, one logic module, one topic | one dependency, a status publisher | one check and one topic in the driver |
| Gains | the warning rule is ours and unit tested | least display code | one node fewer |
| Costs | code to own | the limit still needs a home | the driver gains a second job |
| Test | unit and ROS tests | launch test | driver tests grow |

Recommendation: the own node, because the rule can be unit tested and the driver keeps one job.
