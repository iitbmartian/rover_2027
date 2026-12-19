# Port plan: radio link

Status: proposed

The code was written with this plan, before an approval. Approval of the pull request is approval of the plan; an
item the reviewer rejects is changed on the branch.

## Summary

The team's radio link package comes into the repository. Main problems of the old code: the camera picture did not
cross the link, and the teleop names over it were old. It builds on the [camera port](cameras.md), whose topics,
service and action it carries.

## Before and after

Before: a `rover_comms` that no branch of `main` had. After:

```
hardware/comms/rover_comms        link_heartbeat, bridge_supervisor, link_probe, link_echo
interfaces/rover_msgs             LinkProbe, LinkStats
configs/comms                     comms.yaml, link.yaml, site.yaml, site_bench.yaml, ros.env.in, 60-ros.conf
```

## Changes

### Structure

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| S1 | messages are in `rover_msgs` | one message package | a shared area changes | `message_check`, message tests |
| S2 | logic in plain classes, thin nodes, feature folders | repo rules | none | unit tests |
| S3 | every value in YAML, no defaults in code | repo rules | a missing value stops a node | parameter file tests |
| S4 | `contract.yaml`, relative names | repo rules | none | contract tests |
| S5 | the settings are in `configs/comms/`, read through `rover_configs` | one place for the values a person tunes | a shared area changes | `test_launch.py` |
| S6 | `tools/debs.py` installs the pinned zenoh bridge in setup and CI | neither Ubuntu nor ROS has it, and the bridge tests were skipped in CI | a download from eclipse.org, checked by SHA256 | `test_debs.py`, the CI run |

### Code

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| C1 | `link.yaml` names follow the contracts | teleop over the link could not work | none | `test_link_names.py` |
| C2 | the installer allows the bridge restart with sudo | the supervisor had no permission | a sudoers file for one command | `test_render_bridge.py`; hardware |

### Behavior

| ID | Change | Why | Risk | Check |
|---|---|---|---|---|
| B1 | the camera picture, names, mode, click and jog cross the link, on a third lane | the base station had no camera | bandwidth on the radio | `test_bridge_pair.py`; hardware |
| B2 | the link uses mutual TLS unless a site file turns it off | ports on the rover had no authentication | a gateway needs keys before it starts | `test_render_bridge.py`, `test_bridge_pair.py`; hardware |
| B3 | probe echoes keep the supervisor from restarting the bridge, as heartbeats do | a healthy bridge was restarted every minute without `link_heartbeat` | none | `test_link_nodes.py` |
| B4 | probes are timed by the steady clock | a paused simulator looked like a lost link | none | `test_link_nodes.py` |
| B5 | the rover gateway is the NUC | the team's choice | the bridge shares a computer with navigation | `test_site_config.py`; hardware |
| B6 | the brake and `safety/brake_request` cross the link | the base station's stop did not reach the rover | none | `test_link_names.py`; hardware |
| B7 | the supervisor pings the base gateway, not the base router | a healthy bridge was restarted every minute while the gateway PC was off | a stuck bridge is restarted only while that PC answers | `test_site_config.py`; hardware |

## Stays the same

The link's sites, domains, lanes for control and telemetry, and the installer's steps apart from the keys.

## Result

S1 to S6, C1, C2 and B1 to B7 are done; the test named in each row passes. Untested on hardware: the installer on
a gateway, the sudoers rule, and the radio with the camera picture on it.

See the [test report](../test-reports/2026-12-14-radio-link.md).
