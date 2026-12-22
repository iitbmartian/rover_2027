# Live parameters

Change a value in `configs/` and the running nodes take it, without a restart.

## Usage

```bash
rover params watch                  # every save goes to the running nodes, until Ctrl+C
rover params diff                   # what differs between the files and the running nodes
rover params apply                  # send every value that differs, once
rover params save --dry-run         # the running values that would go into the files
rover params save                   # write them; check with git diff
```

`--target gazebo`, `unity` or `mock` uses the files of that target. The default is `real`.

The same values are on F5 of the [panel](../panel/README.md) and F9 of the [dashboard](../rover_dashboard/README.md).
`rover up <user>@<pi>` also sends a saved file over the NUC, or straight to the Pi when the NUC fails. `rover params` changes the running nodes alone, so after a
restart on the Pi the old value is back until `rover sync`.

## What a change does

| The value is read | Apply | Apply and restart |
|---|---|---|
| while the node runs | takes effect at once | |
| only at the start | | restarts the programs that read it, after a question that names them |
| under CAN | | restarts the whole CAN system |

A refused value is shown with its reason and the old one stays. Saving keeps the comments and layout of the YAML file.
**Stop the rover before a restart:** nothing engages the brake for you.

## Debugging

| You see | Do |
|---|---|
| `none of the nodes run` | start the stack, and check `ROS_DOMAIN_ID` (10 for the rover) |
| `refused` | the reason follows: usually a limit or a wrong type |
| `restart` | the node reads this value at its start: apply and restart it in the panel or the dashboard |
| `the files cannot be used` | the YAML has a mistake; the message names the file |
| `not copied: the Pi's file differs from yours` | `rover sync pi` |

## Where things are

| For | Open |
|---|---|
| the command | `rover_params.py` |
| the value each node gets from the files | `file_values.py` |
| noticing a save | `file_watch.py` |
| sending, remembering and undoing changes | `live_params.py` |
| the ROS services | `param_client.py` |
| the page of the panel and the dashboard | `param_page.py`, with its places in `page.yaml` |
| changing one value in a YAML file | `yaml_edit.py` |

A node outside the drive stack needs its files listed in `nodes.yaml`, and its place in `page.yaml`. Every other YAML
file of `configs/` and of the packages is under "More files": a change is saved and counts from the next start of
what reads it, and the page restarts nothing for it.

## Tests

```bash
source install/setup.bash
python3 -m pytest src/tests/tools/tests/test_param*.py
```
