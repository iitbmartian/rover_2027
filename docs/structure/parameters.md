# Parameters

## Where a value lives

| Value | Place |
|---|---|
| tunable: gains, limits, rates, timeouts, frame names, device paths, addresses | node parameter, set in `config/*.yaml` |
| robot geometry and masses | one data file of the description package, generated from CAD, passed to nodes as a file path |
| differs per machine (Jetson, NUC, laptop, sim) | override file or launch argument in `rover_bringup` |
| fixed by a standard or a protocol | named constant in the code |
| secrets | never in the repository |

A value has one home. A node does not keep a second copy of a limit another node owns.
For what differs between mock, simulator and the real rover, see [targets.md](targets.md).

## One rule

Every value an operator may tune is a YAML parameter and also has a safe default in code. A per-target file lists
only what differs from the shared file, except the parameters of that target's own adapter, which no shared file
holds, so it lists all of them. Where a code default and a YAML value exist for the same node, a test proves they
are equal (`src/tests/bringup/rover_bringup/test_parameter_files.py`). It does not cover the Gazebo adapter yet.
[targets.md](targets.md) applies this to the targets.

## Declaring

- Declare every parameter in the node's constructor, with a safe default. Declaring from a dataclass keeps the
  names, defaults and the logic object together.
- Names are lowercase with underscores, grouped with dots (`pid.kp`).
- The unit goes in the comment next to the value: `max_speed: 1.0  # m/s`.
- Use a `ParameterDescriptor` for the description and range. Mark a parameter `read_only` when it is only read at
  start, so that setting it later fails instead of doing nothing.
- Check values at start and stop with a message naming the parameter: rates and periods above zero, limits
  positive, no NaN.
- A parameter that may change at run time has a set callback that validates and then applies it. Reject a bad
  value, do not clamp it silently.

## Files

- `config/<subject>.yaml`, one block per node name. `/**` only for values every node in the file shares.
- Order of precedence, later wins: default in code, package YAML, bringup override, launch argument.
- The package YAML lists every value an operator is expected to tune, with a comment saying why the value is what it
  is when that is not obvious. History of tuning goes in the commit message or the package docs.
- Every key must be declared by its node. ROS ignores a misspelt key without a word, so the suite tests this
  with `unknown_parameters`.
- Changing a default that alters how the rover moves is a design change: ask.

When a second package needs a helper such as `params.py`, move it to `interfaces`, do not copy it.
