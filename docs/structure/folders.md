# Folders inside a package

The tree is the index of the code. A person reads the folder and file names and opens the right file.
Nest folders when that makes the search shorter. Group and package come first: [layout.md](layout.md).

## Feature folders

A feature is one thing the package does, named in the rover's words: `brake`, `wheel`, `gripper`, `codec`.

- A feature folder holds its node and the logic that serves it, side by side.
- The folder says what its files are about, and each file name says which part: `brake/brake_node.py`,
  `brake/brake_latch.py`.
- Peers sit at one level. The drive targets `mock`, `gazebo`, `real` and `unity` are four sibling folders.
- Code used by several features sits in their closest common parent. Code used by two groups moves to
  `src/common` ([layout.md](layout.md#which-group)).
- Each name states a subject. `utils`, `helpers` or `misc` tell a reader too little.
- A helper that several features of one package use goes in a `common/` folder of that package. A feature does not
  include another feature's file.

```
<package>/<package>/<feature>/               <what>_node.py  <job>.py
include/<package>/<feature>/<job>.hpp        src/<feature>/<what>_node.cpp  <job>.cpp
Assets/Scripts/<Feature>/                    <What>Bridge.cs  <Job>.cs, each with its .meta
firmware/<chip>/<board>/<feature>/           logic beside its driver
```

C++ headers and sources use the same feature names, as `codec/` does in `rover_can_bus`.

### C++ nesting

A feature that has several jobs nests its folders by role. `rover_can_bus` splits the bus node into
`can_bus/{driver,queue,heartbeat,topics,report,live}`, and the header `include/rover_can_bus/can_bus/queue/tx_queue.hpp`
pairs with `src/can_bus/queue/tx_queue.cpp`.

- One job per class, one class per file pair.
- A helper two features need sits in `common/` (`include/rover_can_bus/common/clock_time.hpp`), not in one feature and
  included from the other.
- Each feature builds into one STATIC library, and the node executables are thin files that link the libraries
  they need (`rover_can_bus_core`, `rover_can_bus_manager_core`, `rover_can_bus_parameters`).

## Size signals

These numbers prompt a look. Follow them as far as the result stays easy to search.

| Signal | Question to ask |
|---|---|
| a file passes about 100 code lines | Does it hold two subjects that a person would search for separately? |
| a folder passes 4 to 5 files | Do some of them form a feature with a name? |
| a path goes deeper than 3 folders below the code root | Does every level help the search? |

Comment and docstring lines are free. Tests, vendored code, generated files, assets, `.meta` files and
`__init__.py` are exempt. `msg/`, `srv/`, `action/` and `scripts/` stay flat.

A file or folder stays large when splitting it would scatter one subject.

## Config and launch

`config/` and `launch/` follow the same rules: past about 5 files, nest them by feature or target.

A file here is opened by its path, so these change together with the move:

| What | Detail |
|---|---|
| openers | every launch file, node, test, tool and document that names the file, in all packages |
| install rules | CMake `install(DIRECTORY config ...)` copies sub-folders. A `setup.py` list or a one-level glob needs each folder |
| test requirement | `src/tests/tools/lint/test_check.py` reads `launch/` and `config/` at every depth and wants a test that names each file |

Installed names are interfaces: files in `config/`, `launch/`, `msg/` and `scripts/` are opened from outside
the package. Agree a rename or move with the people who use them.

## Where things are

A package with feature folders has this table in its README, one row for each thing a person comes to do.
An example for a package with one folder for each drive target:

| To change | Look in |
|---|---|
| how effort becomes PWM | `real/` |
| the simulated link delay | `unity/` |

Write the left column in the words of the person searching. The right column names a folder or file that exists.
