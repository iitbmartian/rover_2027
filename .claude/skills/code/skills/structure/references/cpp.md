# C++

## include and src mirror each other

`include/<package>/<feature>/<job>.hpp` pairs with `src/<feature>/<job>.cpp`. Includes then show the feature:
`#include "rover_motor/encoder/counts.hpp"`.

## Nest by role

A feature with several jobs nests its folders by role, as `rover_can_bus` does in `can_bus/{driver,queue,heartbeat,
topics,report,live}`. One class does one job. A helper that two features use goes in a `common/` folder, never
included across features. Each feature builds into one STATIC library that thin node executables link. The rules and
the tree are in [folders.md](../../../../../../docs/structure/folders.md#c-nesting).

### Roles in a node's folder

| Role | Holds | In `can_bus` |
|---|---|---|
| node file | wires topics, services and timers, and nothing else | `can_bus_node.cpp` |
| parameters class | reads the values and checks them | `bus_parameters.cpp` |
| live table | says which value is live and which needs a restart | `live/` |
| report folder | one class per output: diagnostics, stats message, dump, event log, trace | `report/` (`bus_diagnostics`, `bus_stats_message`, `driver_dump`, `event_log`, `frame_trace`) |

## Core library

Logic without ROS builds into a core library that the nodes and the tests link. A package may collect it from
`src/*_logic.cpp`.

## CMake globs

A `file(GLOB ...)` on `src/*_logic.cpp` or `src/*_node.cpp` matches one level. Check the package's
`CMakeLists.txt` for one.

**A node source in a sub-folder is left out of these globs, and the build still succeeds.** Use `GLOB_RECURSE`
in the change that adds the folder.

- Keep file names unique within the package. Target and class names come from the file name alone.
- `install(DIRECTORY include/ ...)` copies sub-folders.
- A package that lists its sources needs the new paths in the list.
