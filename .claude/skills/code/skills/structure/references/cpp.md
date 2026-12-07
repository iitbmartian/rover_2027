# C++

## include and src mirror each other

`include/<package>/<feature>/<job>.hpp` pairs with `src/<feature>/<job>.cpp`. Includes then show the feature:
`#include "rover_motor/encoder/counts.hpp"`.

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
