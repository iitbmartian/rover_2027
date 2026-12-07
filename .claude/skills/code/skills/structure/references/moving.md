# Moving and splitting

## Move, then split

1. Move files, with their references, in one change. Their contents stay as they are, apart from import and
   include paths.
2. Split files in the next change.
3. Change behaviour in a third.

Use `git mv`, so history follows the file.

## Who names it

Search the whole repository for the module name, the file name and the folder:

- Python imports and `scripts/` entry points
- C++ includes and `CMakeLists.txt`
- launch files and other packages that open the file
- tests, including ones that read a source file by path, as a test that compares a constant in
  `motor_driver_node.cpp` with a YAML value
- tools under `src/tests/tools/` and `tools/`, and documents

## What breaks quietly

| Move | Result |
|---|---|
| C++ source below a one-level CMake glob | fewer executables, build succeeds ([cpp.md](cpp.md#cmake-globs)) |
| launch or parameter file into a sub-folder | its test requirement goes, check passes ([folders.md](../../../../../../docs/structure/folders.md#config-and-launch)) |
| Unity script without its `.meta` | scenes lose the script |
| a test that counts `parents[n]` or adds a sibling suite to `sys.path` | wrong folder, found only when it runs |

## Prove it

1. Note `ros2 pkg executables <package>` and the installed share files before the move.
2. Move, build, and compare both lists.
3. Run `./rover test` for the package and every package that names the moved files, then `./rover check`.
