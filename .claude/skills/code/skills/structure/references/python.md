# Python and launch files

## Subpackages

- A feature folder is a subpackage with an `__init__.py`.
- `ament_python_install_package` installs subpackages. A `setup.py` package needs `find_packages()`, which finds
  folders that have `__init__.py`.
- The entry points in `scripts/`, or in `setup.py`, name the module path. They follow the module.

## Imports

- Import by the full path: `from rover_motor.encoder import EncoderCounter`.
- A module shared by several features stays at their common parent, so its import path stays short.
- Features import shared modules. When one feature imports another, the imported code belongs in the parent.

## Launch files

- A launch file is named for what it starts: `<what>.launch.py`.
- A long one includes smaller launch files, or uses a class of the package that holds its tables and checks.
- Sub-folders of `launch/` follow [folders.md](../../../../../../docs/structure/folders.md#config-and-launch).
