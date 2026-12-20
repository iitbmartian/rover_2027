# Inside the rover command

For a person who adds or changes a `rover` command. The list of commands is in [tools](../README.md#all-commands).

## What happens when you type one

1. [`tools/rover`](../rover) finds the checkout you stand in and runs its `app/main.py`.
2. `app/settings.py` reads [config.yaml](../config.yaml). A missing key stops the command and names the key.
3. `app/command_index.py` finds the command, and builds the help and the tab completion from the same list.
4. The command runs programs through `shell/`, which prints each one and sources ROS when needed.

## Add a command

1. Write a class in the file of its group, with a docstring that ends in an example:

   ```python
   class HelloCommand(Command):
       """Says hello to a computer.

       Example: rover hello pi
       """

       name = "hello"
       group = "Robot"
       usage = "hello <computer>"
       description = "say hello to a computer"

       def arguments(self, parser):
           parser.add_argument("computer")

       def run(self, args) -> int:
           return self._context.shell.run(["echo", "hello", args.computer])
   ```

2. Add it to `COMMANDS` in [command_index.py](../app/command_index.py). The order there is the order of the help.
3. Add its row to the table in [tools](../README.md#all-commands). `test_cli_index.py` fails until it matches.
4. Test it in `src/tests/tools/tests/` with `--dry-run`, which prints the programs and runs none.

`run` returns the exit code. Use `context.shell.run` for a program and `context.ros.run` for one that needs ROS; both obey
`--dry-run`.

| To add | Change |
|---|---|
| a short name for a ros2 command, such as `rover topics` | one line of `shortcuts` in `config.yaml`, and its row |
| a launch name for `rover launch` | one line of `launch` in `config.yaml` |
| an apt package for `rover setup` | `setup.apt` in `config.yaml` |
| a package type for `rover create` | a class in `create/templates/` |

## Where things are

| For | Open |
|---|---|
| setup, build | `workspace/` |
| create, and the files of a new package | `create/` |
| check, test and the simulator report | `quality/` |
| sim, can, connect, up, panel, params and stack | `robot/` |
| topics, launch, bag and other ros2 commands | `ros2/` |
| help and tab completion | `help.py`, `completion.py` |
| reading the command line, settings, help and output | `../app/` |
| running programs, sourcing ROS, the Windows container, the shell's startup file | `../shell/` |

## Tests

```bash
python3 -m pytest src/tests/tools/tests/test_cli_*.py
```
