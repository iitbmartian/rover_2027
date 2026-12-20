# Reach the rover computers

One setup per laptop. After it every tool knows the Pi by name: `rover connect pi`, `ssh rover-pi`.

## Usage

```bash
rover connect --setup pi            # once per laptop, and again when the address changes
rover connect                       # who answers, with its folder, branch and clock
rover connect pi                    # its shell; waits up to 120 s while it boots (--wait <seconds>)
rover run pi -- git status          # one command there, in the folder of the repository
rover copy pi:bags/today ./bags/    # fetch files; swap the two to send them
rover sync -n                       # list what your checkout would change on the Pi
rover sync pi                       # the same list, then it asks, copies and builds what changed
rover reboot pi                     # start it again; rover shutdown pi turns it off
```

In `rover copy` a path on the Pi starts at its home folder. `ssh`, `scp`, `rsync` and editors can use the name
`rover-pi`.

## Setup

`rover connect --setup pi` asks for the values below. Enter keeps the value it shows. It asks for the Pi's password
once, to install the key.

| It asks for | Example |
|---|---|
| name of this computer | `laptop` |
| first three numbers of the rover network | `10.0.0` |
| address, user and folder of the repository on the Pi | `~/rover_2027` |

It writes three files on your laptop, none of them in git:

| File | Holds |
|---|---|
| `~/.config/rover/computers.yaml` | the network, the users, the folders, and which computer this one is |
| `~/.ssh/config.d/rover` | the entry `rover-pi`, read through one `Include` line in `~/.ssh/config` |
| `~/.ssh/rover_ed25519` | the key of this laptop for the rover |

The repository is public, so [computers.yaml](../../configs/stack/computers.yaml) holds only the last number of each
address. `rover up`, the panel and `rover sync` read the same address and folder.

**Add a computer:** give it a free number of the `rover_computers` band in that file, then run the setup on each laptop.

## What sync does

`rover sync` makes the folder on the Pi equal to yours, deletions included.

| It refuses | Then |
|---|---|
| without a yes to its list | `--yes` skips the question |
| while rover programs run from that folder, and names them | `rover down`, or `--force` to copy anyway |
| a folder that holds something else, or the home folder | choose another folder with `rover connect --setup pi` |

It builds only what needs it, with `--symlink-install` and without the tests. `--all` builds everything, `--no-build`
copies only.

| You changed | On the Pi |
|---|---|
| an existing Python, YAML or launch file | restart the node, no build |
| a new or deleted file, C++, CMake or package files | that package is built |
| messages or C++ headers | the packages that depend on them too |

## Reboot and shut down

`rover reboot pi` and `rover shutdown pi` ask for a yes, then for the Pi's password. They refuse while rover programs
run there, and name them: run `rover down` first, or use `--force`. After a shutdown someone at the rover has to turn
it on again.

## Debugging

| You see | Do |
|---|---|
| `this computer is not on the rover network` | join the rover's Wi-Fi or cable |
| `no answer` | is the Pi on? `rover connect pi` waits for it |
| `answers, but no login` | `rover connect --setup pi` installs the key again |
| `no address yet` | the computer has no number in `computers.yaml` |
| `clock 10 h behind` | set the Pi's clock: nodes drop messages that look old |
| `no folder ~/rover_2027` | correct the folder with `rover connect --setup pi` |

## Where things are

| For | Open |
|---|---|
| the one place every tool gets an address from | `profiles.py` |
| the questions of `--setup` | `setup.py` |
| the SSH entries, the key | `ssh_profiles.py`, `keys.py` |
| the SSH command lines of every tool | `ssh_command.py` |
| what runs on another computer | `far_programs.py` |
| waiting for a computer, the list | `waiter.py`, `computer_probe.py` |
| the commands | [`commands/robot/`](../commands/robot/): `connect.py`, `computer.py` |
| the numbers, bands and your own file | [`stack/`](../stack/README.md): `network.py`, `own_file.py` |

## Tests

```bash
python3 -m pytest src/tests/tools/tests/test_connect.py src/tests/tools/tests/test_computer_commands.py
```

They use a temporary home folder and a stand-in for SSH, so your own `~/.ssh` stays as it is.
