# Reach the rover computers

One setup per laptop. After it every tool knows the Pi by name: `rover connect pi`, `ssh rover-pi`.

## Usage

```bash
rover connect --setup pi            # once per laptop, and again when the address changes
rover connect                       # who answers, with its folder, branch and clock
rover connect pi                    # its shell; waits up to 120 s while it boots (--wait <seconds>)
rover run pi -- git status          # one command there, in the folder of the repository
rover copy pi:bags/today ./bags/    # fetch files; swap the two to send them
rover sync -n                       # list what a sync would change on every computer
rover sync                          # the same list, then it asks, copies and builds what changed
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

`rover sync` brings your folder and the rover computers to one version. The primary computer (`primary` in
[computers.yaml](../../configs/stack/computers.yaml), the NUC) holds it; the copies of
[sync.yaml](../../configs/stack/sync.yaml) (the Pi and the Jetson) take it from there.

```bash
rover sync -n                 # only list what would change, on every computer
rover sync                    # the same list, then it asks, copies and builds what changed
rover sync pi --direct        # the NUC is broken: straight to the Pi
```

Files go as they are on your disk, committed or not. Your branches and commits stay as they are, and the rover
computers need no git checkout. What is never copied is in `sync.yaml`.

| Case | Result |
|---|---|
| only one side changed a file | that side is taken, also into your folder |
| both changed other lines of one file | the changes are joined |
| both changed the same lines | nothing is sent, and the files are named |
| your folder never synced, and files differ | say which side counts: `--first send` or `--first take` |
| a file was made or changed on a rover computer by hand | it is listed, copied to `~/.rover/kept` there, then replaced |
| a file of your folder is replaced | its old text is in `~/.rover/kept` on your laptop |
| rover programs run from the folder there | that computer waits: `rover down`, then `rover sync` again, or `--force` |
| a computer is off | the others get the version; the next sync brings it |
| the copy breaks off | the old files stay: they are replaced only when all have arrived |
| another laptop syncs at the same moment | the second waits, then joins its changes |

Each computer builds only what needs it, with `--symlink-install` and without the tests. `--all` builds everything,
`--no-build` copies only. Your laptop builds nothing by itself: run `rover build` after you took a change that needs it.

| You changed | On the rover computers |
|---|---|
| an existing Python, YAML or launch file | restart the node, no build |
| a new or deleted file, C++, CMake or package files | that package is built |
| messages or C++ headers | the packages that depend on them too |

The first sync of a computer builds everything there. The code is in [`code_sync/`](../code_sync/): `laptop.py` and
`primary.py` are the two sides, `device.py` is one computer taking a version, `store.py` keeps the versions with git in
`~/.rover`.

The primary needs a key of its own for the copies, `~/.ssh/rover_ed25519`, in their `~/.ssh/authorized_keys`.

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
python3 -m pytest src/tests/tools/tests/test_connect.py src/tests/tools/tests/test_computer_commands.py \
    src/tests/tools/tests/test_code_sync.py
```

They use a temporary home folder and a stand-in for SSH, so your own `~/.ssh` stays as it is.
