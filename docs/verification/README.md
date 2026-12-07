# Verification

How to check a change before a pull request, and what each machine can show. The order and scope follow
[ci.yml](../../.github/workflows/ci.yml).

## Rungs

| Rung | Command | Needs |
|---|---|---|
| lint | `pre-commit run --all-files` | pre-commit |
| rules | `./rover check --rules` | Python, PyYAML |
| tool tests | `python3 -m pytest src/tests/tools/tests` | Python, pytest |
| build | `./rover build -- --packages-up-to <names> rover_tests` | ROS 2 Jazzy |
| unit | `./rover test --layer unit --cov <names>` | build |
| ros | `./rover test --layer ros --cov <names>` | build |
| rostest | `./rover test --layer rostest <names>` | build |
| gtest | `python3 src/tests/tools/run/gtest.py unit`, then `ros2` | build, workspace sourced |
| sim | `./rover test --layer sim <names>` | run on request |
| hardware | a person, from a checklist | the rover |

`<names>` is the `names=` line of `src/tests/tools/run/affected.py <base>`: the changed packages, their dependents
and the suites that read them. [src/tests/README.md](../../src/tests/README.md#what-a-pull-request-runs) has the table. C# in Unity and firmware builds are run by a person with those tools.
[src/tests/README.md](../../src/tests/README.md) explains each command.

## Where it runs

| Machine | How | CAN bus tests |
|---|---|---|
| CI | on each pull request | run when the job can create `vcan0`; check the job summary |
| Team Ubuntu 24.04 | the commands above | run with `vcan0` up |
| Windows with Docker | [in_jazzy.py](../../src/tests/tools/local/in_jazzy.py) | skipped: the WSL2 kernel lacks `vcan` |

A skipped bus test counts as skipped, apart from the passed tests. Run it in CI or on a team Ubuntu machine.

To create the bus on Ubuntu:

```bash
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
```

In CI a missing `vcan0` or a skipped bus test fails the job.

## Windows checkouts

Git writes CRLF line endings there, and `./rover` fails in Linux with `python3\r`. A bind mount also shows every file
as executable. `in_jazzy.py` copies the files into a Docker volume with the line endings and modes git records.

## Local container

| Item | Value |
|---|---|
| Base image | the CI test job's, `ros:jazzy-ros-base` |
| Dependency image | `rover-jazzy:<hash>`, from `./rover setup --ci`; the hash covers `package.xml`, `deps/`, `rover` and the image recipe |
| Build cache | Docker volume `rover-jazzy` |
| Disk | `setup` asks for 8 GB free; the base image is 1.3 GB and the dependencies about 4.4 GB |

Remove the cache and images with `docker volume rm rover-jazzy` and `docker image rm <image>`.

`docker/Dockerfile.ci` holds tools only and is a separate image from this one.

## Unverified

The dependency image from `setup`, a full build, the gtest rung, `--cov` and the sim rung in a container.
