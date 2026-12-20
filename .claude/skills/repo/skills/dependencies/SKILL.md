---
name: dependencies
description: >-
  Adds or updates dependencies in rover_2027: package.xml and rosdep keys, apt, pip, third-party repos in deps/,
  the Docker image and tools/rover setup. Use for a missing package, a version bump or a new tool.
argument-hint: "[dependency]"
---

# Dependencies and the Docker setup

Use this when code, a test, a launch file or a tool needs something missing from the machine, or when a
pinned version moves.

## Pick the home

| The need | Home |
|---|---|
| a ROS package or system library used by a package | that package's `package.xml` |
| an import used only by tests | [rover_tests/package.xml](../../../../../src/tests/support/rover_tests/package.xml) |
| source that has to be built here, at a fixed version | a `.repos` file in [deps/](../../../../../deps/third_party.repos) |
| a tool every developer or CI needs before rosdep runs | `setup.apt` in [tools/config.yaml](../../../../../tools/config.yaml), or the [setup command](../../../../../tools/commands/workspace/setup.py) |
| a `.deb` that neither Ubuntu nor ROS has | `setup.debs` in [tools/config.yaml](../../../../../tools/config.yaml): a version, a URL and a SHA256 per CPU type, installed by [tools/debs.py](../../../../../tools/debs.py) |
| a tool every job needs that setup does not install | [docker/Dockerfile.ci](../../../../../docker/Dockerfile.ci), and the same tool in setup so the fallback matches |
| a style or secret hook | [.pre-commit-config.yaml](../../../../../.pre-commit-config.yaml) |

Prefer, in this order: a released apt package through a rosdep key, a rosdep pip key, pinned source in `deps/`.

## package.xml and rosdep

1. Find the key and what it installs: `rosdep resolve <key>`. A ROS package's key is its package name. System and
   Python keys are listed in [rosdistro](https://github.com/ros/rosdistro/tree/master/rosdep).
2. Add the narrowest tag ([package format 3](https://ros.org/reps/rep-0149.html)):

   | Used | Tag |
   |---|---|
   | to build and to run | `depend` |
   | to compile only | `build_depend` |
   | by packages that include your headers | `build_export_depend` |
   | at run or launch time | `exec_depend` |
   | by tests | `test_depend` |
   | as the build tool | `buildtool_depend` |

3. For a dependency on another package of this repository, follow the group rule in
   [CONTRIBUTING.md](../../../../../CONTRIBUTING.md#rules). `rover check` enforces it.
4. Run `tools/rover setup`, then `rover build <package>`.

## pip and apt

- Declare Python libraries as rosdep keys, usually `python3-<name>`, so `tools/rover setup` installs them everywhere.
- Ubuntu 24.04 protects the system Python ([PEP 668](https://peps.python.org/pep-0668/)). Install a command line
  tool with `pipx`, as `tools/rover setup` does for `pre-commit`.
- A library available only from pip takes a `-pip` key from rosdistro. Ask the team before adding one: rosdep
  installs it unpinned into the system.
- For a dependency that lacks a rosdep key, add one to rosdistro upstream or put its source in `deps/`.

## Third-party source

1. Add an entry with `type`, `url` and `version`. Set `version` to a tag or commit. Confirm a tag with
   `git ls-remote --tags <url>`.
2. Run `tools/rover setup`. It imports every `deps/*.repos` into `src/third_party/`, which git ignores, then runs
   rosdep over `src/`.
3. Name the dependency in the `package.xml` that uses it, with a comment giving the `.repos` file.
4. Build the packages that use it.

A patched copy kept in `src/` carries a README with the upstream tag, the change, the reason and when to remove
it, as [gz_ros2_control](../../../../../src/simulation/gz_ros2_control/README.md) does.

## Docker

[docker/Dockerfile.ci](../../../../../docker/Dockerfile.ci) is the dependency image of CI and local checks, built for
`linux/amd64` and `linux/arm64`. [docker/ci_image.py](../../../../../docker/ci_image.py) names its inputs
(`docker/`, `deps/`, every `package.xml`, the `setup.apt` and `setup.debs` lists of `tools/config.yaml`, `tools/debs.py`)
and their hash. A change to any of them is a new image:
[docker.yml](../../../../../.github/workflows/docker.yml) builds it on the pull request, amd64 and arm64 on a machine of
their own, and publishes
`ci:jazzy` and `ci:<hash>` on `main`, while [ci.yml](../../../../../.github/workflows/ci.yml) tests that pull request
on `ros:jazzy-ros-base` plus `tools/rover setup --ci`. A dependency the tests need therefore goes in `package.xml` or
`tools/config.yaml`, never in the Dockerfile alone.

```bash
python3 docker/ci_image.py context /tmp/ci-context
docker build --memory 5g -f docker/Dockerfile.ci -t rover-ci /tmp/ci-context
docker buildx build --platform linux/amd64,linux/arm64 -f docker/Dockerfile.ci /tmp/ci-context   # as CI builds it
```

`in_jazzy.py setup` (and `tools\rover.cmd setup`) runs the first two lines as `rover-jazzy:<hash>`. The last needs a
[multi-platform builder](https://docs.docker.com/build/building/multi-platform/). Check that a new apt package exists
for both architectures. The ghcr package must be public, which a person sets once in the package settings, so
runners pull it without a token.

## Pinning

| What | Pinned by | Updated by |
|---|---|---|
| `deps/*.repos` | tag or commit | hand |
| pre-commit hooks | `rev` | `pre-commit autoupdate` or hand |
| Docker base image | digest in `Dockerfile.ci` and `BASE` in `ci_image.py` | hand; `test_ci_image.py` fails until both match |
| GitHub Actions | version tag | hand |
| apt and rosdep packages | the Ubuntu 24.04 and Jazzy repositories | system updates |

Move one pin per change, read its release notes and build what uses it.

## Check before reporting done

1. `rover --dry-run setup` shows the intended commands.
2. `tools/rover setup`, `rover build`, `rover check` and `rover test <package>` pass. List any left unrun.
3. A change under `docker/` builds the image.
4. The pull request names each shared area it touches, listed in
   [CONTRIBUTING.md](../../../../../CONTRIBUTING.md#make-a-change), with the new or moved version and the reason.
