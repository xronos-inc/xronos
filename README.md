# Xronos

[![GitHub Release](https://img.shields.io/github/v/release/xronos-inc/xronos?logo=GitHub)](https://github.com/xronos-inc/xronos/releases/latest)
[![PyPI - Version](https://img.shields.io/pypi/v/xronos?logo=Python&logoColor=silver)](https://pypi.org/project/xronos/)
[![GitHub License](https://img.shields.io/github/license/xronos-inc/xronos)](https://github.com/xronos-inc/xronos/blob/main/LICENSE)
[![PyPI - Python Version](https://img.shields.io/pypi/pyversions/xronos?logo=Python&logoColor=silver)](https://pypi.org/project/xronos/)
[![Docs](https://img.shields.io/badge/docs-blue?logo=Read%20the%20Docs&logoColor=white)](https://docs.xronos.com/)
[![Discord](https://img.shields.io/discord/1431403540475285578?logo=discord&logoColor=white)](https://discord.gg/Azvua4wBNp)

Xronos is the engine for automotive and robotics autonomy. You write
components in Python or C++ against an open SDK, and Xronos executes them so
that every run is repeatable and its behavior reproducible.

Applications are built from reactive components called reactors, which exchange
timestamped messages through connected ports. Execution is purely event-driven,
and the runtime processes events in timestamp order, using the port connections
as data dependencies to determine execution order within each timestamp. The
result is a deterministic application: given the same inputs, it behaves the
same on every run.

This repository contains the Python SDK, the C++ SDK, and example applications.

## Features

- **Repeatable runs.** Running an application again with the same inputs
  reproduces its outputs, so failures can be reproduced and tests give the
  same result every time.
- **Python and C++.** Both SDKs share the same programming model: reactors,
  ports, connections, reactions, timers, and physical events.
- **Trace view.** The [Xronos Dashboard](https://docs.xronos.com/dashboard.html)
  shows every reaction handler invocation of an application in a trace view.
- **Diagrams from code.** The
  [Xronos VS Code Extension](https://marketplace.visualstudio.com/items?itemName=xronos.xronos)
  renders the reactors and connections of an application as a diagram.
- **Robotics integration.** The examples connect Xronos to ROS 2, NVIDIA Isaac
  Sim, and Webots.

## Quick start

### Python

```shell
python -m venv .venv
source .venv/bin/activate
pip install xronos
```

The Python SDK requires Python 3.11 or later and a
[manylinux_2_39](https://github.com/mayeut/pep600_compliance?tab=readme-ov-file#distro-compatibility)
compliant Linux distribution. We recommend Ubuntu 24.04 or newer.

Save this as `hello.py`:

```python
import xronos

class Hello(xronos.Reactor):
    @xronos.reaction
    def hello(self, ctx):
        ctx.add_trigger(self.startup)
        return lambda: print("Hello, World!")

def main():
    env = xronos.Environment()
    env.create_reactor("hello", Hello)
    env.execute()

if __name__ == "__main__":
    main()
```

Run it:

```console
$ python hello.py
Hello, World!
```

The [Python Getting Started guide](https://docs.xronos.com/python_sdk/getting_started.html)
explains each part of this example.

### C++

CMake integrates the C++ SDK with `FetchContent`, either as pre-built binaries
on compatible platforms or by building it from source. It requires a POSIX
operating system, a C++20 compiler (GCC 12 or later, Clang 16 or later with
libstdc++, or Clang 20 or later with libc++), and CMake 3.28 or later. The
[C++ Getting Started guide](https://docs.xronos.com/cpp_sdk/getting_started.html)
walks through a Hello World application and its `CMakeLists.txt`. The
[installation guide](https://docs.xronos.com/cpp_sdk/reference_guide/installation.html)
describes the other installation options, including a .deb package and a
Docker image.

## Examples

Python:

- [`examples/hello-ros2-comparison`](./examples/hello-ros2-comparison):
  the same "Hello, World!" application in Xronos and in ROS 2. The ROS 2
  version must coordinate the startup order of its nodes; the Xronos version
  needs no coordination.
- [`examples/isaac`](./examples/isaac): a Franka robot arm in NVIDIA Isaac Sim
  that picks up cubes and stacks them, controlled by reactors.
- [`examples/webots`](./examples/webots): software-in-the-loop simulation in
  Webots. A Xronos application replaces the C controller of the Universal Robots
  can-grasping demo.
- [`examples/YOLO`](./examples/YOLO): an object detection pipeline with
  YOLOv11.

C++:

- [`cpp-sdk/examples`](./cpp-sdk/examples): Hello World, timers, a counter,
  metrics, and a reaction-time game.
- [`cpp-sdk/examples/ros-interoperability`](./cpp-sdk/examples/ros-interoperability):
  Xronos applications inside ROS 2 nodes, with `rclcpp` handling the
  communication between processes.

The [Python tutorials](https://docs.xronos.com/python_sdk/tutorials/index.html)
build applications step by step.

## Links

- [Documentation](https://docs.xronos.com)
- [Release notes](https://github.com/xronos-inc/xronos/releases)
- [Issues](https://github.com/xronos-inc/xronos/issues)
- [Discord](https://discord.gg/Azvua4wBNp)
- [Python package](https://pypi.org/project/xronos/)
- [Company website](https://xronos.com)

## Building from source

The build uses [Docker Bake](https://docs.docker.com/build/bake/). Install
[Docker](https://docker.com) with the
[Buildx plugin](https://github.com/docker/buildx), then run:

```shell
docker buildx bake build
```

## License

The code in this repository is released under the
[BSD 3-Clause License](./LICENSE). Xronos distributes other tools separately
under commercial licenses. The Xronos Dashboard and the Xronos VS Code Extension
are free to use.
