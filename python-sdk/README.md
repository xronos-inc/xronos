# Xronos

[![GitHub Release](https://img.shields.io/github/v/release/xronos-inc/xronos?logo=GitHub)](https://github.com/xronos-inc/xronos/releases/latest)
[![PyPI - Version](https://img.shields.io/pypi/v/xronos?logo=Python&logoColor=silver)](https://pypi.org/project/xronos/)
[![GitHub License](https://img.shields.io/github/license/xronos-inc/xronos)](https://github.com/xronos-inc/xronos/blob/main/LICENSE)
[![PyPI - Python Version](https://img.shields.io/pypi/pyversions/xronos?logo=Python&logoColor=silver)](https://pypi.org/project/xronos/)
[![Static Badge](https://img.shields.io/badge/docs-blue?logo=Read%20the%20Docs&logoColor=white)](https://docs.xronos.com/)

Xronos is the engine for automotive and robotics autonomy. This package
is the Xronos Python SDK. You write components in Python against an open SDK,
and Xronos executes them so that every run is repeatable and its behavior
reproducible.

Applications are built from reactive components called reactors, which exchange
timestamped messages through connected ports. Execution is purely event-driven,
and the runtime processes events in timestamp order, using the port connections
as data dependencies to determine execution order within each timestamp. The
result is a deterministic application: given the same inputs, it behaves the
same on every run.

## Install

```shell
python -m venv .venv
source .venv/bin/activate
pip install xronos
```

Xronos requires Python 3.11 or later and a
[manylinux_2_39](https://github.com/mayeut/pep600_compliance?tab=readme-ov-file#distro-compatibility)
compliant Linux distribution. We recommend Ubuntu 24.04 or newer.

## Hello World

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

## See what your application does

Call `enable_telemetry()` on the environment before `execute()`, then install
and start the Xronos Dashboard to see every reaction handler invocation in a
trace view:

```shell
pip install xronos-dashboard
xronos-dashboard start
```

The dashboard needs a running Docker daemon. See the
[Dashboard guide](https://docs.xronos.com/dashboard.html).

The [Xronos VS Code Extension](https://marketplace.visualstudio.com/items?itemName=xronos.xronos)
renders a diagram of the reactors and connections in your application. See
[Diagram View](https://docs.xronos.com/diagrams.html).

## C++

The C++ SDK ships separately, as pre-built binaries that CMake downloads. See the
[C++ Getting Started guide](https://docs.xronos.com/cpp_sdk/getting_started.html).

## Links

- [Python Getting Started](https://docs.xronos.com/python_sdk/getting_started.html)
- [Documentation](https://docs.xronos.com)
- [Release notes](https://github.com/xronos-inc/xronos/releases)
- [Issues](https://github.com/xronos-inc/xronos/issues)
- [Source](https://github.com/xronos-inc/xronos)

Xronos is released under the BSD 3-Clause License.
