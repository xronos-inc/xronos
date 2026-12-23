FROM node:24.24.0-trixie-slim@sha256:fc3d17e5f2086c620cceb5410af6a7b1e44e6e3079865fbd991101784c896fe6 AS node

FROM ubuntu:noble-20261120.1@sha256:168a88cc61bdd95c8f871e3903d4e0a525e340c2b28a70dadd6d1503ecc7c391 AS base
WORKDIR /xronos

ENV DEBIAN_FRONTEND=noninteractive
ENV DISPLAY=localhost:0.0

ARG clang_tools_version=23

RUN apt-get update -qq
RUN apt-get install -y -q --no-install-recommends apt-utils
RUN echo 'debconf debconf/frontend select Noninteractive' | debconf-set-selections

# Some base packages required for adding ppas
RUN apt-get install -y -q --no-install-recommends \
        ca-certificates \
        curl \
        gnupg \
        gpg \
        software-properties-common \
        wget

# add ppa for clang tools
RUN wget -qO- https://apt.llvm.org/llvm.sh | bash -s -- ${clang_tools_version}

# add ppa for Python
RUN gpg --keyserver keyserver.ubuntu.com --recv-keys 6A755776
RUN gpg --export 6A755776 | gpg --dearmor > /etc/apt/trusted.gpg.d/deadsnakes-ppa.gpg
RUN echo "deb [signed-by=/etc/apt/trusted.gpg.d/deadsnakes-ppa.gpg] http://ppa.launchpad.net/deadsnakes/ppa/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/deadsnakes-ppa.list

# install all packages
RUN apt-get update -qq && apt-get install -y -q --no-install-recommends \
        build-essential \
        cmake \
        clang-format-${clang_tools_version} \
        clang-tidy-${clang_tools_version} \
        dpkg-dev \
        file \
        g++-12 \
        gcc-12 \
        git \
        global \
        gnupg \
        graphviz \
        llvm-${clang_tools_version}-dev \
        libclang-${clang_tools_version}-dev \
        libgl1 \
        python3.11-dev python3.11-venv \
        python3.12-dev python3.12-venv \
        python3.13-dev python3.13-venv python3.13-nogil \
        python3.14-dev python3.14-venv python3.14-nogil \
        python3.15-dev python3.15-venv python3.15-nogil \
        python3-pygments \
        zlib1g-dev

# This is a workaround for a gcc bug. See https://gcc.gnu.org/bugzilla/show_bug.cgi?id=118700
RUN set -e; for v in 3.13 3.14 3.15; do \
        cp /usr/include/python${v}t/pyconfig.h ./; \
        rm -rf /usr/include/python${v}t; \
        cp -r /usr/include/python${v} /usr/include/python${v}t; \
        mv ./pyconfig.h /usr/include/python${v}t/pyconfig.h; \
    done

# Our code must build with GCC 12, the GCC that QNX provides. Ubuntu 24.04's
# default GCC 13 stays installed, because build-essential and the clang packages
# depend on it.
RUN update-alternatives --install /usr/bin/gcc gcc /usr/bin/gcc-12 100 \
        --slave /usr/bin/g++ g++ /usr/bin/g++-12 \
        --slave /usr/bin/gcov gcov /usr/bin/gcov-12 \
        --slave /usr/bin/gcc-ar gcc-ar /usr/bin/gcc-ar-12 \
        --slave /usr/bin/gcc-nm gcc-nm /usr/bin/gcc-nm-12 \
        --slave /usr/bin/gcc-ranlib gcc-ranlib /usr/bin/gcc-ranlib-12
# GCC 13 keeps its target-prefixed names such as x86_64-linux-gnu-g++. Python's
# sysconfig names them, and scikit-build-core uses them unless CC and CXX are set.
ENV CC=gcc CXX=g++
RUN set -e; for c in gcc g++ cc c++ "$CC" "$CXX"; do \
        v=$($c -dumpversion); \
        if [ "${v%%.*}" != 12 ]; then echo "error: $c is version $v, not 12" >&2; exit 1; fi; \
    done

RUN update-alternatives --install /usr/bin/clang clang /usr/bin/clang-${clang_tools_version} 100
RUN update-alternatives --install /usr/bin/clang++ clang++ /usr/bin/clang++-${clang_tools_version} 100
RUN update-alternatives --install /usr/bin/clang-format clang-format /usr/bin/clang-format-${clang_tools_version} 100
RUN update-alternatives --install /usr/bin/clang-tidy clang-tidy /usr/bin/clang-tidy-${clang_tools_version} 100


FROM base AS py-venv
ARG python_version
COPY dev-requirements.txt ./
RUN python$python_version -m venv /venv
# mypy cannot be installed on free-threaded Python 3.13. Its ast-serialize
# dependency ships no wheel for that interpreter, and building it from source
# fails because PyO3 supports free-threaded builds only from Python 3.14 on.
# Both packages need to be dropped, as installing mypy alone pulls in
# ast-serialize again. Linting runs on Python 3.12, so this venv does not need
# mypy.
RUN if [ "$python_version" = "3.13t" ]; then \
        grep -vE '^(mypy|ast-serialize)==' dev-requirements.txt > venv-requirements.txt; \
    else \
        cp dev-requirements.txt venv-requirements.txt; \
    fi
RUN . /venv/bin/activate && pip install --no-cache-dir -r venv-requirements.txt
# pyright uses the node on PATH. Without one, it installs the latest Node.js
# release on first run, and the build then depends on whatever release that is.
COPY --from=node /usr/local/bin/node /usr/local/bin/node
ENV MYPY_CACHE_DIR=/dev/null


FROM scratch AS configs
COPY .clang-tidy .clang-format dev-requirements.txt scripts/check-binaries.sh /

FROM hashicorp/terraform:1.17.3@sha256:6d6999dfef9c3b8c2e2b34bd13cd8c5f856b17565933d505c62add4893891a0f AS check-format
WORKDIR /xronos
# Need to rename the file because terraform fmt errors out for .hcl (without tftest)
COPY docker-bake.hcl docker-bake.tftest.hcl
RUN terraform fmt --check docker-bake.tftest.hcl
