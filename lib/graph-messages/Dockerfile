# syntax=docker/dockerfile:1-labs@sha256:36366b12c1dffb228bb25e9feffb73707b93388f084f4927d2b7686dba29e76a

FROM scratch AS rust-src
WORKDIR /graph-messages
COPY --parents src xronos .
COPY build.rs Cargo.lock Cargo.toml CMakeLists.txt .
