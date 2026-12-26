# SPDX-License-Identifier: GPL-3.0-or-later
# The B210 open FPGA container image: synthesis (Yosys) and bitstream
# assembly (Project X-Ray).  `scripts/toolchain.sh image` (part of
# `just setup`) builds it with the build arguments scripts/env.sh holds;
# no argument has a default here, so the pins live in one place.
#
# Place and route is NOT in here: nextpnr is built on the host from pinned
# sources by scripts/toolchain.sh, together with the device database that
# scripts/assemble.sh mounts into this image at /opt/fpga/share/prjxray-db.
#
# One builder stage compiles both tools into /opt/fpga; the image is the same
# base with the run-time libraries only, no compiler and no sources.
#
# What is pinned: the base image by digest (a tag is mutable), Yosys and
# Project X-Ray by commit, the Python packages by version.  The Ubuntu
# packages come from the archive as it is on the day of the build, so two
# images built on different days need not be bit-identical; scripts/build.sh
# records the Yosys version with every bitstream.
ARG UBUNTU

# ---------------------------------------------------------------------------
FROM ${UBUNTU} AS build
ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS
ENV LANG=C.UTF-8 LC_ALL=C.UTF-8 FPGA_HOME=/opt/fpga
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build pkg-config git ca-certificates \
      bison flex gawk \
      python3 python3-dev python3-venv \
      libreadline-dev zlib1g-dev libffi-dev tcl-dev \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /src

# Yosys: the Verilog compiler.  Cloned by its release tag (its version string
# comes from there), then checked against the commit: a moved tag fails here.
ARG YOSYS_URL
ARG YOSYS_TAG
ARG YOSYS_REV
RUN git clone --depth 1 --branch "${YOSYS_TAG}" "${YOSYS_URL}" yosys \
 && cd yosys \
 && test "$(git rev-parse HEAD)" = "${YOSYS_REV}" \
 && git submodule update --init --recursive --depth 1 \
 && cmake -S . -B build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="${FPGA_HOME}" \
 && cmake --build build --parallel "${JOBS}" \
 && cmake --install build --strip \
 && rm -rf /src/yosys

# Project X-Ray: FASM -> frames -> .bit.  openXC7's fork: it carries the
# HP-bank (1.8 V) I/O handling the Kintex-7 flow needs, and from 658b304 on it
# no longer forces the OLOGIC bypass on a pad whose OLOGIC holds a register
# (which kept every ODDR output static).
ARG PRJXRAY_URL
ARG PRJXRAY_REV

# The network steps are retried: a dropped connection to the source host
# must not decide whether the image builds.
RUN retry() { for n in 1 2 3 4 5 6; do "$@" && return 0; sleep $((n * 15)); done; return 1; } \
 && git init prjxray \
 && cd prjxray \
 && git remote add origin "${PRJXRAY_URL}" \
 && retry git fetch --depth 1 origin "${PRJXRAY_REV}" \
 && git checkout --detach FETCH_HEAD \
 && retry git submodule update --init --depth 1 \
      third_party/abseil-cpp \
      third_party/gflags \
      third_party/googletest \
      third_party/yaml-cpp \
      third_party/sanitizers-cmake \
 && sed -i 's/add_compile_options(-Wall -Werror)/add_compile_options(-Wall)/' CMakeLists.txt \
 && cmake -S . -B build -G Ninja \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX="${FPGA_HOME}" \
      -DPRJXRAY_BUILD_TESTING=OFF \
 && cmake --build build --parallel "${JOBS}" \
 && cmake --install build

# pip retries by itself; a build dependency it fetches in a sub-process
# (cython, for fasm) does not inherit that, hence the outer retry as well.
ENV PIP_RETRIES=8 PIP_DEFAULT_TIMEOUT=60
RUN retry() { for n in 1 2 3 4 5 6; do "$@" && return 0; sleep $((n * 15)); done; return 1; } \
 && python3 -m venv "${FPGA_HOME}/venv" \
 && retry "${FPGA_HOME}/venv/bin/pip" install \
      pip==26.3 setuptools==84.2.1 wheel==0.48.0 \
 && retry "${FPGA_HOME}/venv/bin/pip" install \
      fasm==0.0.2.post88 \
      intervaltree==3.2.1 \
      numpy==2.5.5 \
      packaging==26.3 \
      pyjson5==2.0.1 \
      pyyaml==6.0.3 \
      simplejson==4.3.0 \
      sortedcontainers==2.4.0 \
      textx==4.4.0 \
 && cd /src/prjxray \
 && "${FPGA_HOME}/venv/bin/pip" install --no-deps . \
 && rm -rf /src/prjxray

# ---------------------------------------------------------------------------
FROM ${UBUNTU}
ARG DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8 LC_ALL=C.UTF-8
# What the tools load at run time: the interpreter behind the venv and the
# four shared libraries Yosys links against.
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      python3 libreadline8t64 libtcl8.6 libffi8 zlib1g \
 && rm -rf /var/lib/apt/lists/*

COPY --from=build /opt/fpga /opt/fpga

ENV FPGA_HOME=/opt/fpga
ENV PATH="/opt/fpga/venv/bin:/opt/fpga/bin:${PATH}"

RUN yosys -V \
 && fasm2frames --help > /dev/null \
 && test -x "$(command -v xc7frames2bit)" \
 && test -x "$(command -v bittool)"

WORKDIR /work
CMD ["/bin/bash"]
