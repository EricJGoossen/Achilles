#!/usr/bin/env bash
# Copyright (c) 2026 Eric J. Goossen
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# The pan-tilt camera demo: the two-joint arm swinging under gravity,
# watched by a camera on a pan-tilt rig (examples/pan_tilt). Its own
# program, examples/pan_tilt/pan_tilt.cpp, builds as the pan_tilt target.
# It opens a window each for the camera's color image and its depth, either
# one flying the camera; close them to stop. Builds an optimized binary into
# build-release/. Extra arguments are passed through, e.g. --headless or
# --seconds 20.
# The build runs at most JOBS (default 6) compile jobs at once: an unbounded
# one can run the machine out of memory.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build-release"

cmake -S "$ROOT_DIR" -B "$BUILD_DIR" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD_DIR" --target pan_tilt -j"${JOBS:-6}"

exec "$BUILD_DIR/pan_tilt" \
    "$ROOT_DIR/examples/pan_tilt/pan_tilt.arow" \
    "$ROOT_DIR/examples/pan_tilt/sim_config.yaml" \
    "$@"
