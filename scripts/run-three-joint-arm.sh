#!/usr/bin/env bash
# Copyright (c) 2026 Eric J. Goossen
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# The three-joint arm: a revolute chain (shoulder -> elbow -> wrist)
# swinging under gravity (examples/three_joint_arm). It has no program of its
# own, so it runs in the viewer (examples/viewer), a window per sensor.
# Builds an optimized binary into build-release/. Extra arguments are passed
# through, e.g. --seconds 20 or --integrator rk4.
# The build runs at most JOBS (default 6) compile jobs at once: an unbounded
# one can run the machine out of memory.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build-release"

cmake -S "$ROOT_DIR" -B "$BUILD_DIR" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$BUILD_DIR" --target viewer -j"${JOBS:-6}"

exec "$BUILD_DIR/viewer" \
    "$ROOT_DIR/examples/three_joint_arm/three_joint_arm.arow" \
    "$ROOT_DIR/examples/three_joint_arm/sim_config.yaml" \
    "$@"
