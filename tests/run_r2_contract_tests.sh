#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT"

source /opt/ros/jazzy/setup.bash

L2="${L2_ROOT:-$ROOT/../Project_002_RGBD_Object_Localizer}"

BASE="5f854126e171dbd9baaa1520577bee73c0f8c3c4"

git -C "$L2" cat-file -e "$BASE^{commit}"

SNAP="$(mktemp -d /tmp/ai_lab_r2_XXXXXX)"

trap 'rm -rf -- "$SNAP"' EXIT

git -C "$L2" archive --format=tar "$BASE" src |
    tar -xf - -C "$SNAP"

export PYTHONPATH="$ROOT/ros2_ws/src/l3_perception_py:$SNAP${PYTHONPATH:+:$PYTHONPATH}"

echo "LEVEL2_BASELINE_SHA=$BASE"

echo "=== EXP013 ==="

python3 -B tests/test_r2_image_contract.py

echo "=== EXP014 ==="

python3 -B tests/test_r2_rgbd_adapter.py

echo "R2_01_ALL_TESTS_PASS"
