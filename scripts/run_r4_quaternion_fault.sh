#!/usr/bin/env bash

set -Eeo pipefail

trap 'rc=$?; echo "FAILED_LINE=$LINENO EXIT_CODE=$rc COMMAND=$BASH_COMMAND"' ERR

cd "$(dirname "${BASH_SOURCE[0]}")/.."

source /opt/ros/jazzy/setup.bash
source ~/ai_lab_project003_colcon/install/local_setup.bash

PKG="ros2_ws/src/l3_perception_cpp"

TMP="$(mktemp -d)"

trap 'rm -rf -- "$TMP"' EXIT

mkdir -p "$TMP/pkg/src"

cp "$PKG/package.xml" "$TMP/pkg/"
cp "$PKG/CMakeLists.txt" "$TMP/pkg/"
cp "$PKG/src/coordinate_transformer_cpp.cpp" \
    "$TMP/pkg/src/"

cp "$PKG/src/transform_math.hpp" "$TMP/pkg/src/"

echo "=== BUILD ISOLATED QUATERNION MUTANT ==="

python3 -B - "$TMP/pkg/src/transform_math.hpp" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
source = path.read_text()

correct = "xyzw.w(), xyzw.x(), xyzw.y(), xyzw.z()"
wrong = "xyzw.x(), xyzw.y(), xyzw.z(), xyzw.w()"

assert source.count(correct) == 1

path.write_text(source.replace(correct, wrong, 1))

print("QUATERNION_ORDER_MUTATION_APPLIED")
PY

cmake \
    -S "$TMP/pkg" \
    -B "$TMP/build" \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

cmake --build "$TMP/build" --parallel 2

echo "MUTANT_COMPILE_PASS"

export ROS_DOMAIN_ID=81

python3 -B -u tests/test_r4_quaternion_fault_live.py \
    --mutant "$TMP/build/coordinate_transformer_cpp"

echo "=== REGRESSION: FULL C++ PIPELINE ==="

export ROS_DOMAIN_ID=82

python3 -B -u tests/test_r3_spatiotemporal_live.py \
    --transformer cpp

echo "T11_CPP_END_TO_END_PASS"
echo "EXP029_ALL_SCENARIOS_PASS"
