#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source "$HOME/ai_lab_project003_colcon/install/local_setup.bash"

# 使用独立的 ROS Domain
export ROS_DOMAIN_ID=68

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="$ROOT/config/l3_talker_param.yaml"
NODE=/l3_talker_param
TOPIC=/l3/param_chatter

EXE="$(ros2 pkg prefix l3_r1_cpp)/lib/l3_r1_cpp/l3_talker_param"

LOG_DIR="$(mktemp -d)"
PID=""

stop_node() {
    if [ -n "$PID" ]; then
        kill "$PID" 2>/dev/null || true
        wait "$PID" 2>/dev/null || true
        PID=""
    fi
}

cleanup() {
    stop_node
    echo "LOG_DIR=$LOG_DIR"
}

trap cleanup EXIT

expect() {
    local expected="$1"
    shift

    local output
    output="$(timeout 8s "$@" 2>&1)"
    printf '%s\n' "$output"

    if ! grep -Fxq "$expected" <<< "$output"; then
        echo "ASSERTION_FAILED: $expected"
        exit 1
    fi
}

start_node() {
    "$EXE" --ros-args --params-file "$CONFIG" \
        > "$LOG_DIR/node.log" 2>&1 &
    PID=$!

    for i in {1..5}; do
        kill -0 "$PID"
        if timeout 5s ros2 param get "$NODE" message_text \
            > "$LOG_DIR/ready.log" 2>&1 &&
            grep -Fxq "String value is: YAML depth ready" \
                "$LOG_DIR/ready.log"; then
            return 0
        fi
        sleep 1
    done

    cat "$LOG_DIR/node.log"
    echo "NODE_START_FAILED"
    exit 1
}

echo "=== T02-A: YAML STARTUP ==="
start_node

expect "String value is: YAML depth ready" \
    ros2 param get "$NODE" message_text

expect "Boolean value is: True" \
    ros2 param get "$NODE" read_each_tick

expect "Boolean value is: True" \
    ros2 param get "$NODE" publish_enabled

expect "data: YAML depth ready" \
    ros2 topic echo "$TOPIC" --once

echo "PASS_T02_A"

echo "=== T02-B: RUNTIME VALIDATION ==="

expect "Set parameter successful" \
    ros2 param set "$NODE" message_text "Runtime depth ready"

expect "data: Runtime depth ready" \
    ros2 topic echo "$TOPIC" --once

RC=0
OUTPUT="$(timeout 8s ros2 param set "$NODE" message_text "" 2>&1)" || RC=$?

printf '%s\n' "$OUTPUT"
test "$RC" -eq 0 || test "$RC" -eq 1

grep -Fq "Setting parameter failed: message_text must be a non-empty string" \
    <<< "$OUTPUT"

expect "String value is: Runtime depth ready" \
    ros2 param get "$NODE" message_text

expect "data: Runtime depth ready" \
    ros2 topic echo "$TOPIC" --once

kill -0 "$PID"

echo "PASS_T02_B"

echo "=== T02-C: YAML RESTART ==="

stop_node
start_node

expect "String value is: YAML depth ready" \
    ros2 param get "$NODE" message_text

expect "data: YAML depth ready" \
    ros2 topic echo "$TOPIC" --once

echo "PASS_T02_C"

stop_node

echo "=== T02-D: INVALID STARTUP CONFIG ==="

cat > "$LOG_DIR/invalid.yaml" <<'YAML'
/l3_talker_param:
  ros__parameters:
    message_text: ""
    read_each_tick: true
    publish_enabled: true
YAML

RC=0
timeout 8s "$EXE" --ros-args \
    --params-file "$LOG_DIR/invalid.yaml" \
    > "$LOG_DIR/invalid.log" 2>&1 || RC=$?

cat "$LOG_DIR/invalid.log"
echo "INVALID_STARTUP_EXIT_CODE=$RC"

test "$RC" -eq 1

grep -Fq "message_text must not be empty" \
    "$LOG_DIR/invalid.log"

echo "PASS_T02_D"

echo "T02_ALL_SCENARIOS_PASS"
