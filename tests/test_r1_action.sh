#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source "$HOME/ai_lab_project003_colcon/install/local_setup.bash"

export ROS_DOMAIN_ID=70

PREFIX="$(ros2 pkg prefix l3_r1_cpp)"

SERVER="$PREFIX/lib/l3_r1_cpp/l3_action_server"
CLIENT="$PREFIX/lib/l3_r1_cpp/l3_action_client"

LOG_DIR="$(mktemp -d)"
PID=""

echo "LOG_DIR=$LOG_DIR"

stop_server() {
    if [ -n "$PID" ]; then
        kill "$PID" 2>/dev/null || true
        wait "$PID" 2>/dev/null || true
        PID=""
    fi
}

BG_CLIENT_PID=""

cleanup() {
    if [ -n "$BG_CLIENT_PID" ]; then
        kill "$BG_CLIENT_PID" 2>/dev/null || true
        wait "$BG_CLIENT_PID" 2>/dev/null || true
    fi
    stop_server
}

trap cleanup EXIT

expect_client() {
    local expected_rc="$1"
    local expected_text="$2"
    shift 2

    local rc=0
    local output

    output="$(timeout 30s "$CLIENT" "$@" 2>&1)" || rc=$?

    printf '%s\n' "$output"
    echo "CLIENT_EXIT_CODE=$rc"

    test "$rc" -eq "$expected_rc"

    grep -Fxq "$expected_text" <<< "$output"

    LAST_OUTPUT="$output"
}

echo "=== T04-A: ACTION UNAVAILABLE ==="

expect_client 4 "ACTION_UNAVAILABLE"

echo "PASS_T04_A"

echo "=== T04-B: GOAL REJECTION ==="

"$SERVER" > "$LOG_DIR/server.log" 2>&1 &
PID=$!

expect_client 3 "GOAL_REJECTED" \
    --ros-args -p steps:=0

kill -0 "$PID"

echo "PASS_T04_B"

echo "=== T04-C: NORMAL COMPLETION ==="

expect_client 0 "RESULT=SUCCEEDED" \
    --ros-args -p steps:=12

grep -Fxq "GOAL_ACCEPTED" <<< "$LAST_OUTPUT"
grep -Fxq "COMPLETED_STEPS=12" <<< "$LAST_OUTPUT"
grep -Eq '^FEEDBACK_STEP=[1-9][0-9]* PROGRESS=' \
    <<< "$LAST_OUTPUT"

kill -0 "$PID"

echo "PASS_T04_C"

echo "=== T04-D: COOPERATIVE CANCEL ==="

expect_client 6 "RESULT=CANCELED" \
    --ros-args \
    -p steps:=12 \
    -p cancel_after_step:=2

grep -Fxq "CANCEL_REQUESTED" <<< "$LAST_OUTPUT"
grep -Fxq "CANCEL_ACCEPTED" <<< "$LAST_OUTPUT"

COMPLETED="$(sed -n \
    's/^COMPLETED_STEPS=//p' <<< "$LAST_OUTPUT")"

test "$COMPLETED" -ge 2
test "$COMPLETED" -lt 12

echo "CANCELED_AFTER_STEPS=$COMPLETED"

kill -0 "$PID"

echo "PASS_T04_D"

stop_server

echo "=== T04-E: SERVER ABORT ==="

"$SERVER" --ros-args -p abort_at_step:=3 \
    > "$LOG_DIR/abort.log" 2>&1 &

PID=$!

expect_client 2 "RESULT=ABORTED" \
    --ros-args -p steps:=12

grep -Fxq "COMPLETED_STEPS=3" <<< "$LAST_OUTPUT"
grep -Fxq "MESSAGE=Simulated perception failure" \
    <<< "$LAST_OUTPUT"

kill -0 "$PID"

echo "PASS_T04_E"

stop_server

echo "=== SERVER LOGS ==="
cat "$LOG_DIR/server.log"
cat "$LOG_DIR/abort.log"

echo "=== T04-F: BUSY GOAL REJECTION ==="

"$SERVER" > "$LOG_DIR/busy.log" 2>&1 &
PID=$!

# Start a long task which requests cancellation at step 32.
timeout -k 2s 30s "$CLIENT" \
    --ros-args \
    -p steps:=40 \
    -p cancel_after_step:=32 \
    > "$LOG_DIR/first_client.log" 2>&1 &

BG_CLIENT_PID=$!

# Wait for actual task progress before sending another goal.
for i in {1..100}; do
    if grep -Fq "FEEDBACK_STEP=1 " \
        "$LOG_DIR/first_client.log"; then
        break
    fi

    kill -0 "$BG_CLIENT_PID"
    sleep 0.1
done

grep -Fq "FEEDBACK_STEP=1 " \
    "$LOG_DIR/first_client.log"

expect_client 3 "GOAL_REJECTED" \
    --ros-args -p steps:=4

grep -Fq "GOAL_REJECTED_BUSY" \
    "$LOG_DIR/busy.log"

kill -0 "$PID"

echo "PASS_T04_F"

echo "=== T04-G: RECOVERY AFTER CANCEL ==="

RC=0
wait "$BG_CLIENT_PID" || RC=$?
BG_CLIENT_PID=""

cat "$LOG_DIR/first_client.log"

echo "FIRST_CLIENT_EXIT_CODE=$RC"

test "$RC" -eq 6

grep -Fxq "RESULT=CANCELED" \
    "$LOG_DIR/first_client.log"

grep -Fq "TASK_TERMINAL=CANCELED" \
    "$LOG_DIR/busy.log"

# The same server must accept a new task.
expect_client 0 "RESULT=SUCCEEDED" \
    --ros-args -p steps:=4

grep -Fxq "COMPLETED_STEPS=4" \
    <<< "$LAST_OUTPUT"

kill -0 "$PID"

echo "PASS_T04_G"

stop_server

cat "$LOG_DIR/busy.log"

echo "T04_ALL_SCENARIOS_PASS"
