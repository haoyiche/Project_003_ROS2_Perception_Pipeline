#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source "$HOME/ai_lab_project003_colcon/install/local_setup.bash"

export ROS_DOMAIN_ID=69

PREFIX="$(ros2 pkg prefix l3_r1_cpp)"

SERVER="$PREFIX/lib/l3_r1_cpp/l3_service_server"
CLIENT="$PREFIX/lib/l3_r1_cpp/l3_service_client"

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

trap stop_server EXIT

expect_client() {
    local expected_rc="$1"
    local expected_text="$2"
    shift 2
    local rc=0
    local output

    output="$(timeout 15s "$CLIENT" "$@" 2>&1)" || rc=$?

    printf '%s\n' "$output"
    echo "CLIENT_EXIT_CODE=$rc"

    test "$rc" -eq "$expected_rc"
    grep -Fxq "$expected_text" <<< "$output"

    LAST_OUTPUT="$output"
}

echo "=== T03-A: SERVICE UNAVAILABLE ==="

expect_client 3 "SERVICE_UNAVAILABLE"

echo "PASS_T03_A"

echo "=== T03-B: NORMAL REQUEST ==="

"$SERVER" > "$LOG_DIR/server.log" 2>&1 &
PID=$!

expect_client 0 "BUSINESS_SUCCESS=true"

grep -Fxq "COMMUNICATION_OK" <<< "$LAST_OUTPUT"
grep -Fxq "MESSAGE=Perception ready" <<< "$LAST_OUTPUT"

kill -0 "$PID"

echo "PASS_T03_B"

echo "=== T03-C: BUSINESS REJECTION ==="

OUTPUT="$(timeout 8s ros2 param set \
    /l3_service_server perception_ready false 2>&1)"

printf '%s\n' "$OUTPUT"
grep -Fxq "Set parameter successful" <<< "$OUTPUT"

expect_client 2 "BUSINESS_SUCCESS=false"

grep -Fxq "COMMUNICATION_OK" <<< "$LAST_OUTPUT"
grep -Fxq "MESSAGE=Perception not ready" <<< "$LAST_OUTPUT"

kill -0 "$PID"

echo "PASS_T03_C"

stop_server

echo "=== T03-D: RESPONSE TIMEOUT ==="

"$SERVER" --ros-args -p test_delay_ms:=4000 \
    > "$LOG_DIR/delayed.log" 2>&1 &

PID=$!

expect_client 4 "RESPONSE_TIMEOUT" \
    --ros-args -p response_timeout_ms:=2000

# Check whether the server still completes its callback.
for i in {1..16}; do
    if grep -Fq "RESPONSE_PREPARED" "$LOG_DIR/delayed.log"; then
        break
    fi
    sleep 0.5
done

cat "$LOG_DIR/delayed.log"

grep -Fq "REQUEST_RECEIVED" "$LOG_DIR/delayed.log"
grep -Fq "RESPONSE_PREPARED" "$LOG_DIR/delayed.log"

kill -0 "$PID"

echo "PASS_T03_D"

stop_server

echo "=== T03-E: EXTENDED RESPONSE TIMEOUT ==="

"$SERVER" --ros-args -p test_delay_ms:=4000 \
    > "$LOG_DIR/extended.log" 2>&1 &

PID=$!

expect_client 0 "BUSINESS_SUCCESS=true" \
    --ros-args -p response_timeout_ms:=5000

grep -Fxq "COMMUNICATION_OK" <<< "$LAST_OUTPUT"
grep -Fxq "MESSAGE=Perception ready" <<< "$LAST_OUTPUT"

kill -0 "$PID"

cat "$LOG_DIR/extended.log"

echo "=== EXP011: SERVER PROCESSING TIME ==="

python3 - "$LOG_DIR/delayed.log" "$LOG_DIR/extended.log" <<'PYTIME'
from pathlib import Path
from decimal import Decimal
import re
import sys

def duration(filename):
    text = Path(filename).read_text()

    def timestamp(marker):
        pattern = (
            r"\[(\d+\.\d+)\]"
            r"[^\n]*" + marker
        )
        match = re.search(pattern, text)

        if not match:
            raise SystemExit(
                f"TIMESTAMP_NOT_FOUND: {marker}"
            )

        return Decimal(match.group(1))

    return (
        timestamp("RESPONSE_PREPARED")
        - timestamp("REQUEST_RECEIVED")
    )

a = duration(sys.argv[1])
b = duration(sys.argv[2])
delta = abs(a - b)

print(f"SERVER_2000MS_DURATION={a:.6f}s")
print(f"SERVER_5000MS_DURATION={b:.6f}s")
print(f"SERVER_DURATION_DIFFERENCE={delta:.6f}s")

# Learning experiment tolerance, not a real-time SLA
if not (
    Decimal("3.9") <= a <= Decimal("4.5")
    and Decimal("3.9") <= b <= Decimal("4.5")
    and delta <= Decimal("0.5")
):
    raise SystemExit("TIMING_COMPARISON_FAILED")

print("SERVER_DURATION_COMPARISON_PASS")
PYTIME

echo "PASS_T03_E"

stop_server

echo "=== T03-F: INVALID CLIENT CONFIG ==="

RC=0

OUTPUT="$(timeout 8s "$CLIENT" \
    --ros-args -p response_timeout_ms:=0 \
    2>&1)" || RC=$?

printf '%s\n' "$OUTPUT"
echo "CLIENT_EXIT_CODE=$RC"

test "$RC" -eq 1

grep -Fq "Invalid response_timeout_ms" <<< "$OUTPUT"

echo "PASS_T03_F"

echo "EXP011_ALL_PREDICTIONS_VERIFIED"

echo "T03_ALL_SCENARIOS_PASS"
