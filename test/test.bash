#!/bin/bash
# Copyright 2026 Dewa Hansana
# SPDX-FileCopyrightText: 2026 Dewa Hansana
# SPDX-License-Identifier: BSD-3-Clause

set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
PKG_DIR=$(cd "$SCRIPT_DIR/.." && pwd)
WS_DIR=$(cd "$PKG_DIR/../.." && pwd)

set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
fi
set -u

LAUNCH_LOG=$(mktemp)
cleanup () {
    if [ -n "${LAUNCH_PID:-}" ]; then
        kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || kill -TERM "$LAUNCH_PID" 2>/dev/null || true
        for _ in 1 2 3 4 5 6; do
            if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
                break
            fi
            sleep 0.3
        done
        kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || kill -KILL "$LAUNCH_PID" 2>/dev/null || true
        wait "$LAUNCH_PID" 2>/dev/null || true
    fi
    rm -f "$LAUNCH_LOG"
}
trap cleanup EXIT

setsid ros2 launch cmd_vel_safety_guard safety_guard.launch.py     max_linear_vel:=0.5     max_angular_vel:=1.5     max_linear_accel:=5.0     max_angular_accel:=10.0     timeout_sec:=0.4     publish_rate_hz:=20.0 >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

python3 "$SCRIPT_DIR/integration_check.py"
echo "ALL_TESTS_PASSED"
