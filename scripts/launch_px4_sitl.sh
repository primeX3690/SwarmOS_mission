#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
DRONES="${DRONES:-4}"
PX4_MODEL="${PX4_MODEL:-x500}"
MAVSDK_ADDRESS="${MAVSDK_ADDRESS:-udpin://127.0.0.1:14540}"
SIMULATOR="$PX4_DIR/Tools/simulation/gz/sitl_multiple_run.sh"

if [[ ! "$DRONES" =~ ^[0-9]+$ ]] || (( DRONES < 1 || DRONES > 50 )); then
    echo "DRONES must be an integer from 1 to 50" >&2
    exit 2
fi
if [[ "$MAVSDK_ADDRESS" != udpin://127.0.0.1:* ]]; then
    echo "For safety, MAVSDK_ADDRESS must use local loopback UDP (udpin://127.0.0.1:PORT)" >&2
    exit 2
fi
if [[ ! -x "$SIMULATOR" ]]; then
    echo "PX4 Gazebo multi-vehicle runner not found: $SIMULATOR" >&2
    echo "Set PX4_DIR to a built PX4-Autopilot checkout." >&2
    exit 2
fi
if ! python3 -c 'import mavsdk' >/dev/null 2>&1; then
    echo "MAVSDK-Python is missing. Install it with: python3 -m pip install mavsdk" >&2
    exit 2
fi

export PYTHONPATH="$REPO_ROOT${PYTHONPATH:+:$PYTHONPATH}"
export SWARMOS_MAVSDK_ADDRESS="$MAVSDK_ADDRESS"
cd "$PX4_DIR"

setsid "$SIMULATOR" -m "$PX4_MODEL" -n "$DRONES" &
PX4_PID=$!
cleanup() {
    kill -TERM -- "-$PX4_PID" 2>/dev/null || true
    wait "$PX4_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "Started local PX4/Gazebo SITL: model=$PX4_MODEL vehicles=$DRONES"
echo "MAVSDK monitor address: $MAVSDK_ADDRESS"
echo "This bridge monitor is read-only; it does not arm or send flight commands."

python3 - <<'PY'
import os
import time

from hw.mavsdk_bridge import MavsdkBackend

backend = MavsdkBackend(address=os.environ['SWARMOS_MAVSDK_ADDRESS'])
backend.connect()
print('MAVSDK connected; telemetry (Ctrl+C to stop):')
try:
    while True:
        telemetry = backend.telemetry()
        print(
            f"mode={telemetry.mode} armed={telemetry.armed} in_air={telemetry.in_air} "
            f"gps_fix={telemetry.gps_fix} battery={telemetry.battery_pct:.1f}% "
            f"NED=({telemetry.n:.1f},{telemetry.e:.1f},{telemetry.d:.1f})",
            flush=True,
        )
        time.sleep(1.0)
except KeyboardInterrupt:
    pass
PY
