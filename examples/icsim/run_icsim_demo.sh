#!/usr/bin/env bash
# Runs the CAN Signal Replay + Gateway against ICSim (github.com/zombieCraig/ICSim).
#
#   replay (vcan0) --> Gateway --> vcan1 --> ICSim instrument cluster
#   [--with-controls]  ICSim controls (vcan2) --> Gateway --> vcan1   (turn signals, doors)
#
# Usage: ./run_icsim_demo.sh [--with-controls] [--rate X] [--no-icsim]
# Environment:
#   ICSIM_DIR   directory holding the built icsim / controls binaries (default: ~/ICSim/builddir)
#   VSECSIM_BIN directory holding vehicle_sim / icsim_monitor (default: ../../build)
set -euo pipefail
cd "$(dirname "$0")"

ICSIM_DIR="${ICSIM_DIR:-$HOME/ICSim/builddir}"
VSECSIM_BIN="${VSECSIM_BIN:-../../build}"
WITH_CONTROLS=0
START_ICSIM=1
RATE=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --with-controls) WITH_CONTROLS=1 ;;
    --no-icsim) START_ICSIM=0 ;;
    --rate) RATE="$2"; shift ;;
    -h|--help) sed -n 2,12p "$0"; exit 0 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
  shift
done

[[ -x "$VSECSIM_BIN/vehicle_sim" ]] || { echo "vehicle_sim not found in $VSECSIM_BIN (build the project or set VSECSIM_BIN)"; exit 1; }

# 1. Virtual CAN buses (needs root once; harmless if they exist)
BUSES=(vcan0 vcan1)
[[ $WITH_CONTROLS == 1 ]] && BUSES+=(vcan2)
if ! lsmod 2>/dev/null | grep -q '^vcan'; then sudo modprobe can && sudo modprobe vcan; fi
for bus in "${BUSES[@]}"; do
  ip link show "$bus" >/dev/null 2>&1 || sudo ip link add dev "$bus" type vcan
  sudo ip link set up "$bus"
done

# 2. ICSim cluster on the gateway's cluster bus (and the controls on their own bus)
PIDS=()
cleanup() { for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill "$p" 2>/dev/null || true; done; }
trap cleanup EXIT
if [[ $START_ICSIM == 1 ]]; then
  [[ -x "$ICSIM_DIR/icsim" ]] || { echo "icsim not found in $ICSIM_DIR (set ICSIM_DIR, or use --no-icsim)"; exit 1; }
  ( cd "$ICSIM_DIR" && ./icsim vcan1 ) & PIDS+=($!)   # ICSim loads its art relative to its directory
  if [[ $WITH_CONTROLS == 1 ]]; then
    ( cd "$ICSIM_DIR" && ./controls vcan2 ) & PIDS+=($!)
  fi
  sleep 1
fi

# 3. Gateway + replay
GW_CFG=gateway_icsim.json
[[ $WITH_CONTROLS == 1 ]] && GW_CFG=gateway_icsim_controls.json
echo "Tip: watch the buses with 'candump vcan0' / 'candump vcan1', or '$VSECSIM_BIN/icsim_monitor vcan1'"
"$VSECSIM_BIN/vehicle_sim" --replay-config replay_icsim.json --gateway-config "$GW_CFG" --rate "$RATE"
echo "Reports: icsim_replay_report.json, icsim_gateway_report.json, icsim_gateway_records.csv"
if [[ $START_ICSIM == 1 ]]; then
  echo "ICSim keeps showing the final state; press Enter to close it."
  read -r _ || true
fi
