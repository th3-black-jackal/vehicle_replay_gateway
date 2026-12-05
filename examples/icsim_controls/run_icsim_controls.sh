#!/usr/bin/env bash
# ICSim controls -> SignalReplay (live stream) -> Gateway -> ICSim instrument cluster.
#
#   ICSim controls --vcan0--> SignalReplay (can_live source) --vcan1--> Gateway --vcan2--> ICSim cluster
#
# The replay subscribes to vcan0 and streams every frame to the Gateway as it
# arrives; the Gateway forwards the cluster messages to vcan2.
#
# Usage: ./run_icsim_controls.sh [--no-background] [--no-gui]
#   --no-background  start ICSim controls with -X (no canplayer background traffic on vcan0)
#   --no-gui         do not start ICSim windows (run your own: controls on vcan0, icsim on vcan2)
# Environment:
#   ICSIM_DIR    directory holding the built icsim / controls binaries and data/ (default: ~/ICSim/builddir)
#   VSECSIM_BIN  directory holding vehicle_sim (default: ../../build)
# Stop with Ctrl+C: the replay session ends and both reports are written.
set -euo pipefail
cd "$(dirname "$0")"

ICSIM_DIR="${ICSIM_DIR:-$HOME/ICSim/}"
VSECSIM_BIN="${VSECSIM_BIN:-../../build}"
CONTROLS_ARGS=()
START_GUI=1
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-background) CONTROLS_ARGS+=(-X) ;;
    --no-gui) START_GUI=0 ;;
    -h|--help) sed -n 2,16p "$0"; exit 0 ;;
    *) echo "unknown option $1"; exit 2 ;;
  esac
  shift
done

[[ -x "$VSECSIM_BIN/vehicle_sim" ]] || { echo "vehicle_sim not found in $VSECSIM_BIN (build the project or set VSECSIM_BIN)"; exit 1; }
if [[ $START_GUI == 1 ]]; then
  for bin in icsim controls; do
    [[ -x "$ICSIM_DIR/$bin" ]] || { echo "$bin not found in $ICSIM_DIR (set ICSIM_DIR, or use --no-gui)"; exit 1; }
  done
fi

# 1. Three virtual CAN buses: controls (vcan0), replay output / gateway input (vcan1), cluster (vcan2)
if ! lsmod 2>/dev/null | grep -q '^vcan'; then sudo modprobe can && sudo modprobe vcan; fi
for bus in vcan0 vcan1 vcan2; do
  ip link show "$bus" >/dev/null 2>&1 || sudo ip link add dev "$bus" type vcan
  sudo ip link set up "$bus"
done

PIDS=()
cleanup() { for p in "${PIDS[@]:-}"; do [[ -n "$p" ]] && kill "$p" 2>/dev/null || true; done; }
trap cleanup EXIT

# 2. ICSim cluster on the gateway's output bus, controls on the input bus
#    (ICSim loads its art from ./data, so run it from its directory)
if [[ $START_GUI == 1 ]]; then
  ( cd "$ICSIM_DIR" && exec ./icsim vcan2 ) & PIDS+=($!)
  ( cd "$ICSIM_DIR" && exec ./controls ${CONTROLS_ARGS[@]+"${CONTROLS_ARGS[@]}"} vcan0 ) & PIDS+=($!)
  sleep 1
fi

echo "Watch each hop: candump vcan0 (controls) | candump vcan1 (replay stream) | candump vcan2 (gateway -> cluster)"
echo "or: $VSECSIM_BIN/icsim_monitor vcan2"
# 3. Replay (live stream) + Gateway; runs until Ctrl+C
"$VSECSIM_BIN/vehicle_sim" --replay-config replay_icsim_controls.json --gateway-config gateway_icsim_controls_live.json || true
echo "Reports: icsim_controls_replay_report.json, icsim_controls_replay_frames.csv,"
echo "         icsim_controls_gateway_report.json, icsim_controls_gateway_records.csv"
