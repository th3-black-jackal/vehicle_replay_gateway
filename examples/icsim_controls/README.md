# ICSim controls → Replay (live stream) → Gateway → ICSim cluster

The ICSim **controls** window is the CAN source. The **SignalReplay** subscribes
to the controls bus and streams each frame on to the **Gateway** as it arrives;
the Gateway forwards the cluster messages to the ICSim **instrument cluster**:

```
ICSim controls ─vcan0─► SignalReplay ─vcan1─► Gateway ─vcan2─► ICSim cluster
   0x244 speed,         can_live source        routes + checks;
   0x188 turn,          (stream in,            background traffic
   0x19B doors,          stream out)           dropped here
   background traffic
```

There are no files and no pipes in between. The replay's `can_live` source reads `vcan0`
directly (SocketCAN), forwards each frame the moment it arrives, and keeps running until
you stop it. The Gateway forwards only `0x244`, `0x188` and `0x19B` to the cluster bus,
after length and rate-limit checks. Everything else (ICSim's `canplayer` background
traffic) is dropped as `dropped_no_route`.

Each hop has its own bus, so you can watch each stage with `candump`, and the cluster
sees only what the Gateway forwards.

## Prerequisites (Linux)

* SocketCAN `vcan` module, `iproute2`, `can-utils` (ICSim controls uses `canplayer` for background traffic).
* ICSim built (`meson setup builddir && meson compile -C builddir` in the ICSim repository).
* This project built: `cmake -S . -B build && cmake --build build` gives `build/vehicle_sim`.

## Run

```bash
cd examples/icsim_controls
./run_icsim_controls.sh                    # creates vcan0/1/2, starts ICSim cluster + controls, replay + gateway
./run_icsim_controls.sh --no-background    # controls -X: only the controller's own frames on vcan0
ICSIM_DIR=/path/to/ICSim/builddir ./run_icsim_controls.sh
```

Drive with the controls window: arrow keys accelerate and work the turn signals; Left/Right
Shift plus A/B/X/Y lock and unlock doors. The cluster window follows. Stop with Ctrl+C; both
components write their reports:

* `icsim_controls_replay_report.json` (`"input_mode": "live_stream"`; its timing figures are
  forwarding latency) and `icsim_controls_replay_frames.csv` (one row per frame: receive time,
  send time, latency)
* `icsim_controls_gateway_report.json` and `icsim_controls_gateway_records.csv` (route decision,
  checks and latency per message)

By hand, in separate terminals:

```bash
sudo modprobe vcan
for b in vcan0 vcan1 vcan2; do sudo ip link add dev $b type vcan; sudo ip link set up $b; done
cd ~/ICSim/builddir && ./icsim vcan2                                         # cluster
cd ~/ICSim/builddir && ./controls vcan0                                      # controller
../../build/vehicle_sim --replay-config replay_icsim_controls.json \
                        --gateway-config gateway_icsim_controls_live.json    # in examples/icsim_controls
```

The order doesn't matter. The replay simply streams whatever appears on `vcan0` while it runs.

## Live stream source (`can_live`)

```json
{ "id": "icsim_controls", "format": "can_live",
  "options": { "binding": "socketcan", "channel": "vcan0", "decode_with_dbc": false } }
```

| option | meaning |
|---|---|
| `binding` | `socketcan` (Linux) or `loopback` (in-process bus, for tests and Windows) |
| `channel` | bus to subscribe to, e.g. `vcan0`; must differ from the replay's output channel |
| `decode_with_dbc` | `false`: raw frames pass through unchanged. `true`: each frame is decoded into signals, validated against the DBC (range, required signals), grouped and re-encoded. |
| `unknown_frames` | with decoding: `reject` (count + log, default) or `ignore` frames not in the DBC |
| `ids` | only these identifiers enter the session, e.g. `["0x244", "0x188", "0x19B"]` |
| `idle_timeout_s` | end the session after this long without traffic (default 0: run until stopped) |
| `queue_capacity` | input buffer; if the replay cannot keep up, drops are reported as rejected records |

Live sessions run at rate 1 and cannot be mixed with file sources. The validator rejects
both, as well as a source listening on the replay's own output bus.

## Measured (test suite, emulated ICSim controls)

`tests/live_stream_tests.cpp` drives the shipped configs (buses switched to the in-process
binding) with ICSim's `controls.c` frame encodings and timing, plus the unmodified Gateway:

* every frame the controls sent reached the replay and went on to the Gateway; all 268
  controller frames reached the cluster; all background frames were dropped at the Gateway;
* controls → cluster latency ≈ 0.1 ms median, < 0.5 ms p99, with or without background traffic
  (replay forwarding p99 ≈ 0.1–0.2 ms);
* the displayed speed, turn signal and door states followed the controller.

Not run against real ICSim or vcan here (the build sandbox has no SocketCAN). The SocketCAN
reader is the same pattern as the Gateway's interface; its missing-interface path is tested.

## Notes

* Start ICSim without `-s` (randomised IDs and positions) and with `-l 0` difficulty, otherwise
  adjust the Gateway routes. Higher difficulty randomises DLC up to 7, which the length checks allow.
* With background traffic the CSV logs grow by a few MB per minute (one row per frame). Drop
  `frame_log_path` / `record_path`, or add an `ids` filter, if you don't need them.
