# VSecSim — CAN Signal Replay Adapter + Gateway ECU

C++17 implementation of two components of the lightweight vehicle simulator
(`vehicle_hlo`: CAN Signal Replay Adapter --«flow»--> Gateway --«flow»--> ECUs):

* **CAN Signal Replay Adapter** (`vsecsim_can_replay`) – replays recorded CAN
  signal data (WASA JSON, candump logs, …) with DBC encoding, timestamp-faithful
  pacing, playback control and a session report.
* **Gateway ECU** (`vsecsim_gateway`) – connects CAN, CAN FD, LIN, FlexRay and
  automotive-Ethernet segments: validation, security checks, PDU- and
  signal-level routing, protocol conversion, destination queues, diagnostic
  routing, per-message logging and latency monitoring. See [`docs/gateway.md`](docs/gateway.md).
* **`vehicle_sim`** – runs both together: the replay's `output_can_frame` feeds
  the gateway's `RxPort` over a shared bus.

Common traits:

* No third-party dependencies (own JSON, DBC, SHA-256 code), CMake ≥ 3.20, Linux (GCC/Clang) and Windows (MSVC).
* Headless, no GPU; libraries + CLIs + test suites.
* Modular: input formats, CAN transports and gateway network bindings are plug-ins registered by name.

## Replay + Gateway in one run

```bash
cd examples
../build/vehicle_sim --replay-config replay_config.json --gateway-config gateway_config.json --diag-demo
```

```
SignalReplay ──output_can_frame──► bus "vbus0" ──network_input──► Gateway interface "replay_can" (RxPort)
Gateway TxPort ──network_output──► powertrain_can (CAN) · chassis_canfd (CAN FD) · body_lin (LIN) · backbone_eth (SOME/IP)
DiagnosticTester ──DiagnosticPort──► Gateway ──► engine ECU on powertrain_can ──► response back to the tester
```

The link is the bus: the replay's `output.interface`/`output.channel`
(`loopback:vbus0`, or `socketcan:vcan0`) must match a gateway interface with the
same binding and channel; `vehicle_sim` refuses to start otherwise. Result of the
example at 1×: 260 replayed frames received, 20 unrouted `EXT_STATUS` frames
dropped by the filter, 642 copies transmitted on four networks, every latency
class within its limit, diagnostic round trip answered. Reports:
`replay_report.json`, `gateway_report.json`, `gateway_records.csv`, bus captures.

## With ICSim (instrument cluster)

`examples/icsim/` drives [ICSim](https://github.com/zombieCraig/ICSim) through the
gateway: replay → `vcan0` → Gateway → `vcan1` → ICSim (speedometer, turn signals,
door locks), plus a variant where ICSim's `controls` sit on their own bus behind
the gateway. Start with `examples/icsim/run_icsim_demo.sh`; see
[`examples/icsim/README.md`](examples/icsim/README.md). `build/icsim_monitor vcan1`
shows the same cluster state as text.

**Live stream from ICSim controls:** `examples/icsim_controls/` makes the ICSim controls window
the source. The replay reads the controls bus as a live stream (`can_live` source) and streams
every frame on to the Gateway as it arrives: controls → `vcan0` → SignalReplay → `vcan1` →
Gateway → `vcan2` → ICSim cluster. Start with `examples/icsim_controls/run_icsim_controls.sh`; see
[`examples/icsim_controls/README.md`](examples/icsim_controls/README.md).

## Replay input: files or a live stream

| Input | Source format | Behaviour |
|---|---|---|
| Recorded data | `wasa_json`, `candump_log` | replayed on the recorded timeline (rate, gap policy, multi-source alignment); ends at end of file |
| Live CAN stream | `can_live` (`binding`: `socketcan` / `loopback`, `channel`) | subscribes to a bus; each frame is streamed to the Gateway on arrival, raw or DBC-decoded (validated, grouped, re-encoded); runs until stopped or `idle_timeout_s` |

Either way the replay streams frames to the Gateway frame by frame over a CAN bus (`loopback`
in-process, or SocketCAN `vcan`/`can`). For live input the report's timing figures are
forwarding latency (send time minus bus receive time).

# CAN Signal Replay Adapter

## Architecture (matches `UML Model - CAN Signal Replay Adapter Component`)

```
ConfigurationFile ──► ConfigurationModule ─[ConfigurationParserValidator]─► IReplayConfiguration
                                                                    (immutable snapshot, id cfg-xxxxxxxx)
                                 ┌──────────────────────── SignalReplay ─────────────────────────┐
CANSource ──sourceData──► SourceAdapters ──signal_event──► SignalNormalizerAndGrouper            │
                          (wasa_json, candump_log, …)        │ «delegate» configuration_settings │
                                                       grouped_signal_values                     │
                                                             ▼                                   │
                                          DBCSignalToCANFrameEncoder  «delegate» dbc_selection   │
                                                             ▼                                   │
                                          ReplayScheduler             «delegate» rate_limit_timing│
                                                             │ scheduled_frames                  │
                                                             ▼                                   │
                                          CANOutputAdapter  «delegate» interface_failure_policy  │
                                 └───────────────────────────┬─────────────────────────────────┘
                                                  output_can_frame
                                                             ▼
                                         ICanTransport: loopback │ socketcan │ candump_file │ …
                                                             ▼
                                                          Gateway
```

| UML element | Code |
|---|---|
| ConfigurationModule / ConfigurationParserValidator / IReplayConfiguration | `ConfigurationModule.hpp`, `ReplayConfig.hpp` |
| SourceAdapters | `SourceAdapters.hpp` (`ISourceAdapter`, `SourceAdapterRegistry`, `WasaJsonAdapter`, `CandumpLogAdapter`, `SourceMerger`) |
| SignalNormalizerAndGrouper | `SignalNormalizerAndGrouper.hpp` |
| DBCSignalToCANFrameEncoder | `DbcSignalToCanFrameEncoder.hpp`, `Dbc.hpp` |
| ReplayScheduler | `ReplayScheduler.hpp` |
| CANOutputAdapter / output_can_frame | `CanOutputAdapter.hpp`, `CanTransport.hpp` |
| SignalReplay (component facade) | `SignalReplay.hpp` |

Threading: a producer thread runs adapters → validation/grouping → encoding and
feeds a **bounded blocking queue** (back-pressure, never drops records); the
scheduler thread paces frames (`cv.wait_until` + short final busy-wait) and
transmits them. Control calls (`pause/resume/stop`) are thread-safe.

## Build & test (both components)

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --output-on-failure        # 46 replay + 23 gateway tests, CLI validations
```

Windows (Developer prompt): `cmake -S . -B build -G "Visual Studio 17 2022"` then
`cmake --build build --config Release`. SocketCAN is Linux-only; on Windows use
`loopback` (in-process bus) or `candump_file` (SRS IF-4 day-one path).

Verified here: GCC 13 and Clang 18 (no warnings with `-Wall -Wextra -Wpedantic -Wshadow`),
AddressSanitizer + UBSan and ThreadSanitizer clean (both suites and `vehicle_sim`). Input stage measured at
~550 000 records/s (requirement: > 700/s); real-time replay p99 deviation ≈ 20 µs
on the loopback/test transport. **Not verified here:** live transmission on a real
`vcan0`/`can0` (the sandbox has no vcan module); the SocketCAN backends of both
components compile and their failure paths are tested. Run `examples/replay_config.json` with
`--interface socketcan --channel vcan0` on a Linux host to check it.

## Run

```bash
./build/can_signal_replay --list
./build/can_signal_replay --config examples/replay_config.json --validate-only
./build/can_signal_replay --config examples/replay_config.json --rate 2 --interactive   # p / r / s / ?
# Linux, real virtual CAN:
sudo ip link add dev vcan0 type vcan && sudo ip link set vcan0 up
./build/can_signal_replay --config examples/replay_config.json --interface socketcan --channel vcan0
candump vcan0        # in another terminal
```

Exit codes: 0 completed/stopped, 1 failed, 2 usage, 3 invalid configuration (replay not started), 4 start failure.

## Library use

```cpp
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/SignalReplay.hpp"
using namespace vsecsim::replay;

ConfigurationModule cfg;
auto res = cfg.load("replay_config.json");
if (!res.ok()) { std::cerr << res.describeIssues(); return; }   // CFG-SW-02: never start on invalid config

// Simulated Gateway ECU listens on the in-process bus named in output.channel.
auto bus = LoopbackBus::channel("vbus0");
bus->subscribe([&](const CanFrame& f) { gateway.onCanFrame(f); });

SignalReplay replay(cfg);          // takes an immutable snapshot (CFG-SW-10)
replay.start();
replay.pause(); replay.resume();   // SR-SW-07
replay.wait();
auto report = replay.report();     // counters, timing stats, issues, resolved config
```

Extending without touching the core:

* **New input format** – implement `ISourceAdapter`, then
  `SourceAdapterRegistry::instance().registerFormat("my_fmt", {...})`.
* **New CAN interface / bridge (TUN/TAP, PEAK, Kvaser, SLCAN, …)** – implement
  `ICanTransport` and `CanTransportRegistry::instance().registerTransport(...)`
  with its `TransportCapabilities` (FD support, bitrates, virtual/physical); the
  configuration validator uses them automatically (CFG-SW-08).

## Configuration reference

See `examples/replay_config.json`. Unknown fields are errors (typos fail fast).
Relative paths are resolved against the configuration file's directory.

| Section | Field | Meaning |
|---|---|---|
| — | `config_version` *(req)*, `session_name` | recorded in the report |
| `sources[]` | `id`, `format`, `path` *(req for files)* | `format`: `wasa_json`, `candump_log`, `can_live` (live stream, no `path`), or a registered plug-in |
| | `timestamp.unit` | `s` (default), `ms`, `us`, `ns` |
| | `timestamp.offset_s` | shifts this source (applied after start alignment) |
| | `options` | `wasa_json`: `timestamp_field`, `frame_id_field`, `message_field`, `signal_field`, `value_field`, `event_key_field`; `candump_log`: `channel` (filter), `decode_with_dbc` (decode → re-encode instead of raw pass-through); `can_live`: `binding`, `channel` *(req)*, `decode_with_dbc`, `unknown_frames`, `ids`, `idle_timeout_s`, `queue_capacity` (see `examples/icsim_controls/README.md`) |
| `dbc` | `path` *(req)* | must load before replay starts |
| `grouping` | `mode` *(req)* | `timestamp_window` (key: source + message + window) or `event_key` (source + message + event key) |
| | `window_ms` | max spread of one group (0 = identical timestamps) |
| | `deadline_ms` | `event_key` only: close an open group after this long |
| | `incomplete_policy` *(req)* | `reject`, `default_value`, `last_known` |
| | `defaults` | `{"MESSAGE.SIGNAL": value}` – explicit fallbacks, checked against the DBC range |
| `replay` | `rate`, `min_rate`, `max_rate` *(req)* | rate must lie in [min, max]; source timestamps define 1× |
| | `alignment` | `start_aligned` (default; each source starts at t=0) or `absolute` |
| | `long_gap.policy` / `max_gap_ms` | `preserve` or `clamp` idle gaps |
| | `spin_us`, `queue_capacity` | scheduler precision window / pipeline buffer |
| `timing` | `max_deviation_ms`, `action` *(req)* | `report`, `pause`, `stop` |
| `output` | `interface`, `channel`, `bitrate`, `mode` *(req)* | `mode`: `can` / `can_fd` |
| | `data_bitrate`, `fd_frames`, `bitrate_switch` | CAN FD only; `fd_frames`: `auto` (FD only when > 8 bytes) or `all` |
| | `allow_physical` | SocketCAN on a non-`vcan` interface requires `true` (SRS NFR-9) |
| `transmit_failure` | `send_timeout_ms`, `max_retries`, `on_exhausted` *(req)*, `retry_delay_ms` | `on_exhausted`: `continue` / `stop` |
| `report` | `path`, `frame_log_path`, `max_issues` | JSON session report / per-frame CSV |

### Behavioural notes / decisions

* **Values are never invented** (CAN-RA-CFG-04): missing signals are filled only from a
  last-known value of the *same source* or an explicit `defaults` entry; otherwise the
  group is rejected and logged. Filled signals are counted (`groups_completed_by_policy`).
* A group closes as soon as it holds every required signal (multiplexer-aware), when its
  window/deadline passes, when a duplicate signal or new event key arrives, or at end of input.
  Groups are released in start order, so frame order follows source order.
* Out-of-order timestamps inside one source keep source order and are sent immediately.
* Raw candump frames bypass DBC encoding but are still checked against the output mode
  (e.g. a 64-byte FD frame is rejected on a classic CAN output).
* SocketCAN bitrate is set with `ip link` by the system; the configured bitrate is validated
  (standard rates) and recorded but not applied from user space.
* Reports from virtual interfaces carry a note that they are functional-integration evidence
  only, not physical arbitration/bus-load evidence (CAN-RA-SYS-15).

## Requirements traceability

See [`docs/traceability.md`](docs/traceability.md) (replay and gateway requirements).
