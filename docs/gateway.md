# Gateway ECU component

Library `vsecsim_gateway` (namespace `vsecsim::gateway`), built on the replay
library's shared JSON / DBC / CAN-frame / LoopbackBus code.

## Architecture (matches `UML Model - Gateway Component`)

```
Source/VehicleNetworks --network_input--> RxPort
  ReceiveAdapter --received_frame--> FrameParser --valid_message--> SecurityChecks --> RoutingEngine
                                                                                        ^  route_rules (RoutingConfiguration)
  DiagnosticTester --> DiagnosticPort «delegate» DiagnosticRouter --diagnostic_request--+
  RoutingEngine --conversion_needed--> MessageTransformation --converted_message--> DestinationQueues
  DestinationQueues --transmit_message--> VirtualNetworkTransmitAdapter --> TxPort --network_output--> Destination ECUs
  EventAndRouteLogger <-- check_results, routing_decision, transmission_result
  DiagnosticRouter --diagnostic_response--> DiagnosticTester
```

| UML element | Code |
|---|---|
| RxPort / ReceiveAdapter | `GatewayAdapters.hpp` `ReceiveAdapter` (+ `Gateway::inject`) |
| FrameParser | `FrameParser.hpp` |
| SecurityChecks | `SecurityChecks.hpp` |
| RoutingConfiguration | `RoutingConfiguration.hpp` (`GatewayConfig`, `GatewayConfigParser`) |
| RoutingEngine | `RoutingEngine.hpp` |
| DiagnosticPort / DiagnosticRouter | `GatewayAdapters.hpp` `DiagnosticPortInterface`, `DiagnosticRouter.hpp` |
| MessageTransformation | `MessageTransformation.hpp` |
| DestinationQueues | `DestinationQueues.hpp` |
| VirtualNetworkTransmitAdapter / TxPort | `GatewayAdapters.hpp` (+ `Gateway::setTransmitObserver`) |
| EventAndRouteLogger | `EventAndRouteLogger.hpp` |
| Vehicle network interfaces | `NetworkInterface.hpp` (`loopback`, `virtual`, `socketcan` bindings) |
| Gateway (facade) | `Gateway.hpp` |

Threads: interface callbacks only stamp and enqueue (never block the sending
node); one processing thread runs parse → security → diagnostics/routing →
transformation; one transmit worker per destination interface.

## Network interfaces (GW-IF-01, SGW-SW-01/02)

| binding | networks | use |
|---|---|---|
| `loopback` | can, can_fd | in-process CAN bus shared with SignalReplay (`output.interface: loopback`) and simulated ECUs |
| `virtual` | can, can_fd, lin, flexray, ethernet | in-process segment carrying gateway messages |
| `socketcan` | can, can_fd | Linux `vcanN` / `canN`; non-`vcan` needs `allow_physical: true` (SRS NFR-9) |

`bitrate` (and `data_bitrate` for CAN FD) enables a bandwidth model: an
interface is busy while a frame is on the wire (CAN with stuffing allowance, CAN FD
two-phase, LIN header+response, FlexRay, Ethernet incl. preamble/IFG). That busy
state is what makes the DestinationQueues queue (SGW-SW-13). `capture_path`
writes a candump-style log of everything the interface sees. New bindings
(UDP, TAP, vendor adapters) register with `InterfaceBindingRegistry`.

Message identifiers: CAN arbitration ID, LIN frame ID (0..0x3F), FlexRay slot
(1..2047), Ethernet SOME/IP message ID (`service << 16 | method`).

## Configuration reference (`examples/gateway_config.json`)

Unknown fields are errors; every problem is reported with its field path and
the gateway does not start on an invalid configuration. Variants are separate
files (SGW-SW-16 / GW-CONF-01); the snapshot id (`gwcfg-…`) hashes the file and DBC.

| Section | Fields |
|---|---|
| root | `config_version` *(req)*, `variant`, `dbc.path` (needed for `message`/`signal` references) |
| `interfaces[]` | `id`, `network`, `binding`, `channel` *(req)*; `bitrate`, `data_bitrate`, `allow_physical`, `capture_path` |
| `routes[]` | `name`, `type` (`pdu` / `signal`), `source`, `destinations[]` *(req)*, `traffic_class` |
| `source` | `interface` + (`id` [+ `extended`] or DBC `message`); signal routes: `signal` (DBC name or explicit layout); `decapsulate: "someip"` for Ethernet sources |
| `destinations[]` | `interface`; `id`, `extended`, `length` (pad / truncate), `pad_byte`, `allow_truncate`, `frame_format` (`auto`/`classic`/`fd`), `bitrate_switch`, `encapsulation: "someip"` + `someip{client_id, interface_version, message_type}`; signal routes: `signal` layout, `scale`, `shift` |
| signal layout | `{ "message": "SPEED", "signal": "SPEED" }` or `{ "start_bit", "length", "byte_order", "signed", "factor", "offset", "min", "max" }` |
| `default_route` | `enabled`, `source_interfaces`, `destinations`, `traffic_class` |
| `security.rules[]` | `name`, `interface`, `ids` (empty = all), `checks[]` |
| checks | `length{min,max}`, `checksum{algorithm: sum8/xor8/crc8_sae_j1850, byte, from, to}`, `counter{byte, bits, max_step}`, `rate_limit{max_per_second, burst}`, `mac{key (hex ≥ 16 B), mac_byte, mac_length, freshness_byte}` |
| `diagnostics` | `tester_interface` (optional), `response_timeout_ms`, `traffic_class`, `targets[]{name, request_id, response_ids, interfaces, extended}` |
| `queues` | `order` (`fifo` / `priority`), `capacity`, `overflow` (`drop_newest` / `drop_oldest`), `max_retries`, `retry_delay_ms`, `ingress_capacity` |
| `traffic_classes` | `{ "<name>": { "max_latency_ms": x } }` (`default` = 100 ms unless overridden) |
| `log` | `record_path` (per-message CSV), `report_path` (JSON at stop), `keep_records` |

## Behaviour and decisions

* **Filtering (GW-FILT-01):** a message is dropped, with a logged reason, when it is
  structurally invalid, fails a security check, has no route (and no default route),
  cannot be converted, or overflows a destination queue. Nothing is forwarded implicitly.
* **No echo / no loops:** the gateway never hears its own transmissions, a route may
  not target its source interface, and the default route never sends back to the source.
* **PDU conversion:** `length` pads with `pad_byte`; truncation that would drop
  non-zero bytes is rejected unless `allow_truncate`. CAN FD destinations pad to the
  next valid FD length. FlexRay pads to an even length. SOME/IP adds a 16-byte header
  (message ID, length, client/session, protocol 1, interface version, type, return code).
* **Signal routes** decode the source signal, apply `dest = src * scale + shift`, and
  write it into a per-destination shadow message, so several routes compose one
  destination message; the whole message is sent on every update.
* **Security:** checks run in order and all are evaluated (state such as counters and
  rate buckets stays consistent); the first failure is the drop reason. The alive
  counter resynchronises on every message; the MAC freshness value advances only on
  a valid message (replays are rejected). The MAC covers 4-byte big-endian ID ||
  payload without the MAC bytes. Keys live in the config file — fine for a simulator,
  not for production key management.
* **Diagnostics:** requests from the tester interface or the in-process DiagnosticPort
  go to every interface of the target (functional addressing when > 1). Responses
  are routed back only while the session is open; each frame extends the timeout so
  ISO-TP multi-frame transfers pass through. Other responses are unsolicited → dropped.
* **Queues:** `priority` = lowest identifier first (CAN arbitration), FIFO among equal
  IDs; a message stays queued while its interface is busy and is re-arbitrated when it
  frees. Errors are retried `max_retries` times.
* **Latency (SGW-SW-17):** receive timestamp at the interface callback to transmit
  completion, per traffic class: mean, p99, max, violations, `limit_met`.

## Verified behaviour

* 23 gateway tests (one or more per SGW-SW requirement) incl. a full
  SignalReplay → Gateway run; ASan/UBSan and TSan clean; Clang/GCC warning-free.
* Example at 1×: control p99 ≈ 0.5 ms (limit 2 ms), body LIN p99 ≈ 6.5 ms
  (limit 15 ms, one LIN frame ≈ 6 ms at 19.2 kbit/s). At 2× the LIN segment is
  oversubscribed (two 6 ms frames every 10 ms); the queue grows and the report
  flags the body class as `EXCEEDED` – expected bus physics, shown by the monitor.
* Not run here: SocketCAN on a live `vcan` (no vcan module in the sandbox) and an MSVC build.
