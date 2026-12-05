# Gateway ECU — Requirements Traceability

Implementation: `src/gateway/`, `include/vsecsim/gateway/` (C++17), integration app `apps/vehicle_sim.cpp`.
Tests: `tests/gateway_tests.cpp` (23 tests, `ctest`), plus ctest `vehicle_sim_validate_example`.
Design notes: `docs/gateway.md`.

## Gateway software requirements

| Requirement | Implementation | Verification (test) |
|---|---|---|
| SGW-SW-01 Interfaces with unique id and network type | `InterfaceSettings`, `INetworkInterface`, `InterfaceBindingRegistry` (`loopback`, `virtual`, `socketcan`); unique-id validation | `sgw_sw_05_example_gateway_config_is_valid`, `sgw_sw_05_invalid_configuration_reports_each_field` |
| SGW-SW-02 Accept messages via the source network's interface | `ReceiveAdapter` (RxPort) per interface, non-blocking ingress queue | `sgw_sw_02_06_pdu_forwarding_without_echo`, `integration_signal_replay_feeds_gateway_end_to_end` |
| SGW-SW-03 Message representation | `GatewayMessage` (source interface, network type, id, payload, length, rx timestamp, seq) | all routing tests; records in `sgw_sw_14_route_records_and_csv` |
| SGW-SW-04 Structural validation before routing | `FrameParser::validate` (per CAN, CAN FD, LIN, FlexRay, Ethernet) | `sgw_sw_04_structural_validation_per_network`, `sgw_sw_04_11_invalid_frames_dropped_with_reason` |
| SGW-SW-05 Routing configuration (interface + id/signal → destinations) | `GatewayConfigParser`, `Route`, `RoutingEngine` index | `sgw_sw_05_*`, `sgw_sw_08_*` |
| SGW-SW-06 PDU-level forwarding | `MessageTransformation::convertPdu` | `sgw_sw_02_06_pdu_forwarding_without_echo` |
| SGW-SW-07 Signal-level routing | signal routes: decode source signal, map, encode into destination shadow message | `sgw_sw_07_signal_routes_compose_destination_message` |
| SGW-SW-08 One-to-many | multiple destinations per route, multiple routes per message, functional diagnostics | `sgw_sw_08_gw_route_05_one_to_many_with_id_remap`, `sgw_sw_15_diagnostic_request_response_through_tester_interface` |
| SGW-SW-09 Conversion between network formats | id remap, CAN→CAN FD (pad, BRS), →LIN, →FlexRay (even pad), SOME/IP encapsulate / decapsulate, guarded truncation | `sgw_sw_09_conversion_can_to_canfd_ethernet_lin_flexray`, `sgw_sw_09_someip_decapsulation_ethernet_to_can` |
| SGW-SW-10 Discard without route unless default route | `RoutingEngine::decide`, `default_route` | `sgw_sw_10_gw_filt_01_no_route_dropped_default_route_forwards` |
| SGW-SW-11 Discard on failed validation / security, record reason | `Gateway::process` drop paths → `EventAndRouteLogger` | `sgw_sw_04_11_*`, `sgw_sw_12_*` |
| SGW-SW-12 Configurable security checks | `SecurityChecks`: length, checksum (sum8/xor8/CRC-8 J1850), alive counter, rate limit, truncated HMAC-SHA256 MAC + freshness | `sgw_sw_12_checksum_counter_and_length_checks`, `sgw_sw_12_rate_limit_blocks_flooding`, `sgw_sw_12_mac_and_freshness_secoc_style`, `sha256_and_hmac_known_answers` |
| SGW-SW-13 Queue when destination busy; configured order | `DestinationQueues` (per interface, fifo / priority, overflow policy, retries), bandwidth model in `InterfaceBase` | `sgw_sw_13_queues_while_busy_and_transmits_in_priority_order`, `sgw_sw_13_queue_overflow_policy_logged` |
| SGW-SW-14 Record rx time, decision, checks, conversion, destination, tx time, result | `RouteRecord`, CSV log, JSON report | `sgw_sw_14_route_records_and_csv` |
| SGW-SW-15 Diagnostic request routing and reverse response | `DiagnosticRouter` (sessions, timeout, unsolicited drop), `DiagnosticPortInterface`, tester interface | `sgw_sw_15_diagnostic_request_response_through_tester_interface`, `sgw_sw_15_unsolicited_and_late_responses_dropped`; `vehicle_sim --diag-demo` |
| SGW-SW-16 Variant configuration without software change | JSON variants, `variant` + snapshot id | `sgw_sw_16_gw_conf_01_variants_change_routing_without_code_change` |
| SGW-SW-17 Latency measurement vs per-class limits | `traffic_classes`, latency stats per class (mean, p99, max, violations, `limit_met`) | `sgw_sw_17_latency_per_traffic_class_against_limits` |

## Gateway system requirements coverage

| System requirement | Covered by |
|---|---|
| GW-ARCH-01 Connect assigned segments | configured `interfaces`; example connects replay CAN, powertrain CAN, chassis CAN FD, body LIN, Ethernet backbone, diagnostic CAN |
| GW-IF-01 Interface per network technology | CAN, CAN FD, LIN, FlexRay, Ethernet network types; bindings plug-in registry (`gw_if_01_socketcan_interface_missing_fails_start`) |
| GW-IO-01 Receive and hand to routing | SGW-SW-02 |
| GW-IO-02 Transmit in destination format | SGW-SW-09, `VirtualNetworkTransmitAdapter` |
| GW-ROUTE-01 Routing definition decides forwarding | SGW-SW-05/10 |
| GW-ROUTE-02 PDU-level forwarding | SGW-SW-06 |
| GW-ROUTE-03 Signal-level routing | SGW-SW-07 |
| GW-ROUTE-04 Conversion / repackaging | SGW-SW-09 |
| GW-ROUTE-05 One-to-many | SGW-SW-08 |
| GW-FILT-01 Drop unrouted / failed messages | SGW-SW-10/11 (integration test: 20 unrouted `EXT_STATUS` frames dropped) |
| GW-DIAG-01 Diagnostic routing | SGW-SW-15 |
| GW-SEC-01 Security checks before crossing boundary | SGW-SW-12 |
| GW-PERF-01 Latency / throughput limits per traffic class | SGW-SW-13/17 |
| GW-CONF-01 Variant-specific routing configuration | SGW-SW-16 |

## Integration with the CAN Signal Replay Adapter

| Link | Implementation | Verification |
|---|---|---|
| Replay `output_can_frame` → Gateway `RxPort` (`vehicle_hlo` «flow») | shared bus: replay `output.interface`/`channel` = gateway interface `binding`/`channel` (`loopback` or `socketcan`); `vehicle_sim` checks the link and CAN FD compatibility before starting | `integration_signal_replay_feeds_gateway_end_to_end` (260 frames sent = 260 received; powertrain SPEED frames bit-identical to replay output; 640 copies accounted for), ctest `vehicle_sim_validate_example` |

## Open items

* SocketCAN binding not exercised on a live `vcan` in the build sandbox (no vcan module); failure path tested.
* No MSVC build run here (CMake flags in place).
* Security keys are stored in the configuration file (acceptable for simulation, not for production key handling).
* Example config: at ≥ 2× replay rate the 19.2 kbit/s body LIN segment is oversubscribed and its latency limit is reported as exceeded.
