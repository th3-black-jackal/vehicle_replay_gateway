# CAN Signal Replay — Requirements Traceability

Gateway ECU requirements: see `gateway_traceability.md`.

Implementation: `can_signal_replay/` (C++17). Tests: `tests/test_main.cpp` (46 tests, run with `ctest`).

## Signal Replay software requirements

| Requirement | Implementation | Verification (test) |
|---|---|---|
| SR-SW-01 Consume normalized events | `SignalEvent`/`SourceRecord`; `WasaJsonAdapter`, `CandumpLogAdapter`, `LiveCanAdapter` (`can_live`: live SocketCAN / loopback stream, raw or DBC-decoded); `SourceAdapterRegistry` | `live_decoded_signals_are_validated_and_reencoded`, `live_ids_filter_and_unknown_frames_ignore`, `sr_sw_01_wasa_adapter_accepts_all_layouts`, `sr_sw_01_wasa_adapter_reports_malformed_records_and_continues`, `sr_sw_01_candump_adapter_parses_classic_fd_extended`, `sys_01_new_source_format_plugs_in_without_core_changes` |
| SR-SW-02 Validate signal events | `SignalNormalizerAndGrouper::push` (required fields, DBC message/signal lookup, name/ID consistency, range) | `sr_sw_02_validation_rejects_and_counts`, `sys_14_report_written_with_all_counts` |
| SR-SW-03 Group signals into messages | `SignalNormalizerAndGrouper` (timestamp window / event key, multiplexer-aware completeness, incomplete policy) | `sr_sw_03_groups_signals_sharing_timestamp`, `sr_sw_03_timestamp_window_groups_nearby_events`, `cfg_03_event_key_grouping`, `cfg_04_*` |
| SR-SW-04 Encode CAN frames | `DbcDatabase::encode` (Intel/Motorola, signed, float, mux, strict), `DbcSignalToCanFrameEncoder` (ID, extended, FD/BRS) | `dbc_encode_*`, `dbc_strict_encoding_rejects_bad_input`, `dbc_multiplexed_message`, `sr_sw_04_fd_and_extended_frames` |
| SR-SW-05 Schedule timestamped replay | `ReplayScheduler::run` (rate scaling, order, long-gap clamp); ordered release in grouper; live streams forwarded on arrival in arrival order (no read-ahead) | `sys_07_replay_timing_and_rate`, `sr_sw_05_long_gap_clamped`, `sr_sw_05_groups_released_in_start_order`, `icsim_controls_stream_through_replay_to_gateway_*` |
| SR-SW-06 Synchronize multiple sources | `SourceMerger` (k-way merge, `absolute` / `start_aligned` + per-source offset) | `sys_08_multiple_sources_aligned_on_common_time_basis` |
| SR-SW-07 Control playback lifecycle | `SignalReplay::start/pause/resume/stop`, `ReplayScheduler`; stop closes the queue, cancels retries and interrupts live streams | `sr_sw_07_pause_resume_stop`, `live_stop_returns_promptly_on_a_quiet_stream`, `live_idle_timeout_completes_session` |
| SR-SW-08 Transmit frames | `CanOutputAdapter::transmit` → `ICanTransport` (loopback, socketcan, candump_file) | `sys_11_end_to_end_loopback_to_gateway_subscriber`, `candump_file_transport_writes_canplayer_compatible_log` |
| SR-SW-09 Handle transmit failures | `CanOutputAdapter` retry loop, timeout/error, continue-or-stop | `sr_sw_09_retry_then_success`, `sys_12_retries_exhausted_continue_vs_stop` |
| SR-SW-10 Measure replay timing | `FrameRecord` scheduled/actual/deviation, `TimingStats`, report/pause/stop action | `sr_sw_10_timing_deviation_measured_and_stop_action`, `sr_sw_10_pause_action_on_deviation` |
| SR-SW-11 Report session counts | `SessionCounters`, `SignalReplay::report()` / report file / frame CSV | `sys_14_report_written_with_all_counts`, `sys_11_*` |
| SR-SW-12 Input throughput (> 700 rec/s) | streaming adapters, bounded back-pressure queue | `sys_13_sr_sw_12_input_throughput_exceeds_700_records_per_second` (~550k rec/s measured), `sys_13_sustained_real_time_replay_at_wasa_rate_without_loss` |

## Configuration module software requirements

| Requirement | Implementation | Verification (test) |
|---|---|---|
| CFG-SW-01 Load session configuration | `ConfigurationParserValidator::parseFile`, `ConfigurationModule::load` | `cfg_sw_01_02_valid_example_config_loads` |
| CFG-SW-02 Validate before replay | field/type/range/cross-field checks, unknown-field detection, `ConfigIssue{field, reason}`; CLI exits 3 without starting | `cfg_sw_02_missing_fields_reported_with_field_names`, `cfg_sw_02_unknown_and_mistyped_fields_rejected`, ctest `cli_validate_example` |
| CFG-SW-03 Configure source adapters | `sources[]`: id, format, path (files) or live `options` (binding, channel, …), timestamp unit/offset, format-specific option validation; live rules: no path, no live/file mix, rate 1, no feedback loop on the output channel | `cfg_sw_01_02_*`, `sys_08_*`, `cfg_live_source_rules` |
| CFG-SW-04 Configure DBC and encoding | `dbc.path` loaded and layout-checked at validation time | `cfg_sw_04_dbc_must_load`, `dbc_rejects_overlapping_or_oversized_signals` |
| CFG-SW-05 Configure signal grouping | `grouping` mode/window/deadline/event key/policy/defaults (defaults checked against DBC) | `cfg_sw_05_grouping_defaults_checked_against_dbc` |
| CFG-SW-06 Configure replay rate | `replay.rate/min_rate/max_rate`, CLI `--rate` override validated the same way | `cfg_sw_06_rate_outside_bounds_rejected` |
| CFG-SW-07 Configure timing tolerance | `timing.max_deviation_ms/action` | `cfg_sw_07_timing_action_validated` |
| CFG-SW-08 Configure destination interface | `output.*` validated against `TransportCapabilities` (FD, bitrate) + transport-specific checks (NFR-9 vcan guard) | `cfg_sw_08_interface_settings_validated`, `sys_10_start_fails_cleanly_when_interface_missing` |
| CFG-SW-09 Configure transmit-failure handling | `transmit_failure.*` bounded, non-negative, integer retries | `cfg_sw_09_retry_settings_bounded` |
| CFG-SW-10 Freeze and identify configuration | `shared_ptr<const ResolvedReplayConfig>`, `snapshotId` = FNV-1a over canonical resolved config + DBC hash; recorded in report | `cfg_sw_10_snapshot_immutable_and_identified` |

## System requirements coverage

| System requirement | Covered by |
|---|---|
| CAN-RA-SYS-01 Source support via adapters | SR-SW-01, plug-in registry (file adapters and the `can_live` stream adapter) |
| CAN-RA-SYS-02 WASA JSON + one timestamped log | `wasa_json`, `candump_log` |
| CAN-RA-SYS-03 Common representation | `SignalEvent` |
| CAN-RA-SYS-04/05 DBC mapping, encoding, validation | SR-SW-02/04 |
| CAN-RA-SYS-06 Signal grouping | SR-SW-03 |
| CAN-RA-SYS-07 Replay timing and rate | SR-SW-05 (live input: order preserved, forwarding latency measured and reported) |
| CAN-RA-SYS-08 Multi-source synchronization | SR-SW-06 |
| CAN-RA-SYS-09 Playback control | SR-SW-07 |
| CAN-RA-SYS-10 CAN output configuration | CFG-SW-08 |
| CAN-RA-SYS-11 Gateway transmission | SR-SW-08; Gateway ECU receives the replay output on the shared bus — verified end to end by `integration_signal_replay_feeds_gateway_end_to_end` (gateway tests) |
| CAN-RA-SYS-12 Transmission error handling | SR-SW-09 |
| CAN-RA-SYS-13 WASA input throughput | SR-SW-12 |
| CAN-RA-SYS-14 Status and counts | SR-SW-11 |
| CAN-RA-SYS-15 Virtual CAN integration | `loopback` and SocketCAN `vcan`; reports flag virtual runs as functional-integration evidence only |
| CAN-RA-CFG-01…09 | CFG-SW-01…10 as above |

## Live stream relation (replay ↔ Gateway)

The replay can read a live stream of CAN frames from a bus (`can_live`) instead of a file and streams
every frame to the Gateway on arrival over a CAN bus (in-process loopback or SocketCAN). Verified by
`tests/live_stream_tests.cpp` (10 tests): config rules, input-overflow reporting, raw and DBC-decoded
streams, ID filter, idle timeout, prompt stop, missing SocketCAN interface, and ICSim controls → replay →
Gateway → cluster with and without background traffic (no frame lost; controls → cluster latency
p99 < 0.5 ms).

## Open items

* `can_live` with the `socketcan` binding has not been run against a live `vcan` in the build sandbox
  (no SocketCAN); its missing-interface path is tested and the loopback binding covers the shared logic.

* SocketCAN transmission on a live `vcan0` has not been run in the build sandbox (no vcan kernel module); run the example with `--interface socketcan --channel vcan0` on a Linux host.
* Windows build: CMake/MSVC flags are in place but no MSVC build was run here.
* Additional log formats from CAN-RA-SYS-02's list (ASC, BLF, CSV) can be added as `ISourceAdapter` plug-ins.
