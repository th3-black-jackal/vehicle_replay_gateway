// Normalized replay data passed between SignalReplay sub-components
// (UML links: signal_event, grouped_signal_values, scheduled_frames).
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"

namespace vsecsim::replay {

struct DbcMessage;

// SR-SW-01 / CAN-RA-SYS-03: common representation of one source record.
struct SignalEvent {
    enum class Kind {
        Signal,   // decoded signal value (e.g. WASA JSON) -> needs DBC encoding
        RawFrame  // already-encoded CAN frame (e.g. candump log) -> pass-through
    };

    Kind kind = Kind::Signal;
    std::string sourceId;
    std::uint64_t sequence = 0;     // position within its source (source order)
    std::uint64_t mergeOrder = 0;   // position in the merged multi-source stream
    TimeNs sourceTime = 0;          // timestamp as interpreted by the adapter
    TimeNs replayTime = 0;          // on the common replay time basis (set by the merger)
    TimeNs receivedSteadyNs = 0;    // live streams: steady-clock receive time (0 for file sources)

    std::optional<std::uint32_t> frameId;
    bool extended = false;
    std::string messageName;
    std::string signalName;
    std::optional<double> value;
    std::optional<std::string> eventKey;  // used by the event_key grouping mode

    std::optional<CanFrame> rawFrame;  // Kind::RawFrame
};

// What an adapter yields for one input record: either a normalized event, or
// a description of why the record could not be read (counted as rejected).
struct SourceRecord {
    bool ok = true;
    SignalEvent event;
    std::string error;
    std::string location;  // e.g. "file.json:123"
};

// Output of the SignalNormalizerAndGrouper (UML: grouped_signal_values).
struct SignalGroup {
    std::string sourceId;
    const DbcMessage* message = nullptr;  // null for RawFrame pass-through without DBC match
    TimeNs replayTime = 0;                // first event of the group
    TimeNs sourceTime = 0;
    std::uint64_t order = 0;              // global merge order of the first event
    TimeNs receivedSteadyNs = 0;          // live streams: receive time of the first event
    std::map<std::string, double> values;
    std::vector<std::string> filledByPolicy;  // signals completed by the incomplete-group policy
    std::size_t eventCount = 0;
    std::optional<CanFrame> rawFrame;
};

// Output of the DBCSignalToCANFrameEncoder, input to the ReplayScheduler.
struct EncodedFrame {
    CanFrame frame;
    std::string sourceId;
    std::string messageName;
    TimeNs replayTime = 0;
    std::uint64_t order = 0;
    // Live streams: steady-clock receive time. The scheduler forwards such
    // frames on arrival and reports (send - receive) as the timing deviation.
    TimeNs receivedSteadyNs = 0;
};

}  // namespace vsecsim::replay
