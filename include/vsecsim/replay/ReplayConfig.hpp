// Resolved (validated, immutable) replay-session configuration and the
// IReplayConfiguration interface provided by the ConfigurationModule.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"
#include "vsecsim/replay/Dbc.hpp"
#include "vsecsim/replay/Json.hpp"

namespace vsecsim::replay {

// A configuration problem: the offending field (dotted path) and the reason.
struct ConfigIssue {
    std::string field;
    std::string reason;
};

// ---- CFG-SW-03 source adapters ------------------------------------------
struct TimestampSettings {
    TimeNs unitScale = kNsPerSec;  // ns per source timestamp unit
    TimeNs offsetNs = 0;           // added to every timestamp of this source
};

struct SourceSettings {
    std::string id;
    std::string format;  // registered adapter format, e.g. "wasa_json", "candump_log"
    std::string path;    // resolved absolute or config-relative path
    TimestampSettings timestamp;
    json::Value options;  // adapter-specific settings (object)
};

// ---- CFG-SW-05 grouping ---------------------------------------------------
enum class GroupingMode { TimestampWindow, EventKey };
enum class IncompletePolicy { Reject, DefaultValue, LastKnown };

struct GroupingSettings {
    GroupingMode mode = GroupingMode::TimestampWindow;
    TimeNs windowNs = 0;                 // timestamp_window: max spread of one group
    std::optional<TimeNs> deadlineNs;    // event_key: group closes this long after it opens
    std::string eventKeyField = "event_id";
    IncompletePolicy incomplete = IncompletePolicy::Reject;
    // Explicit fallback values, keyed "MESSAGE.SIGNAL". Used by default_value,
    // and by last_known when no value has been seen yet.
    std::map<std::string, double> defaults;
};

// ---- CFG-SW-06 replay rate / timing basis ------------------------------
enum class Alignment { Absolute, StartAligned };
enum class LongGapPolicy { Preserve, Clamp };

struct ReplaySettings {
    double rate = 1.0;
    double minRate = 1.0;
    double maxRate = 1.0;
    Alignment alignment = Alignment::StartAligned;
    LongGapPolicy gapPolicy = LongGapPolicy::Preserve;
    TimeNs maxGapNs = 0;
    TimeNs spinNs = 200 * kNsPerUs;  // busy-wait window before each deadline
    std::size_t queueCapacity = 4096;
};

// ---- CFG-SW-07 timing tolerance ------------------------------------------
enum class DeviationAction { Report, Pause, Stop };

struct TimingSettings {
    TimeNs maxDeviationNs = 5 * kNsPerMs;
    DeviationAction action = DeviationAction::Report;
};

// ---- CFG-SW-08 destination interface ------------------------------------
enum class CanMode { Classic, Fd };
enum class FdFramePolicy { Auto /*FD only when > 8 bytes*/, All };

struct OutputSettings {
    std::string interface;  // registered transport, e.g. "loopback", "socketcan", "candump_file"
    std::string channel;    // e.g. "vcan0", "vbus0", or a file path for candump_file
    std::uint32_t bitrate = 500000;
    CanMode mode = CanMode::Classic;
    std::uint32_t dataBitrate = 0;
    FdFramePolicy fdFrames = FdFramePolicy::Auto;
    bool bitrateSwitch = false;
    bool allowPhysical = false;  // SRS NFR-9: only virtual interfaces unless explicitly allowed
    json::Value options;
};

// ---- CFG-SW-09 transmit failure -----------------------------------------
enum class ExhaustedAction { Continue, Stop };

struct TransmitFailureSettings {
    TimeNs sendTimeoutNs = 100 * kNsPerMs;
    unsigned maxRetries = 0;
    TimeNs retryDelayNs = 0;
    ExhaustedAction onExhausted = ExhaustedAction::Continue;
};

struct ReportSettings {
    std::string path;          // session report JSON; empty => not written
    std::string frameLogPath;  // per-frame CSV; empty => not written
    std::size_t maxIssues = 1000;
};

// CFG-SW-10: immutable resolved snapshot handed to SignalReplay.
struct ResolvedReplayConfig {
    std::string configVersion;
    std::string sessionName;
    std::string sourceFile;  // configuration file it was loaded from

    std::vector<SourceSettings> sources;
    std::string dbcPath;
    std::shared_ptr<const DbcDatabase> dbc;
    GroupingSettings grouping;
    ReplaySettings replay;
    TimingSettings timing;
    OutputSettings output;
    TransmitFailureSettings transmit;
    ReportSettings report;

    std::string snapshotId;  // "cfg-<16 hex>" over the canonical resolved config + DBC content

    json::Value toJson() const;  // canonical resolved view (recorded in the report)
};

// Interface provided by the ConfigurationModule (UML: IReplayConfiguration).
class IReplayConfiguration {
public:
    virtual ~IReplayConfiguration() = default;
    // Returns the currently active, validated snapshot, or nullptr if none.
    virtual std::shared_ptr<const ResolvedReplayConfig> snapshot() const = 0;
};

const char* toString(GroupingMode);
const char* toString(IncompletePolicy);
const char* toString(Alignment);
const char* toString(LongGapPolicy);
const char* toString(DeviationAction);
const char* toString(CanMode);
const char* toString(FdFramePolicy);
const char* toString(ExhaustedAction);

}  // namespace vsecsim::replay
