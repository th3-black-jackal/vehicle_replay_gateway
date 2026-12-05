// Session counters, issue log and the end-of-session report
// (CAN-RA-SYS-14, SR-SW-10, SR-SW-11, CAN-RA-CFG-09).
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"
#include "vsecsim/replay/Json.hpp"

namespace vsecsim::replay {

struct SessionCounters {
    std::atomic<std::uint64_t> recordsReceived{0};  // records read from all sources
    std::atomic<std::uint64_t> recordsAccepted{0};  // passed validation
    std::atomic<std::uint64_t> recordsRejected{0};  // failed parsing/validation
    std::atomic<std::uint64_t> groupsFormed{0};     // "grouped": message groups ready for encoding
    std::atomic<std::uint64_t> groupsRejected{0};   // incomplete groups rejected by policy
    std::atomic<std::uint64_t> groupsCompletedByPolicy{0};
    std::atomic<std::uint64_t> framesEncoded{0};
    std::atomic<std::uint64_t> encodeFailures{0};
    std::atomic<std::uint64_t> framesTransmitted{0};
    std::atomic<std::uint64_t> transmitRetries{0};
    std::atomic<std::uint64_t> framesFailed{0};     // transmit failed after retries
    std::atomic<std::uint64_t> framesNotSent{0};    // encoded but cancelled by stop
    std::atomic<std::uint64_t> timingViolations{0};

    json::Value toJson() const;
};

struct SessionIssue {
    enum class Stage { Source, Validation, Grouping, Encoding, Transmit, Timing, Session };
    Stage stage;
    std::string source;
    std::string location;  // record location or frame description
    std::string reason;
};

const char* toString(SessionIssue::Stage s);

// Thread-safe, bounded issue log (counts stay exact even when entries are dropped).
class IssueLog {
public:
    explicit IssueLog(std::size_t maxEntries = 1000) : max_(maxEntries) {}
    void add(SessionIssue issue);
    std::vector<SessionIssue> entries() const;
    std::uint64_t total() const;

private:
    mutable std::mutex mu_;
    std::size_t max_;
    std::vector<SessionIssue> entries_;
    std::uint64_t total_ = 0;
};

// Timing statistics of |actual - scheduled| per transmitted frame.
class TimingStats {
public:
    void add(TimeNs deviation);
    json::Value toJson() const;
    std::uint64_t count() const;
    TimeNs maxAbs() const;

private:
    mutable std::mutex mu_;
    std::uint64_t n_ = 0;
    double sumAbs_ = 0.0;
    TimeNs maxAbs_ = 0, minDev_ = 0, maxDev_ = 0;
    // |deviation| samples for percentiles; deterministic decimation keeps memory bounded.
    static constexpr std::size_t kMaxSamples = 1u << 20;
    std::vector<TimeNs> samples_;
    std::uint64_t stride_ = 1;
};

}  // namespace vsecsim::replay
