// SignalNormalizerAndGrouper sub-component (UML: consumes signal_event,
// provides grouped_signal_values; configured by configuration_settings).
//
//  * SR-SW-02: validates required fields and DBC message/signal references,
//    rejects and counts invalid events.
//  * SR-SW-03: groups signal events into CAN messages by
//    (source, message, timestamp window | event key), then applies the
//    configured incomplete-group policy. Values are never invented: missing
//    signals are filled only from explicit defaults or last-known values.
//  * Groups are released in replay-time order, so source ordering is
//    preserved downstream (SR-SW-05).
#pragma once

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/SessionReport.hpp"
#include "vsecsim/replay/SignalEvent.hpp"

namespace vsecsim::replay {

class SignalNormalizerAndGrouper {
public:
    SignalNormalizerAndGrouper(std::shared_ptr<const ResolvedReplayConfig> cfg, SessionCounters& counters,
                               IssueLog& issues);

    // Processes one record from the merged source stream; appends any groups
    // that became ready (in replay-time order) to `out`.
    void push(const SourceRecord& rec, std::vector<SignalGroup>& out);
    // End of input: closes every open group and releases everything.
    void flush(std::vector<SignalGroup>& out);

    std::size_t openGroups() const { return open_.size(); }

private:
    struct OpenGroup {
        SignalGroup group;
        std::string eventKey;
        TimeNs deadline = 0;  // replay time after which the group closes
    };
    struct Later {
        bool operator()(const SignalGroup& a, const SignalGroup& b) const {
            return a.replayTime != b.replayTime ? a.replayTime > b.replayTime : a.order > b.order;
        }
    };

    const DbcMessage* resolveMessage(const SignalEvent& ev, std::string& why) const;
    void reject(const SourceRecord& rec, SessionIssue::Stage stage, const std::string& why);
    void closeGroup(OpenGroup&& g);
    void advanceClock(const std::string& source, TimeNs t);
    void closeExpired();
    void release(std::vector<SignalGroup>& out, bool all);

    std::shared_ptr<const ResolvedReplayConfig> cfg_;
    SessionCounters& counters_;
    IssueLog& issues_;
    std::unordered_map<std::string, OpenGroup> open_;  // key: source \x1f message
    std::priority_queue<SignalGroup, std::vector<SignalGroup>, Later> ready_;
    std::unordered_map<std::string, double> lastKnown_;  // key: source \x1f MESSAGE.SIGNAL
    std::unordered_map<std::string, TimeNs> sourceNow_;
};

}  // namespace vsecsim::replay
