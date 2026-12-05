// DBCSignalToCANFrameEncoder sub-component (UML: consumes grouped_signal_values,
// configured by dbc_selection; feeds the ReplayScheduler).
// SR-SW-04: strict DBC encoding of each complete group into a CAN payload and
// frame with the configured identifier and frame type (classic / FD / extended).
#pragma once

#include <memory>
#include <optional>

#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/SessionReport.hpp"
#include "vsecsim/replay/SignalEvent.hpp"

namespace vsecsim::replay {

class DbcSignalToCanFrameEncoder {
public:
    DbcSignalToCanFrameEncoder(std::shared_ptr<const ResolvedReplayConfig> cfg, SessionCounters& counters,
                               IssueLog& issues);
    // Returns the encoded frame, or nullopt when encoding failed (counted + logged).
    std::optional<EncodedFrame> encode(const SignalGroup& group);

private:
    bool applyFrameType(CanFrame& f, const std::string& what);
    std::shared_ptr<const ResolvedReplayConfig> cfg_;
    SessionCounters& counters_;
    IssueLog& issues_;
};

}  // namespace vsecsim::replay
