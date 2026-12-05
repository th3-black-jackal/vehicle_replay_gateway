// CANOutputAdapter sub-component (UML: consumes scheduled_frames, configured by
// interface_failure_policy, drives the output_can_frame port to the Gateway).
//  * SR-SW-08: submits each scheduled frame to the configured transport.
//  * SR-SW-09: retry / continue-or-stop policy on transmit error or timeout.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/SessionReport.hpp"
#include "vsecsim/replay/SignalEvent.hpp"

namespace vsecsim::replay {

struct TransmitOutcome {
    bool sent = false;
    bool aborted = false;     // stop requested during retries
    bool stopSession = false; // retries exhausted and policy says stop
    unsigned attempts = 0;
    SendStatus lastStatus = SendStatus::Ok;
    std::string error;
};

class CanOutputAdapter {
public:
    // `transport` may be null: it is then created from the registry using output.interface.
    CanOutputAdapter(std::shared_ptr<const ResolvedReplayConfig> cfg, std::unique_ptr<ICanTransport> transport,
                     SessionCounters& counters, IssueLog& issues);
    ~CanOutputAdapter();

    void open();  // throws TransportError
    void close();

    // `sleepOrStop(ns)` waits up to ns and returns false if the session was stopped.
    TransmitOutcome transmit(const EncodedFrame& frame, const std::function<bool(TimeNs)>& sleepOrStop);

private:
    std::shared_ptr<const ResolvedReplayConfig> cfg_;
    std::unique_ptr<ICanTransport> transport_;
    SessionCounters& counters_;
    IssueLog& issues_;
    bool open_ = false;
};

}  // namespace vsecsim::replay
