#include "vsecsim/replay/CanOutputAdapter.hpp"

namespace vsecsim::replay {

CanOutputAdapter::CanOutputAdapter(std::shared_ptr<const ResolvedReplayConfig> cfg,
                                   std::unique_ptr<ICanTransport> transport, SessionCounters& counters,
                                   IssueLog& issues)
    : cfg_(std::move(cfg)), transport_(std::move(transport)), counters_(counters), issues_(issues) {}

CanOutputAdapter::~CanOutputAdapter() { close(); }

void CanOutputAdapter::open() {
    if (!transport_) {
        const TransportType* t = CanTransportRegistry::instance().find(cfg_->output.interface);
        if (!t) throw TransportError("CAN interface '" + cfg_->output.interface + "' is not available");
        transport_ = t->create();
    }
    transport_->open(cfg_->output);
    open_ = true;
}

void CanOutputAdapter::close() {
    if (open_ && transport_) transport_->close();
    open_ = false;
}

TransmitOutcome CanOutputAdapter::transmit(const EncodedFrame& f, const std::function<bool(TimeNs)>& sleepOrStop) {
    const auto& pol = cfg_->transmit;
    TransmitOutcome out;
    const unsigned maxAttempts = 1 + pol.maxRetries;
    while (out.attempts < maxAttempts) {
        if (out.attempts > 0) {
            ++counters_.transmitRetries;
            if (pol.retryDelayNs > 0 && !sleepOrStop(pol.retryDelayNs)) {
                out.aborted = true;
                break;
            }
        }
        ++out.attempts;
        SendResult r = transport_->send(f.frame, std::chrono::nanoseconds(pol.sendTimeoutNs));
        out.lastStatus = r.status;
        if (r.status == SendStatus::Ok) {
            out.sent = true;
            out.error.clear();
            ++counters_.framesTransmitted;
            return out;
        }
        out.error = (r.status == SendStatus::Timeout ? "timeout: " : "error: ") + r.error;
    }

    // SR-SW-09: record the final result for the affected frame.
    ++counters_.framesFailed;
    std::string what = f.sourceId + " " + (f.messageName.empty() ? std::string("<raw>") : f.messageName) + " " +
                       f.frame.toCandump() + " t=" + formatSeconds(f.replayTime);
    issues_.add({SessionIssue::Stage::Transmit, f.sourceId, what,
                 (out.aborted ? "aborted by stop after " : "failed after ") + std::to_string(out.attempts) +
                     " attempt(s): " + out.error});
    out.stopSession = !out.aborted && pol.onExhausted == ExhaustedAction::Stop;
    return out;
}

}  // namespace vsecsim::replay
