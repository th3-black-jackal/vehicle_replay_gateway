#include "vsecsim/replay/DbcSignalToCanFrameEncoder.hpp"

#include <vector>

namespace vsecsim::replay {

DbcSignalToCanFrameEncoder::DbcSignalToCanFrameEncoder(std::shared_ptr<const ResolvedReplayConfig> cfg,
                                                       SessionCounters& counters, IssueLog& issues)
    : cfg_(std::move(cfg)), counters_(counters), issues_(issues) {}

bool DbcSignalToCanFrameEncoder::applyFrameType(CanFrame& f, const std::string& what) {
    const auto& out = cfg_->output;
    if (out.mode == CanMode::Classic) {
        if (f.len > CanFrame::kMaxClassicLen || f.fd) {
            ++counters_.encodeFailures;
            issues_.add({SessionIssue::Stage::Encoding, "", what,
                         std::to_string(f.len) + "-byte / FD frame requires output.mode 'can_fd'"});
            return false;
        }
        f.fd = false;
        f.bitrateSwitch = false;
        return true;
    }
    f.fd = f.fd || f.len > CanFrame::kMaxClassicLen || out.fdFrames == FdFramePolicy::All;
    if (f.fd) f.bitrateSwitch = out.bitrateSwitch;
    if (f.fd && !CanFrame::isValidFdLength(f.len)) {
        ++counters_.encodeFailures;
        issues_.add({SessionIssue::Stage::Encoding, "", what, "invalid CAN FD payload length"});
        return false;
    }
    return true;
}

std::optional<EncodedFrame> DbcSignalToCanFrameEncoder::encode(const SignalGroup& g) {
    EncodedFrame ef;
    ef.sourceId = g.sourceId;
    ef.replayTime = g.replayTime;
    ef.order = g.order;
    ef.receivedSteadyNs = g.receivedSteadyNs;

    if (g.rawFrame) {  // already encoded at the source (e.g. candump log)
        ef.frame = *g.rawFrame;
        ef.messageName = g.message ? g.message->name : "";
        if (!applyFrameType(ef.frame, g.sourceId + " t=" + formatSeconds(g.sourceTime) + " " +
                                          ef.frame.toCandump()))
            return std::nullopt;
        ++counters_.framesEncoded;
        return ef;
    }

    const DbcMessage& m = *g.message;
    ef.messageName = m.name;
    ef.frame.id = m.id;
    ef.frame.extended = m.extended;
    ef.frame.len = m.length;
    std::vector<EncodeError> errors;
    if (!DbcDatabase::encode(m, g.values, ef.frame.data.data(), ef.frame.data.size(), errors)) {
        ++counters_.encodeFailures;
        std::string why;
        for (const auto& e : errors) why += (why.empty() ? "" : "; ") + (e.signal.empty() ? "" : e.signal + ": ") + e.reason;
        issues_.add({SessionIssue::Stage::Encoding, g.sourceId, m.name + " t=" + formatSeconds(g.sourceTime), why});
        return std::nullopt;
    }
    if (!applyFrameType(ef.frame, g.sourceId + " " + m.name + " t=" + formatSeconds(g.sourceTime)))
        return std::nullopt;
    ++counters_.framesEncoded;
    return ef;
}

}  // namespace vsecsim::replay
