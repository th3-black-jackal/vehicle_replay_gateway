#include "vsecsim/replay/SignalNormalizerAndGrouper.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace vsecsim::replay {

namespace {
constexpr char kSep = '\x1f';

std::optional<std::int64_t> muxValueOf(const DbcMessage& m, const std::map<std::string, double>& values) {
    const DbcSignal* mux = m.multiplexer();
    if (!mux) return std::nullopt;
    auto it = values.find(mux->name);
    if (it == values.end()) return std::nullopt;
    return static_cast<std::int64_t>(std::llround((it->second - mux->offset) / mux->factor));
}

std::vector<std::string> missingSignals(const DbcMessage& m, const std::map<std::string, double>& values) {
    std::vector<std::string> out;
    for (const DbcSignal* s : m.requiredSignals(muxValueOf(m, values)))
        if (!values.count(s->name)) out.push_back(s->name);
    return out;
}

std::string join(const std::vector<std::string>& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : ", ") + x;
    return s;
}
}  // namespace

SignalNormalizerAndGrouper::SignalNormalizerAndGrouper(std::shared_ptr<const ResolvedReplayConfig> cfg,
                                                       SessionCounters& counters, IssueLog& issues)
    : cfg_(std::move(cfg)), counters_(counters), issues_(issues) {}

void SignalNormalizerAndGrouper::reject(const SourceRecord& rec, SessionIssue::Stage stage, const std::string& why) {
    ++counters_.recordsRejected;
    issues_.add({stage, rec.event.sourceId, rec.location, why});
}

const DbcMessage* SignalNormalizerAndGrouper::resolveMessage(const SignalEvent& ev, std::string& why) const {
    const DbcDatabase& db = *cfg_->dbc;
    const DbcMessage* byName = ev.messageName.empty() ? nullptr : db.findByName(ev.messageName);
    const DbcMessage* byId = ev.frameId ? db.findById(*ev.frameId, ev.extended) : nullptr;
    if (!ev.messageName.empty() && !byName) {
        why = "unknown message '" + ev.messageName + "'";
        return nullptr;
    }
    if (ev.frameId && !byId && !byName) {
        why = "unknown frame identifier " + std::to_string(*ev.frameId);
        return nullptr;
    }
    if (byName && ev.frameId && (byName->id != *ev.frameId)) {
        why = "frame identifier does not match DBC identifier of message '" + ev.messageName + "'";
        return nullptr;
    }
    return byName ? byName : byId;
}

void SignalNormalizerAndGrouper::push(const SourceRecord& rec, std::vector<SignalGroup>& out) {
    ++counters_.recordsReceived;
    if (!rec.ok) {
        reject(rec, SessionIssue::Stage::Source, rec.error);
        return;
    }
    const SignalEvent& ev = rec.event;

    if (ev.kind == SignalEvent::Kind::RawFrame) {
        if (!ev.rawFrame) {
            reject(rec, SessionIssue::Stage::Validation, "raw frame event without frame data");
            return;
        }
        ++counters_.recordsAccepted;
        SignalGroup g;
        g.sourceId = ev.sourceId;
        g.message = cfg_->dbc->findById(ev.rawFrame->id, ev.rawFrame->extended);
        g.replayTime = ev.replayTime;
        g.sourceTime = ev.sourceTime;
        g.order = ev.mergeOrder;
        g.receivedSteadyNs = ev.receivedSteadyNs;
        g.eventCount = 1;
        g.rawFrame = ev.rawFrame;
        ++counters_.groupsFormed;
        ready_.push(std::move(g));
        advanceClock(ev.sourceId, ev.replayTime);
        release(out, false);
        return;
    }

    // ---- SR-SW-02 validation
    if (ev.signalName.empty()) return reject(rec, SessionIssue::Stage::Validation, "missing required field 'signal'");
    if (!ev.value) return reject(rec, SessionIssue::Stage::Validation, "missing required field 'value'");
    if (ev.messageName.empty() && !ev.frameId)
        return reject(rec, SessionIssue::Stage::Validation, "missing message name and frame identifier");
    const bool byKey = cfg_->grouping.mode == GroupingMode::EventKey;
    if (byKey && !ev.eventKey)
        return reject(rec, SessionIssue::Stage::Validation,
                      "missing event key '" + cfg_->grouping.eventKeyField + "' (grouping mode event_key)");
    std::string why;
    const DbcMessage* msg = resolveMessage(ev, why);
    if (!msg) return reject(rec, SessionIssue::Stage::Validation, why);
    const DbcSignal* sig = msg->findSignal(ev.signalName);
    if (!sig) return reject(rec, SessionIssue::Stage::Validation,
                            "unknown signal '" + ev.signalName + "' in message '" + msg->name + "'");
    why = DbcDatabase::checkValue(*sig, *ev.value);
    if (!why.empty()) return reject(rec, SessionIssue::Stage::Validation, msg->name + "." + sig->name + ": " + why);
    ++counters_.recordsAccepted;
    lastKnown_[ev.sourceId + kSep + msg->name + "." + sig->name] = *ev.value;

    // ---- SR-SW-03 grouping
    advanceClock(ev.sourceId, ev.replayTime);
    const std::string key = ev.sourceId + kSep + msg->name;
    auto it = open_.find(key);
    if (it != open_.end()) {
        OpenGroup& g = it->second;
        bool split = g.group.values.count(sig->name) > 0 ||
                     (byKey ? (*ev.eventKey != g.eventKey) : (ev.replayTime > g.deadline));
        if (split) {
            OpenGroup done = std::move(g);
            open_.erase(it);
            closeGroup(std::move(done));
            it = open_.end();
        }
    }
    if (it == open_.end()) {
        OpenGroup g;
        g.group.sourceId = ev.sourceId;
        g.group.message = msg;
        g.group.replayTime = ev.replayTime;
        g.group.sourceTime = ev.sourceTime;
        g.group.order = ev.mergeOrder;
        g.group.receivedSteadyNs = ev.receivedSteadyNs;
        if (byKey) {
            g.eventKey = *ev.eventKey;
            g.deadline = cfg_->grouping.deadlineNs ? ev.replayTime + *cfg_->grouping.deadlineNs
                                                   : std::numeric_limits<TimeNs>::max();
        } else {
            g.deadline = ev.replayTime + cfg_->grouping.windowNs;
        }
        it = open_.emplace(key, std::move(g)).first;
    }
    it->second.group.values[sig->name] = *ev.value;
    ++it->second.group.eventCount;

    // A group that already holds every required signal is closed at once.
    if (missingSignals(*msg, it->second.group.values).empty()) {
        OpenGroup done = std::move(it->second);
        open_.erase(it);
        closeGroup(std::move(done));
    }
    release(out, false);
}

void SignalNormalizerAndGrouper::closeGroup(OpenGroup&& og) {
    SignalGroup g = std::move(og.group);
    const DbcMessage& m = *g.message;
    auto missing = missingSignals(m, g.values);
    if (!missing.empty()) {
        const auto policy = cfg_->grouping.incomplete;
        std::vector<std::string> unresolved;
        // Two passes: filling a multiplexer can change the required set.
        for (int pass = 0; pass < 2 && !missing.empty() && policy != IncompletePolicy::Reject; ++pass) {
            unresolved.clear();
            for (const auto& s : missing) {
                const std::string q = m.name + "." + s;
                std::optional<double> v;
                if (policy == IncompletePolicy::LastKnown) {
                    auto lk = lastKnown_.find(g.sourceId + kSep + q);
                    if (lk != lastKnown_.end()) v = lk->second;
                }
                if (!v) {
                    auto d = cfg_->grouping.defaults.find(q);
                    if (d != cfg_->grouping.defaults.end()) v = d->second;
                }
                if (v) {
                    g.values[s] = *v;
                    g.filledByPolicy.push_back(s);
                } else {
                    unresolved.push_back(s);
                }
            }
            missing = missingSignals(m, g.values);
        }
        if (!missing.empty()) {
            ++counters_.groupsRejected;
            issues_.add({SessionIssue::Stage::Grouping, g.sourceId, "t=" + formatSeconds(g.sourceTime),
                         "incomplete group for message '" + m.name + "' (policy " +
                             toString(cfg_->grouping.incomplete) + "): missing " + join(missing)});
            return;
        }
        ++counters_.groupsCompletedByPolicy;
    }
    ++counters_.groupsFormed;
    ready_.push(std::move(g));
}

// Each source has its own grouping clock, advanced only by accepted events, so
// a stray timestamp in one source cannot expire groups of another (or be
// moved by a record that was rejected anyway).
void SignalNormalizerAndGrouper::advanceClock(const std::string& source, TimeNs t) {
    auto it = sourceNow_.find(source);
    if (it == sourceNow_.end()) sourceNow_.emplace(source, t);
    else if (t > it->second) it->second = t;
    else return;
    closeExpired();
}

void SignalNormalizerAndGrouper::closeExpired() {
    std::vector<std::string> expired;
    for (const auto& kv : open_) {
        auto now = sourceNow_.find(kv.second.group.sourceId);
        if (now != sourceNow_.end() && now->second > kv.second.deadline) expired.push_back(kv.first);
    }
    // Close in start order for deterministic issue logs.
    std::sort(expired.begin(), expired.end(), [&](const std::string& a, const std::string& b) {
        return open_[a].group.order < open_[b].group.order;
    });
    for (const auto& k : expired) {
        OpenGroup g = std::move(open_[k]);
        open_.erase(k);
        closeGroup(std::move(g));
    }
}

void SignalNormalizerAndGrouper::release(std::vector<SignalGroup>& out, bool all) {
    bool haveOpen = false;
    TimeNs minT = 0;
    std::uint64_t minOrder = 0;
    if (!all) {
        for (const auto& kv : open_) {
            const auto& g = kv.second.group;
            if (!haveOpen || g.replayTime < minT || (g.replayTime == minT && g.order < minOrder)) {
                minT = g.replayTime;
                minOrder = g.order;
                haveOpen = true;
            }
        }
    }
    while (!ready_.empty()) {
        const SignalGroup& top = ready_.top();
        if (haveOpen && (top.replayTime > minT || (top.replayTime == minT && top.order > minOrder))) break;
        out.push_back(top);
        ready_.pop();
    }
}

void SignalNormalizerAndGrouper::flush(std::vector<SignalGroup>& out) {
    std::vector<std::pair<std::uint64_t, std::string>> keys;
    for (const auto& kv : open_) keys.emplace_back(kv.second.group.order, kv.first);
    std::sort(keys.begin(), keys.end());
    for (const auto& k : keys) {
        OpenGroup g = std::move(open_[k.second]);
        open_.erase(k.second);
        closeGroup(std::move(g));
    }
    release(out, true);
}

}  // namespace vsecsim::replay
