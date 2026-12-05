#include "vsecsim/replay/SessionReport.hpp"

#include <algorithm>
#include <cmath>

namespace vsecsim::replay {

json::Value SessionCounters::toJson() const {
    json::Value o = json::Value::object();
    auto put = [&](const char* k, const std::atomic<std::uint64_t>& v) { o.set(k, static_cast<std::uint64_t>(v.load())); };
    put("records_received", recordsReceived);
    put("records_accepted", recordsAccepted);
    put("records_rejected", recordsRejected);
    put("groups_formed", groupsFormed);
    put("groups_rejected", groupsRejected);
    put("groups_completed_by_policy", groupsCompletedByPolicy);
    put("frames_encoded", framesEncoded);
    put("encode_failures", encodeFailures);
    put("frames_transmitted", framesTransmitted);
    put("transmit_retries", transmitRetries);
    put("frames_failed", framesFailed);
    put("frames_not_sent", framesNotSent);
    put("timing_violations", timingViolations);
    return o;
}

const char* toString(SessionIssue::Stage s) {
    switch (s) {
        case SessionIssue::Stage::Source: return "source";
        case SessionIssue::Stage::Validation: return "validation";
        case SessionIssue::Stage::Grouping: return "grouping";
        case SessionIssue::Stage::Encoding: return "encoding";
        case SessionIssue::Stage::Transmit: return "transmit";
        case SessionIssue::Stage::Timing: return "timing";
        case SessionIssue::Stage::Session: return "session";
    }
    return "?";
}

void IssueLog::add(SessionIssue issue) {
    std::lock_guard<std::mutex> lk(mu_);
    ++total_;
    if (entries_.size() < max_) entries_.push_back(std::move(issue));
}

std::vector<SessionIssue> IssueLog::entries() const {
    std::lock_guard<std::mutex> lk(mu_);
    return entries_;
}

std::uint64_t IssueLog::total() const {
    std::lock_guard<std::mutex> lk(mu_);
    return total_;
}

void TimingStats::add(TimeNs dev) {
    std::lock_guard<std::mutex> lk(mu_);
    TimeNs a = dev < 0 ? -dev : dev;
    if (n_ == 0) { minDev_ = maxDev_ = dev; }
    minDev_ = std::min(minDev_, dev);
    maxDev_ = std::max(maxDev_, dev);
    maxAbs_ = std::max(maxAbs_, a);
    sumAbs_ += static_cast<double>(a);
    if (n_ % stride_ == 0) {
        samples_.push_back(a);
        if (samples_.size() >= kMaxSamples) {
            // Keep every other sample and halve the sampling rate.
            std::size_t w = 0;
            for (std::size_t i = 0; i < samples_.size(); i += 2) samples_[w++] = samples_[i];
            samples_.resize(w);
            stride_ *= 2;
        }
    }
    ++n_;
}

std::uint64_t TimingStats::count() const {
    std::lock_guard<std::mutex> lk(mu_);
    return n_;
}

TimeNs TimingStats::maxAbs() const {
    std::lock_guard<std::mutex> lk(mu_);
    return maxAbs_;
}

json::Value TimingStats::toJson() const {
    std::lock_guard<std::mutex> lk(mu_);
    json::Value o = json::Value::object();
    o.set("frames_measured", static_cast<std::uint64_t>(n_));
    if (n_ == 0) return o;
    std::vector<TimeNs> s = samples_;
    std::sort(s.begin(), s.end());
    auto pct = [&](double p) {
        std::size_t idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(s.size()))) ;
        idx = idx == 0 ? 0 : idx - 1;
        return static_cast<double>(s[std::min(idx, s.size() - 1)]) / 1e3;
    };
    o.set("mean_abs_deviation_us", sumAbs_ / static_cast<double>(n_) / 1e3);
    o.set("p50_abs_deviation_us", pct(0.50));
    o.set("p99_abs_deviation_us", pct(0.99));
    o.set("max_abs_deviation_us", static_cast<double>(maxAbs_) / 1e3);
    o.set("min_deviation_us", static_cast<double>(minDev_) / 1e3);
    o.set("max_deviation_us", static_cast<double>(maxDev_) / 1e3);
    return o;
}

}  // namespace vsecsim::replay
