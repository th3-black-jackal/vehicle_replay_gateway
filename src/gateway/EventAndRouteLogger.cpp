#include "vsecsim/gateway/EventAndRouteLogger.hpp"

#include <algorithm>
#include <cmath>

namespace vsecsim::gateway {

const char* toString(Outcome o) {
    switch (o) {
        case Outcome::Transmitted: return "transmitted";
        case Outcome::DroppedRxOverflow: return "dropped_rx_overflow";
        case Outcome::DroppedInvalid: return "dropped_invalid";
        case Outcome::DroppedSecurity: return "dropped_security";
        case Outcome::DroppedNoRoute: return "dropped_no_route";
        case Outcome::DroppedUnsolicited: return "dropped_unsolicited_diag_response";
        case Outcome::DroppedTransform: return "dropped_conversion";
        case Outcome::DroppedQueueOverflow: return "dropped_queue_overflow";
        case Outcome::TransmitFailed: return "transmit_failed";
        case Outcome::DroppedStopped: return "dropped_gateway_stopped";
    }
    return "?";
}

json::Value GatewayCounters::toJson() const {
    json::Value o = json::Value::object();
    auto put = [&](const char* k, const std::atomic<std::uint64_t>& v) { o.set(k, static_cast<std::uint64_t>(v.load())); };
    put("received", received);
    put("dropped_rx_overflow", rxOverflow);
    put("dropped_invalid", invalid);
    put("dropped_security", securityDropped);
    put("dropped_no_route", noRoute);
    put("routed", routed);
    put("forward_copies", forwardCopies);
    put("dropped_conversion", transformFailed);
    put("dropped_queue_overflow", queueOverflow);
    put("transmitted", transmitted);
    put("transmit_failed", transmitFailed);
    put("transmit_retries", transmitRetries);
    put("dropped_gateway_stopped", droppedStopped);
    put("diagnostic_requests", diagRequests);
    put("diagnostic_responses", diagResponses);
    put("diagnostic_unsolicited", diagUnsolicited);
    put("latency_violations", latencyViolations);
    return o;
}

EventAndRouteLogger::EventAndRouteLogger(LogSettings s, std::map<std::string, TimeNs> tc)
    : s_(std::move(s)), limits_(std::move(tc)) {}

EventAndRouteLogger::~EventAndRouteLogger() { close(); }

void EventAndRouteLogger::open() {
    std::lock_guard<std::mutex> lk(mu_);
    if (s_.recordPath.empty() || csv_) return;
    csv_ = std::fopen(s_.recordPath.c_str(), "w");
    if (csv_)
        std::fprintf(csv_,
                     "seq,rx_time_ns,source_interface,message_id,length,decision,checks,conversion,dest_interface,"
                     "dest_id,tx_time_ns,latency_us,attempts,outcome,reason,traffic_class\n");
}

void EventAndRouteLogger::close() {
    std::lock_guard<std::mutex> lk(mu_);
    if (csv_) {
        std::fclose(csv_);
        csv_ = nullptr;
    }
}

void EventAndRouteLogger::record(RouteRecord r) {
    switch (r.outcome) {
        case Outcome::Transmitted: ++counters_.transmitted; break;
        case Outcome::DroppedRxOverflow: ++counters_.rxOverflow; break;
        case Outcome::DroppedInvalid: ++counters_.invalid; break;
        case Outcome::DroppedSecurity: ++counters_.securityDropped; break;
        case Outcome::DroppedNoRoute: ++counters_.noRoute; break;
        case Outcome::DroppedUnsolicited: ++counters_.diagUnsolicited; break;
        case Outcome::DroppedTransform: ++counters_.transformFailed; break;
        case Outcome::DroppedQueueOverflow: ++counters_.queueOverflow; break;
        case Outcome::TransmitFailed: ++counters_.transmitFailed; break;
        case Outcome::DroppedStopped: ++counters_.droppedStopped; break;
    }
    std::lock_guard<std::mutex> lk(mu_);
    if (r.outcome == Outcome::Transmitted) {
        const TimeNs lat = r.txTime - r.rxTime;
        auto& L = latency_[r.trafficClass];
        auto lim = limits_.find(r.trafficClass);
        if (lim != limits_.end() && lat > lim->second) {
            ++L.violations;
            ++counters_.latencyViolations;
        }
        L.sum += static_cast<double>(lat);
        L.max = std::max(L.max, lat);
        if (L.n % L.stride == 0) {
            L.samples.push_back(lat);
            if (L.samples.size() >= 200000) {
                std::size_t w = 0;
                for (std::size_t i = 0; i < L.samples.size(); i += 2) L.samples[w++] = L.samples[i];
                L.samples.resize(w);
                L.stride *= 2;
            }
        }
        ++L.n;
    }
    if (csv_) {
        auto clean = [](std::string s) {
            for (auto& ch : s)
                if (ch == ',' || ch == '\n') ch = ';';
            return s;
        };
        std::fprintf(csv_, "%llu,%lld,%s,%s,%zu,%s,%s,%s,%s,%s,%lld,%.3f,%u,%s,%s,%s\n",
                     static_cast<unsigned long long>(r.seq), static_cast<long long>(r.rxTime),
                     r.sourceInterface.c_str(), r.messageId.c_str(), r.length, clean(r.decision).c_str(),
                     clean(r.checks).c_str(), clean(r.conversion).c_str(), r.destInterface.c_str(), r.destId.c_str(),
                     static_cast<long long>(r.txTime), r.txTime ? (r.txTime - r.rxTime) / 1e3 : 0.0, r.attempts,
                     toString(r.outcome), clean(r.reason).c_str(), r.trafficClass.c_str());
    }
    if (s_.keepRecords) {
        recent_.push_back(std::move(r));
        if (recent_.size() > s_.keepRecords) recent_.pop_front();
    }
}

std::vector<RouteRecord> EventAndRouteLogger::recent() const {
    std::lock_guard<std::mutex> lk(mu_);
    return {recent_.begin(), recent_.end()};
}

json::Value EventAndRouteLogger::latencyJson() const {
    std::lock_guard<std::mutex> lk(mu_);
    json::Value out = json::Value::object();
    for (const auto& kv : limits_) {
        json::Value o = json::Value::object();
        o.set("max_latency_limit_us", static_cast<double>(kv.second) / 1e3);
        auto it = latency_.find(kv.first);
        if (it == latency_.end() || it->second.n == 0) {
            o.set("messages", static_cast<std::uint64_t>(0));
            o.set("limit_met", true);
            out.set(kv.first, o);
            continue;
        }
        const Latency& L = it->second;
        std::vector<TimeNs> s = L.samples;
        std::sort(s.begin(), s.end());
        auto pct = [&](double p) {
            std::size_t idx = static_cast<std::size_t>(std::ceil(p * static_cast<double>(s.size())));
            idx = idx == 0 ? 0 : idx - 1;
            return static_cast<double>(s[std::min(idx, s.size() - 1)]) / 1e3;
        };
        o.set("messages", static_cast<std::uint64_t>(L.n));
        o.set("mean_latency_us", L.sum / static_cast<double>(L.n) / 1e3);
        o.set("p99_latency_us", pct(0.99));
        o.set("max_latency_us", static_cast<double>(L.max) / 1e3);
        o.set("violations", static_cast<std::uint64_t>(L.violations));
        o.set("limit_met", L.violations == 0);
        out.set(kv.first, o);
    }
    return out;
}

bool EventAndRouteLogger::latencyLimitsMet() const {
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto& kv : latency_)
        if (kv.second.violations) return false;
    return true;
}

}  // namespace vsecsim::gateway
