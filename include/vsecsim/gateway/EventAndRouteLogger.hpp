// EventAndRouteLogger component (UML: receives check_results, routing_decision,
// transmission_result).
//  * SGW-SW-14: per processed message: receive time, route decision, checks and
//    conversion performed, destination interface, transmit time, final result.
//  * SGW-SW-17: end-to-end latency per traffic class against its configured limit.
#pragma once

#include <atomic>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "vsecsim/gateway/RoutingConfiguration.hpp"

namespace vsecsim::gateway {

enum class Outcome {
    Transmitted,
    DroppedRxOverflow,      // ingress queue full
    DroppedInvalid,         // structural validation failed (SGW-SW-04)
    DroppedSecurity,        // security check failed (SGW-SW-11)
    DroppedNoRoute,         // no matching route and no default route (SGW-SW-10)
    DroppedUnsolicited,     // diagnostic response without a pending request
    DroppedTransform,       // conversion impossible (e.g. would truncate data)
    DroppedQueueOverflow,   // destination queue full (SGW-SW-13)
    TransmitFailed,         // destination interface error after retries
    DroppedStopped          // gateway stopped before transmission
};
const char* toString(Outcome o);

struct RouteRecord {
    std::uint64_t seq = 0;
    TimeNs rxTime = 0;
    std::string sourceInterface;
    std::string messageId;
    std::size_t length = 0;
    std::string decision;    // "route:<name>", "default", "diag_request:<target>", "diag_response", "none"
    std::string checks;      // "counter=pass;rate_limit=pass"
    std::string conversion;  // "none", "can->can_fd pad 12", "someip encapsulate", "signal SPEED->LIN_SPEED"
    std::string destInterface;
    std::string destId;
    TimeNs txTime = 0;
    unsigned attempts = 0;
    Outcome outcome = Outcome::Transmitted;
    std::string reason;
    std::string trafficClass = "default";
};

struct GatewayCounters {
    std::atomic<std::uint64_t> received{0};
    std::atomic<std::uint64_t> rxOverflow{0};
    std::atomic<std::uint64_t> invalid{0};
    std::atomic<std::uint64_t> securityDropped{0};
    std::atomic<std::uint64_t> noRoute{0};
    std::atomic<std::uint64_t> routed{0};          // messages with at least one route decision
    std::atomic<std::uint64_t> forwardCopies{0};   // destination copies produced
    std::atomic<std::uint64_t> transformFailed{0};
    std::atomic<std::uint64_t> queueOverflow{0};
    std::atomic<std::uint64_t> transmitted{0};
    std::atomic<std::uint64_t> transmitFailed{0};
    std::atomic<std::uint64_t> transmitRetries{0};
    std::atomic<std::uint64_t> droppedStopped{0};
    std::atomic<std::uint64_t> diagRequests{0};
    std::atomic<std::uint64_t> diagResponses{0};
    std::atomic<std::uint64_t> diagUnsolicited{0};
    std::atomic<std::uint64_t> latencyViolations{0};
    json::Value toJson() const;
};

class EventAndRouteLogger {
public:
    EventAndRouteLogger(LogSettings settings, std::map<std::string, TimeNs> trafficClasses);
    ~EventAndRouteLogger();

    void open();   // opens the CSV record file, if configured
    void close();
    void record(RouteRecord r);

    GatewayCounters& counters() { return counters_; }
    const GatewayCounters& counters() const { return counters_; }
    std::vector<RouteRecord> recent() const;
    json::Value latencyJson() const;
    bool latencyLimitsMet() const;

private:
    struct Latency {
        std::uint64_t n = 0, violations = 0;
        double sum = 0;
        TimeNs max = 0;
        std::vector<TimeNs> samples;
        std::uint64_t stride = 1;
    };
    LogSettings s_;
    std::map<std::string, TimeNs> limits_;
    GatewayCounters counters_;
    mutable std::mutex mu_;
    std::deque<RouteRecord> recent_;
    std::map<std::string, Latency> latency_;
    std::FILE* csv_ = nullptr;
};

}  // namespace vsecsim::gateway
