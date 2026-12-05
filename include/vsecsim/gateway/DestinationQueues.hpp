// DestinationQueues component (UML: converted_message -> transmit_message,
// transmission_result -> EventAndRouteLogger).
// SGW-SW-13 / GW-PERF-01: one queue + transmit worker per destination
// interface. A message waits while the interface cannot accept it (busy: frame
// on the wire / kernel queue full) and queued messages leave in the configured
// order: fifo, or priority (lowest identifier first, CAN arbitration order;
// FIFO among equal identifiers). Overflow follows the configured policy and is
// logged. Transmit errors are retried per configuration.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "vsecsim/gateway/EventAndRouteLogger.hpp"
#include "vsecsim/gateway/GatewayAdapters.hpp"
#include "vsecsim/gateway/MessageTransformation.hpp"

namespace vsecsim::gateway {

class DestinationQueues {
public:
    DestinationQueues(const QueueSettings& s, VirtualNetworkTransmitAdapter& tx, EventAndRouteLogger& log);
    ~DestinationQueues();

    void start(const std::vector<std::string>& interfaces);
    // Stops the workers; anything still queued is logged as dropped_gateway_stopped.
    void stop();
    void enqueue(OutboundMessage&& m);
    std::size_t pending() const;  // queued + in flight, all destinations

private:
    struct Q {
        std::mutex mu;
        std::condition_variable cv;
        std::map<std::pair<std::uint64_t, std::uint64_t>, OutboundMessage> items;  // (priority key, order)
        std::size_t inFlight = 0;
        std::thread worker;
    };
    void run(const std::string& iface, Q& q);
    void finish(OutboundMessage& m, Outcome o, const std::string& reason, TimeNs txTime);

    QueueSettings s_;
    VirtualNetworkTransmitAdapter& tx_;
    EventAndRouteLogger& log_;
    std::map<std::string, std::unique_ptr<Q>> queues_;
    std::atomic<bool> stop_{false};
    std::atomic<std::uint64_t> order_{0};
};

}  // namespace vsecsim::gateway
