// Gateway component (UML «component» Gateway).
//
//   Source/VehicleNetworks --network_input--> RxPort -> ReceiveAdapter
//     --received_frame--> FrameParser --valid_message--> SecurityChecks
//     --> RoutingEngine (route_rules from RoutingConfiguration)
//          ^-- diagnostic_request -- DiagnosticRouter <-«delegate»- DiagnosticPort <- DiagnosticTester
//     --conversion_needed--> MessageTransformation --converted_message-->
//     DestinationQueues --transmit_message--> VirtualNetworkTransmitAdapter
//     -> TxPort --network_output--> Destination ECUs / Vehicle Network
//   EventAndRouteLogger <- check_results, routing_decision, transmission_result
//
// Threads: interface callbacks only enqueue (ReceiveAdapter); one processing
// thread runs parse -> security -> diagnostics/routing -> transformation; one
// transmit worker per destination interface.
#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "vsecsim/gateway/DestinationQueues.hpp"
#include "vsecsim/gateway/DiagnosticRouter.hpp"
#include "vsecsim/gateway/EventAndRouteLogger.hpp"
#include "vsecsim/gateway/FrameParser.hpp"
#include "vsecsim/gateway/GatewayAdapters.hpp"
#include "vsecsim/gateway/MessageTransformation.hpp"
#include "vsecsim/gateway/RoutingConfiguration.hpp"
#include "vsecsim/gateway/RoutingEngine.hpp"
#include "vsecsim/gateway/SecurityChecks.hpp"

namespace vsecsim::gateway {

class Gateway {
public:
    explicit Gateway(std::shared_ptr<const GatewayConfig> config);
    ~Gateway();
    Gateway(const Gateway&) = delete;
    Gateway& operator=(const Gateway&) = delete;

    // Opens all interfaces and starts processing. Throws InterfaceError.
    void start();
    // Stops receiving, lets queued traffic drain (up to `drainTimeout`), stops
    // the workers, closes interfaces and writes the report (if configured).
    void stop(std::chrono::milliseconds drainTimeout = std::chrono::milliseconds(1000));
    // True once ingress, processing and all destination queues are empty.
    bool waitIdle(std::chrono::milliseconds timeout);
    bool running() const { return running_; }

    // RxPort: inject a message as received on m.sourceInterface (simulated node, test).
    bool inject(GatewayMessage m);

    // DiagnosticPort (in-process DiagnosticTester access).
    bool sendDiagnosticRequest(std::uint32_t id, std::vector<std::uint8_t> payload, bool extended = false);
    void setDiagnosticResponseHandler(std::function<void(const GatewayMessage&)> h);

    // TxPort tap: called for every message successfully transmitted.
    void setTransmitObserver(std::function<void(const std::string& iface, const GatewayMessage&)> obs);

    const GatewayConfig& config() const { return *cfg_; }
    const GatewayCounters& counters() const { return logger_.counters(); }
    std::vector<RouteRecord> records() const { return logger_.recent(); }
    json::Value report() const;
    bool writeReport(const std::string& path, std::string* error = nullptr) const;

private:
    void processLoop();
    void process(GatewayMessage& m);
    void drop(const GatewayMessage& m, Outcome o, const std::string& decision, const std::string& checks,
              const std::string& reason);

    std::shared_ptr<const GatewayConfig> cfg_;
    EventAndRouteLogger logger_;
    InterfaceMap interfaces_;
    DiagnosticPortInterface* diagPort_ = nullptr;
    ReceiveAdapter rx_;
    VirtualNetworkTransmitAdapter tx_;
    SecurityChecks security_;
    RoutingEngine engine_;
    DiagnosticRouter diag_;
    MessageTransformation transform_;
    DestinationQueues queues_;

    std::thread worker_;
    std::atomic<bool> running_{false}, stopping_{false};
    std::mutex lifecycleMu_;
    std::string startedUtc_, stoppedUtc_;
};

}  // namespace vsecsim::gateway
