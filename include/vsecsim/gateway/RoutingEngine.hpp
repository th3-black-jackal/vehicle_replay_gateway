// RoutingEngine component (UML: consumes route_rules, valid messages and
// diagnostic_request; emits conversion_needed / routing_decision).
//  * SGW-SW-05: route lookup by source interface + identifier.
//  * SGW-SW-08 / GW-ROUTE-05: one message may match several routes and each
//    route may have several destinations (one-to-many).
//  * SGW-SW-10: no matching route => discard, unless a default route exists.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "vsecsim/gateway/RoutingConfiguration.hpp"

namespace vsecsim::gateway {

struct RouteDecision {
    enum class Kind { Route, Default, DiagRequest, DiagResponse };
    Kind kind = Kind::Route;
    const Route* route = nullptr;                    // Kind::Route
    std::vector<const Destination*> destinations;    // Route / Default
    std::vector<std::string> passthroughInterfaces;  // Diag*: forwarded unchanged
    std::string label;                               // "route:<name>", "default", "diag_request:<target>", ...
    std::string trafficClass = "default";
};

class RoutingEngine {
public:
    explicit RoutingEngine(std::shared_ptr<const GatewayConfig> cfg);
    // All routing decisions for the message; empty => no route.
    std::vector<RouteDecision> decide(const GatewayMessage& m) const;

private:
    std::shared_ptr<const GatewayConfig> cfg_;
    std::map<std::tuple<std::string, std::uint32_t, bool>, std::vector<const Route*>> index_;
};

}  // namespace vsecsim::gateway
