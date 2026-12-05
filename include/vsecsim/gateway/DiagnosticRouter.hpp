// DiagnosticRouter component (UML: DiagnosticPort «delegate» -> DiagnosticRouter
// -> diagnostic_request -> RoutingEngine; diagnostic_response back to the tester).
// SGW-SW-15 / GW-DIAG-01:
//  * a request (tester interface or in-process DiagnosticPort, configured
//    request ID) is forwarded to the target network(s) – several targets =
//    functional addressing;
//  * responses (configured response IDs on a target interface) are routed back
//    to the requester while the request session is open (response timeout,
//    extended by every frame so ISO-TP multi-frame transfers pass through);
//  * a response without an open request is an unsolicited message and dropped.
#pragma once

#include <map>
#include <memory>
#include <string>

#include "vsecsim/gateway/RoutingEngine.hpp"

namespace vsecsim::gateway {

class DiagnosticRouter {
public:
    static constexpr const char* kPortInterface = "diagnostic_port";
    enum class Class { NotDiagnostic, Request, Response, Unsolicited };

    explicit DiagnosticRouter(std::shared_ptr<const GatewayConfig> cfg);
    // Not thread-safe: called from the gateway processing thread only.
    Class classify(const GatewayMessage& m, TimeNs now, RouteDecision& out);

private:
    struct Session {
        std::string requester;  // tester interface or diagnostic_port
        TimeNs deadline = 0;
    };
    std::shared_ptr<const GatewayConfig> cfg_;
    std::map<std::size_t, Session> sessions_;  // by target index
};

}  // namespace vsecsim::gateway
