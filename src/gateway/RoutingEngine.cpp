#include "vsecsim/gateway/RoutingEngine.hpp"

#include <algorithm>

#include "vsecsim/gateway/DiagnosticRouter.hpp"

namespace vsecsim::gateway {

RoutingEngine::RoutingEngine(std::shared_ptr<const GatewayConfig> cfg) : cfg_(std::move(cfg)) {
    for (const auto& r : cfg_->routes)
        index_[{r.source.interface, r.source.id, r.source.extended}].push_back(&r);
}

std::vector<RouteDecision> RoutingEngine::decide(const GatewayMessage& m) const {
    std::vector<RouteDecision> out;
    auto it = index_.find({m.sourceInterface, m.id, m.extended});
    if (it != index_.end()) {
        for (const Route* r : it->second) {
            RouteDecision d;
            d.kind = RouteDecision::Kind::Route;
            d.route = r;
            d.label = "route:" + r->name;
            d.trafficClass = r->trafficClass;
            for (const auto& dest : r->destinations) d.destinations.push_back(&dest);
            out.push_back(std::move(d));
        }
        return out;
    }
    const auto& def = cfg_->defaultRoute;
    if (def.enabled && m.sourceInterface != DiagnosticRouter::kPortInterface &&
        (def.sourceInterfaces.empty() || def.sourceInterfaces.count(m.sourceInterface))) {
        RouteDecision d;
        d.kind = RouteDecision::Kind::Default;
        d.label = "default";
        d.trafficClass = def.trafficClass;
        for (const auto& dest : def.destinations)
            if (dest.interface != m.sourceInterface) d.destinations.push_back(&dest);  // never echo back
        if (!d.destinations.empty()) out.push_back(std::move(d));
    }
    return out;
}

// ------------------------------------------------------------ diagnostics
DiagnosticRouter::DiagnosticRouter(std::shared_ptr<const GatewayConfig> cfg) : cfg_(std::move(cfg)) {}

DiagnosticRouter::Class DiagnosticRouter::classify(const GatewayMessage& m, TimeNs now, RouteDecision& out) {
    const auto& ds = cfg_->diagnostics;
    if (!ds.enabled) return Class::NotDiagnostic;
    const bool fromTester =
        m.sourceInterface == kPortInterface || (!ds.testerInterface.empty() && m.sourceInterface == ds.testerInterface);
    for (std::size_t i = 0; i < ds.targets.size(); ++i) {
        const DiagTarget& t = ds.targets[i];
        if (t.extended != m.extended) continue;
        if (fromTester && m.id == t.requestId) {
            Session& s = sessions_[i];
            s.requester = m.sourceInterface;
            s.deadline = now + ds.responseTimeoutNs;
            out = RouteDecision{};
            out.kind = RouteDecision::Kind::DiagRequest;
            out.passthroughInterfaces = t.interfaces;
            out.label = "diag_request:" + t.name;
            out.trafficClass = ds.trafficClass;
            return Class::Request;
        }
        if (!fromTester && t.responseIds.count(m.id) &&
            std::find(t.interfaces.begin(), t.interfaces.end(), m.sourceInterface) != t.interfaces.end()) {
            auto s = sessions_.find(i);
            if (s == sessions_.end() || now > s->second.deadline) return Class::Unsolicited;
            s->second.deadline = now + ds.responseTimeoutNs;  // keep multi-frame transfers open
            out = RouteDecision{};
            out.kind = RouteDecision::Kind::DiagResponse;
            out.passthroughInterfaces = {s->second.requester};
            out.label = "diag_response:" + t.name;
            out.trafficClass = ds.trafficClass;
            return Class::Response;
        }
    }
    return Class::NotDiagnostic;
}

}  // namespace vsecsim::gateway
