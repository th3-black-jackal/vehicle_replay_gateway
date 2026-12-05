#include "vsecsim/gateway/GatewayAdapters.hpp"

#include "vsecsim/gateway/DiagnosticRouter.hpp"

namespace vsecsim::gateway {

ReceiveAdapter::ReceiveAdapter(std::size_t cap, EventAndRouteLogger& logger)
    : sink_(std::make_shared<Sink>(cap)), logger_(logger) {}

ReceiveAdapter::~ReceiveAdapter() { close(); }

void ReceiveAdapter::open(InterfaceMap& interfaces) {
    interfaces_ = &interfaces;
    for (auto& kv : interfaces) {
        std::shared_ptr<Sink> sink = sink_;
        EventAndRouteLogger* log = &logger_;
        kv.second->open([sink, log](GatewayMessage&& m) {
            if (!sink->enabled) return;
            ++log->counters().received;
            m.seq = ++sink->seq;
            if (m.rxTime == 0) m.rxTime = steadyNowNs();
            RouteRecord r;
            r.seq = m.seq;
            r.rxTime = m.rxTime;
            r.sourceInterface = m.sourceInterface;
            r.messageId = m.idString();
            r.length = m.payload.size();
            ++sink->outstanding;
            if (!sink->queue.tryPush(std::move(m))) {
                --sink->outstanding;
                r.decision = "none";
                r.outcome = Outcome::DroppedRxOverflow;
                r.reason = "ingress queue full";
                log->record(std::move(r));
            }
        });
    }
}

// Stops accepting input. Interfaces stay open (the transmit side still needs
// them); the Gateway closes them after the destination queues have stopped.
void ReceiveAdapter::close() {
    sink_->enabled = false;
    interfaces_ = nullptr;
}

bool ReceiveAdapter::accept(GatewayMessage&& m) {
    if (!sink_->enabled) return false;
    ++logger_.counters().received;
    m.seq = ++sink_->seq;
    if (m.rxTime == 0) m.rxTime = steadyNowNs();
    RouteRecord r;
    r.seq = m.seq;
    r.rxTime = m.rxTime;
    r.sourceInterface = m.sourceInterface;
    r.messageId = m.idString();
    r.length = m.payload.size();
    ++sink_->outstanding;
    if (sink_->queue.tryPush(std::move(m))) return true;
    --sink_->outstanding;
    r.decision = "none";
    r.outcome = Outcome::DroppedRxOverflow;
    r.reason = "ingress queue full";
    logger_.record(std::move(r));
    return false;
}

TxResult VirtualNetworkTransmitAdapter::transmit(const std::string& iface, const GatewayMessage& m) {
    auto it = interfaces_.find(iface);
    if (it == interfaces_.end()) return {TxStatus::Error, "unknown interface '" + iface + "'", 0};
    TxResult r = it->second->transmit(m);
    if (r.status == TxStatus::Sent && observer_) observer_(iface, m);
    return r;
}

DiagnosticPortInterface::DiagnosticPortInterface()
    : InterfaceBase([] {
          InterfaceSettings s;
          s.id = DiagnosticRouter::kPortInterface;
          s.network = NetworkType::CanFd;  // accepts classic and FD diagnostic frames
          s.binding = "internal";
          return s;
      }()) {}

void DiagnosticPortInterface::setHandler(Handler h) {
    std::lock_guard<std::mutex> lk(mu_);
    handler_ = std::move(h);
}

TxResult DiagnosticPortInterface::transmit(const GatewayMessage& m) {
    Handler h;
    {
        std::lock_guard<std::mutex> lk(mu_);
        h = handler_;
    }
    if (h) h(m);
    return {};
}

}  // namespace vsecsim::gateway
