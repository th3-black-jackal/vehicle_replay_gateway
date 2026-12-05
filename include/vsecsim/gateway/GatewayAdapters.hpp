// Gateway edge components:
//  * ReceiveAdapter (UML, behind RxPort, network_input -> received_frame):
//    SGW-SW-02 / GW-IO-01 – accepts messages from every configured interface,
//    stamps receive time + sequence number, and hands them to processing
//    through a bounded ingress queue (never blocks the sending node; overflow
//    is counted and logged).
//  * VirtualNetworkTransmitAdapter (UML, behind TxPort, network_output):
//    GW-IO-02 – transmits converted messages on the destination interface.
//  * DiagnosticPortInterface (UML DiagnosticPort): in-process tester access;
//    responses routed to it are delivered to a callback.
#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "vsecsim/gateway/EventAndRouteLogger.hpp"
#include "vsecsim/gateway/NetworkInterface.hpp"
#include "vsecsim/replay/BlockingQueue.hpp"

namespace vsecsim::gateway {

using InterfaceMap = std::map<std::string, std::unique_ptr<INetworkInterface>>;

class ReceiveAdapter {
public:
    ReceiveAdapter(std::size_t ingressCapacity, EventAndRouteLogger& logger);
    ~ReceiveAdapter();
    // Opens every interface with a receive handler bound to this adapter.
    void open(InterfaceMap& interfaces);
    void close();
    // RxPort: accept a message as if received on m.sourceInterface.
    bool accept(GatewayMessage&& m);
    replay::BlockingQueue<GatewayMessage>& ingress() { return sink_->queue; }
    // Messages accepted into the ingress queue and not yet fully processed.
    std::uint64_t outstanding() const { return sink_->outstanding.load(); }
    void markProcessed() { --sink_->outstanding; }
    void markDiscarded(std::uint64_t n) { sink_->outstanding -= n; }

private:
    struct Sink {
        explicit Sink(std::size_t cap) : queue(cap) {}
        replay::BlockingQueue<GatewayMessage> queue;
        std::atomic<bool> enabled{true};
        std::atomic<std::uint64_t> seq{0};
        std::atomic<std::uint64_t> outstanding{0};
    };
    std::shared_ptr<Sink> sink_;  // outlives in-flight bus callbacks
    EventAndRouteLogger& logger_;
    InterfaceMap* interfaces_ = nullptr;
};

class VirtualNetworkTransmitAdapter {
public:
    using Observer = std::function<void(const std::string& iface, const GatewayMessage&)>;
    explicit VirtualNetworkTransmitAdapter(InterfaceMap& interfaces) : interfaces_(interfaces) {}
    TxResult transmit(const std::string& iface, const GatewayMessage& m);
    void setObserver(Observer o) { observer_ = std::move(o); }

private:
    InterfaceMap& interfaces_;
    Observer observer_;
};

class DiagnosticPortInterface : public InterfaceBase {
public:
    using Handler = std::function<void(const GatewayMessage&)>;
    DiagnosticPortInterface();
    void open(RxHandler) override {}
    void close() override {}
    TxResult transmit(const GatewayMessage& m) override;
    void setHandler(Handler h);

private:
    std::mutex mu_;
    Handler handler_;
};

}  // namespace vsecsim::gateway
