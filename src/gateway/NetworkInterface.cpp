#include "vsecsim/gateway/NetworkInterface.hpp"

#include <algorithm>
#include <chrono>

namespace vsecsim::gateway {

#if defined(__linux__)
InterfaceBinding makeSocketCanBinding();  // SocketCanInterface.cpp
#endif

namespace {
void noOptions(const InterfaceSettings& s, const std::string& field, std::vector<ConfigIssue>& issues) {
    if (!s.options.isNull() && !(s.options.isObject() && s.options.asObject().empty()))
        issues.push_back({field + ".options", "binding '" + s.binding + "' takes no options"});
}
}  // namespace

// ------------------------------------------------------------------ registry
InterfaceBindingRegistry& InterfaceBindingRegistry::instance() {
    static InterfaceBindingRegistry r;
    return r;
}

InterfaceBindingRegistry::InterfaceBindingRegistry() {
    InterfaceBinding loop;
    loop.description = "In-process CAN/CAN FD bus shared with SignalReplay (output_can_frame) and simulated ECUs";
    loop.networks = {NetworkType::Can, NetworkType::CanFd};
    loop.validate = noOptions;
    loop.create = [](const InterfaceSettings& s) {
        return std::unique_ptr<INetworkInterface>(new LoopbackCanInterface(s));
    };
    bindings_["loopback"] = std::move(loop);

    InterfaceBinding virt;
    virt.description = "In-process network segment (CAN, CAN FD, LIN, FlexRay, Ethernet)";
    virt.networks = {NetworkType::Can, NetworkType::CanFd, NetworkType::Lin, NetworkType::FlexRay,
                     NetworkType::Ethernet};
    virt.validate = noOptions;
    virt.create = [](const InterfaceSettings& s) {
        return std::unique_ptr<INetworkInterface>(new VirtualNetworkInterface(s));
    };
    bindings_["virtual"] = std::move(virt);

#if defined(__linux__)
    bindings_["socketcan"] = makeSocketCanBinding();
#endif
}

void InterfaceBindingRegistry::registerBinding(const std::string& name, InterfaceBinding b) {
    std::lock_guard<std::mutex> lk(mu_);
    bindings_[name] = std::move(b);
}

const InterfaceBinding* InterfaceBindingRegistry::find(const std::string& name) const {
    std::lock_guard<std::mutex> lk(mu_);
    auto it = bindings_.find(name);
    return it == bindings_.end() ? nullptr : &it->second;
}

std::vector<std::string> InterfaceBindingRegistry::names() const {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<std::string> out;
    for (const auto& kv : bindings_) out.push_back(kv.first);
    return out;
}

// ------------------------------------------------------------------ base
InterfaceBase::~InterfaceBase() { closeCapture(); }

bool InterfaceBase::reserveAirtime(const GatewayMessage& m, TxResult& busy) {
    const TimeNs air = airtimeNs(s_.network, m.payload.size(), m.extended, m.fd, s_.bitrate, s_.dataBitrate);
    if (air == 0) return true;
    std::lock_guard<std::mutex> lk(airMu_);
    const TimeNs now = steadyNowNs();
    if (now < busyUntil_) {
        busy.status = TxStatus::Busy;
        busy.retryAt = busyUntil_;
        busy.error = "interface busy (frame on the wire)";
        return false;
    }
    busyUntil_ = now + air;
    return true;
}

void InterfaceBase::openCapture() {
    if (s_.capturePath.empty()) return;
    std::lock_guard<std::mutex> lk(capMu_);
    cap_ = std::fopen(s_.capturePath.c_str(), "w");
    if (!cap_) throw InterfaceError("cannot open capture file '" + s_.capturePath + "'");
}

void InterfaceBase::closeCapture() {
    std::lock_guard<std::mutex> lk(capMu_);
    if (cap_) {
        std::fclose(cap_);
        cap_ = nullptr;
    }
}

void InterfaceBase::capture(const GatewayMessage& m) {
    std::lock_guard<std::mutex> lk(capMu_);
    if (!cap_) return;
    auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch())
                    .count();
    if (m.network == NetworkType::Can || m.network == NetworkType::CanFd) {
        std::fprintf(cap_, "(%s) %s %s\n", replay::formatSeconds(wall).c_str(), s_.id.c_str(),
                     m.toCanFrame().toCandump().c_str());
    } else {
        std::fprintf(cap_, "(%s) %s %s %s#%s\n", replay::formatSeconds(wall).c_str(), s_.id.c_str(),
                     toString(m.network), m.idString().c_str(), hexBytes(m.payload).c_str());
    }
}

// ------------------------------------------------------------------ virtual bus
std::shared_ptr<VirtualNetworkBus> VirtualNetworkBus::channel(const std::string& name) {
    static std::mutex mu;
    static std::map<std::string, std::weak_ptr<VirtualNetworkBus>> buses;
    std::lock_guard<std::mutex> lk(mu);
    auto& w = buses[name];
    if (auto sp = w.lock()) return sp;
    auto sp = std::make_shared<VirtualNetworkBus>();
    w = sp;
    return sp;
}

std::uint64_t VirtualNetworkBus::subscribe(Listener l) {
    std::lock_guard<std::mutex> lk(mu_);
    listeners_[next_] = std::move(l);
    return next_++;
}

void VirtualNetworkBus::unsubscribe(std::uint64_t token) {
    std::lock_guard<std::mutex> lk(mu_);
    listeners_.erase(token);
}

void VirtualNetworkBus::publish(const GatewayMessage& m, std::uint64_t excludeToken) {
    std::map<std::uint64_t, Listener> copy;
    {
        std::lock_guard<std::mutex> lk(mu_);
        copy = listeners_;
    }
    for (auto& kv : copy)
        if (kv.first != excludeToken) kv.second(m);
}

// ------------------------------------------------------------------ loopback CAN
void LoopbackCanInterface::open(RxHandler onReceive) {
    if (s_.channel.empty()) throw InterfaceError("interface '" + s_.id + "': loopback binding requires a channel");
    openCapture();
    bus_ = replay::LoopbackBus::channel(s_.channel);
    const std::string id = s_.id;
    const NetworkType net = s_.network;
    token_ = bus_->subscribe([this, id, net, onReceive](const CanFrame& f) {
        GatewayMessage m = GatewayMessage::fromCanFrame(f, id, net);
        m.rxTime = steadyNowNs();
        capture(m);
        onReceive(std::move(m));
    });
}

void LoopbackCanInterface::close() {
    if (bus_ && token_) bus_->unsubscribe(token_);
    token_ = 0;
    bus_.reset();
    closeCapture();
}

TxResult LoopbackCanInterface::transmit(const GatewayMessage& m) {
    TxResult r;
    if (!bus_) return {TxStatus::Error, "interface not open", 0};
    if (!reserveAirtime(m, r)) return r;
    capture(m);
    bus_->publish(m.toCanFrame(), token_);  // the gateway does not hear its own frames
    return r;
}

// ------------------------------------------------------------------ virtual segment
void VirtualNetworkInterface::open(RxHandler onReceive) {
    if (s_.channel.empty()) throw InterfaceError("interface '" + s_.id + "': virtual binding requires a channel");
    openCapture();
    bus_ = VirtualNetworkBus::channel(s_.channel);
    const std::string id = s_.id;
    const NetworkType net = s_.network;
    token_ = bus_->subscribe([this, id, net, onReceive](const GatewayMessage& in) {
        GatewayMessage m = in;
        m.sourceInterface = id;
        m.network = net;
        m.rxTime = steadyNowNs();
        capture(m);
        onReceive(std::move(m));
    });
}

void VirtualNetworkInterface::close() {
    if (bus_ && token_) bus_->unsubscribe(token_);
    token_ = 0;
    bus_.reset();
    closeCapture();
}

TxResult VirtualNetworkInterface::transmit(const GatewayMessage& m) {
    TxResult r;
    if (!bus_) return {TxStatus::Error, "interface not open", 0};
    if (!reserveAirtime(m, r)) return r;
    capture(m);
    bus_->publish(m, token_);
    return r;
}

}  // namespace vsecsim::gateway
