// Gateway network interfaces (GW-IF-01, SGW-SW-01/02).
//
// Each configured vehicle network is a software interface with a unique id and
// a network type, bound to a transport ("binding"). Bindings are plug-ins:
//   * "loopback"  – CAN / CAN FD on the in-process LoopbackBus. This is the bus
//                   the SignalReplay CANOutputAdapter writes to (output_can_frame),
//                   so a replay channel and a gateway interface with the same
//                   channel name are connected.
//   * "virtual"   – in-process segment for any network type (LIN, FlexRay,
//                   automotive Ethernet, CAN) used by simulated ECUs.
//   * "socketcan" – Linux SocketCAN (vcan0, can0) for external tools.
// A bandwidth model (bitrate) makes an interface "busy" while a frame is on
// the wire, which drives the DestinationQueues (SGW-SW-13).
#pragma once

#include <atomic>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "vsecsim/gateway/GatewayMessage.hpp"
#include "vsecsim/replay/CanTransport.hpp"  // LoopbackBus
#include "vsecsim/replay/Json.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"  // ConfigIssue

namespace vsecsim::gateway {

namespace json = replay::json;
using replay::ConfigIssue;

class InterfaceError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct InterfaceSettings {
    std::string id;
    NetworkType network = NetworkType::Can;
    std::string binding;      // "loopback", "virtual", "socketcan", ...
    std::string channel;      // bus / device name
    std::uint32_t bitrate = 0;      // 0 = no bandwidth limit
    std::uint32_t dataBitrate = 0;  // CAN FD data phase
    bool allowPhysical = false;     // SRS NFR-9 guard for SocketCAN
    std::string capturePath;        // optional candump-style capture of all traffic seen on the interface
    json::Value options;
};

enum class TxStatus { Sent, Busy, Error };

struct TxResult {
    TxStatus status = TxStatus::Sent;
    std::string error;
    TimeNs retryAt = 0;  // Busy: steady-clock time when the interface is free again
};

class INetworkInterface {
public:
    using RxHandler = std::function<void(GatewayMessage&&)>;
    virtual ~INetworkInterface() = default;
    virtual const InterfaceSettings& settings() const = 0;
    virtual void open(RxHandler onReceive) = 0;  // throws InterfaceError
    virtual void close() = 0;
    virtual TxResult transmit(const GatewayMessage& msg) = 0;
};

struct InterfaceBinding {
    std::string description;
    std::vector<NetworkType> networks;  // network types this binding can carry
    bool isVirtual = true;
    std::function<void(const InterfaceSettings&, const std::string& field, std::vector<ConfigIssue>&)> validate;
    std::function<std::unique_ptr<INetworkInterface>(const InterfaceSettings&)> create;
};

class InterfaceBindingRegistry {
public:
    static InterfaceBindingRegistry& instance();
    void registerBinding(const std::string& name, InterfaceBinding b);
    const InterfaceBinding* find(const std::string& name) const;
    std::vector<std::string> names() const;

private:
    InterfaceBindingRegistry();
    mutable std::mutex mu_;
    std::map<std::string, InterfaceBinding> bindings_;
};

// Shared base: bandwidth model + capture file.
class InterfaceBase : public INetworkInterface {
public:
    explicit InterfaceBase(InterfaceSettings s) : s_(std::move(s)) {}
    ~InterfaceBase() override;
    const InterfaceSettings& settings() const override { return s_; }

protected:
    // Returns Busy if the previous frame is still on the wire; otherwise books the airtime.
    bool reserveAirtime(const GatewayMessage& m, TxResult& busy);
    void openCapture();
    void closeCapture();
    void capture(const GatewayMessage& m);

    InterfaceSettings s_;

private:
    std::mutex airMu_;
    TimeNs busyUntil_ = 0;
    std::mutex capMu_;
    std::FILE* cap_ = nullptr;
};

// ---- in-process segment carrying any network type -------------------------
class VirtualNetworkBus {
public:
    using Listener = std::function<void(const GatewayMessage&)>;
    static std::shared_ptr<VirtualNetworkBus> channel(const std::string& name);
    std::uint64_t subscribe(Listener l);
    void unsubscribe(std::uint64_t token);
    void publish(const GatewayMessage& m, std::uint64_t excludeToken = 0);

private:
    std::mutex mu_;
    std::map<std::uint64_t, Listener> listeners_;
    std::uint64_t next_ = 1;
};

class LoopbackCanInterface : public InterfaceBase {
public:
    using InterfaceBase::InterfaceBase;
    ~LoopbackCanInterface() override { close(); }
    void open(RxHandler onReceive) override;
    void close() override;
    TxResult transmit(const GatewayMessage& msg) override;

private:
    std::shared_ptr<replay::LoopbackBus> bus_;
    std::uint64_t token_ = 0;
};

class VirtualNetworkInterface : public InterfaceBase {
public:
    using InterfaceBase::InterfaceBase;
    ~VirtualNetworkInterface() override { close(); }
    void open(RxHandler onReceive) override;
    void close() override;
    TxResult transmit(const GatewayMessage& msg) override;

private:
    std::shared_ptr<VirtualNetworkBus> bus_;
    std::uint64_t token_ = 0;
};

}  // namespace vsecsim::gateway
