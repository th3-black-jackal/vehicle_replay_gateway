// CAN transport abstraction used by the CANOutputAdapter (SRS IF-1 Bus HAL).
// Concrete transports are registered by name so new interfaces (hardware
// adapters, TUN/TAP bridges, ...) can be added without changing SignalReplay.
//
// Built-in transports:
//   * "loopback"     – in-process virtual CAN bus (all platforms; SRS IF-2).
//                      The simulated Gateway ECU subscribes to the channel.
//   * "socketcan"    – Linux SocketCAN (can0 / vcan0; SRS IF-3).
//   * "candump_file" – writes frames as a candump log (verification / IF-9).
#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"

namespace vsecsim::replay {

class TransportError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct TransportCapabilities {
    bool canFd = false;
    bool isVirtual = true;            // false => may reach a physical bus (NFR-9 guard)
    bool requiresChannel = true;
    std::vector<std::uint32_t> bitrates;  // empty => any standard bitrate accepted
    std::uint32_t maxDataBitrate = 8'000'000;
};

enum class SendStatus { Ok, Error, Timeout };

struct SendResult {
    SendStatus status = SendStatus::Ok;
    std::string error;
};

class ICanTransport {
public:
    virtual ~ICanTransport() = default;
    virtual std::string name() const = 0;
    virtual void open(const OutputSettings& settings) = 0;  // throws TransportError
    virtual void close() = 0;
    virtual SendResult send(const CanFrame& frame, std::chrono::nanoseconds timeout) = 0;
};

struct TransportType {
    std::string description;
    TransportCapabilities capabilities;
    // Interface-specific validation of output settings (CFG-SW-08).
    std::function<void(const OutputSettings&, std::vector<ConfigIssue>&)> validate;
    std::function<std::unique_ptr<ICanTransport>()> create;
};

class CanTransportRegistry {
public:
    static CanTransportRegistry& instance();
    void registerTransport(const std::string& name, TransportType type);
    const TransportType* find(const std::string& name) const;
    std::vector<std::string> names() const;

private:
    CanTransportRegistry();
    mutable std::mutex mu_;
    std::map<std::string, TransportType> types_;
};

// ---- in-process virtual bus -------------------------------------------------
// Named channels shared inside the process. Subscribers (e.g. the Gateway
// component) receive frames synchronously in send order.
class LoopbackBus {
public:
    using Listener = std::function<void(const CanFrame&)>;
    static std::shared_ptr<LoopbackBus> channel(const std::string& name);

    std::uint64_t subscribe(Listener l);
    void unsubscribe(std::uint64_t token);
    void publish(const CanFrame& f);
    // Publish to every listener except `excludeToken` (a node does not hear
    // its own transmissions, like a CAN controller without self-reception).
    void publish(const CanFrame& f, std::uint64_t excludeToken);
    std::uint64_t framesPublished() const;

private:
    mutable std::mutex mu_;
    std::map<std::uint64_t, Listener> listeners_;
    std::uint64_t nextToken_ = 1;
    std::uint64_t published_ = 0;
};

class LoopbackTransport : public ICanTransport {
public:
    std::string name() const override { return "loopback"; }
    void open(const OutputSettings& s) override;
    void close() override { bus_.reset(); }
    SendResult send(const CanFrame& f, std::chrono::nanoseconds) override;

private:
    std::shared_ptr<LoopbackBus> bus_;
    bool fd_ = false;
};

class CandumpFileTransport : public ICanTransport {
public:
    std::string name() const override { return "candump_file"; }
    void open(const OutputSettings& s) override;
    void close() override;
    SendResult send(const CanFrame& f, std::chrono::nanoseconds) override;
    ~CandumpFileTransport() override { close(); }

private:
    std::FILE* file_ = nullptr;
    std::string ifaceName_;
    bool fd_ = false;
};

}  // namespace vsecsim::replay
