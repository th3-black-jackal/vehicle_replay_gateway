#include "vsecsim/replay/CanTransport.hpp"

#include <chrono>

namespace vsecsim::replay {

#if defined(__linux__)
// Defined in SocketCanTransport.cpp (Linux only; SRS NFR-6: OS code stays in backends).
TransportType makeSocketCanTransportType();
#endif

CanTransportRegistry& CanTransportRegistry::instance() {
    static CanTransportRegistry reg;
    return reg;
}

CanTransportRegistry::CanTransportRegistry() {
    TransportType loop;
    loop.description = "In-process virtual CAN bus (Gateway ECU integration, all platforms)";
    loop.capabilities.canFd = true;
    loop.capabilities.isVirtual = true;
    loop.validate = [](const OutputSettings& s, std::vector<ConfigIssue>& issues) {
        if (!s.options.isNull() && !(s.options.isObject() && s.options.asObject().empty()))
            issues.push_back({"output.options", "loopback transport takes no options"});
    };
    loop.create = [] { return std::unique_ptr<ICanTransport>(new LoopbackTransport()); };
    types_["loopback"] = std::move(loop);

    TransportType file;
    file.description = "Write frames to a candump-format log file";
    file.capabilities.canFd = true;
    file.capabilities.isVirtual = true;
    file.validate = [](const OutputSettings& s, std::vector<ConfigIssue>& issues) {
        if (s.options.isNull()) return;
        if (!s.options.isObject()) { issues.push_back({"output.options", "must be an object"}); return; }
        for (const auto& kv : s.options.asObject()) {
            if (kv.first == "interface_name") {
                if (!kv.second.isString() || kv.second.asString().empty())
                    issues.push_back({"output.options.interface_name", "must be a non-empty string"});
            } else {
                issues.push_back({"output.options." + kv.first, "unknown option for candump_file"});
            }
        }
    };
    file.create = [] { return std::unique_ptr<ICanTransport>(new CandumpFileTransport()); };
    types_["candump_file"] = std::move(file);

#if defined(__linux__)
    types_["socketcan"] = makeSocketCanTransportType();
#endif
}

void CanTransportRegistry::registerTransport(const std::string& name, TransportType type) {
    std::lock_guard<std::mutex> lk(mu_);
    types_[name] = std::move(type);
}

const TransportType* CanTransportRegistry::find(const std::string& name) const {
    std::lock_guard<std::mutex> lk(mu_);
    auto it = types_.find(name);
    return it == types_.end() ? nullptr : &it->second;
}

std::vector<std::string> CanTransportRegistry::names() const {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<std::string> out;
    for (const auto& kv : types_) out.push_back(kv.first);
    return out;
}

// ------------------------------------------------------------ loopback bus
std::shared_ptr<LoopbackBus> LoopbackBus::channel(const std::string& name) {
    static std::mutex mu;
    static std::map<std::string, std::weak_ptr<LoopbackBus>> buses;
    std::lock_guard<std::mutex> lk(mu);
    auto& w = buses[name];
    if (auto sp = w.lock()) return sp;
    auto sp = std::make_shared<LoopbackBus>();
    w = sp;
    return sp;
}

std::uint64_t LoopbackBus::subscribe(Listener l) {
    std::lock_guard<std::mutex> lk(mu_);
    std::uint64_t t = nextToken_++;
    listeners_[t] = std::move(l);
    return t;
}

void LoopbackBus::unsubscribe(std::uint64_t token) {
    std::lock_guard<std::mutex> lk(mu_);
    listeners_.erase(token);
}

void LoopbackBus::publish(const CanFrame& f) { publish(f, 0); }

void LoopbackBus::publish(const CanFrame& f, std::uint64_t excludeToken) {
    std::map<std::uint64_t, Listener> copy;
    {
        std::lock_guard<std::mutex> lk(mu_);
        ++published_;
        copy = listeners_;
    }
    for (auto& kv : copy)
        if (kv.first != excludeToken) kv.second(f);
}

std::uint64_t LoopbackBus::framesPublished() const {
    std::lock_guard<std::mutex> lk(mu_);
    return published_;
}

void LoopbackTransport::open(const OutputSettings& s) {
    if (s.channel.empty()) throw TransportError("loopback transport requires a channel name");
    bus_ = LoopbackBus::channel(s.channel);
    fd_ = s.mode == CanMode::Fd;
}

SendResult LoopbackTransport::send(const CanFrame& f, std::chrono::nanoseconds) {
    if (!bus_) return {SendStatus::Error, "transport not open"};
    if (f.fd && !fd_) return {SendStatus::Error, "CAN FD frame on classic CAN channel"};
    bus_->publish(f);
    return {};
}

// ------------------------------------------------------------ candump file
void CandumpFileTransport::open(const OutputSettings& s) {
    if (s.channel.empty()) throw TransportError("candump_file transport requires a file path in output.channel");
    file_ = std::fopen(s.channel.c_str(), "w");
    if (!file_) throw TransportError("cannot open '" + s.channel + "' for writing");
    ifaceName_ = "vcan0";
    if (const json::Value* v = s.options.find("interface_name"); v && v->isString()) ifaceName_ = v->asString();
    fd_ = s.mode == CanMode::Fd;
}

void CandumpFileTransport::close() {
    if (file_) {
        std::fclose(file_);
        file_ = nullptr;
    }
}

SendResult CandumpFileTransport::send(const CanFrame& f, std::chrono::nanoseconds) {
    if (!file_) return {SendStatus::Error, "transport not open"};
    if (f.fd && !fd_) return {SendStatus::Error, "CAN FD frame on classic CAN channel"};
    auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::system_clock::now().time_since_epoch())
                   .count();
    if (std::fprintf(file_, "(%s) %s %s\n", formatSeconds(now).c_str(), ifaceName_.c_str(),
                     f.toCandump().c_str()) < 0)
        return {SendStatus::Error, "write to candump file failed"};
    return {};
}

}  // namespace vsecsim::replay
