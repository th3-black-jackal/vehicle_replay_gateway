#include "vsecsim/gateway/GatewayMessage.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace vsecsim::gateway {

const char* toString(NetworkType t) {
    switch (t) {
        case NetworkType::Can: return "can";
        case NetworkType::CanFd: return "can_fd";
        case NetworkType::Lin: return "lin";
        case NetworkType::FlexRay: return "flexray";
        case NetworkType::Ethernet: return "ethernet";
    }
    return "?";
}

std::optional<NetworkType> networkTypeFromString(const std::string& s) {
    if (s == "can") return NetworkType::Can;
    if (s == "can_fd") return NetworkType::CanFd;
    if (s == "lin") return NetworkType::Lin;
    if (s == "flexray") return NetworkType::FlexRay;
    if (s == "ethernet") return NetworkType::Ethernet;
    return std::nullopt;
}

NetworkLimits limitsOf(NetworkType t) {
    switch (t) {
        case NetworkType::Can: return {0x7FF, 0x1FFFFFFF, 8};
        case NetworkType::CanFd: return {0x7FF, 0x1FFFFFFF, 64};
        case NetworkType::Lin: return {0x3F, 0, 8};
        case NetworkType::FlexRay: return {2047, 0, 254};
        case NetworkType::Ethernet: return {0xFFFFFFFF, 0, 1500};
    }
    return {0, 0, 0};
}

GatewayMessage GatewayMessage::fromCanFrame(const CanFrame& f, const std::string& iface, NetworkType net) {
    GatewayMessage m;
    m.sourceInterface = iface;
    m.network = net;
    m.id = f.id;
    m.extended = f.extended;
    m.fd = f.fd;
    m.bitrateSwitch = f.bitrateSwitch;
    m.payload.assign(f.data.begin(), f.data.begin() + f.len);
    return m;
}

CanFrame GatewayMessage::toCanFrame() const {
    CanFrame f;
    f.id = id;
    f.extended = extended;
    f.fd = fd;
    f.bitrateSwitch = bitrateSwitch;
    f.len = static_cast<std::uint8_t>(payload.size() > 64 ? 64 : payload.size());
    for (std::size_t i = 0; i < f.len; ++i) f.data[i] = payload[i];
    return f;
}

std::string GatewayMessage::idString() const {
    char b[24];
    if (network == NetworkType::Ethernet) std::snprintf(b, sizeof b, "0x%08X", id);
    else if (extended) std::snprintf(b, sizeof b, "0x%08Xx", id);
    else std::snprintf(b, sizeof b, "0x%03X", id);
    return b;
}

std::string hexBytes(const std::vector<std::uint8_t>& v) {
    static const char* d = "0123456789ABCDEF";
    std::string s;
    s.reserve(v.size() * 2);
    for (auto b : v) {
        s += d[b >> 4];
        s += d[b & 15];
    }
    return s;
}

std::string GatewayMessage::describe() const {
    return sourceInterface + " " + idString() + (fd ? " FD" : "") + " [" + std::to_string(payload.size()) + "] " +
           hexBytes(payload);
}

TimeNs steadyNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

TimeNs airtimeNs(NetworkType net, std::size_t len, bool extended, bool fd, std::uint32_t bitrate,
                 std::uint32_t dataBitrate) {
    if (bitrate == 0) return 0;
    const double n = static_cast<double>(len);
    auto ns = [](double bits, double rate) { return bits / rate * 1e9; };
    double t = 0;
    switch (net) {
        case NetworkType::Can:
        case NetworkType::CanFd:
            if (fd) {
                // Arbitration + control at nominal rate, data + CRC at data rate (worst-case stuffing ~ +10%).
                const double arb = (extended ? 48.0 : 29.0) * 1.1;
                const double data = (8.0 * n + (n > 16 ? 28.0 : 24.0)) * 1.1;
                t = ns(arb, bitrate) + ns(data, dataBitrate ? dataBitrate : bitrate);
            } else {
                // 44 (standard) / 64 (extended) overhead bits + data, worst-case stuffing ~ +20%, 3-bit IFS.
                t = ns(((extended ? 64.0 : 44.0) + 8.0 * n) * 1.2 + 3.0, bitrate);
            }
            break;
        case NetworkType::Lin:
            // Header (34 bits) + response (10 bits per byte incl. checksum), 40% inter-byte space allowance.
            t = ns((34.0 + 10.0 * (n + 1.0)) * 1.4, bitrate);
            break;
        case NetworkType::FlexRay:
            t = ns(80.0 + 10.0 * n, bitrate);  // byte start sequences + header/trailer
            break;
        case NetworkType::Ethernet: {
            const double frame = std::max(64.0, n + 8.0 /*UDP*/ + 20.0 /*IP*/ + 18.0 /*MAC+FCS*/);
            t = ns((frame + 20.0 /*preamble + IFG*/) * 8.0, bitrate);
            break;
        }
    }
    return static_cast<TimeNs>(t);
}

}  // namespace vsecsim::gateway
