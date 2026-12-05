#include "vsecsim/gateway/FrameParser.hpp"

#include <cstdio>

namespace vsecsim::gateway {

std::string FrameParser::validate(const GatewayMessage& m, const InterfaceSettings& iface) {
    if (m.network != iface.network)
        return std::string("network type ") + toString(m.network) + " does not match interface type " +
               toString(iface.network);
    const NetworkLimits lim = limitsOf(m.network);
    const std::size_t n = m.payload.size();
    char buf[96];
    switch (m.network) {
        case NetworkType::Can:
        case NetworkType::CanFd:
            if (m.fd && m.network == NetworkType::Can) return "CAN FD frame on a classic CAN interface";
            if (!m.fd && m.bitrateSwitch) return "BRS flag set on a classic frame";
            if (m.fd ? (n > 64 || !CanFrame::isValidFdLength(n)) : n > 8) {
                std::snprintf(buf, sizeof buf, "invalid payload length %zu for %s frame", n, m.fd ? "CAN FD" : "CAN");
                return buf;
            }
            if (m.extended ? m.id > lim.maxExtendedId : m.id > lim.maxId) {
                std::snprintf(buf, sizeof buf, "identifier 0x%X out of range for %s format", m.id,
                              m.extended ? "extended" : "standard");
                return buf;
            }
            return {};
        case NetworkType::Lin:
            if (m.extended || m.fd) return "LIN frames have no extended / FD format";
            if (m.id > lim.maxId) return "LIN frame identifier exceeds 0x3F";
            if (n < 1 || n > 8) return "LIN response must carry 1..8 bytes";
            return {};
        case NetworkType::FlexRay:
            if (m.extended || m.fd) return "FlexRay frames have no extended / FD format";
            if (m.id < 1 || m.id > lim.maxId) return "FlexRay slot identifier must be 1..2047";
            if (n > lim.maxPayload || n % 2 != 0) return "FlexRay payload must be an even number of bytes <= 254";
            return {};
        case NetworkType::Ethernet:
            if (m.extended || m.fd) return "Ethernet messages have no extended / FD format";
            if (n > lim.maxPayload) return "Ethernet payload exceeds 1500 bytes";
            return {};
    }
    return "unknown network type";
}

}  // namespace vsecsim::gateway
