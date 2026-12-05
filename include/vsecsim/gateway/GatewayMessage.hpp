// Gateway message model (SGW-SW-01, SGW-SW-03): one representation for every
// network technology the gateway connects.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"

namespace vsecsim::gateway {

using replay::CanFrame;
using replay::TimeNs;
using replay::kNsPerMs;
using replay::kNsPerSec;
using replay::kNsPerUs;

enum class NetworkType { Can, CanFd, Lin, FlexRay, Ethernet };

const char* toString(NetworkType t);
std::optional<NetworkType> networkTypeFromString(const std::string& s);

// Identifier ranges / payload limits per network technology.
struct NetworkLimits {
    std::uint32_t maxId;           // largest valid identifier (standard CAN: 0x7FF)
    std::uint32_t maxExtendedId;   // 0 when the network has no extended identifiers
    std::size_t maxPayload;
};
NetworkLimits limitsOf(NetworkType t);

struct GatewayMessage {
    std::string sourceInterface;  // interface the message was received on
    NetworkType network = NetworkType::Can;
    // CAN / CAN FD: arbitration ID; LIN: frame ID (0..63); FlexRay: slot ID;
    // Ethernet: SOME/IP message ID (service << 16 | method).
    std::uint32_t id = 0;
    bool extended = false;       // CAN 29-bit identifier
    bool fd = false;             // CAN FD frame format
    bool bitrateSwitch = false;  // CAN FD BRS
    std::vector<std::uint8_t> payload;
    TimeNs rxTime = 0;  // steady-clock ns at reception
    std::uint64_t seq = 0;

    static GatewayMessage fromCanFrame(const CanFrame& f, const std::string& iface, NetworkType net);
    CanFrame toCanFrame() const;  // CAN / CAN FD only
    std::string idString() const;  // "0x0B4", "0x00000200x" (x = extended)
    std::string describe() const;  // "iface 0x0B4 [8] 0011..."
};

TimeNs steadyNowNs();

// Approximate time on the wire of one frame, used by the bandwidth model of the
// virtual interfaces (0 bitrate => no limit).
TimeNs airtimeNs(NetworkType net, std::size_t payloadLen, bool extended, bool fd, std::uint32_t bitrate,
                 std::uint32_t dataBitrate);

std::string hexBytes(const std::vector<std::uint8_t>& v);

}  // namespace vsecsim::gateway
