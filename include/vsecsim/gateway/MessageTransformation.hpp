// MessageTransformation component (UML: conversion_needed -> converted_message).
//  * SGW-SW-06 / GW-ROUTE-02: PDU routes forward the complete payload.
//  * SGW-SW-07 / GW-ROUTE-03: signal routes extract the source signal, map it,
//    and place it into the destination message (a per-destination shadow buffer,
//    so several signal routes can compose one destination message).
//  * SGW-SW-09 / GW-ROUTE-04: conversion to the destination network format:
//    identifier, frame format (CAN / CAN FD), length (pad / guarded truncate),
//    and SOME/IP (de)encapsulation for automotive Ethernet.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "vsecsim/gateway/RoutingEngine.hpp"

namespace vsecsim::gateway {

struct OutboundMessage {
    std::string destInterface;
    GatewayMessage msg;         // in destination format
    std::string routeLabel;
    std::string conversion;
    std::string checks;
    std::string trafficClass = "default";
    // source context for the route record
    std::string sourceInterface;
    std::string sourceId;
    std::size_t sourceLength = 0;
    TimeNs rxTime = 0;
    std::uint64_t seq = 0;
    unsigned attempts = 0;
};

struct TransformFailure {
    std::string destInterface;
    std::string routeLabel;
    std::string trafficClass;
    std::string reason;
};

class MessageTransformation {
public:
    explicit MessageTransformation(std::shared_ptr<const GatewayConfig> cfg);
    // Not thread-safe (shadow buffers): processing thread only.
    void transform(const GatewayMessage& in, const RouteDecision& d, const std::string& checks,
                   std::vector<OutboundMessage>& out, std::vector<TransformFailure>& failures);

    static constexpr std::size_t kSomeIpHeader = 16;

private:
    bool convertPdu(const GatewayMessage& in, const Route* route, const Destination& dest,
                    const InterfaceSettings& di, GatewayMessage& o, std::string& conv, std::string& why);
    bool finishFormat(const Destination* dest, const InterfaceSettings& di, bool sourceFd, bool sourceBrs,
                      GatewayMessage& o, std::string& conv, std::string& why);

    std::shared_ptr<const GatewayConfig> cfg_;
    std::map<std::pair<std::string, std::uint32_t>, std::vector<std::uint8_t>> shadow_;
    std::map<std::string, std::uint16_t> someipSession_;
};

}  // namespace vsecsim::gateway
