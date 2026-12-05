// FrameParser component (UML: received_frame -> valid_message).
// SGW-SW-04: structural validity for the source network before routing.
#pragma once

#include <string>

#include "vsecsim/gateway/GatewayMessage.hpp"
#include "vsecsim/gateway/NetworkInterface.hpp"

namespace vsecsim::gateway {

class FrameParser {
public:
    // Returns an empty string when the message is structurally valid for the
    // interface it arrived on, otherwise the reason it is invalid.
    static std::string validate(const GatewayMessage& m, const InterfaceSettings& iface);
};

}  // namespace vsecsim::gateway
