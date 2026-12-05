#include "vsecsim/gateway/MessageTransformation.hpp"

#include <algorithm>
#include <cstdio>

namespace vsecsim::gateway {

MessageTransformation::MessageTransformation(std::shared_ptr<const GatewayConfig> cfg) : cfg_(std::move(cfg)) {}

namespace {
std::size_t nextFdLength(std::size_t n) {
    static const std::size_t L[] = {12, 16, 20, 24, 32, 48, 64};
    if (n <= 8) return n;
    for (auto l : L)
        if (n <= l) return l;
    return 0;
}
}  // namespace

// Frame-format conversion for the destination network (common to all routes).
bool MessageTransformation::finishFormat(const Destination* dest, const InterfaceSettings& di, bool srcFd,
                                         bool srcBrs, GatewayMessage& o, std::string& conv, std::string& why) {
    const std::uint8_t pad = dest ? dest->padByte : 0;
    const FrameFormat ff = dest ? dest->frameFormat : FrameFormat::Auto;
    o.network = di.network;
    switch (di.network) {
        case NetworkType::Can:
            o.fd = o.bitrateSwitch = false;
            if (o.payload.size() > 8) {
                why = std::to_string(o.payload.size()) + "-byte payload does not fit classic CAN (set length + allow_truncate)";
                return false;
            }
            break;
        case NetworkType::CanFd: {
            o.fd = ff == FrameFormat::Fd || (ff == FrameFormat::Auto && (srcFd || o.payload.size() > 8));
            if (!o.fd && o.payload.size() > 8) {
                why = "frame_format 'classic' cannot carry more than 8 bytes";
                return false;
            }
            if (o.fd) {
                std::size_t n = nextFdLength(o.payload.size());
                if (n == 0) { why = "payload exceeds 64 bytes"; return false; }
                if (n != o.payload.size()) {
                    conv += " pad->" + std::to_string(n);
                    o.payload.resize(n, pad);
                }
                o.bitrateSwitch = (dest && dest->bitrateSwitch) || (ff == FrameFormat::Auto && srcFd && srcBrs);
            } else {
                o.bitrateSwitch = false;
            }
            break;
        }
        case NetworkType::Lin:
            o.fd = o.bitrateSwitch = o.extended = false;
            if (o.payload.empty() || o.payload.size() > 8) { why = "LIN response must be 1..8 bytes"; return false; }
            break;
        case NetworkType::FlexRay:
            o.fd = o.bitrateSwitch = o.extended = false;
            if (o.payload.size() % 2) {
                o.payload.push_back(pad);
                conv += " pad->even";
            }
            if (o.payload.size() > 254) { why = "payload exceeds 254 bytes"; return false; }
            break;
        case NetworkType::Ethernet:
            o.fd = o.bitrateSwitch = o.extended = false;
            if (dest && dest->encapsulation == Encapsulation::SomeIp) {
                // SOME/IP header: Message ID, Length (8 + payload), Request ID (client, session),
                // protocol version 1, interface version, message type, return code.
                std::uint16_t& session = someipSession_[di.id + "/" + std::to_string(o.id)];
                session = static_cast<std::uint16_t>(session == 0xFFFF ? 1 : session + 1);
                const std::uint32_t len = static_cast<std::uint32_t>(8 + o.payload.size());
                std::vector<std::uint8_t> h = {
                    static_cast<std::uint8_t>(o.id >> 24), static_cast<std::uint8_t>(o.id >> 16),
                    static_cast<std::uint8_t>(o.id >> 8),  static_cast<std::uint8_t>(o.id),
                    static_cast<std::uint8_t>(len >> 24),  static_cast<std::uint8_t>(len >> 16),
                    static_cast<std::uint8_t>(len >> 8),   static_cast<std::uint8_t>(len),
                    static_cast<std::uint8_t>(dest->someip.clientId >> 8), static_cast<std::uint8_t>(dest->someip.clientId),
                    static_cast<std::uint8_t>(session >> 8), static_cast<std::uint8_t>(session),
                    0x01, dest->someip.interfaceVersion, dest->someip.messageType, 0x00};
                o.payload.insert(o.payload.begin(), h.begin(), h.end());
                conv += " someip-encapsulate";
            }
            if (o.payload.size() > 1500) { why = "payload exceeds 1500 bytes"; return false; }
            break;
    }
    const NetworkLimits lim = limitsOf(di.network);
    if (o.extended ? o.id > lim.maxExtendedId : o.id > lim.maxId) {
        char b[80];
        std::snprintf(b, sizeof b, "identifier 0x%X not valid on %s", o.id, toString(di.network));
        why = b;
        return false;
    }
    return true;
}

bool MessageTransformation::convertPdu(const GatewayMessage& in, const Route* route, const Destination& dest,
                                       const InterfaceSettings& di, GatewayMessage& o, std::string& conv,
                                       std::string& why) {
    o.payload = in.payload;
    if (route && route->source.decapsulate == Encapsulation::SomeIp) {
        if (o.payload.size() < kSomeIpHeader) { why = "message shorter than a SOME/IP header"; return false; }
        const std::uint32_t len = (std::uint32_t(o.payload[4]) << 24) | (std::uint32_t(o.payload[5]) << 16) |
                                  (std::uint32_t(o.payload[6]) << 8) | o.payload[7];
        if (len < 8 || len - 8 != o.payload.size() - kSomeIpHeader) { why = "SOME/IP length field mismatch"; return false; }
        o.payload.erase(o.payload.begin(), o.payload.begin() + kSomeIpHeader);
        conv += " someip-decapsulate";
    }
    const bool canLike = di.network == NetworkType::Can || di.network == NetworkType::CanFd;
    o.id = dest.id.value_or(in.id);
    o.extended = dest.extended.value_or(canLike && (in.network == NetworkType::Can || in.network == NetworkType::CanFd)
                                            ? in.extended
                                            : false);
    if (o.id != in.id) {
        char b[48];
        std::snprintf(b, sizeof b, " id 0x%X->0x%X", in.id, o.id);
        conv += b;
    }
    if (dest.length) {
        const std::size_t n = *dest.length;
        if (o.payload.size() > n) {
            bool lossy = std::any_of(o.payload.begin() + static_cast<long>(n), o.payload.end(),
                                     [](std::uint8_t b) { return b != 0; });
            if (lossy && !dest.allowTruncate) {
                why = "truncating to " + std::to_string(n) + " bytes would drop non-zero data (allow_truncate=false)";
                return false;
            }
            conv += " truncate->" + std::to_string(n);
        } else if (o.payload.size() < n) {
            conv += " pad->" + std::to_string(n);
        }
        o.payload.resize(n, dest.padByte);
    }
    return finishFormat(&dest, di, in.fd, in.bitrateSwitch, o, conv, why);
}

void MessageTransformation::transform(const GatewayMessage& in, const RouteDecision& d, const std::string& checks,
                                      std::vector<OutboundMessage>& out, std::vector<TransformFailure>& fails) {
    auto emit = [&](const std::string& iface, GatewayMessage&& o, std::string conv) {
        OutboundMessage ob;
        ob.destInterface = iface;
        o.sourceInterface = in.sourceInterface;
        o.rxTime = in.rxTime;
        o.seq = in.seq;
        ob.msg = std::move(o);
        ob.routeLabel = d.label;
        ob.conversion = conv.empty() ? "none" : conv.substr(conv[0] == ' ' ? 1 : 0);
        ob.checks = checks;
        ob.trafficClass = d.trafficClass;
        ob.sourceInterface = in.sourceInterface;
        ob.sourceId = in.idString();
        ob.sourceLength = in.payload.size();
        ob.rxTime = in.rxTime;
        ob.seq = in.seq;
        out.push_back(std::move(ob));
    };
    auto fail = [&](const std::string& iface, const std::string& why) {
        fails.push_back({iface, d.label, d.trafficClass, why});
    };

    if (d.kind == RouteDecision::Kind::DiagRequest || d.kind == RouteDecision::Kind::DiagResponse) {
        for (const auto& iface : d.passthroughInterfaces) {
            const InterfaceSettings* di = cfg_->findInterface(iface);
            GatewayMessage o = in;
            std::string conv = "diagnostic passthrough", why;
            if (!di) {  // the in-process DiagnosticPort
                emit(iface, std::move(o), conv);
                continue;
            }
            if (finishFormat(nullptr, *di, in.fd, in.bitrateSwitch, o, conv, why)) emit(iface, std::move(o), conv);
            else fail(iface, why);
        }
        return;
    }

    const bool signalRoute = d.route && d.route->type == RouteType::Signal;
    double value = 0;
    if (signalRoute) {
        const auto& layout = d.route->source.signal->layout;
        if (!replay::DbcDatabase::fits(layout, in.payload.size())) {
            for (const Destination* dest : d.destinations) fail(dest->interface, "source payload too short for signal " + layout.name);
            return;
        }
        value = replay::DbcDatabase::decodeSignal(layout, in.payload.data(), in.payload.size());
    }

    for (const Destination* dest : d.destinations) {
        const InterfaceSettings* di = cfg_->findInterface(dest->interface);
        if (!di) { fail(dest->interface, "unknown destination interface"); continue; }
        GatewayMessage o;
        std::string conv = std::string(" ") + toString(in.network) + "->" + toString(di->network), why;
        if (!signalRoute) {
            if (convertPdu(in, d.route, *dest, *di, o, conv, why)) emit(dest->interface, std::move(o), conv);
            else fail(dest->interface, why);
            continue;
        }
        // Signal-level routing into the destination shadow message.
        const double mapped = value * dest->scale + dest->shift;
        o.id = *dest->id;
        o.extended = dest->extended.value_or(false);
        auto& buf = shadow_[{dest->interface, o.id}];
        if (buf.size() != *dest->length) buf.assign(*dest->length, dest->padByte);
        why = replay::DbcDatabase::encodeSignal(dest->signal->layout, mapped, buf.data(), buf.size());
        if (!why.empty()) {
            fail(dest->interface, "signal " + dest->signal->layout.name + ": " + why);
            continue;
        }
        o.payload = buf;
        conv += " signal " + d.route->source.signal->layout.name + "->" + dest->signal->layout.name;
        if (finishFormat(dest, *di, false, false, o, conv, why)) emit(dest->interface, std::move(o), conv);
        else fail(dest->interface, why);
    }
}

}  // namespace vsecsim::gateway
