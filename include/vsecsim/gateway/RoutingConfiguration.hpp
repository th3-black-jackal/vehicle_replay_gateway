// RoutingConfiguration component (UML: provides route_rules to the RoutingEngine).
// Vehicle-variant specific, loaded from JSON without code changes
// (SGW-SW-05, SGW-SW-16, GW-CONF-01). Validated before the gateway starts.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "vsecsim/gateway/NetworkInterface.hpp"
#include "vsecsim/replay/Dbc.hpp"

namespace vsecsim::gateway {

// A signal location inside a payload: taken from the DBC (message + signal)
// or given explicitly (start_bit, length, byte_order, ...).
struct SignalRef {
    std::string messageName;  // DBC message (informational for explicit layouts)
    replay::DbcSignal layout;
};

enum class RouteType { Pdu, Signal };
enum class FrameFormat { Auto, Classic, Fd };
enum class Encapsulation { None, SomeIp };

struct SomeIpSettings {
    std::uint16_t clientId = 0;
    std::uint8_t interfaceVersion = 1;
    std::uint8_t messageType = 0x02;  // NOTIFICATION
};

struct Destination {
    std::string interface;
    std::optional<std::uint32_t> id;  // default: source id (PDU) / DBC id (signal)
    std::optional<bool> extended;
    std::optional<std::size_t> length;  // pad / truncate to this length
    std::uint8_t padByte = 0x00;
    bool allowTruncate = false;
    FrameFormat frameFormat = FrameFormat::Auto;
    bool bitrateSwitch = false;
    Encapsulation encapsulation = Encapsulation::None;
    SomeIpSettings someip;
    std::optional<SignalRef> signal;  // signal routes
    double scale = 1.0, shift = 0.0;  // signal value mapping: dest = src * scale + shift
};

struct RouteSource {
    std::string interface;
    std::uint32_t id = 0;
    bool extended = false;
    std::optional<SignalRef> signal;  // signal routes
    Encapsulation decapsulate = Encapsulation::None;
};

struct Route {
    std::string name;
    RouteType type = RouteType::Pdu;
    RouteSource source;
    std::vector<Destination> destinations;
    std::string trafficClass = "default";
};

struct DefaultRoute {
    bool enabled = false;
    std::set<std::string> sourceInterfaces;  // empty = every interface
    std::vector<Destination> destinations;
    std::string trafficClass = "default";
};

struct SecurityCheckSpec {
    enum class Type { Length, Checksum, Counter, RateLimit, Mac };
    enum class Algorithm { Sum8, Xor8, Crc8SaeJ1850 };
    Type type = Type::Length;
    // length
    std::size_t minLength = 0, maxLength = 0;
    // checksum
    Algorithm algorithm = Algorithm::Sum8;
    std::size_t byte = 0, from = 0, to = 0;  // checksum byte; data range [from, to) without the checksum byte
    // counter (alive counter in the low `bits` of `byte`)
    unsigned bits = 8, maxStep = 1;
    // rate limit (token bucket)
    double maxPerSecond = 0, burst = 1;
    // MAC (truncated HMAC-SHA256, SecOC-style) + freshness byte
    std::vector<std::uint8_t> key;
    std::size_t macByte = 0, macLength = 4, freshnessByte = 0;
    std::string describe() const;
};

struct SecurityRule {
    std::string name;
    std::string interface;
    std::set<std::uint32_t> ids;  // empty = all identifiers on the interface
    std::vector<SecurityCheckSpec> checks;
};

struct DiagTarget {
    std::string name;
    std::uint32_t requestId = 0;
    std::set<std::uint32_t> responseIds;
    std::vector<std::string> interfaces;  // > 1 => functional (one-to-many) addressing
    bool extended = false;
};

struct DiagnosticSettings {
    bool enabled = false;
    std::string testerInterface;  // optional; the in-process DiagnosticPort is always available
    std::vector<DiagTarget> targets;
    TimeNs responseTimeoutNs = 2 * kNsPerSec;
    std::string trafficClass = "default";
};

enum class QueueOrder { Fifo, Priority };
enum class OverflowPolicy { DropNewest, DropOldest };

struct QueueSettings {
    QueueOrder order = QueueOrder::Fifo;
    std::size_t capacity = 256;
    OverflowPolicy overflow = OverflowPolicy::DropNewest;
    unsigned maxRetries = 0;
    TimeNs retryDelayNs = kNsPerMs;
    std::size_t ingressCapacity = 65536;
};

struct LogSettings {
    std::string recordPath;  // per-message CSV
    std::string reportPath;  // JSON report written at stop
    std::size_t keepRecords = 10000;
};

struct GatewayConfig {
    std::string configVersion;
    std::string variant;
    std::string sourceFile;
    std::string dbcPath;
    std::shared_ptr<const replay::DbcDatabase> dbc;  // optional
    std::vector<InterfaceSettings> interfaces;
    std::vector<Route> routes;
    DefaultRoute defaultRoute;
    std::vector<SecurityRule> security;
    DiagnosticSettings diagnostics;
    QueueSettings queues;
    std::map<std::string, TimeNs> trafficClasses;  // name -> max latency (always has "default")
    LogSettings log;
    std::string snapshotId;

    const InterfaceSettings* findInterface(const std::string& id) const;
    json::Value toJson() const;
};

struct GatewayConfigResult {
    std::shared_ptr<const GatewayConfig> config;
    std::vector<ConfigIssue> issues;
    bool ok() const { return config != nullptr; }
    std::string describeIssues() const;
};

class GatewayConfigParser {
public:
    GatewayConfigResult parse(const std::string& jsonText, const std::string& baseDir,
                              const std::string& sourceFile = "") const;
    GatewayConfigResult parseFile(const std::string& path) const;
};

const char* toString(RouteType t);
const char* toString(QueueOrder o);

}  // namespace vsecsim::gateway
