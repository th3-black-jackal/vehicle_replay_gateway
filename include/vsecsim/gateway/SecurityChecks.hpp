// SecurityChecks component (UML: valid_message -> RoutingEngine, check_results ->
// EventAndRouteLogger). SGW-SW-11/12, GW-SEC-01, GW-FILT-01.
//
// Configured rules (interface + identifier set) apply checks before a message
// may cross the gateway boundary:
//   length     – payload length window
//   checksum   – sum8 / xor8 / CRC-8 SAE J1850 over a byte range
//   counter    – alive counter must advance by 1..max_step (frozen / skipped => fail)
//   rate_limit – token bucket per identifier (flooding / DoS)
//   mac        – truncated HMAC-SHA256 over (ID || payload without MAC) plus a
//                freshness byte that must increase (replay protection), SecOC-style
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include "vsecsim/gateway/RoutingConfiguration.hpp"

namespace vsecsim::gateway {

struct CheckResult {
    bool pass = true;
    std::string summary;  // "rule/check=pass;..." (empty when no rule matched)
    std::string reason;   // first failure
};

class SecurityChecks {
public:
    explicit SecurityChecks(std::shared_ptr<const GatewayConfig> cfg);
    // Not thread-safe: called from the gateway processing thread only.
    CheckResult evaluate(const GatewayMessage& m);

private:
    struct Bucket { double tokens = 0; TimeNs last = 0; bool init = false; };
    using Key = std::tuple<std::size_t, std::size_t, std::uint32_t>;  // rule, check, id
    std::string run(const SecurityCheckSpec& c, const Key& key, const GatewayMessage& m);

    std::shared_ptr<const GatewayConfig> cfg_;
    std::map<std::string, std::vector<std::size_t>> rulesByInterface_;
    std::map<Key, Bucket> buckets_;
    std::map<Key, unsigned> lastCounter_;
    std::map<Key, unsigned> lastFreshness_;
};

// Helpers (also used by tests and simulated ECUs to produce valid traffic).
std::array<std::uint8_t, 32> sha256(const std::uint8_t* data, std::size_t len);
std::array<std::uint8_t, 32> hmacSha256(const std::vector<std::uint8_t>& key, const std::vector<std::uint8_t>& data);
std::uint8_t computeChecksum(SecurityCheckSpec::Algorithm alg, const std::vector<std::uint8_t>& payload,
                             std::size_t from, std::size_t to);
// Bytes authenticated by the MAC check: 4-byte big-endian ID || payload without the MAC bytes.
std::vector<std::uint8_t> macInput(const GatewayMessage& m, std::size_t macByte, std::size_t macLength);

}  // namespace vsecsim::gateway
