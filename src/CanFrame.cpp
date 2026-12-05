#include "vsecsim/replay/CanFrame.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace vsecsim::replay {

bool CanFrame::isValidFdLength(std::size_t n) {
    if (n <= 8) return true;
    switch (n) {
        case 12: case 16: case 20: case 24: case 32: case 48: case 64: return true;
        default: return false;
    }
}

std::string CanFrame::toCandump() const {
    char buf[16];
    std::string s;
    if (extended) std::snprintf(buf, sizeof buf, "%08X", static_cast<unsigned>(id));
    else std::snprintf(buf, sizeof buf, "%03X", static_cast<unsigned>(id));
    s += buf;
    if (fd) {
        unsigned flags = bitrateSwitch ? 1u : 0u;
        std::snprintf(buf, sizeof buf, "##%X", flags);
        s += buf;
    } else {
        s += '#';
    }
    for (std::size_t i = 0; i < len; ++i) {
        std::snprintf(buf, sizeof buf, "%02X", data[i]);
        s += buf;
    }
    return s;
}

bool operator==(const CanFrame& a, const CanFrame& b) {
    return a.id == b.id && a.extended == b.extended && a.fd == b.fd &&
           a.bitrateSwitch == b.bitrateSwitch && a.len == b.len &&
           std::memcmp(a.data.data(), b.data.data(), a.len) == 0;
}

std::optional<TimeNs> parseDecimalTime(const std::string& text, TimeNs unitScale) {
    if (text.empty() || unitScale <= 0) return std::nullopt;
    std::size_t i = 0;
    bool neg = false;
    if (text[i] == '-' || text[i] == '+') { neg = text[i] == '-'; ++i; }
    if (i >= text.size()) return std::nullopt;

    // Exponent notation: fall back to floating point (rare in logs).
    if (text.find_first_of("eE") != std::string::npos) {
        char* end = nullptr;
        double d = std::strtod(text.c_str(), &end);
        if (end == text.c_str() || *end != '\0' || !std::isfinite(d)) return std::nullopt;
        double ns = d * static_cast<double>(unitScale);
        if (std::fabs(ns) > 9.0e18) return std::nullopt;
        return static_cast<TimeNs>(std::llround(ns));
    }

    TimeNs whole = 0;
    bool anyDigit = false;
    for (; i < text.size() && text[i] >= '0' && text[i] <= '9'; ++i) {
        anyDigit = true;
        if (whole > (std::numeric_limits<TimeNs>::max() / 10 - 9) / unitScale) return std::nullopt;
        whole = whole * 10 + (text[i] - '0');
    }
    TimeNs result = whole * unitScale;
    if (i < text.size() && text[i] == '.') {
        ++i;
        TimeNs scale = unitScale;
        for (; i < text.size() && text[i] >= '0' && text[i] <= '9'; ++i) {
            anyDigit = true;
            scale /= 10;  // digits beyond ns resolution are truncated
            result += (text[i] - '0') * scale;
        }
    }
    if (!anyDigit || i != text.size()) return std::nullopt;
    return neg ? -result : result;
}

std::string formatSeconds(TimeNs t) {
    char buf[48];
    bool neg = t < 0;
    std::uint64_t a = neg ? static_cast<std::uint64_t>(-(t + 1)) + 1u : static_cast<std::uint64_t>(t);
    std::snprintf(buf, sizeof buf, "%s%llu.%06llu", neg ? "-" : "",
                  static_cast<unsigned long long>(a / 1'000'000'000ull),
                  static_cast<unsigned long long>((a % 1'000'000'000ull) / 1000ull));
    return buf;
}

}  // namespace vsecsim::replay
