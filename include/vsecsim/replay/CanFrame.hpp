// Common data types shared by all SignalReplay sub-components.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace vsecsim::replay {

// All replay time values are integer nanoseconds to keep microsecond source
// timestamps (e.g. WASA's 1780480412.007036) exact.
using TimeNs = std::int64_t;

constexpr TimeNs kNsPerUs = 1'000;
constexpr TimeNs kNsPerMs = 1'000'000;
constexpr TimeNs kNsPerSec = 1'000'000'000;

struct CanFrame {
    static constexpr std::uint8_t kMaxClassicLen = 8;
    static constexpr std::uint8_t kMaxFdLen = 64;

    std::uint32_t id = 0;        // 11-bit or 29-bit identifier (no flag bits)
    bool extended = false;       // 29-bit identifier
    bool fd = false;             // CAN FD frame
    bool bitrateSwitch = false;  // CAN FD BRS flag
    std::uint8_t len = 0;        // payload length in bytes
    std::array<std::uint8_t, kMaxFdLen> data{};

    // True when `n` is a payload length CAN FD can carry (0..8,12,16,20,24,32,48,64).
    static bool isValidFdLength(std::size_t n);
    // Formats as candump "ID#DATA" (classic) or "ID##FDATA" (FD).
    std::string toCandump() const;
};

bool operator==(const CanFrame& a, const CanFrame& b);
inline bool operator!=(const CanFrame& a, const CanFrame& b) { return !(a == b); }

// Parse a decimal timestamp string such as "1780480412.007036" into ns without
// going through floating point. `unitScale` is ns per unit (1e9 for seconds).
std::optional<TimeNs> parseDecimalTime(const std::string& text, TimeNs unitScale);

// Formats ns as seconds with 6 decimals ("1780480412.007036").
std::string formatSeconds(TimeNs t);

}  // namespace vsecsim::replay
