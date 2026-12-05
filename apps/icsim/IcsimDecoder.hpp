// Decodes instrument-cluster frames the way ICSim (github.com/zombieCraig/ICSim,
// default IDs, no -r / -s randomisation) does, so the cluster state can be
// checked headlessly and in tests:
//   0x244 speed : bytes 3..4 big-endian = km/h x 100 (needs >= 4 bytes);
//                 shown as (km/h / 100, integer) * 0.6213751 mph, truncated
//   0x188 turn  : byte 0 bit 0 = left, bit 1 = right
//   0x19B doors : byte 2 bits 0..3 = door 1..4 locked (needs >= 2 bytes)
// ICSim matches the raw can_id, so extended (29-bit) frames never match.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

#include "vsecsim/replay/CanFrame.hpp"

namespace vsecsim::icsim {

constexpr std::uint32_t kSpeedId = 0x244, kSignalId = 0x188, kDoorId = 0x19B;
constexpr unsigned kSpeedPos = 3, kSignalPos = 0, kDoorPos = 2;

struct ClusterState {
    long speedMph = 0;
    unsigned speedKph = 0;
    bool left = false, right = false;
    bool doorLocked[4] = {true, true, true, true};  // ICSim starts with all doors locked
    std::uint64_t speedFrames = 0, signalFrames = 0, doorFrames = 0, otherFrames = 0;

    // Returns true if the frame changed what ICSim would display.
    bool apply(const replay::CanFrame& f) {
        if (f.extended) { ++otherFrames; return false; }
        const std::size_t len = f.len;
        if (f.id == kSpeedId) {
            ++speedFrames;
            if (len < kSpeedPos + 1) return false;  // ICSim's own length test
            int raw = (f.data[kSpeedPos] << 8) + f.data[kSpeedPos + 1];
            unsigned kph = static_cast<unsigned>(raw / 100);
            long mph = static_cast<long>(kph * 0.6213751);
            bool changed = mph != speedMph;
            speedKph = kph;
            speedMph = mph;
            return changed;
        }
        if (f.id == kSignalId) {
            ++signalFrames;
            bool l = f.data[kSignalPos] & 1, r = f.data[kSignalPos] & 2;
            bool changed = l != left || r != right;
            left = l;
            right = r;
            return changed;
        }
        if (f.id == kDoorId) {
            ++doorFrames;
            if (len < kDoorPos) return false;
            bool changed = false;
            for (int i = 0; i < 4; ++i) {
                bool locked = (f.data[kDoorPos] >> i) & 1;
                changed |= locked != doorLocked[i];
                doorLocked[i] = locked;
            }
            return changed;
        }
        ++otherFrames;
        return false;
    }

    std::string line() const {
        char b[160];
        std::snprintf(b, sizeof b, "speed %3ld mph (%3u km/h) | turn %s %s | doors %c%c%c%c (L=locked U=unlocked)",
                      speedMph, speedKph, left ? "<LEFT " : "      ", right ? " RIGHT>" : "       ",
                      doorLocked[0] ? 'L' : 'U', doorLocked[1] ? 'L' : 'U', doorLocked[2] ? 'L' : 'U',
                      doorLocked[3] ? 'L' : 'U');
        return b;
    }
};

}  // namespace vsecsim::icsim
