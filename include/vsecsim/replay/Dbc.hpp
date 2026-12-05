// DBC (CAN database) loader with strict signal encoding and decoding.
// Supports Intel (little-endian) and Motorola (big-endian) byte order, signed
// and unsigned integers, IEEE float/double signals (SIG_VALTYPE_), simple
// multiplexing (M / mN), extended identifiers and CAN FD payload lengths.
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "vsecsim/replay/CanFrame.hpp"

namespace vsecsim::replay {

class DbcError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct DbcSignal {
    enum class ByteOrder { LittleEndian /*Intel @1*/, BigEndian /*Motorola @0*/ };
    enum class ValueType { Integer, Float32, Float64 };

    std::string name;
    unsigned startBit = 0;
    unsigned length = 0;
    ByteOrder byteOrder = ByteOrder::LittleEndian;
    bool isSigned = false;
    ValueType valueType = ValueType::Integer;
    double factor = 1.0;
    double offset = 0.0;
    double minimum = 0.0;
    double maximum = 0.0;
    std::string unit;
    bool isMultiplexer = false;
    std::optional<std::int64_t> multiplexId;  // set for multiplexed signals (mN)

    // DBC convention (shared with cantools): min == max == 0 means "unbounded".
    bool hasRange() const { return !(minimum == 0.0 && maximum == 0.0); }
};

struct DbcMessage {
    std::string name;
    std::uint32_t id = 0;  // without the extended flag
    bool extended = false;
    std::uint8_t length = 0;
    std::string sender;
    std::vector<DbcSignal> signals;

    const DbcSignal* findSignal(const std::string& name) const;
    const DbcSignal* multiplexer() const;
    // Names of the signals required to encode the message when the
    // multiplexer (if any) carries `muxValue`.
    std::vector<const DbcSignal*> requiredSignals(std::optional<std::int64_t> muxValue) const;
};

struct EncodeError {
    std::string signal;  // empty for message-level errors
    std::string reason;
};

class DbcDatabase {
public:
    static std::shared_ptr<DbcDatabase> loadFile(const std::string& path);  // throws DbcError
    static std::shared_ptr<DbcDatabase> loadString(const std::string& text,
                                                   const std::string& sourceName = "<string>");

    const DbcMessage* findByName(const std::string& name) const;
    const DbcMessage* findById(std::uint32_t id, bool extended) const;
    const std::vector<DbcMessage>& messages() const { return messages_; }
    // FNV-1a hash of the DBC text; recorded in the configuration snapshot.
    std::uint64_t contentHash() const { return hash_; }
    const std::string& sourceName() const { return sourceName_; }

    // Range/representability check for one physical value. Returns an empty
    // string when valid, otherwise the reason.
    static std::string checkValue(const DbcSignal& sig, double physical);

    // Strict encoding: every required signal must be present and valid and no
    // unknown signal may be supplied. Returns true on success; on failure
    // `errors` lists every problem found.
    static bool encode(const DbcMessage& msg, const std::map<std::string, double>& values,
                       std::uint8_t* payload, std::size_t payloadLen,
                       std::vector<EncodeError>& errors);

    static std::map<std::string, double> decode(const DbcMessage& msg, const std::uint8_t* payload,
                                                std::size_t payloadLen);

    // Single-signal helpers (used by signal-level gateway routing).
    // True when every bit of `sig` lies inside a payload of `payloadLen` bytes.
    static bool fits(const DbcSignal& sig, std::size_t payloadLen);
    static double decodeSignal(const DbcSignal& sig, const std::uint8_t* payload, std::size_t payloadLen);
    // Writes one signal, leaving the other bits untouched. Returns an empty
    // string on success, otherwise the reason (range, representability, fit).
    static std::string encodeSignal(const DbcSignal& sig, double physical, std::uint8_t* payload,
                                    std::size_t payloadLen);

private:
    std::vector<DbcMessage> messages_;
    std::unordered_map<std::string, std::size_t> byName_;
    std::unordered_map<std::uint64_t, std::size_t> byId_;
    std::uint64_t hash_ = 0;
    std::string sourceName_;
};

std::uint64_t fnv1a64(const std::string& data, std::uint64_t seed = 1469598103934665603ull);

}  // namespace vsecsim::replay
