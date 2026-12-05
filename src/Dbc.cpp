#include "vsecsim/replay/Dbc.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

namespace vsecsim::replay {

std::uint64_t fnv1a64(const std::string& data, std::uint64_t seed) {
    std::uint64_t h = seed;
    for (unsigned char c : data) {
        h ^= c;
        h *= 1099511628211ull;
    }
    return h;
}

namespace {

std::uint64_t idKey(std::uint32_t id, bool extended) {
    return (static_cast<std::uint64_t>(extended) << 32) | id;
}

// Payload bit position (byte*8 + bit) for each raw-value bit, index 0 = LSB.
void bitPositions(const DbcSignal& s, unsigned* out) {
    if (s.byteOrder == DbcSignal::ByteOrder::LittleEndian) {
        for (unsigned i = 0; i < s.length; ++i) out[i] = s.startBit + i;
    } else {
        int pos = static_cast<int>(s.startBit);
        for (unsigned k = 0; k < s.length; ++k) {
            out[s.length - 1 - k] = static_cast<unsigned>(pos);
            pos = (pos % 8 == 0) ? pos + 15 : pos - 1;
        }
    }
}

// --- tiny cursor-based tokenizer for DBC lines ---------------------------
struct Cursor {
    const std::string& s;
    std::size_t p = 0;
    void ws() { while (p < s.size() && std::isspace(static_cast<unsigned char>(s[p]))) ++p; }
    bool eat(char c) { ws(); if (p < s.size() && s[p] == c) { ++p; return true; } return false; }
    std::string ident() {
        ws();
        std::size_t b = p;
        while (p < s.size() && (std::isalnum(static_cast<unsigned char>(s[p])) || s[p] == '_')) ++p;
        return s.substr(b, p - b);
    }
    std::string number() {
        ws();
        std::size_t b = p;
        while (p < s.size() && (std::isdigit(static_cast<unsigned char>(s[p])) || s[p] == '.' ||
                                s[p] == '-' || s[p] == '+' || s[p] == 'e' || s[p] == 'E'))
            ++p;
        return s.substr(b, p - b);
    }
    std::string quoted() {
        ws();
        if (p >= s.size() || s[p] != '"') return {};
        std::size_t b = ++p;
        while (p < s.size() && s[p] != '"') ++p;
        std::string r = s.substr(b, p - b);
        if (p < s.size()) ++p;
        return r;
    }
};

double toDouble(const std::string& t, const std::string& ctx) {
    if (t.empty()) throw DbcError("missing number in " + ctx);
    char* end = nullptr;
    double d = std::strtod(t.c_str(), &end);
    if (*end != '\0') throw DbcError("invalid number '" + t + "' in " + ctx);
    return d;
}

std::uint64_t toUInt(const std::string& t, const std::string& ctx) {
    if (t.empty()) throw DbcError("missing integer in " + ctx);
    char* end = nullptr;
    unsigned long long v = std::strtoull(t.c_str(), &end, 10);
    if (*end != '\0') throw DbcError("invalid integer '" + t + "' in " + ctx);
    return v;
}

DbcSignal parseSignal(const std::string& line, std::size_t lineNo) {
    const std::string ctx = "SG_ at line " + std::to_string(lineNo);
    Cursor c{line};
    c.ws();
    if (c.ident() != "SG_") throw DbcError("expected SG_ in " + ctx);
    DbcSignal s;
    s.name = c.ident();
    if (s.name.empty()) throw DbcError("missing signal name in " + ctx);
    c.ws();
    if (c.p < line.size() && line[c.p] != ':') {
        std::string mux = c.ident();
        if (mux == "M") {
            s.isMultiplexer = true;
        } else if (mux.size() > 1 && mux[0] == 'm') {
            std::string idPart = mux.substr(1);
            bool alsoMux = false;
            if (!idPart.empty() && idPart.back() == 'M') { alsoMux = true; idPart.pop_back(); }
            s.multiplexId = static_cast<std::int64_t>(toUInt(idPart, ctx));
            s.isMultiplexer = alsoMux;
        } else {
            throw DbcError("invalid multiplexer indicator '" + mux + "' in " + ctx);
        }
    }
    if (!c.eat(':')) throw DbcError("expected ':' in " + ctx);
    s.startBit = static_cast<unsigned>(toUInt(c.number(), ctx));
    if (!c.eat('|')) throw DbcError("expected '|' in " + ctx);
    s.length = static_cast<unsigned>(toUInt(c.number(), ctx));
    if (!c.eat('@')) throw DbcError("expected '@' in " + ctx);
    c.ws();
    if (c.p >= line.size()) throw DbcError("truncated " + ctx);
    char order = line[c.p++];
    if (order == '1') s.byteOrder = DbcSignal::ByteOrder::LittleEndian;
    else if (order == '0') s.byteOrder = DbcSignal::ByteOrder::BigEndian;
    else throw DbcError("invalid byte order in " + ctx);
    if (c.p >= line.size()) throw DbcError("truncated " + ctx);
    char sign = line[c.p++];
    if (sign == '+') s.isSigned = false;
    else if (sign == '-') s.isSigned = true;
    else throw DbcError("invalid sign flag in " + ctx);
    if (!c.eat('(')) throw DbcError("expected '(' in " + ctx);
    s.factor = toDouble(c.number(), ctx);
    if (!c.eat(',')) throw DbcError("expected ',' in " + ctx);
    s.offset = toDouble(c.number(), ctx);
    if (!c.eat(')')) throw DbcError("expected ')' in " + ctx);
    if (!c.eat('[')) throw DbcError("expected '[' in " + ctx);
    s.minimum = toDouble(c.number(), ctx);
    if (!c.eat('|')) throw DbcError("expected '|' in " + ctx);
    s.maximum = toDouble(c.number(), ctx);
    if (!c.eat(']')) throw DbcError("expected ']' in " + ctx);
    s.unit = c.quoted();
    if (s.length == 0 || s.length > 64) throw DbcError("signal length must be 1..64 in " + ctx);
    if (s.factor == 0.0) throw DbcError("signal factor must not be 0 in " + ctx);
    return s;
}

}  // namespace

const DbcSignal* DbcMessage::findSignal(const std::string& n) const {
    for (const auto& s : signals)
        if (s.name == n) return &s;
    return nullptr;
}

const DbcSignal* DbcMessage::multiplexer() const {
    for (const auto& s : signals)
        if (s.isMultiplexer && !s.multiplexId) return &s;
    return nullptr;
}

std::vector<const DbcSignal*> DbcMessage::requiredSignals(std::optional<std::int64_t> muxValue) const {
    std::vector<const DbcSignal*> out;
    for (const auto& s : signals) {
        if (!s.multiplexId) out.push_back(&s);
        else if (muxValue && *s.multiplexId == *muxValue) out.push_back(&s);
    }
    return out;
}

std::shared_ptr<DbcDatabase> DbcDatabase::loadFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw DbcError("cannot open DBC file '" + path + "'");
    std::stringstream ss;
    ss << f.rdbuf();
    return loadString(ss.str(), path);
}

std::shared_ptr<DbcDatabase> DbcDatabase::loadString(const std::string& text, const std::string& sourceName) {
    auto db = std::make_shared<DbcDatabase>();
    db->hash_ = fnv1a64(text);
    db->sourceName_ = sourceName;

    std::istringstream in(text);
    std::string line;
    std::size_t lineNo = 0;
    DbcMessage* current = nullptr;
    struct ValType { std::uint32_t rawId; std::string sig; int type; std::size_t line; };
    std::vector<ValType> valTypes;

    while (std::getline(in, line)) {
        ++lineNo;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        Cursor c{line};
        c.ws();
        if (c.p >= line.size()) { continue; }
        std::size_t save = c.p;
        std::string kw = c.ident();
        if (kw == "BO_") {
            const std::string ctx = "BO_ at line " + std::to_string(lineNo);
            DbcMessage m;
            std::uint64_t rawId = toUInt(c.number(), ctx);
            m.extended = (rawId & 0x80000000ull) != 0;
            m.id = static_cast<std::uint32_t>(rawId & 0x1FFFFFFFull);
            m.name = c.ident();
            if (m.name.empty()) throw DbcError("missing message name in " + ctx);
            if (!c.eat(':')) throw DbcError("expected ':' in " + ctx);
            std::uint64_t len = toUInt(c.number(), ctx);
            if (!CanFrame::isValidFdLength(len))
                throw DbcError("invalid message length " + std::to_string(len) + " in " + ctx);
            m.length = static_cast<std::uint8_t>(len);
            m.sender = c.ident();
            if (!m.extended && m.id > 0x7FF)
                throw DbcError("standard identifier exceeds 0x7FF in " + ctx);
            if (db->byName_.count(m.name)) throw DbcError("duplicate message name '" + m.name + "' in " + ctx);
            if (db->byId_.count(idKey(m.id, m.extended)))
                throw DbcError("duplicate message identifier in " + ctx);
            db->messages_.push_back(std::move(m));
            current = &db->messages_.back();
            db->byName_[current->name] = db->messages_.size() - 1;
            db->byId_[idKey(current->id, current->extended)] = db->messages_.size() - 1;
        } else if (kw == "SG_") {
            if (!current) throw DbcError("SG_ outside of a BO_ block at line " + std::to_string(lineNo));
            c.p = save;
            DbcSignal s = parseSignal(line, lineNo);
            if (current->findSignal(s.name))
                throw DbcError("duplicate signal '" + s.name + "' in message " + current->name);
            current->signals.push_back(std::move(s));
        } else if (kw == "SIG_VALTYPE_") {
            const std::string ctx = "SIG_VALTYPE_ at line " + std::to_string(lineNo);
            ValType vt;
            vt.rawId = static_cast<std::uint32_t>(toUInt(c.number(), ctx));
            vt.sig = c.ident();
            c.eat(':');
            vt.type = static_cast<int>(toUInt(c.number(), ctx));
            vt.line = lineNo;
            valTypes.push_back(vt);
            current = nullptr;
        } else {
            current = nullptr;  // any other section ends the BO_ block
        }
    }

    for (const auto& vt : valTypes) {
        bool ext = (vt.rawId & 0x80000000u) != 0;
        auto it = db->byId_.find(idKey(vt.rawId & 0x1FFFFFFFu, ext));
        if (it == db->byId_.end()) continue;
        auto& msg = db->messages_[it->second];
        for (auto& s : msg.signals) {
            if (s.name != vt.sig) continue;
            if (vt.type == 1) {
                if (s.length != 32) throw DbcError("float32 signal " + s.name + " must be 32 bits");
                s.valueType = DbcSignal::ValueType::Float32;
            } else if (vt.type == 2) {
                if (s.length != 64) throw DbcError("float64 signal " + s.name + " must be 64 bits");
                s.valueType = DbcSignal::ValueType::Float64;
            }
        }
    }

    // Layout validation: each signal must fit inside the payload and must not
    // overlap another signal that can be active at the same time.
    for (auto& m : db->messages_) {
        std::vector<int> owner(static_cast<std::size_t>(m.length) * 8, -1);
        for (std::size_t si = 0; si < m.signals.size(); ++si) {
            const auto& s = m.signals[si];
            unsigned pos[64];
            bitPositions(s, pos);
            for (unsigned i = 0; i < s.length; ++i) {
                if (pos[i] >= owner.size())
                    throw DbcError("signal " + s.name + " exceeds payload of message " + m.name);
                int prev = owner[pos[i]];
                if (prev >= 0) {
                    const auto& o = m.signals[static_cast<std::size_t>(prev)];
                    bool exclusive = s.multiplexId && o.multiplexId && *s.multiplexId != *o.multiplexId;
                    if (!exclusive)
                        throw DbcError("signals " + o.name + " and " + s.name + " overlap in message " + m.name);
                } else {
                    owner[pos[i]] = static_cast<int>(si);
                }
            }
        }
    }
    return db;
}

const DbcMessage* DbcDatabase::findByName(const std::string& name) const {
    auto it = byName_.find(name);
    return it == byName_.end() ? nullptr : &messages_[it->second];
}

const DbcMessage* DbcDatabase::findById(std::uint32_t id, bool extended) const {
    auto it = byId_.find(idKey(id, extended));
    return it == byId_.end() ? nullptr : &messages_[it->second];
}

std::string DbcDatabase::checkValue(const DbcSignal& sig, double phys) {
    if (!std::isfinite(phys)) return "value is not a finite number";
    if (sig.hasRange()) {
        double tol = 1e-9 * std::max(1.0, std::max(std::fabs(sig.minimum), std::fabs(sig.maximum)));
        if (phys < sig.minimum - tol || phys > sig.maximum + tol) {
            std::ostringstream os;
            os << "value " << phys << " outside configured range [" << sig.minimum << ", " << sig.maximum << "]";
            return os.str();
        }
    }
    if (sig.valueType != DbcSignal::ValueType::Integer) return {};
    double raw = std::round((phys - sig.offset) / sig.factor);
    double lo, hi;
    if (sig.isSigned) {
        lo = -std::ldexp(1.0, static_cast<int>(sig.length) - 1);
        hi = std::ldexp(1.0, static_cast<int>(sig.length) - 1) - 1.0;
    } else {
        lo = 0.0;
        hi = std::ldexp(1.0, static_cast<int>(sig.length)) - 1.0;
    }
    if (raw < lo || raw > hi) {
        std::ostringstream os;
        os << "value " << phys << " not representable in " << sig.length << "-bit "
           << (sig.isSigned ? "signed" : "unsigned") << " raw field";
        return os.str();
    }
    return {};
}

bool DbcDatabase::encode(const DbcMessage& msg, const std::map<std::string, double>& values,
                         std::uint8_t* payload, std::size_t payloadLen, std::vector<EncodeError>& errors) {
    errors.clear();
    if (payloadLen < msg.length) {
        errors.push_back({"", "payload buffer smaller than message length"});
        return false;
    }
    std::optional<std::int64_t> mux;
    if (const DbcSignal* m = msg.multiplexer()) {
        auto it = values.find(m->name);
        if (it != values.end()) mux = static_cast<std::int64_t>(std::llround((it->second - m->offset) / m->factor));
    }
    auto required = msg.requiredSignals(mux);

    for (const auto& kv : values) {
        const DbcSignal* s = msg.findSignal(kv.first);
        if (!s) {
            errors.push_back({kv.first, "unknown signal for message " + msg.name});
            continue;
        }
        if (s->multiplexId && (!mux || *s->multiplexId != *mux))
            errors.push_back({kv.first, "signal not active for the multiplexer value"});
    }
    for (const DbcSignal* s : required) {
        auto it = values.find(s->name);
        if (it == values.end()) {
            errors.push_back({s->name, "required signal missing"});
            continue;
        }
        std::string why = checkValue(*s, it->second);
        if (!why.empty()) errors.push_back({s->name, why});
    }
    if (!errors.empty()) return false;

    std::memset(payload, 0, msg.length);
    for (const DbcSignal* s : required) {
        double phys = values.at(s->name);
        std::uint64_t raw = 0;
        switch (s->valueType) {
            case DbcSignal::ValueType::Float32: {
                float f = static_cast<float>((phys - s->offset) / s->factor);
                std::uint32_t u;
                std::memcpy(&u, &f, 4);
                raw = u;
                break;
            }
            case DbcSignal::ValueType::Float64: {
                double d = (phys - s->offset) / s->factor;
                std::memcpy(&raw, &d, 8);
                break;
            }
            case DbcSignal::ValueType::Integer: {
                double r = std::round((phys - s->offset) / s->factor);
                if (s->isSigned) raw = static_cast<std::uint64_t>(static_cast<std::int64_t>(r));
                else raw = static_cast<std::uint64_t>(r);
                break;
            }
        }
        unsigned pos[64];
        bitPositions(*s, pos);
        for (unsigned i = 0; i < s->length; ++i) {
            if ((raw >> i) & 1u) payload[pos[i] / 8] |= static_cast<std::uint8_t>(1u << (pos[i] % 8));
        }
    }
    return true;
}

std::map<std::string, double> DbcDatabase::decode(const DbcMessage& msg, const std::uint8_t* payload,
                                                  std::size_t payloadLen) {
    auto extract = [&](const DbcSignal& s) -> std::uint64_t {
        unsigned pos[64];
        bitPositions(s, pos);
        std::uint64_t raw = 0;
        for (unsigned i = 0; i < s.length; ++i) {
            if (pos[i] / 8 < payloadLen && ((payload[pos[i] / 8] >> (pos[i] % 8)) & 1u)) raw |= (1ull << i);
        }
        return raw;
    };
    auto physical = [&](const DbcSignal& s, std::uint64_t raw) -> double {
        switch (s.valueType) {
            case DbcSignal::ValueType::Float32: {
                std::uint32_t u = static_cast<std::uint32_t>(raw);
                float f;
                std::memcpy(&f, &u, 4);
                return static_cast<double>(f) * s.factor + s.offset;
            }
            case DbcSignal::ValueType::Float64: {
                double d;
                std::memcpy(&d, &raw, 8);
                return d * s.factor + s.offset;
            }
            case DbcSignal::ValueType::Integer:
                break;
        }
        if (s.isSigned && s.length < 64 && ((raw >> (s.length - 1)) & 1u)) raw |= ~0ull << s.length;
        double v = s.isSigned ? static_cast<double>(static_cast<std::int64_t>(raw)) : static_cast<double>(raw);
        return v * s.factor + s.offset;
    };

    std::map<std::string, double> out;
    std::optional<std::int64_t> mux;
    if (const DbcSignal* m = msg.multiplexer()) mux = static_cast<std::int64_t>(extract(*m));
    for (const DbcSignal* s : msg.requiredSignals(mux)) out[s->name] = physical(*s, extract(*s));
    return out;
}

bool DbcDatabase::fits(const DbcSignal& sig, std::size_t payloadLen) {
    if (sig.length == 0 || sig.length > 64) return false;
    unsigned pos[64];
    bitPositions(sig, pos);
    for (unsigned i = 0; i < sig.length; ++i)
        if (pos[i] / 8 >= payloadLen) return false;
    return true;
}

double DbcDatabase::decodeSignal(const DbcSignal& sig, const std::uint8_t* payload, std::size_t payloadLen) {
    DbcMessage tmp;
    tmp.signals.push_back(sig);
    tmp.signals.back().isMultiplexer = false;
    tmp.signals.back().multiplexId.reset();
    return decode(tmp, payload, payloadLen).begin()->second;
}

std::string DbcDatabase::encodeSignal(const DbcSignal& sig, double physical, std::uint8_t* payload,
                                      std::size_t payloadLen) {
    if (!fits(sig, payloadLen)) return "signal does not fit in a " + std::to_string(payloadLen) + "-byte payload";
    std::string why = checkValue(sig, physical);
    if (!why.empty()) return why;
    // Encode into a scratch buffer, then copy only this signal's bits.
    DbcMessage tmp;
    tmp.length = static_cast<std::uint8_t>(std::min<std::size_t>(payloadLen, 64));
    tmp.signals.push_back(sig);
    tmp.signals.back().isMultiplexer = false;
    tmp.signals.back().multiplexId.reset();
    std::uint8_t scratch[64] = {0};
    std::vector<EncodeError> errs;
    if (!encode(tmp, {{sig.name, physical}}, scratch, sizeof scratch, errs))
        return errs.empty() ? "encoding failed" : errs.front().reason;
    unsigned pos[64];
    bitPositions(sig, pos);
    for (unsigned i = 0; i < sig.length; ++i) {
        const unsigned byte = pos[i] / 8, bit = pos[i] % 8;
        const std::uint8_t mask = static_cast<std::uint8_t>(1u << bit);
        payload[byte] = static_cast<std::uint8_t>((payload[byte] & ~mask) | (scratch[byte] & mask));
    }
    return {};
}

}  // namespace vsecsim::replay
