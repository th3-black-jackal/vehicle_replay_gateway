#include "vsecsim/replay/Json.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace vsecsim::replay::json {

namespace {
std::string formatDouble(double v) {
    if (!std::isfinite(v)) return "null";
    if (v == std::floor(v) && std::fabs(v) < 1e15) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.0f", v);
        return buf;
    }
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    // Prefer the shortest representation that round-trips.
    for (int prec = 6; prec <= 17; ++prec) {
        char tmp[40];
        std::snprintf(tmp, sizeof tmp, "%.*g", prec, v);
        if (std::strtod(tmp, nullptr) == v) return tmp;
    }
    return buf;
}
}  // namespace

Value::Value(double v) : type_(Type::Number), number_(v), raw_(formatDouble(v)) {}

Value::Value(const Value& o)
    : type_(o.type_), bool_(o.bool_), number_(o.number_), raw_(o.raw_), string_(o.string_),
      array_(o.array_ ? std::make_shared<Array>(*o.array_) : nullptr),
      object_(o.object_ ? std::make_shared<Object>(*o.object_) : nullptr) {}

Value& Value::operator=(const Value& o) {
    if (this != &o) {
        Value tmp(o);
        *this = std::move(tmp);
    }
    return *this;
}

Value Value::numberFromRaw(std::string raw, double parsed) {
    Value v;
    v.type_ = Type::Number;
    v.number_ = parsed;
    v.raw_ = std::move(raw);
    return v;
}

const char* Value::typeName(Type t) {
    switch (t) {
        case Type::Null: return "null";
        case Type::Bool: return "boolean";
        case Type::Number: return "number";
        case Type::String: return "string";
        case Type::Array: return "array";
        case Type::Object: return "object";
    }
    return "?";
}

static std::logic_error typeError(Value::Type want, Value::Type got) {
    return std::logic_error(std::string("JSON type error: expected ") + Value::typeName(want) +
                            ", got " + Value::typeName(got));
}

bool Value::asBool() const {
    if (type_ != Type::Bool) throw typeError(Type::Bool, type_);
    return bool_;
}
double Value::asNumber() const {
    if (type_ != Type::Number) throw typeError(Type::Number, type_);
    return number_;
}
const std::string& Value::numberText() const {
    if (type_ != Type::Number) throw typeError(Type::Number, type_);
    return raw_;
}
const std::string& Value::asString() const {
    if (type_ != Type::String) throw typeError(Type::String, type_);
    return string_;
}
const Value::Array& Value::asArray() const {
    if (type_ != Type::Array) throw typeError(Type::Array, type_);
    return *array_;
}
Value::Array& Value::asArray() {
    if (type_ != Type::Array) throw typeError(Type::Array, type_);
    return *array_;
}
const Value::Object& Value::asObject() const {
    if (type_ != Type::Object) throw typeError(Type::Object, type_);
    return *object_;
}
Value::Object& Value::asObject() {
    if (type_ != Type::Object) throw typeError(Type::Object, type_);
    return *object_;
}

const Value* Value::find(std::string_view key) const {
    if (type_ != Type::Object) return nullptr;
    for (const auto& kv : *object_)
        if (kv.first == key) return &kv.second;
    return nullptr;
}

Value& Value::set(std::string key, Value v) {
    if (type_ == Type::Null) *this = object();
    auto& obj = asObject();
    for (auto& kv : obj)
        if (kv.first == key) {
            kv.second = std::move(v);
            return kv.second;
        }
    obj.emplace_back(std::move(key), std::move(v));
    return obj.back().second;
}

void Value::push(Value v) {
    if (type_ == Type::Null) *this = array();
    asArray().push_back(std::move(v));
}

// ---------------------------------------------------------------- parser
namespace {

class Parser {
public:
    explicit Parser(std::string_view s) : s_(s) {}

    Value parseDocument() {
        skipWs();
        Value v = parseValue(0);
        skipWs();
        if (pos_ != s_.size()) fail("unexpected trailing characters");
        return v;
    }

private:
    static constexpr int kMaxDepth = 256;

    [[noreturn]] void fail(const std::string& msg) const {
        std::size_t line = 1, col = 1;
        for (std::size_t i = 0; i < pos_ && i < s_.size(); ++i) {
            if (s_[i] == '\n') { ++line; col = 1; } else { ++col; }
        }
        throw ParseError(msg, line, col);
    }

    void skipWs() {
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++pos_;
            else break;
        }
    }

    char peek() const { return pos_ < s_.size() ? s_[pos_] : '\0'; }

    void expect(char c) {
        if (peek() != c) fail(std::string("expected '") + c + "'");
        ++pos_;
    }

    Value parseValue(int depth) {
        if (depth > kMaxDepth) fail("nesting too deep");
        char c = peek();
        switch (c) {
            case '{': return parseObject(depth);
            case '[': return parseArray(depth);
            case '"': return Value(parseString());
            case 't': literal("true"); return Value(true);
            case 'f': literal("false"); return Value(false);
            case 'n': literal("null"); return Value();
            default:
                if (c == '-' || (c >= '0' && c <= '9')) return parseNumber();
                if (c == '\0') fail("unexpected end of input");
                fail(std::string("unexpected character '") + c + "'");
        }
    }

    void literal(const char* lit) {
        std::string_view l(lit);
        if (s_.substr(pos_, l.size()) != l) fail("invalid literal");
        pos_ += l.size();
    }

    Value parseNumber() {
        std::size_t start = pos_;
        if (peek() == '-') ++pos_;
        if (peek() == '0') {
            ++pos_;
        } else if (peek() >= '1' && peek() <= '9') {
            while (peek() >= '0' && peek() <= '9') ++pos_;
        } else {
            fail("invalid number");
        }
        if (peek() == '.') {
            ++pos_;
            if (!(peek() >= '0' && peek() <= '9')) fail("invalid number fraction");
            while (peek() >= '0' && peek() <= '9') ++pos_;
        }
        if (peek() == 'e' || peek() == 'E') {
            ++pos_;
            if (peek() == '+' || peek() == '-') ++pos_;
            if (!(peek() >= '0' && peek() <= '9')) fail("invalid number exponent");
            while (peek() >= '0' && peek() <= '9') ++pos_;
        }
        std::string raw(s_.substr(start, pos_ - start));
        double d = std::strtod(raw.c_str(), nullptr);
        return Value::numberFromRaw(std::move(raw), d);
    }

    static void appendUtf8(std::string& out, std::uint32_t cp) {
        if (cp < 0x80) {
            out += static_cast<char>(cp);
        } else if (cp < 0x800) {
            out += static_cast<char>(0xC0 | (cp >> 6));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        } else if (cp < 0x10000) {
            out += static_cast<char>(0xE0 | (cp >> 12));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        } else {
            out += static_cast<char>(0xF0 | (cp >> 18));
            out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
            out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (cp & 0x3F));
        }
    }

    std::uint32_t parseHex4() {
        if (pos_ + 4 > s_.size()) fail("truncated \\u escape");
        std::uint32_t v = 0;
        for (int i = 0; i < 4; ++i) {
            char c = s_[pos_++];
            v <<= 4;
            if (c >= '0' && c <= '9') v |= static_cast<std::uint32_t>(c - '0');
            else if (c >= 'a' && c <= 'f') v |= static_cast<std::uint32_t>(c - 'a' + 10);
            else if (c >= 'A' && c <= 'F') v |= static_cast<std::uint32_t>(c - 'A' + 10);
            else fail("invalid \\u escape");
        }
        return v;
    }

    std::string parseString() {
        expect('"');
        std::string out;
        while (true) {
            if (pos_ >= s_.size()) fail("unterminated string");
            char c = s_[pos_++];
            if (c == '"') break;
            if (static_cast<unsigned char>(c) < 0x20) fail("control character in string");
            if (c != '\\') { out += c; continue; }
            if (pos_ >= s_.size()) fail("unterminated escape");
            char e = s_[pos_++];
            switch (e) {
                case '"': out += '"'; break;
                case '\\': out += '\\'; break;
                case '/': out += '/'; break;
                case 'b': out += '\b'; break;
                case 'f': out += '\f'; break;
                case 'n': out += '\n'; break;
                case 'r': out += '\r'; break;
                case 't': out += '\t'; break;
                case 'u': {
                    std::uint32_t cp = parseHex4();
                    if (cp >= 0xD800 && cp <= 0xDBFF) {
                        if (s_.substr(pos_, 2) != "\\u") fail("unpaired surrogate");
                        pos_ += 2;
                        std::uint32_t lo = parseHex4();
                        if (lo < 0xDC00 || lo > 0xDFFF) fail("invalid surrogate pair");
                        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                    }
                    appendUtf8(out, cp);
                    break;
                }
                default: fail("invalid escape sequence");
            }
        }
        return out;
    }

    Value parseArray(int depth) {
        expect('[');
        Value::Array arr;
        skipWs();
        if (peek() == ']') { ++pos_; return Value(std::move(arr)); }
        while (true) {
            skipWs();
            arr.push_back(parseValue(depth + 1));
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            if (peek() == ']') { ++pos_; break; }
            fail("expected ',' or ']'");
        }
        return Value(std::move(arr));
    }

    Value parseObject(int depth) {
        expect('{');
        Value::Object obj;
        skipWs();
        if (peek() == '}') { ++pos_; return Value(std::move(obj)); }
        while (true) {
            skipWs();
            if (peek() != '"') fail("expected object key string");
            std::string key = parseString();
            skipWs();
            expect(':');
            skipWs();
            Value v = parseValue(depth + 1);
            bool replaced = false;
            for (auto& kv : obj)
                if (kv.first == key) { kv.second = std::move(v); replaced = true; break; }
            if (!replaced) obj.emplace_back(std::move(key), std::move(v));
            skipWs();
            if (peek() == ',') { ++pos_; continue; }
            if (peek() == '}') { ++pos_; break; }
            fail("expected ',' or '}'");
        }
        return Value(std::move(obj));
    }

    std::string_view s_;
    std::size_t pos_ = 0;
};

void escapeString(std::string& out, const std::string& s) {
    out += '"';
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof buf, "\\u%04x", c);
                    out += buf;
                } else {
                    out += static_cast<char>(c);
                }
        }
    }
    out += '"';
}

void serializeImpl(std::string& out, const Value& v, int indent, int level) {
    auto newline = [&](int lvl) {
        if (indent < 0) return;
        out += '\n';
        out.append(static_cast<std::size_t>(indent * lvl), ' ');
    };
    switch (v.type()) {
        case Value::Type::Null: out += "null"; break;
        case Value::Type::Bool: out += v.asBool() ? "true" : "false"; break;
        case Value::Type::Number: out += v.numberText(); break;
        case Value::Type::String: escapeString(out, v.asString()); break;
        case Value::Type::Array: {
            const auto& a = v.asArray();
            out += '[';
            for (std::size_t i = 0; i < a.size(); ++i) {
                if (i) out += ',';
                newline(level + 1);
                serializeImpl(out, a[i], indent, level + 1);
            }
            if (!a.empty()) newline(level);
            out += ']';
            break;
        }
        case Value::Type::Object: {
            const auto& o = v.asObject();
            out += '{';
            for (std::size_t i = 0; i < o.size(); ++i) {
                if (i) out += ',';
                newline(level + 1);
                escapeString(out, o[i].first);
                out += indent < 0 ? ":" : ": ";
                serializeImpl(out, o[i].second, indent, level + 1);
            }
            if (!o.empty()) newline(level);
            out += '}';
            break;
        }
    }
}

}  // namespace

Value parse(std::string_view text) { return Parser(text).parseDocument(); }

std::string serialize(const Value& v, int indent) {
    std::string out;
    serializeImpl(out, v, indent, 0);
    return out;
}

// --------------------------------------------------------- object stream
bool ObjectStreamReader::next(Value& out) {
    // Skip separators between top-level objects: whitespace, '[', ']', ','.
    int c;
    while ((c = in_.get()) != EOF) {
        if (c == '\n') { ++line_; continue; }
        if (c == ' ' || c == '\t' || c == '\r' || c == '[' || c == ']' || c == ',') continue;
        break;
    }
    if (c == EOF) return false;

    const std::size_t startLine = line_;
    if (c != '{') {
        // Resynchronise to the next object so one bad byte does not end the stream.
        while ((c = in_.peek()) != EOF && c != '{') {
            if (in_.get() == '\n') ++line_;
        }
        ++index_;
        throw ParseError("expected '{' at start of record", startLine, 1);
    }

    std::string buf;
    buf += '{';
    int depth = 1;
    bool inString = false, escape = false;
    while (depth > 0 && (c = in_.get()) != EOF) {
        buf += static_cast<char>(c);
        if (c == '\n') ++line_;
        if (inString) {
            if (escape) escape = false;
            else if (c == '\\') escape = true;
            else if (c == '"') inString = false;
            continue;
        }
        if (c == '"') inString = true;
        else if (c == '{') ++depth;
        else if (c == '}') --depth;
    }
    ++index_;
    if (depth != 0) throw ParseError("truncated record at end of stream", startLine, 1);
    try {
        out = parse(buf);
    } catch (const ParseError& e) {
        throw ParseError(std::string("malformed record: ") + e.what(), startLine + e.line() - 1,
                         e.column());
    }
    return true;
}

}  // namespace vsecsim::replay::json
