// Minimal, dependency-free JSON value, parser and serializer.
// Used for the replay configuration file, WASA JSON sources and session reports.
#pragma once

#include <cstdint>
#include <istream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace vsecsim::replay::json {

class ParseError : public std::runtime_error {
public:
    ParseError(const std::string& msg, std::size_t line, std::size_t column)
        : std::runtime_error(msg + " (line " + std::to_string(line) + ", column " +
                             std::to_string(column) + ")"),
          line_(line), column_(column) {}
    std::size_t line() const noexcept { return line_; }
    std::size_t column() const noexcept { return column_; }

private:
    std::size_t line_;
    std::size_t column_;
};

class Value {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };
    using Array = std::vector<Value>;
    using Object = std::vector<std::pair<std::string, Value>>;  // keeps key order

    Value() = default;
    // Value semantics: copies are deep, moves are cheap.
    Value(const Value& o);
    Value& operator=(const Value& o);
    Value(Value&&) noexcept = default;
    Value& operator=(Value&&) noexcept = default;
    ~Value() = default;
    Value(std::nullptr_t) {}
    Value(bool b) : type_(Type::Bool), bool_(b) {}
    Value(int v) : Value(static_cast<double>(v)) {}
    Value(std::int64_t v) : type_(Type::Number), number_(static_cast<double>(v)), raw_(std::to_string(v)) {}
    Value(std::uint64_t v) : type_(Type::Number), number_(static_cast<double>(v)), raw_(std::to_string(v)) {}
    Value(double v);
    Value(const char* s) : type_(Type::String), string_(s) {}
    Value(std::string s) : type_(Type::String), string_(std::move(s)) {}
    Value(Array a) : type_(Type::Array), array_(std::make_shared<Array>(std::move(a))) {}
    Value(Object o) : type_(Type::Object), object_(std::make_shared<Object>(std::move(o))) {}

    static Value numberFromRaw(std::string raw, double parsed);
    static Value array() { return Value(Array{}); }
    static Value object() { return Value(Object{}); }

    Type type() const noexcept { return type_; }
    bool isNull() const noexcept { return type_ == Type::Null; }
    bool isBool() const noexcept { return type_ == Type::Bool; }
    bool isNumber() const noexcept { return type_ == Type::Number; }
    bool isString() const noexcept { return type_ == Type::String; }
    bool isArray() const noexcept { return type_ == Type::Array; }
    bool isObject() const noexcept { return type_ == Type::Object; }

    bool asBool() const;
    double asNumber() const;
    const std::string& numberText() const;  // original lexical form of a number
    const std::string& asString() const;
    const Array& asArray() const;
    Array& asArray();
    const Object& asObject() const;
    Object& asObject();

    // Object helpers. find() returns nullptr when missing.
    const Value* find(std::string_view key) const;
    bool contains(std::string_view key) const { return find(key) != nullptr; }
    Value& set(std::string key, Value v);  // insert or replace
    void push(Value v);                    // append to array

    static const char* typeName(Type t);

private:
    Type type_ = Type::Null;
    bool bool_ = false;
    double number_ = 0.0;
    std::string raw_;     // number lexical form
    std::string string_;  // string value
    std::shared_ptr<Array> array_;
    std::shared_ptr<Object> object_;
};

// Parse a complete JSON document. Throws ParseError.
Value parse(std::string_view text);

// Serialize. indent < 0 => compact, otherwise pretty-printed with `indent` spaces.
std::string serialize(const Value& v, int indent = -1);

// Streams top-level JSON objects from an input stream. Accepts a JSON array of
// objects, JSON Lines, or a bare comma-separated sequence of objects (all three
// layouts appear in practice for WASA exports). Memory use is bounded by one
// record at a time.
class ObjectStreamReader {
public:
    explicit ObjectStreamReader(std::istream& in) : in_(in) {}
    // Returns false at end of stream. Throws ParseError on a malformed record;
    // the reader resynchronises to the next '{' so the caller may continue.
    bool next(Value& out);
    std::size_t line() const noexcept { return line_; }
    std::size_t recordIndex() const noexcept { return index_; }

private:
    std::istream& in_;
    std::size_t line_ = 1;
    std::size_t index_ = 0;
};

}  // namespace vsecsim::replay::json
