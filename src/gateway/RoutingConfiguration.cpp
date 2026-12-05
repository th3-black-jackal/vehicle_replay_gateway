#include "vsecsim/gateway/RoutingConfiguration.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace vsecsim::gateway {

const char* toString(RouteType t) { return t == RouteType::Pdu ? "pdu" : "signal"; }
const char* toString(QueueOrder o) { return o == QueueOrder::Fifo ? "fifo" : "priority"; }

std::string SecurityCheckSpec::describe() const {
    switch (type) {
        case Type::Length: return "length";
        case Type::Checksum: return "checksum";
        case Type::Counter: return "counter";
        case Type::RateLimit: return "rate_limit";
        case Type::Mac: return "mac";
    }
    return "?";
}

const InterfaceSettings* GatewayConfig::findInterface(const std::string& id) const {
    for (const auto& i : interfaces)
        if (i.id == id) return &i;
    return nullptr;
}

std::string GatewayConfigResult::describeIssues() const {
    std::string s;
    for (const auto& i : issues) s += "  " + i.field + ": " + i.reason + "\n";
    return s;
}

json::Value GatewayConfig::toJson() const {
    json::Value r = json::Value::object();
    r.set("config_version", configVersion);
    r.set("variant", variant);
    r.set("snapshot_id", snapshotId);
    r.set("dbc", dbcPath);
    json::Value ifs = json::Value::array();
    for (const auto& i : interfaces) {
        json::Value o = json::Value::object();
        o.set("id", i.id);
        o.set("network", toString(i.network));
        o.set("binding", i.binding);
        o.set("channel", i.channel);
        o.set("bitrate", static_cast<std::uint64_t>(i.bitrate));
        ifs.push(o);
    }
    r.set("interfaces", ifs);
    json::Value rs = json::Value::array();
    for (const auto& rt : routes) {
        json::Value o = json::Value::object();
        o.set("name", rt.name);
        o.set("type", toString(rt.type));
        o.set("source_interface", rt.source.interface);
        char b[16];
        std::snprintf(b, sizeof b, "0x%X", rt.source.id);
        o.set("source_id", std::string(b));
        json::Value d = json::Value::array();
        for (const auto& x : rt.destinations) d.push(x.interface);
        o.set("destinations", d);
        o.set("traffic_class", rt.trafficClass);
        rs.push(o);
    }
    r.set("routes", rs);
    r.set("default_route_enabled", defaultRoute.enabled);
    r.set("security_rules", static_cast<std::uint64_t>(security.size()));
    r.set("diagnostics_enabled", diagnostics.enabled);
    r.set("queue_order", toString(queues.order));
    json::Value tc = json::Value::object();
    for (const auto& kv : trafficClasses) tc.set(kv.first, static_cast<double>(kv.second) / 1e6);
    r.set("traffic_classes_max_latency_ms", tc);
    return r;
}

// ============================================================ parser
namespace {

class C {
public:
    explicit C(std::vector<ConfigIssue>& i) : issues(i) {}
    std::vector<ConfigIssue>& issues;

    void err(const std::string& f, const std::string& r) { issues.push_back({f, r}); }

    const json::Value* get(const json::Value& p, const char* k, const std::string& f, bool req, json::Value::Type t) {
        const json::Value* v = p.find(k);
        if (!v || v->isNull()) {
            if (req) err(f, "required field is missing");
            return nullptr;
        }
        if (v->type() != t) {
            err(f, std::string("must be of type ") + json::Value::typeName(t));
            return nullptr;
        }
        return v;
    }
    std::optional<std::string> str(const json::Value& p, const char* k, const std::string& f, bool req,
                                   std::vector<std::string> allowed = {}) {
        const json::Value* v = get(p, k, f, req, json::Value::Type::String);
        if (!v) return std::nullopt;
        if (v->asString().empty()) { err(f, "must not be empty"); return std::nullopt; }
        if (!allowed.empty() && std::find(allowed.begin(), allowed.end(), v->asString()) == allowed.end()) {
            std::string l;
            for (auto& a : allowed) l += (l.empty() ? "" : ", ") + a;
            err(f, "'" + v->asString() + "' is not one of: " + l);
            return std::nullopt;
        }
        return v->asString();
    }
    std::optional<double> num(const json::Value& p, const char* k, const std::string& f, bool req, double lo,
                              double hi) {
        const json::Value* v = get(p, k, f, req, json::Value::Type::Number);
        if (!v) return std::nullopt;
        double d = v->asNumber();
        if (!std::isfinite(d) || d < lo || d > hi) {
            std::ostringstream os;
            os << "value " << d << " outside allowed range [" << lo << ", " << hi << "]";
            err(f, os.str());
            return std::nullopt;
        }
        return d;
    }
    std::optional<long long> integer(const json::Value& p, const char* k, const std::string& f, bool req, double lo,
                                     double hi) {
        auto d = num(p, k, f, req, lo, hi);
        if (!d) return std::nullopt;
        if (*d != std::floor(*d)) { err(f, "must be an integer"); return std::nullopt; }
        return static_cast<long long>(*d);
    }
    std::optional<bool> boolean(const json::Value& p, const char* k, const std::string& f) {
        const json::Value* v = get(p, k, f, false, json::Value::Type::Bool);
        return v ? std::optional<bool>(v->asBool()) : std::nullopt;
    }
    // Identifier: "0x7E0", "2016" or a JSON number.
    std::optional<std::uint32_t> id(const json::Value& v, const std::string& f) {
        if (v.isNumber()) {
            double d = v.asNumber();
            if (d >= 0 && d <= 4294967295.0 && d == std::floor(d)) return static_cast<std::uint32_t>(d);
        } else if (v.isString() && !v.asString().empty()) {
            std::string s = v.asString();
            int base = 10;
            if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { s = s.substr(2); base = 16; }
            char* end = nullptr;
            unsigned long long r = std::strtoull(s.c_str(), &end, base);
            if (end != s.c_str() && *end == '\0' && r <= 0xFFFFFFFFull) return static_cast<std::uint32_t>(r);
        }
        err(f, "invalid identifier (use e.g. \"0x7E0\" or a number)");
        return std::nullopt;
    }
    std::optional<std::uint32_t> idField(const json::Value& p, const char* k, const std::string& f, bool req) {
        const json::Value* v = p.find(k);
        if (!v || v->isNull()) {
            if (req) err(f, "required field is missing");
            return std::nullopt;
        }
        return id(*v, f);
    }
    void unknown(const json::Value& o, const std::string& pre, std::set<std::string> known) {
        if (!o.isObject()) return;
        for (const auto& kv : o.asObject())
            if (!known.count(kv.first) && kv.first.rfind("_", 0) != 0 && kv.first != "comment")
                err(pre + "." + kv.first, "unknown field");
    }
};

std::string resolvePath(const std::string& p, const std::string& base) {
    fs::path path(p);
    if (path.is_relative() && !base.empty()) path = fs::path(base) / path;
    return path.lexically_normal().string();
}

bool checkId(C& c, std::uint32_t id, bool extended, NetworkType net, const std::string& f) {
    NetworkLimits l = limitsOf(net);
    if (extended) {
        if (l.maxExtendedId == 0) { c.err(f, std::string("network ") + toString(net) + " has no extended identifiers"); return false; }
        if (id > l.maxExtendedId) { c.err(f, "extended identifier exceeds 0x1FFFFFFF"); return false; }
    } else if (id > l.maxId) {
        char b[96];
        std::snprintf(b, sizeof b, "identifier 0x%X exceeds 0x%X for network %s%s", id, l.maxId, toString(net),
                      l.maxExtendedId ? " (set \"extended\": true for 29-bit IDs)" : "");
        c.err(f, b);
        return false;
    }
    return true;
}

std::optional<SignalRef> parseSignal(C& c, const json::Value& v, const std::string& f, const replay::DbcDatabase* dbc) {
    if (!v.isObject()) { c.err(f, "must be an object"); return std::nullopt; }
    SignalRef ref;
    if (v.find("message") || (v.find("signal") && v.find("signal")->isString())) {
        c.unknown(v, f, {"message", "signal"});
        auto m = c.str(v, "message", f + ".message", true);
        auto s = c.str(v, "signal", f + ".signal", true);
        if (!m || !s) return std::nullopt;
        if (!dbc) { c.err(f, "DBC signal reference requires a top-level 'dbc'"); return std::nullopt; }
        const replay::DbcMessage* msg = dbc->findByName(*m);
        if (!msg) { c.err(f + ".message", "message '" + *m + "' not found in DBC"); return std::nullopt; }
        const replay::DbcSignal* sig = msg->findSignal(*s);
        if (!sig) { c.err(f + ".signal", "signal '" + *s + "' not found in message " + *m); return std::nullopt; }
        if (sig->multiplexId || sig->isMultiplexer) {
            c.err(f + ".signal", "multiplexed signals are not supported in signal routes");
            return std::nullopt;
        }
        ref.messageName = *m;
        ref.layout = *sig;
        return ref;
    }
    c.unknown(v, f, {"name", "start_bit", "length", "byte_order", "signed", "factor", "offset", "min", "max"});
    auto& L = ref.layout;
    L.name = c.str(v, "name", f + ".name", false).value_or("signal");
    auto sb = c.integer(v, "start_bit", f + ".start_bit", true, 0, 511);
    auto ln = c.integer(v, "length", f + ".length", true, 1, 64);
    auto bo = c.str(v, "byte_order", f + ".byte_order", false, {"little_endian", "big_endian"});
    if (!sb || !ln) return std::nullopt;
    L.startBit = static_cast<unsigned>(*sb);
    L.length = static_cast<unsigned>(*ln);
    L.byteOrder = bo && *bo == "big_endian" ? replay::DbcSignal::ByteOrder::BigEndian
                                            : replay::DbcSignal::ByteOrder::LittleEndian;
    L.isSigned = c.boolean(v, "signed", f + ".signed").value_or(false);
    L.factor = c.num(v, "factor", f + ".factor", false, -1e12, 1e12).value_or(1.0);
    if (L.factor == 0.0) { c.err(f + ".factor", "must not be 0"); return std::nullopt; }
    L.offset = c.num(v, "offset", f + ".offset", false, -1e12, 1e12).value_or(0.0);
    L.minimum = c.num(v, "min", f + ".min", false, -1e300, 1e300).value_or(0.0);
    L.maximum = c.num(v, "max", f + ".max", false, -1e300, 1e300).value_or(0.0);
    return ref;
}

std::optional<Destination> parseDestination(C& c, const json::Value& d, const std::string& f, const GatewayConfig& cfg,
                                            RouteType type, const InterfaceSettings* src) {
    if (!d.isObject()) { c.err(f, "must be an object"); return std::nullopt; }
    c.unknown(d, f, {"interface", "id", "extended", "length", "pad_byte", "allow_truncate", "frame_format",
                     "bitrate_switch", "encapsulation", "someip", "signal", "scale", "shift"});
    Destination out;
    auto iface = c.str(d, "interface", f + ".interface", true);
    const InterfaceSettings* di = iface ? cfg.findInterface(*iface) : nullptr;
    if (iface && !di) c.err(f + ".interface", "unknown interface '" + *iface + "'");
    if (di && src && di->id == src->id) c.err(f + ".interface", "destination equals source interface (routing loop)");
    if (!di) return std::nullopt;
    out.interface = di->id;
    const NetworkType net = di->network;
    const NetworkLimits lim = limitsOf(net);
    bool ok = true;

    if (auto e = c.boolean(d, "extended", f + ".extended")) out.extended = *e;
    if (auto ff = c.str(d, "frame_format", f + ".frame_format", false, {"auto", "classic", "fd"})) {
        out.frameFormat = *ff == "fd" ? FrameFormat::Fd : *ff == "classic" ? FrameFormat::Classic : FrameFormat::Auto;
        if (out.frameFormat == FrameFormat::Fd && net != NetworkType::CanFd) {
            c.err(f + ".frame_format", "'fd' requires a can_fd destination interface");
            ok = false;
        }
    }
    out.bitrateSwitch = c.boolean(d, "bitrate_switch", f + ".bitrate_switch").value_or(false);
    if (out.bitrateSwitch && net != NetworkType::CanFd) c.err(f + ".bitrate_switch", "only valid on can_fd interfaces");
    if (auto e = c.str(d, "encapsulation", f + ".encapsulation", false, {"none", "someip"})) {
        out.encapsulation = *e == "someip" ? Encapsulation::SomeIp : Encapsulation::None;
        if (out.encapsulation == Encapsulation::SomeIp && net != NetworkType::Ethernet) {
            c.err(f + ".encapsulation", "'someip' requires an ethernet destination interface");
            ok = false;
        }
    }
    if (const json::Value* s = c.get(d, "someip", f + ".someip", false, json::Value::Type::Object)) {
        c.unknown(*s, f + ".someip", {"client_id", "interface_version", "message_type"});
        out.someip.clientId = static_cast<std::uint16_t>(c.integer(*s, "client_id", f + ".someip.client_id", false, 0, 65535).value_or(0));
        out.someip.interfaceVersion = static_cast<std::uint8_t>(c.integer(*s, "interface_version", f + ".someip.interface_version", false, 0, 255).value_or(1));
        out.someip.messageType = static_cast<std::uint8_t>(c.integer(*s, "message_type", f + ".someip.message_type", false, 0, 255).value_or(2));
    }
    out.padByte = static_cast<std::uint8_t>(c.integer(d, "pad_byte", f + ".pad_byte", false, 0, 255).value_or(0));
    out.allowTruncate = c.boolean(d, "allow_truncate", f + ".allow_truncate").value_or(false);
    if (auto l = c.integer(d, "length", f + ".length", false, 0, 1500)) out.length = static_cast<std::size_t>(*l);

    if (type == RouteType::Signal) {
        const json::Value* sv = d.find("signal");
        if (!sv) { c.err(f + ".signal", "required for signal routes"); return std::nullopt; }
        out.signal = parseSignal(c, *sv, f + ".signal", cfg.dbc.get());
        if (!out.signal) return std::nullopt;
        // Defaults from the DBC message of the destination signal.
        const replay::DbcMessage* dm = (!out.signal->messageName.empty() && cfg.dbc)
                                           ? cfg.dbc->findByName(out.signal->messageName)
                                           : nullptr;
        if (dm && !d.find("id")) { out.id = dm->id; if (!out.extended) out.extended = dm->extended; }
        if (dm && !out.length) out.length = dm->length;
        out.scale = c.num(d, "scale", f + ".scale", false, -1e12, 1e12).value_or(1.0);
        out.shift = c.num(d, "shift", f + ".shift", false, -1e12, 1e12).value_or(0.0);
        if (!out.length) { c.err(f + ".length", "required for signal routes without a DBC destination message"); ok = false; }
        if (!d.find("id") && !dm) { c.err(f + ".id", "required for signal routes without a DBC destination message"); ok = false; }
    } else if (d.find("signal") || d.find("scale") || d.find("shift")) {
        c.err(f + ".signal", "only valid for signal routes");
        ok = false;
    }
    if (const json::Value* iv = d.find("id")) {
        if (auto v = c.id(*iv, f + ".id")) out.id = *v;
        else ok = false;
    }
    if (out.id && !checkId(c, *out.id, out.extended.value_or(false), net, f + ".id")) ok = false;

    if (out.length) {
        std::size_t n = *out.length;
        if (out.encapsulation == Encapsulation::SomeIp) n += 16;
        if (n > lim.maxPayload) {
            c.err(f + ".length", "exceeds the " + std::to_string(lim.maxPayload) + "-byte payload of " + toString(net));
            ok = false;
        } else if (net == NetworkType::CanFd && !CanFrame::isValidFdLength(n) && n > 8) {
            c.err(f + ".length", "not a valid CAN FD payload length (12,16,20,24,32,48,64)");
            ok = false;
        } else if (net == NetworkType::Can && out.frameFormat != FrameFormat::Fd && n > 8) {
            c.err(f + ".length", "classic CAN carries at most 8 bytes");
            ok = false;
        }
        if (out.signal && !replay::DbcDatabase::fits(out.signal->layout, *out.length)) {
            c.err(f + ".signal", "signal does not fit in the destination length " + std::to_string(*out.length));
            ok = false;
        }
    }
    return ok ? std::optional<Destination>(out) : std::nullopt;
}

std::vector<Destination> parseDestinations(C& c, const json::Value& parent, const std::string& f,
                                           const GatewayConfig& cfg, RouteType type, const InterfaceSettings* src) {
    std::vector<Destination> out;
    const json::Value* arr = c.get(parent, "destinations", f, true, json::Value::Type::Array);
    if (!arr) return out;
    if (arr->asArray().empty()) c.err(f, "at least one destination is required");
    for (std::size_t i = 0; i < arr->asArray().size(); ++i)
        if (auto d = parseDestination(c, arr->asArray()[i], f + "[" + std::to_string(i) + "]", cfg, type, src))
            out.push_back(std::move(*d));
    return out;
}

std::optional<SecurityCheckSpec> parseCheck(C& c, const json::Value& v, const std::string& f, std::size_t maxPayload) {
    if (!v.isObject()) { c.err(f, "must be an object"); return std::nullopt; }
    SecurityCheckSpec s;
    auto type = c.str(v, "type", f + ".type", true, {"length", "checksum", "counter", "rate_limit", "mac"});
    if (!type) return std::nullopt;
    const double mp = static_cast<double>(maxPayload);
    bool ok = true;
    if (*type == "length") {
        s.type = SecurityCheckSpec::Type::Length;
        c.unknown(v, f, {"type", "min", "max"});
        auto lo = c.integer(v, "min", f + ".min", true, 0, mp);
        auto hi = c.integer(v, "max", f + ".max", true, 0, mp);
        if (!lo || !hi) return std::nullopt;
        if (*lo > *hi) { c.err(f + ".min", "min exceeds max"); ok = false; }
        s.minLength = static_cast<std::size_t>(*lo);
        s.maxLength = static_cast<std::size_t>(*hi);
    } else if (*type == "checksum") {
        s.type = SecurityCheckSpec::Type::Checksum;
        c.unknown(v, f, {"type", "algorithm", "byte", "from", "to"});
        auto a = c.str(v, "algorithm", f + ".algorithm", true, {"sum8", "xor8", "crc8_sae_j1850"});
        auto b = c.integer(v, "byte", f + ".byte", true, 0, mp - 1);
        auto from = c.integer(v, "from", f + ".from", false, 0, mp - 1);
        auto to = c.integer(v, "to", f + ".to", true, 1, mp);
        if (!a || !b || !to) return std::nullopt;
        s.algorithm = *a == "sum8" ? SecurityCheckSpec::Algorithm::Sum8
                      : *a == "xor8" ? SecurityCheckSpec::Algorithm::Xor8
                                     : SecurityCheckSpec::Algorithm::Crc8SaeJ1850;
        s.byte = static_cast<std::size_t>(*b);
        s.from = static_cast<std::size_t>(from.value_or(0));
        s.to = static_cast<std::size_t>(*to);
        if (s.to <= s.from) { c.err(f + ".to", "must be greater than 'from'"); ok = false; }
        if (s.byte >= s.from && s.byte < s.to) { c.err(f + ".byte", "checksum byte lies inside the protected range"); ok = false; }
    } else if (*type == "counter") {
        s.type = SecurityCheckSpec::Type::Counter;
        c.unknown(v, f, {"type", "byte", "bits", "max_step"});
        auto b = c.integer(v, "byte", f + ".byte", true, 0, mp - 1);
        auto bits = c.integer(v, "bits", f + ".bits", false, 1, 8);
        if (!b) return std::nullopt;
        s.byte = static_cast<std::size_t>(*b);
        s.bits = static_cast<unsigned>(bits.value_or(8));
        auto step = c.integer(v, "max_step", f + ".max_step", false, 1, static_cast<double>((1u << s.bits) - 1));
        s.maxStep = static_cast<unsigned>(step.value_or(1));
    } else if (*type == "rate_limit") {
        s.type = SecurityCheckSpec::Type::RateLimit;
        c.unknown(v, f, {"type", "max_per_second", "burst"});
        auto r = c.num(v, "max_per_second", f + ".max_per_second", true, 1e-3, 1e7);
        auto b = c.num(v, "burst", f + ".burst", false, 1, 1e7);
        if (!r) return std::nullopt;
        s.maxPerSecond = *r;
        s.burst = b.value_or(1);
    } else {
        s.type = SecurityCheckSpec::Type::Mac;
        c.unknown(v, f, {"type", "key", "mac_byte", "mac_length", "freshness_byte"});
        auto key = c.str(v, "key", f + ".key", true);
        auto mb = c.integer(v, "mac_byte", f + ".mac_byte", true, 0, mp - 1);
        auto ml = c.integer(v, "mac_length", f + ".mac_length", false, 1, 32);
        auto fb = c.integer(v, "freshness_byte", f + ".freshness_byte", true, 0, mp - 1);
        if (!key || !mb || !fb) return std::nullopt;
        if (key->size() % 2 || key->size() < 32) { c.err(f + ".key", "hex key of at least 16 bytes required"); ok = false; }
        for (std::size_t i = 0; ok && i + 1 < key->size(); i += 2) {
            char h[3] = {(*key)[i], (*key)[i + 1], 0};
            char* e = nullptr;
            unsigned long byte = std::strtoul(h, &e, 16);
            if (*e != '\0') { c.err(f + ".key", "invalid hex"); ok = false; break; }
            s.key.push_back(static_cast<std::uint8_t>(byte));
        }
        s.macByte = static_cast<std::size_t>(*mb);
        s.macLength = static_cast<std::size_t>(ml.value_or(4));
        s.freshnessByte = static_cast<std::size_t>(*fb);
        if (s.macByte + s.macLength > maxPayload) { c.err(f + ".mac_length", "MAC exceeds the payload"); ok = false; }
        if (s.freshnessByte >= s.macByte && s.freshnessByte < s.macByte + s.macLength) {
            c.err(f + ".freshness_byte", "freshness byte overlaps the MAC");
            ok = false;
        }
    }
    return ok ? std::optional<SecurityCheckSpec>(s) : std::nullopt;
}

}  // namespace

GatewayConfigResult GatewayConfigParser::parseFile(const std::string& path) const {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        GatewayConfigResult r;
        r.issues.push_back({"<file>", "cannot open gateway configuration '" + path + "'"});
        return r;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    return parse(ss.str(), fs::path(path).parent_path().string(), path);
}

GatewayConfigResult GatewayConfigParser::parse(const std::string& text, const std::string& base,
                                               const std::string& sourceFile) const {
    GatewayConfigResult res;
    json::Value root;
    try {
        root = json::parse(text);
    } catch (const json::ParseError& e) {
        res.issues.push_back({"<file>", std::string("invalid JSON: ") + e.what()});
        return res;
    }
    if (!root.isObject()) {
        res.issues.push_back({"<root>", "gateway configuration must be a JSON object"});
        return res;
    }
    C c(res.issues);
    auto cfg = std::make_shared<GatewayConfig>();
    cfg->sourceFile = sourceFile;
    c.unknown(root, "", {"config_version", "variant", "dbc", "interfaces", "routes", "default_route", "security",
                         "diagnostics", "queues", "traffic_classes", "log"});
    // c.unknown prefixes "." for root keys; strip it for readability.
    for (auto& i : res.issues)
        if (!i.field.empty() && i.field[0] == '.') i.field.erase(0, 1);

    if (auto v = c.str(root, "config_version", "config_version", true)) cfg->configVersion = *v;
    cfg->variant = c.str(root, "variant", "variant", false).value_or("default");

    if (const json::Value* d = c.get(root, "dbc", "dbc", false, json::Value::Type::Object)) {
        c.unknown(*d, "dbc", {"path"});
        if (auto p = c.str(*d, "path", "dbc.path", true)) {
            cfg->dbcPath = resolvePath(*p, base);
            try {
                cfg->dbc = replay::DbcDatabase::loadFile(cfg->dbcPath);
            } catch (const replay::DbcError& e) {
                c.err("dbc.path", e.what());
            }
        }
    }

    // ---- traffic classes (SGW-SW-17)
    cfg->trafficClasses["default"] = 100 * kNsPerMs;
    if (const json::Value* tc = c.get(root, "traffic_classes", "traffic_classes", false, json::Value::Type::Object)) {
        for (const auto& kv : tc->asObject()) {
            const std::string f = "traffic_classes." + kv.first;
            if (!kv.second.isObject()) { c.err(f, "must be an object"); continue; }
            c.unknown(kv.second, f, {"max_latency_ms"});
            if (auto ms = c.num(kv.second, "max_latency_ms", f + ".max_latency_ms", true, 0.001, 600000))
                cfg->trafficClasses[kv.first] = static_cast<TimeNs>(std::llround(*ms * 1e6));
        }
    }
    auto classOk = [&](const std::string& name, const std::string& f) {
        if (!cfg->trafficClasses.count(name)) c.err(f, "unknown traffic class '" + name + "'");
    };

    // ---- interfaces (SGW-SW-01, GW-IF-01)
    if (const json::Value* arr = c.get(root, "interfaces", "interfaces", true, json::Value::Type::Array)) {
        if (arr->asArray().empty()) c.err("interfaces", "at least one interface is required");
        std::set<std::string> ids;
        auto& reg = InterfaceBindingRegistry::instance();
        for (std::size_t i = 0; i < arr->asArray().size(); ++i) {
            const json::Value& v = arr->asArray()[i];
            const std::string f = "interfaces[" + std::to_string(i) + "]";
            if (!v.isObject()) { c.err(f, "must be an object"); continue; }
            c.unknown(v, f, {"id", "network", "binding", "channel", "bitrate", "data_bitrate", "allow_physical",
                             "capture_path", "options"});
            InterfaceSettings s;
            bool ok = true;
            if (auto id = c.str(v, "id", f + ".id", true)) {
                s.id = *id;
                if (!ids.insert(*id).second) { c.err(f + ".id", "duplicate interface id '" + *id + "'"); ok = false; }
                if (*id == "diagnostic_port") { c.err(f + ".id", "'diagnostic_port' is reserved for the in-process DiagnosticPort"); ok = false; }
            } else ok = false;
            if (auto n = c.str(v, "network", f + ".network", true, {"can", "can_fd", "lin", "flexray", "ethernet"}))
                s.network = *networkTypeFromString(*n);
            else ok = false;
            const InterfaceBinding* b = nullptr;
            if (auto bn = c.str(v, "binding", f + ".binding", true)) {
                s.binding = *bn;
                b = reg.find(*bn);
                if (!b) {
                    std::string l;
                    for (auto& n : reg.names()) l += (l.empty() ? "" : ", ") + n;
                    c.err(f + ".binding", "binding '" + *bn + "' is not available on this platform (available: " + l + ")");
                    ok = false;
                } else if (ok && std::find(b->networks.begin(), b->networks.end(), s.network) == b->networks.end()) {
                    c.err(f + ".network", std::string("binding '") + *bn + "' cannot carry " + toString(s.network));
                    ok = false;
                }
            } else ok = false;
            if (auto ch = c.str(v, "channel", f + ".channel", true)) s.channel = *ch;
            else ok = false;
            s.bitrate = static_cast<std::uint32_t>(c.integer(v, "bitrate", f + ".bitrate", false, 0, 1e9).value_or(0));
            s.dataBitrate = static_cast<std::uint32_t>(c.integer(v, "data_bitrate", f + ".data_bitrate", false, 0, 1e9).value_or(0));
            if (s.dataBitrate && s.network != NetworkType::CanFd) c.err(f + ".data_bitrate", "only valid for can_fd");
            if (s.dataBitrate && s.dataBitrate < s.bitrate) c.err(f + ".data_bitrate", "must be >= bitrate");
            s.allowPhysical = c.boolean(v, "allow_physical", f + ".allow_physical").value_or(false);
            if (auto cp = c.str(v, "capture_path", f + ".capture_path", false)) s.capturePath = resolvePath(*cp, base);
            if (const json::Value* o = v.find("options")) s.options = *o;
            if (ok && b && b->validate) b->validate(s, f, res.issues);
            if (ok) cfg->interfaces.push_back(std::move(s));
        }
    }

    // ---- routes (SGW-SW-05..09)
    if (const json::Value* arr = c.get(root, "routes", "routes", false, json::Value::Type::Array)) {
        std::set<std::string> names;
        for (std::size_t i = 0; i < arr->asArray().size(); ++i) {
            const json::Value& v = arr->asArray()[i];
            const std::string f = "routes[" + std::to_string(i) + "]";
            if (!v.isObject()) { c.err(f, "must be an object"); continue; }
            c.unknown(v, f, {"name", "type", "source", "destinations", "traffic_class"});
            Route r;
            bool ok = true;
            if (auto n = c.str(v, "name", f + ".name", true)) {
                r.name = *n;
                if (!names.insert(*n).second) { c.err(f + ".name", "duplicate route name"); ok = false; }
            } else ok = false;
            if (auto t = c.str(v, "type", f + ".type", true, {"pdu", "signal"}))
                r.type = *t == "signal" ? RouteType::Signal : RouteType::Pdu;
            else ok = false;
            r.trafficClass = c.str(v, "traffic_class", f + ".traffic_class", false).value_or("default");
            classOk(r.trafficClass, f + ".traffic_class");

            const InterfaceSettings* si = nullptr;
            const json::Value* s = c.get(v, "source", f + ".source", true, json::Value::Type::Object);
            if (s) {
                const std::string sf = f + ".source";
                c.unknown(*s, sf, {"interface", "id", "extended", "message", "signal", "decapsulate"});
                if (auto in = c.str(*s, "interface", sf + ".interface", true)) {
                    si = cfg->findInterface(*in);
                    if (!si) { c.err(sf + ".interface", "unknown interface '" + *in + "'"); ok = false; }
                    else r.source.interface = si->id;
                } else ok = false;
                r.source.extended = c.boolean(*s, "extended", sf + ".extended").value_or(false);
                bool haveId = false;
                if (const json::Value* sm = s->find("message"); sm && sm->isString()) {
                    if (!cfg->dbc) { c.err(sf + ".message", "requires a top-level 'dbc'"); ok = false; }
                    else if (const replay::DbcMessage* m = cfg->dbc->findByName(sm->asString())) {
                        r.source.id = m->id;
                        r.source.extended = m->extended;
                        haveId = true;
                    } else { c.err(sf + ".message", "message '" + sm->asString() + "' not found in DBC"); ok = false; }
                }
                if (s->find("id")) {
                    if (auto id = c.idField(*s, "id", sf + ".id", true)) { r.source.id = *id; haveId = true; }
                    else ok = false;
                }
                if (!haveId && ok) { c.err(sf + ".id", "source requires 'id' or a DBC 'message'"); ok = false; }
                if (si && haveId && !checkId(c, r.source.id, r.source.extended, si->network, sf + ".id")) ok = false;
                if (auto dc = c.str(*s, "decapsulate", sf + ".decapsulate", false, {"none", "someip"})) {
                    r.source.decapsulate = *dc == "someip" ? Encapsulation::SomeIp : Encapsulation::None;
                    if (r.source.decapsulate == Encapsulation::SomeIp && si && si->network != NetworkType::Ethernet) {
                        c.err(sf + ".decapsulate", "'someip' requires an ethernet source interface");
                        ok = false;
                    }
                }
                if (r.type == RouteType::Signal) {
                    if (const json::Value* sig = s->find("signal")) {
                        json::Value ref = *sig;
                        if (sig->isString()) {  // shorthand: "signal": "SPEED" with "message"
                            ref = json::Value::object();
                            if (const json::Value* sm = s->find("message")) ref.set("message", *sm);
                            ref.set("signal", *sig);
                        }
                        r.source.signal = parseSignal(c, ref, sf + ".signal", cfg->dbc.get());
                        if (!r.source.signal) ok = false;
                        else if (si && !replay::DbcDatabase::fits(r.source.signal->layout, limitsOf(si->network).maxPayload)) {
                            c.err(sf + ".signal", "signal lies outside the source network payload");
                            ok = false;
                        }
                    } else { c.err(sf + ".signal", "required for signal routes"); ok = false; }
                } else if (s->find("signal")) {
                    c.err(sf + ".signal", "only valid for signal routes");
                    ok = false;
                }
            } else ok = false;
            r.destinations = parseDestinations(c, v, f + ".destinations", *cfg, r.type, si);
            if (r.destinations.empty()) ok = false;
            if (ok) cfg->routes.push_back(std::move(r));
        }
    }

    // ---- default route (SGW-SW-10)
    if (const json::Value* d = c.get(root, "default_route", "default_route", false, json::Value::Type::Object)) {
        c.unknown(*d, "default_route", {"enabled", "source_interfaces", "destinations", "traffic_class"});
        cfg->defaultRoute.enabled = c.boolean(*d, "enabled", "default_route.enabled").value_or(true);
        if (const json::Value* si = c.get(*d, "source_interfaces", "default_route.source_interfaces", false, json::Value::Type::Array))
            for (const auto& x : si->asArray()) {
                if (!x.isString() || !cfg->findInterface(x.asString()))
                    c.err("default_route.source_interfaces", "unknown interface in list");
                else cfg->defaultRoute.sourceInterfaces.insert(x.asString());
            }
        cfg->defaultRoute.trafficClass = c.str(*d, "traffic_class", "default_route.traffic_class", false).value_or("default");
        classOk(cfg->defaultRoute.trafficClass, "default_route.traffic_class");
        if (cfg->defaultRoute.enabled)
            cfg->defaultRoute.destinations = parseDestinations(c, *d, "default_route.destinations", *cfg, RouteType::Pdu, nullptr);
    }

    // ---- security (SGW-SW-11/12)
    if (const json::Value* s = c.get(root, "security", "security", false, json::Value::Type::Object)) {
        c.unknown(*s, "security", {"rules"});
        if (const json::Value* rules = c.get(*s, "rules", "security.rules", true, json::Value::Type::Array)) {
            for (std::size_t i = 0; i < rules->asArray().size(); ++i) {
                const json::Value& v = rules->asArray()[i];
                const std::string f = "security.rules[" + std::to_string(i) + "]";
                if (!v.isObject()) { c.err(f, "must be an object"); continue; }
                c.unknown(v, f, {"name", "interface", "ids", "checks"});
                SecurityRule rule;
                bool ok = true;
                rule.name = c.str(v, "name", f + ".name", false).value_or("rule" + std::to_string(i));
                const InterfaceSettings* ri = nullptr;
                if (auto in = c.str(v, "interface", f + ".interface", true)) {
                    ri = cfg->findInterface(*in);
                    if (!ri) { c.err(f + ".interface", "unknown interface '" + *in + "'"); ok = false; }
                    else rule.interface = ri->id;
                } else ok = false;
                if (const json::Value* ids = c.get(v, "ids", f + ".ids", false, json::Value::Type::Array))
                    for (std::size_t k = 0; k < ids->asArray().size(); ++k)
                        if (auto id = c.id(ids->asArray()[k], f + ".ids[" + std::to_string(k) + "]")) rule.ids.insert(*id);
                if (const json::Value* checks = c.get(v, "checks", f + ".checks", true, json::Value::Type::Array)) {
                    if (checks->asArray().empty()) c.err(f + ".checks", "at least one check is required");
                    const std::size_t mp = ri ? limitsOf(ri->network).maxPayload : 64;
                    for (std::size_t k = 0; k < checks->asArray().size(); ++k)
                        if (auto chk = parseCheck(c, checks->asArray()[k], f + ".checks[" + std::to_string(k) + "]", mp))
                            rule.checks.push_back(std::move(*chk));
                        else ok = false;
                } else ok = false;
                if (ok) cfg->security.push_back(std::move(rule));
            }
        }
    }

    // ---- diagnostics (SGW-SW-15, GW-DIAG-01)
    if (const json::Value* d = c.get(root, "diagnostics", "diagnostics", false, json::Value::Type::Object)) {
        auto& ds = cfg->diagnostics;
        ds.enabled = true;
        c.unknown(*d, "diagnostics", {"tester_interface", "targets", "response_timeout_ms", "traffic_class"});
        auto isCan = [](const InterfaceSettings* i) {
            return i && (i->network == NetworkType::Can || i->network == NetworkType::CanFd);
        };
        if (auto ti = c.str(*d, "tester_interface", "diagnostics.tester_interface", false)) {
            const InterfaceSettings* i = cfg->findInterface(*ti);
            if (!i) c.err("diagnostics.tester_interface", "unknown interface '" + *ti + "'");
            else if (!isCan(i)) c.err("diagnostics.tester_interface", "diagnostic routing supports CAN / CAN FD interfaces");
            else ds.testerInterface = *ti;
        }
        if (auto ms = c.num(*d, "response_timeout_ms", "diagnostics.response_timeout_ms", false, 1, 600000))
            ds.responseTimeoutNs = static_cast<TimeNs>(std::llround(*ms * 1e6));
        ds.trafficClass = c.str(*d, "traffic_class", "diagnostics.traffic_class", false).value_or("default");
        classOk(ds.trafficClass, "diagnostics.traffic_class");
        if (const json::Value* ts = c.get(*d, "targets", "diagnostics.targets", true, json::Value::Type::Array)) {
            if (ts->asArray().empty()) c.err("diagnostics.targets", "at least one target is required");
            std::set<std::uint32_t> reqIds;
            for (std::size_t i = 0; i < ts->asArray().size(); ++i) {
                const json::Value& v = ts->asArray()[i];
                const std::string f = "diagnostics.targets[" + std::to_string(i) + "]";
                if (!v.isObject()) { c.err(f, "must be an object"); continue; }
                c.unknown(v, f, {"name", "request_id", "response_ids", "interfaces", "extended"});
                DiagTarget t;
                bool ok = true;
                t.name = c.str(v, "name", f + ".name", false).value_or("target" + std::to_string(i));
                t.extended = c.boolean(v, "extended", f + ".extended").value_or(false);
                if (auto id = c.idField(v, "request_id", f + ".request_id", true)) {
                    t.requestId = *id;
                    if (!checkId(c, *id, t.extended, NetworkType::Can, f + ".request_id")) ok = false;
                    if (!reqIds.insert(*id).second) { c.err(f + ".request_id", "duplicate request id"); ok = false; }
                } else ok = false;
                if (const json::Value* r = c.get(v, "response_ids", f + ".response_ids", true, json::Value::Type::Array)) {
                    for (std::size_t k = 0; k < r->asArray().size(); ++k)
                        if (auto id = c.id(r->asArray()[k], f + ".response_ids[" + std::to_string(k) + "]")) t.responseIds.insert(*id);
                        else ok = false;
                    if (t.responseIds.empty()) { c.err(f + ".response_ids", "at least one response id is required"); ok = false; }
                } else ok = false;
                if (const json::Value* ifs = c.get(v, "interfaces", f + ".interfaces", true, json::Value::Type::Array)) {
                    for (const auto& x : ifs->asArray()) {
                        const InterfaceSettings* ti = x.isString() ? cfg->findInterface(x.asString()) : nullptr;
                        if (!isCan(ti)) { c.err(f + ".interfaces", "each entry must name a CAN / CAN FD interface"); ok = false; }
                        else if (ti->id == ds.testerInterface) { c.err(f + ".interfaces", "target interface equals tester interface"); ok = false; }
                        else t.interfaces.push_back(ti->id);
                    }
                    if (t.interfaces.empty()) { c.err(f + ".interfaces", "at least one interface is required"); ok = false; }
                } else ok = false;
                if (ok) ds.targets.push_back(std::move(t));
            }
        }
    }

    // ---- queues (SGW-SW-13)
    if (const json::Value* q = c.get(root, "queues", "queues", false, json::Value::Type::Object)) {
        c.unknown(*q, "queues", {"order", "capacity", "overflow", "max_retries", "retry_delay_ms", "ingress_capacity"});
        auto& qs = cfg->queues;
        if (auto o = c.str(*q, "order", "queues.order", false, {"fifo", "priority"}))
            qs.order = *o == "priority" ? QueueOrder::Priority : QueueOrder::Fifo;
        qs.capacity = static_cast<std::size_t>(c.integer(*q, "capacity", "queues.capacity", false, 1, 1e6).value_or(256));
        if (auto o = c.str(*q, "overflow", "queues.overflow", false, {"drop_newest", "drop_oldest"}))
            qs.overflow = *o == "drop_oldest" ? OverflowPolicy::DropOldest : OverflowPolicy::DropNewest;
        qs.maxRetries = static_cast<unsigned>(c.integer(*q, "max_retries", "queues.max_retries", false, 0, 100).value_or(0));
        if (auto d = c.num(*q, "retry_delay_ms", "queues.retry_delay_ms", false, 0, 60000))
            qs.retryDelayNs = static_cast<TimeNs>(std::llround(*d * 1e6));
        qs.ingressCapacity = static_cast<std::size_t>(c.integer(*q, "ingress_capacity", "queues.ingress_capacity", false, 16, 1e7).value_or(65536));
    }

    // ---- log (SGW-SW-14)
    if (const json::Value* l = c.get(root, "log", "log", false, json::Value::Type::Object)) {
        c.unknown(*l, "log", {"record_path", "report_path", "keep_records"});
        if (auto p = c.str(*l, "record_path", "log.record_path", false)) cfg->log.recordPath = resolvePath(*p, base);
        if (auto p = c.str(*l, "report_path", "log.report_path", false)) cfg->log.reportPath = resolvePath(*p, base);
        cfg->log.keepRecords = static_cast<std::size_t>(c.integer(*l, "keep_records", "log.keep_records", false, 0, 1e7).value_or(10000));
    }

    if (cfg->routes.empty() && !cfg->defaultRoute.enabled && !cfg->diagnostics.enabled && res.issues.empty())
        c.err("routes", "configuration defines no routes, default route or diagnostics; nothing would be forwarded");

    if (!res.issues.empty()) return res;
    char id[24];
    std::snprintf(id, sizeof id, "%016llx",
                  static_cast<unsigned long long>(replay::fnv1a64(json::serialize(root), cfg->dbc ? cfg->dbc->contentHash()
                                                                                                 : 1469598103934665603ull)));
    cfg->snapshotId = std::string("gwcfg-") + id;
    res.config = std::move(cfg);
    return res;
}

}  // namespace vsecsim::gateway
