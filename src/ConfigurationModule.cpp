#include "vsecsim/replay/ConfigurationModule.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>

#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

namespace fs = std::filesystem;

namespace vsecsim::replay {

// ------------------------------------------------------------ enum names
const char* toString(GroupingMode m) { return m == GroupingMode::TimestampWindow ? "timestamp_window" : "event_key"; }
const char* toString(IncompletePolicy p) {
    switch (p) {
        case IncompletePolicy::Reject: return "reject";
        case IncompletePolicy::DefaultValue: return "default_value";
        case IncompletePolicy::LastKnown: return "last_known";
    }
    return "?";
}
const char* toString(Alignment a) { return a == Alignment::Absolute ? "absolute" : "start_aligned"; }
const char* toString(LongGapPolicy p) { return p == LongGapPolicy::Preserve ? "preserve" : "clamp"; }
const char* toString(DeviationAction a) {
    switch (a) {
        case DeviationAction::Report: return "report";
        case DeviationAction::Pause: return "pause";
        case DeviationAction::Stop: return "stop";
    }
    return "?";
}
const char* toString(CanMode m) { return m == CanMode::Classic ? "can" : "can_fd"; }
const char* toString(FdFramePolicy p) { return p == FdFramePolicy::Auto ? "auto" : "all"; }
const char* toString(ExhaustedAction a) { return a == ExhaustedAction::Continue ? "continue" : "stop"; }

namespace {

double nsToMs(TimeNs ns) { return static_cast<double>(ns) / 1e6; }

// Strict field accessor that records every problem instead of stopping at the first.
class Checker {
public:
    explicit Checker(std::vector<ConfigIssue>& issues) : issues_(issues) {}

    void err(const std::string& field, const std::string& reason) { issues_.push_back({field, reason}); }

    const json::Value* get(const json::Value& parent, const std::string& key, const std::string& field,
                           bool required, json::Value::Type type) {
        const json::Value* v = parent.find(key);
        if (!v || v->isNull()) {
            if (required) err(field, "required field is missing");
            return nullptr;
        }
        if (v->type() != type) {
            err(field, std::string("must be of type ") + json::Value::typeName(type) + ", got " +
                           json::Value::typeName(v->type()));
            return nullptr;
        }
        return v;
    }

    std::optional<std::string> str(const json::Value& p, const std::string& key, const std::string& field,
                                   bool required, const std::vector<std::string>& allowed = {}) {
        const json::Value* v = get(p, key, field, required, json::Value::Type::String);
        if (!v) return std::nullopt;
        const std::string& s = v->asString();
        if (s.empty()) {
            err(field, "must not be empty");
            return std::nullopt;
        }
        if (!allowed.empty() && std::find(allowed.begin(), allowed.end(), s) == allowed.end()) {
            std::string list;
            for (const auto& a : allowed) list += (list.empty() ? "" : ", ") + a;
            err(field, "'" + s + "' is not one of: " + list);
            return std::nullopt;
        }
        return s;
    }

    std::optional<double> num(const json::Value& p, const std::string& key, const std::string& field, bool required,
                              double lo, double hi, bool loExclusive = false) {
        const json::Value* v = get(p, key, field, required, json::Value::Type::Number);
        if (!v) return std::nullopt;
        double d = v->asNumber();
        if (!std::isfinite(d) || d < lo || d > hi || (loExclusive && d == lo)) {
            std::ostringstream os;
            os << "value " << d << " outside allowed range " << (loExclusive ? "(" : "[") << lo << ", " << hi << "]";
            err(field, os.str());
            return std::nullopt;
        }
        return d;
    }

    std::optional<long long> integer(const json::Value& p, const std::string& key, const std::string& field,
                                     bool required, long long lo, long long hi) {
        auto d = num(p, key, field, required, static_cast<double>(lo), static_cast<double>(hi));
        if (!d) return std::nullopt;
        if (*d != std::floor(*d)) {
            err(field, "must be an integer");
            return std::nullopt;
        }
        return static_cast<long long>(*d);
    }

    std::optional<bool> boolean(const json::Value& p, const std::string& key, const std::string& field) {
        const json::Value* v = get(p, key, field, false, json::Value::Type::Bool);
        if (!v) return std::nullopt;
        return v->asBool();
    }

    const json::Value* object(const json::Value& p, const std::string& key, const std::string& field, bool required) {
        return get(p, key, field, required, json::Value::Type::Object);
    }

    void unknownKeys(const json::Value& obj, const std::string& prefix, const std::set<std::string>& known) {
        if (!obj.isObject()) return;
        for (const auto& kv : obj.asObject()) {
            if (known.count(kv.first) || kv.first.rfind("_", 0) == 0 || kv.first == "comment") continue;
            err(prefix.empty() ? kv.first : prefix + "." + kv.first, "unknown field");
        }
    }

private:
    std::vector<ConfigIssue>& issues_;
};

std::string resolvePath(const std::string& p, const std::string& baseDir) {
    fs::path path(p);
    if (path.is_relative() && !baseDir.empty()) path = fs::path(baseDir) / path;
    return path.lexically_normal().string();
}

TimeNs msToNs(double ms) { return static_cast<TimeNs>(std::llround(ms * 1e6)); }

bool isStandardBitrate(std::uint32_t b) {
    static const std::uint32_t kRates[] = {10000,  20000,  33333,  47619,  50000,  83333,  95238,
                                           100000, 125000, 250000, 500000, 800000, 1000000};
    return std::find(std::begin(kRates), std::end(kRates), b) != std::end(kRates);
}

}  // namespace

// ------------------------------------------------------------ canonical JSON
json::Value ResolvedReplayConfig::toJson() const {
    json::Value root = json::Value::object();
    root.set("config_version", configVersion);
    root.set("session_name", sessionName);
    json::Value srcs = json::Value::array();
    for (const auto& s : sources) {
        json::Value o = json::Value::object();
        o.set("id", s.id);
        o.set("format", s.format);
        o.set("path", s.path);
        json::Value ts = json::Value::object();
        ts.set("unit_ns", static_cast<std::int64_t>(s.timestamp.unitScale));
        ts.set("offset_ns", static_cast<std::int64_t>(s.timestamp.offsetNs));
        o.set("timestamp", ts);
        o.set("options", s.options.isNull() ? json::Value::object() : s.options);
        srcs.push(o);
    }
    root.set("sources", srcs);

    json::Value dbcJ = json::Value::object();
    dbcJ.set("path", dbcPath);
    char hash[24];
    std::snprintf(hash, sizeof hash, "%016llx", static_cast<unsigned long long>(dbc ? dbc->contentHash() : 0));
    dbcJ.set("content_hash", std::string(hash));
    root.set("dbc", dbcJ);

    json::Value g = json::Value::object();
    g.set("mode", toString(grouping.mode));
    g.set("window_ms", nsToMs(grouping.windowNs));
    g.set("deadline_ms", grouping.deadlineNs ? json::Value(nsToMs(*grouping.deadlineNs)) : json::Value());
    g.set("event_key_field", grouping.eventKeyField);
    g.set("incomplete_policy", toString(grouping.incomplete));
    json::Value defs = json::Value::object();
    for (const auto& kv : grouping.defaults) defs.set(kv.first, kv.second);
    g.set("defaults", defs);
    root.set("grouping", g);

    json::Value r = json::Value::object();
    r.set("rate", replay.rate);
    r.set("min_rate", replay.minRate);
    r.set("max_rate", replay.maxRate);
    r.set("alignment", toString(replay.alignment));
    json::Value lg = json::Value::object();
    lg.set("policy", toString(replay.gapPolicy));
    lg.set("max_gap_ms", nsToMs(replay.maxGapNs));
    r.set("long_gap", lg);
    r.set("spin_us", static_cast<double>(replay.spinNs) / 1e3);
    r.set("queue_capacity", static_cast<std::uint64_t>(replay.queueCapacity));
    root.set("replay", r);

    json::Value t = json::Value::object();
    t.set("max_deviation_ms", nsToMs(timing.maxDeviationNs));
    t.set("action", toString(timing.action));
    root.set("timing", t);

    json::Value o = json::Value::object();
    o.set("interface", output.interface);
    o.set("channel", output.channel);
    o.set("bitrate", static_cast<std::uint64_t>(output.bitrate));
    o.set("mode", toString(output.mode));
    o.set("data_bitrate", static_cast<std::uint64_t>(output.dataBitrate));
    o.set("fd_frames", toString(output.fdFrames));
    o.set("bitrate_switch", output.bitrateSwitch);
    o.set("allow_physical", output.allowPhysical);
    o.set("options", output.options.isNull() ? json::Value::object() : output.options);
    root.set("output", o);

    json::Value tf = json::Value::object();
    tf.set("send_timeout_ms", nsToMs(transmit.sendTimeoutNs));
    tf.set("max_retries", static_cast<std::uint64_t>(transmit.maxRetries));
    tf.set("retry_delay_ms", nsToMs(transmit.retryDelayNs));
    tf.set("on_exhausted", toString(transmit.onExhausted));
    root.set("transmit_failure", tf);

    json::Value rep = json::Value::object();
    rep.set("path", report.path);
    rep.set("frame_log_path", report.frameLogPath);
    rep.set("max_issues", static_cast<std::uint64_t>(report.maxIssues));
    root.set("report", rep);
    return root;
}

std::string ConfigResult::describeIssues() const {
    std::string s;
    for (const auto& i : issues) s += "  " + i.field + ": " + i.reason + "\n";
    return s;
}

// ------------------------------------------------------------ parser/validator
ConfigResult ConfigurationParserValidator::parseFile(const std::string& path, const ConfigOverrides& overrides) const {
    ConfigResult res;
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        res.issues.push_back({"<file>", "cannot open configuration file '" + path + "'"});
        return res;
    }
    std::stringstream ss;
    ss << f.rdbuf();
    std::string base = fs::path(path).parent_path().string();
    return parse(ss.str(), base, overrides, path);
}

ConfigResult ConfigurationParserValidator::parse(const std::string& text, const std::string& baseDir,
                                                 const ConfigOverrides& ov, const std::string& sourceFile) const {
    ConfigResult res;
    json::Value root;
    try {
        root = json::parse(text);
    } catch (const json::ParseError& e) {
        res.issues.push_back({"<file>", std::string("invalid JSON: ") + e.what()});
        return res;
    }
    if (!root.isObject()) {
        res.issues.push_back({"<root>", "configuration must be a JSON object"});
        return res;
    }

    Checker c(res.issues);
    auto cfg = std::make_shared<ResolvedReplayConfig>();
    cfg->sourceFile = sourceFile;
    c.unknownKeys(root, "",
                  {"config_version", "session_name", "sources", "dbc", "grouping", "replay", "timing", "output",
                   "transmit_failure", "report"});

    if (auto v = c.str(root, "config_version", "config_version", true)) cfg->configVersion = *v;
    cfg->sessionName = c.str(root, "session_name", "session_name", false).value_or("replay");

    // ---- DBC (CFG-SW-04): must load before replay may start.
    if (const json::Value* d = c.object(root, "dbc", "dbc", true)) {
        c.unknownKeys(*d, "dbc", {"path"});
        if (auto p = c.str(*d, "path", "dbc.path", true)) {
            cfg->dbcPath = resolvePath(*p, baseDir);
            try {
                cfg->dbc = DbcDatabase::loadFile(cfg->dbcPath);
                if (cfg->dbc->messages().empty()) c.err("dbc.path", "DBC contains no messages");
            } catch (const DbcError& e) {
                c.err("dbc.path", e.what());
            }
        }
    }

    // ---- grouping (CFG-SW-05) - parsed before sources so the event key can be forwarded.
    if (const json::Value* g = c.object(root, "grouping", "grouping", true)) {
        c.unknownKeys(*g, "grouping",
                      {"mode", "window_ms", "deadline_ms", "event_key_field", "incomplete_policy", "defaults"});
        auto& gs = cfg->grouping;
        if (auto m = c.str(*g, "mode", "grouping.mode", true, {"timestamp_window", "event_key"}))
            gs.mode = *m == "event_key" ? GroupingMode::EventKey : GroupingMode::TimestampWindow;
        if (auto w = c.num(*g, "window_ms", "grouping.window_ms", gs.mode == GroupingMode::TimestampWindow, 0, 60000))
            gs.windowNs = msToNs(*w);
        if (auto d = c.num(*g, "deadline_ms", "grouping.deadline_ms", false, 0, 600000, true))
            gs.deadlineNs = msToNs(*d);
        gs.eventKeyField = c.str(*g, "event_key_field", "grouping.event_key_field", false).value_or("event_id");
        if (auto p = c.str(*g, "incomplete_policy", "grouping.incomplete_policy", true,
                           {"reject", "default_value", "last_known"}))
            gs.incomplete = *p == "reject" ? IncompletePolicy::Reject
                            : *p == "default_value" ? IncompletePolicy::DefaultValue
                                                    : IncompletePolicy::LastKnown;
        if (const json::Value* defs = c.object(*g, "defaults", "grouping.defaults", false)) {
            for (const auto& kv : defs->asObject()) {
                const std::string field = "grouping.defaults." + kv.first;
                if (!kv.second.isNumber()) { c.err(field, "default value must be a number"); continue; }
                auto dot = kv.first.find('.');
                if (dot == std::string::npos || dot == 0 || dot + 1 == kv.first.size()) {
                    c.err(field, "key must be 'MESSAGE.SIGNAL'");
                    continue;
                }
                if (cfg->dbc) {
                    const DbcMessage* m = cfg->dbc->findByName(kv.first.substr(0, dot));
                    const DbcSignal* s = m ? m->findSignal(kv.first.substr(dot + 1)) : nullptr;
                    if (!m) { c.err(field, "message not found in DBC"); continue; }
                    if (!s) { c.err(field, "signal not found in DBC message"); continue; }
                    std::string why = DbcDatabase::checkValue(*s, kv.second.asNumber());
                    if (!why.empty()) { c.err(field, why); continue; }
                }
                gs.defaults[kv.first] = kv.second.asNumber();
            }
        }
        if (gs.incomplete == IncompletePolicy::DefaultValue && gs.defaults.empty())
            c.err("grouping.defaults", "incomplete_policy 'default_value' requires at least one explicit default");
        if (gs.mode == GroupingMode::TimestampWindow && g->find("deadline_ms"))
            c.err("grouping.deadline_ms", "only valid with mode 'event_key' (timestamp_window uses window_ms)");
    }

    // ---- sources (CFG-SW-03)
    if (const json::Value* srcs = c.get(root, "sources", "sources", true, json::Value::Type::Array)) {
        if (srcs->asArray().empty()) c.err("sources", "at least one source is required");
        std::set<std::string> ids;
        auto& reg = SourceAdapterRegistry::instance();
        for (std::size_t i = 0; i < srcs->asArray().size(); ++i) {
            const json::Value& s = srcs->asArray()[i];
            const std::string pre = "sources[" + std::to_string(i) + "]";
            if (!s.isObject()) { c.err(pre, "must be an object"); continue; }
            c.unknownKeys(s, pre, {"id", "format", "path", "timestamp", "options"});
            SourceSettings ss;
            bool ok = true;
            if (auto id = c.str(s, "id", pre + ".id", true)) {
                ss.id = *id;
                if (!ids.insert(*id).second) { c.err(pre + ".id", "duplicate source id '" + *id + "'"); ok = false; }
            } else ok = false;
            const SourceFormat* fmt = nullptr;
            if (auto f = c.str(s, "format", pre + ".format", true)) {
                ss.format = *f;
                fmt = reg.find(*f);
                if (!fmt) {
                    std::string list;
                    for (const auto& n : reg.formats()) list += (list.empty() ? "" : ", ") + n;
                    c.err(pre + ".format", "unsupported format '" + *f + "' (supported: " + list + ")");
                    ok = false;
                }
            } else ok = false;
            const bool liveFormat = fmt && fmt->live;
            if (liveFormat) {
                if (s.find("path")) { c.err(pre + ".path", "live stream sources take no file path"); ok = false; }
            } else if (auto p = c.str(s, "path", pre + ".path", true)) {
                ss.path = resolvePath(*p, baseDir);
                std::ifstream probe(ss.path);
                if (!probe) { c.err(pre + ".path", "source file '" + ss.path + "' cannot be opened"); ok = false; }
            } else ok = false;
            if (const json::Value* ts = c.object(s, "timestamp", pre + ".timestamp", false)) {
                c.unknownKeys(*ts, pre + ".timestamp", {"unit", "offset_s"});
                if (auto u = c.str(*ts, "unit", pre + ".timestamp.unit", false, {"s", "ms", "us", "ns"}))
                    ss.timestamp.unitScale = *u == "s" ? kNsPerSec : *u == "ms" ? kNsPerMs : *u == "us" ? kNsPerUs : 1;
                if (auto o = c.num(*ts, "offset_s", pre + ".timestamp.offset_s", false, -1e9, 1e9))
                    ss.timestamp.offsetNs = static_cast<TimeNs>(std::llround(*o * 1e9));
            }
            if (const json::Value* o = s.find("options")) {
                if (!o->isObject()) { c.err(pre + ".options", "must be an object"); ok = false; }
                else ss.options = *o;
            }
            if (fmt && fmt->validate) fmt->validate(ss, pre, res.issues);
            // Forward the grouping event key so adapters can populate it.
            if (cfg->grouping.mode == GroupingMode::EventKey && !ss.options.find("event_key_field") &&
                ss.format == "wasa_json")
                ss.options.set("event_key_field", cfg->grouping.eventKeyField);
            if (ok) cfg->sources.push_back(std::move(ss));
        }
    }

    // ---- replay (CFG-SW-06)
    if (const json::Value* r = c.object(root, "replay", "replay", true)) {
        c.unknownKeys(*r, "replay",
                      {"rate", "min_rate", "max_rate", "alignment", "long_gap", "spin_us", "queue_capacity"});
        auto& rs = cfg->replay;
        auto minR = c.num(*r, "min_rate", "replay.min_rate", true, 0.0, 1000.0, true);
        auto maxR = c.num(*r, "max_rate", "replay.max_rate", true, 0.0, 1000.0, true);
        double rate = 0.0;  // 0 => not available
        if (ov.rate) {
            if (std::isfinite(*ov.rate) && *ov.rate > 0) rate = *ov.rate;
            else c.err("replay.rate", "override rate must be a positive number");
        } else if (auto fr = c.num(*r, "rate", "replay.rate", true, 0.0, 1000.0, true)) {
            rate = *fr;
        }
        if (minR && maxR && *minR > *maxR) c.err("replay.min_rate", "min_rate must not exceed max_rate");
        if (rate > 0 && minR && maxR && (rate < *minR || rate > *maxR)) {
            std::ostringstream os;
            os << "rate " << rate << " outside configured bounds [" << *minR << ", " << *maxR << "]";
            c.err("replay.rate", os.str());
        }
        if (minR) rs.minRate = *minR;
        if (maxR) rs.maxRate = *maxR;
        if (rate > 0) rs.rate = rate;
        if (auto a = c.str(*r, "alignment", "replay.alignment", false, {"absolute", "start_aligned"}))
            rs.alignment = *a == "absolute" ? Alignment::Absolute : Alignment::StartAligned;
        if (const json::Value* lg = c.object(*r, "long_gap", "replay.long_gap", false)) {
            c.unknownKeys(*lg, "replay.long_gap", {"policy", "max_gap_ms"});
            if (auto p = c.str(*lg, "policy", "replay.long_gap.policy", true, {"preserve", "clamp"}))
                rs.gapPolicy = *p == "clamp" ? LongGapPolicy::Clamp : LongGapPolicy::Preserve;
            if (auto g = c.num(*lg, "max_gap_ms", "replay.long_gap.max_gap_ms", rs.gapPolicy == LongGapPolicy::Clamp,
                               0.0, 3.6e6, true))
                rs.maxGapNs = msToNs(*g);
        }
        if (auto sp = c.num(*r, "spin_us", "replay.spin_us", false, 0, 5000)) rs.spinNs = msToNs(*sp / 1000.0);
        if (auto q = c.integer(*r, "queue_capacity", "replay.queue_capacity", false, 16, 1000000))
            rs.queueCapacity = static_cast<std::size_t>(*q);
    }

    // ---- timing tolerance (CFG-SW-07)
    if (const json::Value* t = c.object(root, "timing", "timing", true)) {
        c.unknownKeys(*t, "timing", {"max_deviation_ms", "action"});
        if (auto d = c.num(*t, "max_deviation_ms", "timing.max_deviation_ms", true, 0.0, 600000.0, true))
            cfg->timing.maxDeviationNs = msToNs(*d);
        if (auto a = c.str(*t, "action", "timing.action", true, {"report", "pause", "stop"}))
            cfg->timing.action = *a == "report" ? DeviationAction::Report
                                 : *a == "pause" ? DeviationAction::Pause
                                                 : DeviationAction::Stop;
    }

    // ---- destination interface (CFG-SW-08)
    if (const json::Value* o = c.object(root, "output", "output", true)) {
        c.unknownKeys(*o, "output",
                      {"interface", "channel", "bitrate", "mode", "data_bitrate", "fd_frames", "bitrate_switch",
                       "allow_physical", "options"});
        auto& os = cfg->output;
        auto& treg = CanTransportRegistry::instance();
        std::optional<std::string> iface =
            ov.outputInterface ? ov.outputInterface : c.str(*o, "interface", "output.interface", true);
        const TransportType* tt = nullptr;
        if (iface) {
            os.interface = *iface;
            tt = treg.find(*iface);
            if (!tt) {
                std::string list;
                for (const auto& n : treg.names()) list += (list.empty() ? "" : ", ") + n;
                c.err("output.interface", "interface '" + *iface + "' is not available on this platform (available: " +
                                              list + ")");
            }
        }
        std::optional<std::string> chan = ov.outputChannel ? ov.outputChannel
                                                           : c.str(*o, "channel", "output.channel",
                                                                   !tt || tt->capabilities.requiresChannel);
        if (chan) os.channel = os.interface == "candump_file" ? resolvePath(*chan, baseDir) : *chan;
        if (auto m = c.str(*o, "mode", "output.mode", true, {"can", "can_fd"}))
            os.mode = *m == "can_fd" ? CanMode::Fd : CanMode::Classic;
        if (auto b = c.integer(*o, "bitrate", "output.bitrate", true, 1, 1000000)) {
            os.bitrate = static_cast<std::uint32_t>(*b);
            if (tt && !tt->capabilities.bitrates.empty()) {
                const auto& br = tt->capabilities.bitrates;
                if (std::find(br.begin(), br.end(), os.bitrate) == br.end())
                    c.err("output.bitrate", "bitrate not supported by interface '" + os.interface + "'");
            } else if (!isStandardBitrate(os.bitrate)) {
                c.err("output.bitrate", "not a standard CAN arbitration bitrate");
            }
        }
        if (os.mode == CanMode::Fd) {
            if (tt && !tt->capabilities.canFd)
                c.err("output.mode", "interface '" + os.interface + "' does not support CAN FD");
            std::uint32_t maxData = tt ? tt->capabilities.maxDataBitrate : 8000000;
            if (auto db = c.integer(*o, "data_bitrate", "output.data_bitrate", true, 1, maxData)) {
                os.dataBitrate = static_cast<std::uint32_t>(*db);
                if (os.dataBitrate < os.bitrate)
                    c.err("output.data_bitrate", "CAN FD data bitrate must be >= arbitration bitrate");
            }
            if (auto ff = c.str(*o, "fd_frames", "output.fd_frames", false, {"auto", "all"}))
                os.fdFrames = *ff == "all" ? FdFramePolicy::All : FdFramePolicy::Auto;
            os.bitrateSwitch = c.boolean(*o, "bitrate_switch", "output.bitrate_switch").value_or(false);
        } else {
            for (const char* k : {"data_bitrate", "fd_frames", "bitrate_switch"})
                if (o->find(k)) c.err(std::string("output.") + k, "only valid with mode 'can_fd'");
        }
        os.allowPhysical = c.boolean(*o, "allow_physical", "output.allow_physical").value_or(false);
        if (const json::Value* opt = o->find("options")) {
            if (!opt->isObject()) c.err("output.options", "must be an object");
            else os.options = *opt;
        }
        if (tt && tt->validate) tt->validate(os, res.issues);
    }

    // ---- transmit failure (CFG-SW-09)
    if (const json::Value* t = c.object(root, "transmit_failure", "transmit_failure", true)) {
        c.unknownKeys(*t, "transmit_failure", {"send_timeout_ms", "max_retries", "retry_delay_ms", "on_exhausted"});
        auto& tf = cfg->transmit;
        if (auto v = c.num(*t, "send_timeout_ms", "transmit_failure.send_timeout_ms", true, 0.0, 60000.0, true))
            tf.sendTimeoutNs = msToNs(*v);
        if (auto v = c.integer(*t, "max_retries", "transmit_failure.max_retries", true, 0, 100))
            tf.maxRetries = static_cast<unsigned>(*v);
        if (auto v = c.num(*t, "retry_delay_ms", "transmit_failure.retry_delay_ms", tf.maxRetries > 0, 0.0, 60000.0))
            tf.retryDelayNs = msToNs(*v);
        if (auto v = c.str(*t, "on_exhausted", "transmit_failure.on_exhausted", true, {"continue", "stop"}))
            tf.onExhausted = *v == "stop" ? ExhaustedAction::Stop : ExhaustedAction::Continue;
    }

    // ---- report
    if (const json::Value* r = c.object(root, "report", "report", false)) {
        c.unknownKeys(*r, "report", {"path", "frame_log_path", "max_issues"});
        if (auto p = c.str(*r, "path", "report.path", false)) cfg->report.path = resolvePath(*p, baseDir);
        if (auto p = c.str(*r, "frame_log_path", "report.frame_log_path", false))
            cfg->report.frameLogPath = resolvePath(*p, baseDir);
        if (auto m = c.integer(*r, "max_issues", "report.max_issues", false, 0, 10000000))
            cfg->report.maxIssues = static_cast<std::size_t>(*m);
    }
    if (ov.reportPath) cfg->report.path = *ov.reportPath;

    // ---- live stream rules
    {
        auto& reg = SourceAdapterRegistry::instance();
        std::size_t live = 0;
        for (const auto& src : cfg->sources) {
            const SourceFormat* f = reg.find(src.format);
            live += f && f->live ? 1 : 0;
        }
        if (live && live != cfg->sources.size())
            c.err("sources", "live stream sources cannot be combined with file sources in one session");
        if (live && cfg->replay.rate != 1.0)
            c.err("replay.rate", "live stream input is forwarded as it arrives; rate must be 1.0");
        // A live source listening on the replay's own output bus would re-read what it sends.
        for (std::size_t i = 0; i < cfg->sources.size(); ++i) {
            const auto& src = cfg->sources[i];
            const SourceFormat* f = reg.find(src.format);
            if (!f || !f->live || !src.options.isObject()) continue;
            const json::Value* ch = src.options.find("channel");
            const json::Value* b = src.options.find("binding");
            const std::string binding = b && b->isString() ? b->asString() : "socketcan";
            if (ch && ch->isString() && ch->asString() == cfg->output.channel && binding == cfg->output.interface)
                c.err("sources[" + std::to_string(i) + "].options.channel",
                      "'" + ch->asString() + "' is also the replay output channel (feedback loop: the replay would "
                      "receive its own frames)");
        }
    }

    if (!res.issues.empty()) return res;

    // CFG-SW-10: identify the frozen snapshot by its canonical content.
    char id[24];
    std::snprintf(id, sizeof id, "%016llx",
                  static_cast<unsigned long long>(fnv1a64(json::serialize(cfg->toJson()))));
    cfg->snapshotId = std::string("cfg-") + id;
    res.config = std::move(cfg);
    return res;
}

// ------------------------------------------------------------ module
ConfigResult ConfigurationModule::load(const std::string& path, const ConfigOverrides& overrides) {
    ConfigResult r = parser_.parseFile(path, overrides);
    if (r.ok()) {
        std::lock_guard<std::mutex> lk(mu_);
        active_ = r.config;
    }
    return r;
}

ConfigResult ConfigurationModule::loadFromString(const std::string& text, const std::string& baseDir,
                                                 const ConfigOverrides& overrides) {
    ConfigResult r = parser_.parse(text, baseDir, overrides);
    if (r.ok()) {
        std::lock_guard<std::mutex> lk(mu_);
        active_ = r.config;
    }
    return r;
}

std::shared_ptr<const ResolvedReplayConfig> ConfigurationModule::snapshot() const {
    std::lock_guard<std::mutex> lk(mu_);
    return active_;
}

}  // namespace vsecsim::replay
