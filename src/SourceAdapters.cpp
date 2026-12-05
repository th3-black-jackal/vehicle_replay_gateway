#include "vsecsim/replay/SourceAdapters.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>

namespace vsecsim::replay {

#if defined(__linux__)
// SocketCanSource.cpp: reader thread delivering frames from a SocketCAN interface.
std::shared_ptr<void> startSocketCanReader(const std::string& channel, std::shared_ptr<LiveCanAdapter::Inbox> inbox);
#endif

namespace {
TimeNs steadyNow() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
TimeNs wallNow() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}
bool parseIdValue(const json::Value& v, std::uint32_t& id);
}  // namespace

// =========================================================== registry
namespace {

void checkStringOptions(const SourceSettings& s, const std::string& prefix,
                        const std::vector<std::string>& stringKeys, const std::vector<std::string>& boolKeys,
                        std::vector<ConfigIssue>& issues) {
    if (s.options.isNull()) return;
    if (!s.options.isObject()) {
        issues.push_back({prefix + ".options", "must be an object"});
        return;
    }
    for (const auto& kv : s.options.asObject()) {
        const std::string f = prefix + ".options." + kv.first;
        if (std::find(stringKeys.begin(), stringKeys.end(), kv.first) != stringKeys.end()) {
            if (!kv.second.isString() || kv.second.asString().empty())
                issues.push_back({f, "must be a non-empty string"});
        } else if (std::find(boolKeys.begin(), boolKeys.end(), kv.first) != boolKeys.end()) {
            if (!kv.second.isBool()) issues.push_back({f, "must be a boolean"});
        } else {
            issues.push_back({f, "unknown option for format '" + s.format + "'"});
        }
    }
}

std::string optString(const json::Value& opts, const char* key, const std::string& dflt) {
    if (const json::Value* v = opts.find(key))
        if (v->isString()) return v->asString();
    return dflt;
}

bool optBool(const json::Value& opts, const char* key, bool dflt) {
    if (const json::Value* v = opts.find(key))
        if (v->isBool()) return v->asBool();
    return dflt;
}

std::unique_ptr<std::istream> openFile(const std::string& path) {
    auto f = std::make_unique<std::ifstream>(path, std::ios::binary);
    if (!*f) throw SourceError("cannot open source file '" + path + "'");
    return f;
}

// Parses "0x1D3", "1D3h", "467" or a JSON number into an identifier.
bool parseFrameId(const json::Value& v, std::uint32_t& id) {
    if (v.isNumber()) {
        double d = v.asNumber();
        if (d < 0 || d > 0x1FFFFFFF || d != static_cast<double>(static_cast<std::uint32_t>(d))) return false;
        id = static_cast<std::uint32_t>(d);
        return true;
    }
    if (!v.isString()) return false;
    std::string s = v.asString();
    if (s.empty()) return false;
    int base = 10;
    if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) { s = s.substr(2); base = 16; }
    char* end = nullptr;
    unsigned long long r = std::strtoull(s.c_str(), &end, base);
    if (end == s.c_str() || *end != '\0' || r > 0x1FFFFFFF) return false;
    id = static_cast<std::uint32_t>(r);
    return true;
}

}  // namespace

SourceAdapterRegistry& SourceAdapterRegistry::instance() {
    static SourceAdapterRegistry reg;
    return reg;
}

SourceAdapterRegistry::SourceAdapterRegistry() {
    SourceFormat wasa;
    wasa.description = "WASA decoded CAN/GPS signal JSON";
    wasa.validate = [](const SourceSettings& s, const std::string& prefix, std::vector<ConfigIssue>& issues) {
        checkStringOptions(s, prefix,
                           {"timestamp_field", "frame_id_field", "message_field", "signal_field", "value_field",
                            "event_key_field"},
                           {}, issues);
    };
    wasa.create = [](const SourceSettings& s, std::shared_ptr<const DbcDatabase>) {
        return std::unique_ptr<ISourceAdapter>(new WasaJsonAdapter(s));
    };
    formats_["wasa_json"] = std::move(wasa);

    SourceFormat candump;
    candump.description = "can-utils candump log (timestamped CAN frames)";
    candump.validate = [](const SourceSettings& s, const std::string& prefix, std::vector<ConfigIssue>& issues) {
        checkStringOptions(s, prefix, {"channel", "event_key_field"}, {"decode_with_dbc"}, issues);
    };
    candump.create = [](const SourceSettings& s, std::shared_ptr<const DbcDatabase> dbc) {
        return std::unique_ptr<ISourceAdapter>(new CandumpLogAdapter(s, std::move(dbc)));
    };
    formats_["candump_log"] = std::move(candump);

    SourceFormat live;
    live.description = "live CAN stream from a bus (SocketCAN or in-process loopback), raw or DBC-decoded";
    live.live = true;
    live.validate = [](const SourceSettings& s, const std::string& prefix, std::vector<ConfigIssue>& issues) {
        const std::string f = prefix + ".options";
        if (!s.options.isObject()) {
            issues.push_back({f, "required: { \"channel\": ..., \"binding\": \"socketcan\" | \"loopback\" }"});
            return;
        }
        bool haveChannel = false;
        std::string binding = "socketcan";
        for (const auto& kv : s.options.asObject()) {
            const std::string k = f + "." + kv.first;
            const json::Value& v = kv.second;
            if (kv.first == "channel") {
                haveChannel = v.isString() && !v.asString().empty();
                if (!haveChannel) issues.push_back({k, "must be a non-empty string (e.g. \"vcan0\")"});
            } else if (kv.first == "binding") {
                if (!v.isString() || (v.asString() != "socketcan" && v.asString() != "loopback"))
                    issues.push_back({k, "must be \"socketcan\" or \"loopback\""});
                else binding = v.asString();
            } else if (kv.first == "decode_with_dbc") {
                if (!v.isBool()) issues.push_back({k, "must be a boolean"});
            } else if (kv.first == "unknown_frames") {
                if (!v.isString() || (v.asString() != "reject" && v.asString() != "ignore"))
                    issues.push_back({k, "must be \"reject\" or \"ignore\""});
            } else if (kv.first == "idle_timeout_s") {
                if (!v.isNumber() || v.asNumber() < 0 || v.asNumber() > 86400)
                    issues.push_back({k, "must be a number of seconds in [0, 86400] (0 = run until stopped)"});
            } else if (kv.first == "queue_capacity") {
                if (!v.isNumber() || v.asNumber() < 16 || v.asNumber() > 1e7 || v.asNumber() != static_cast<double>(static_cast<long long>(v.asNumber())))
                    issues.push_back({k, "must be an integer in [16, 10000000]"});
            } else if (kv.first == "ids") {
                if (!v.isArray()) { issues.push_back({k, "must be an array of identifiers"}); continue; }
                for (const auto& e : v.asArray()) {
                    std::uint32_t id;
                    if (!parseIdValue(e, id)) { issues.push_back({k, "invalid identifier in list"}); break; }
                }
            } else {
                issues.push_back({k, "unknown option for format 'can_live'"});
            }
        }
        if (!haveChannel && !s.options.find("channel")) issues.push_back({f + ".channel", "required field is missing"});
#if !defined(__linux__)
        if (binding == "socketcan") issues.push_back({f + ".binding", "socketcan is only available on Linux (use loopback)"});
#endif
        if (!s.path.empty()) issues.push_back({prefix + ".path", "live stream sources take no file path"});
    };
    live.create = [](const SourceSettings& s, std::shared_ptr<const DbcDatabase> dbc) {
        return std::unique_ptr<ISourceAdapter>(new LiveCanAdapter(s, std::move(dbc)));
    };
    formats_["can_live"] = std::move(live);
}

void SourceAdapterRegistry::registerFormat(const std::string& name, SourceFormat format) {
    std::lock_guard<std::mutex> lk(mu_);
    formats_[name] = std::move(format);
}

const SourceFormat* SourceAdapterRegistry::find(const std::string& name) const {
    std::lock_guard<std::mutex> lk(mu_);
    auto it = formats_.find(name);
    return it == formats_.end() ? nullptr : &it->second;
}

std::vector<std::string> SourceAdapterRegistry::formats() const {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<std::string> out;
    for (const auto& kv : formats_) out.push_back(kv.first);
    return out;
}

// =========================================================== WASA JSON
WasaJsonAdapter::WasaJsonAdapter(SourceSettings settings) : settings_(std::move(settings)) {}

WasaJsonAdapter::WasaJsonAdapter(SourceSettings settings, std::unique_ptr<std::istream> stream)
    : settings_(std::move(settings)), in_(std::move(stream)) {}

void WasaJsonAdapter::open() {
    const auto& o = settings_.options;
    fTimestamp_ = optString(o, "timestamp_field", fTimestamp_);
    fFrameId_ = optString(o, "frame_id_field", fFrameId_);
    fMessage_ = optString(o, "message_field", fMessage_);
    fSignal_ = optString(o, "signal_field", fSignal_);
    fValue_ = optString(o, "value_field", fValue_);
    fEventKey_ = optString(o, "event_key_field", "");
    if (!in_) in_ = openFile(settings_.path);
    reader_ = std::make_unique<json::ObjectStreamReader>(*in_);
}

bool WasaJsonAdapter::next(SourceRecord& out) {
    out = SourceRecord{};
    json::Value rec;
    try {
        if (!reader_->next(rec)) return false;
    } catch (const json::ParseError& e) {
        out.ok = false;
        out.error = e.what();
        out.location = settings_.path + ":" + std::to_string(e.line());
        out.event.sourceId = settings_.id;
        out.event.sequence = seq_++;
        return true;
    }
    out.location = settings_.path + "#" + std::to_string(reader_->recordIndex());
    SignalEvent& ev = out.event;
    ev.kind = SignalEvent::Kind::Signal;
    ev.sourceId = settings_.id;
    ev.sequence = seq_++;

    auto fail = [&](const std::string& why) {
        out.ok = false;
        out.error = why;
        return true;
    };
    if (!rec.isObject()) return fail("record is not a JSON object");

    const json::Value* ts = rec.find(fTimestamp_);
    if (!ts) return fail("missing field '" + fTimestamp_ + "'");
    std::optional<TimeNs> t;
    if (ts->isNumber()) t = parseDecimalTime(ts->numberText(), settings_.timestamp.unitScale);
    else if (ts->isString()) t = parseDecimalTime(ts->asString(), settings_.timestamp.unitScale);
    if (!t) return fail("invalid timestamp");
    ev.sourceTime = *t + settings_.timestamp.offsetNs;

    if (const json::Value* fid = rec.find(fFrameId_); fid && !fid->isNull()) {
        std::uint32_t id = 0;
        if (!parseFrameId(*fid, id)) return fail("invalid frame identifier");
        ev.frameId = id;
        ev.extended = id > 0x7FF;
    }
    if (const json::Value* m = rec.find(fMessage_); m && m->isString()) ev.messageName = m->asString();
    else if (m && !m->isNull()) return fail("field '" + fMessage_ + "' must be a string");
    if (const json::Value* s = rec.find(fSignal_); s && s->isString()) ev.signalName = s->asString();
    else if (s && !s->isNull()) return fail("field '" + fSignal_ + "' must be a string");
    if (const json::Value* v = rec.find(fValue_); v && !v->isNull()) {
        if (v->isNumber()) ev.value = v->asNumber();
        else if (v->isBool()) ev.value = v->asBool() ? 1.0 : 0.0;
        else return fail("field '" + fValue_ + "' must be numeric");
    }
    if (!fEventKey_.empty()) {
        if (const json::Value* k = rec.find(fEventKey_)) {
            if (k->isString()) ev.eventKey = k->asString();
            else if (k->isNumber()) ev.eventKey = k->numberText();
        }
    }
    return true;
}

// =========================================================== candump log
CandumpLogAdapter::CandumpLogAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc)
    : settings_(std::move(settings)), dbc_(std::move(dbc)) {}

CandumpLogAdapter::CandumpLogAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc,
                                     std::unique_ptr<std::istream> stream)
    : settings_(std::move(settings)), dbc_(std::move(dbc)), in_(std::move(stream)) {}

void CandumpLogAdapter::open() {
    channelFilter_ = optString(settings_.options, "channel", "");
    decodeWithDbc_ = optBool(settings_.options, "decode_with_dbc", false);
    if (decodeWithDbc_ && !dbc_) throw SourceError("decode_with_dbc requires a loaded DBC");
    if (!in_) in_ = openFile(settings_.path);
}

bool CandumpLogAdapter::next(SourceRecord& out) {
    while (true) {
        if (pendingPos_ < pending_.size()) {
            out = std::move(pending_[pendingPos_++]);
            return true;
        }
        pending_.clear();
        pendingPos_ = 0;
        std::string line;
        if (!std::getline(*in_, line)) return false;
        ++lineNo_;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::size_t b = line.find_first_not_of(" \t");
        if (b == std::string::npos || line[b] == '#') continue;  // blank / comment
        SourceRecord rec;
        if (parseLine(line, rec)) {
            out = std::move(rec);
            return true;
        }
        // parseLine queued decoded signals or skipped a filtered line.
    }
}

// Returns true when `out` holds the record to emit; false when the line was
// filtered out or expanded into pending_ (decoded signals).
bool CandumpLogAdapter::parseLine(const std::string& line, SourceRecord& out) {
    out = SourceRecord{};
    out.location = settings_.path + ":" + std::to_string(lineNo_);
    out.event.sourceId = settings_.id;
    out.event.sequence = seq_++;
    auto fail = [&](const std::string& why) {
        out.ok = false;
        out.error = why;
        return true;
    };

    std::istringstream ls(line);
    std::string tsTok, iface, frameTok;
    if (!(ls >> tsTok >> iface >> frameTok)) return fail("expected '(timestamp) interface ID#DATA'");
    if (tsTok.size() < 3 || tsTok.front() != '(' || tsTok.back() != ')') return fail("invalid timestamp token");
    auto t = parseDecimalTime(tsTok.substr(1, tsTok.size() - 2), settings_.timestamp.unitScale);
    if (!t) return fail("invalid timestamp");
    if (!channelFilter_.empty() && iface != channelFilter_) {
        --seq_;
        return false;
    }

    std::size_t hash = frameTok.find('#');
    if (hash == std::string::npos || hash == 0) return fail("missing '#' separator");
    std::string idStr = frameTok.substr(0, hash);
    CanFrame f;
    char* end = nullptr;
    unsigned long idv = std::strtoul(idStr.c_str(), &end, 16);
    if (*end != '\0') return fail("invalid CAN identifier");
    f.extended = idStr.size() > 3;
    if ((!f.extended && idv > 0x7FF) || idv > 0x1FFFFFFF) return fail("CAN identifier out of range");
    f.id = static_cast<std::uint32_t>(idv);

    std::string data;
    if (frameTok.size() > hash + 1 && frameTok[hash + 1] == '#') {
        f.fd = true;
        if (frameTok.size() < hash + 3) return fail("missing CAN FD flags");
        char flag = frameTok[hash + 2];
        unsigned flags = static_cast<unsigned>(std::isdigit(static_cast<unsigned char>(flag))
                                                   ? flag - '0'
                                                   : std::toupper(static_cast<unsigned char>(flag)) - 'A' + 10);
        f.bitrateSwitch = (flags & 0x1u) != 0;
        data = frameTok.substr(hash + 3);
    } else {
        data = frameTok.substr(hash + 1);
        if (!data.empty() && (data[0] == 'R' || data[0] == 'r')) return fail("remote frames are not replayed");
    }
    data.erase(std::remove(data.begin(), data.end(), '.'), data.end());
    if (data.size() % 2 != 0) return fail("odd number of payload hex digits");
    std::size_t n = data.size() / 2;
    if (n > (f.fd ? CanFrame::kMaxFdLen : CanFrame::kMaxClassicLen) || (f.fd && !CanFrame::isValidFdLength(n)))
        return fail("invalid payload length " + std::to_string(n));
    for (std::size_t i = 0; i < n; ++i) {
        char hx[3] = {data[2 * i], data[2 * i + 1], 0};
        char* e2 = nullptr;
        unsigned long byte = std::strtoul(hx, &e2, 16);
        if (*e2 != '\0') return fail("invalid payload hex");
        f.data[i] = static_cast<std::uint8_t>(byte);
    }
    f.len = static_cast<std::uint8_t>(n);

    SignalEvent& ev = out.event;
    ev.sourceTime = *t + settings_.timestamp.offsetNs;
    ev.frameId = f.id;
    ev.extended = f.extended;
    const DbcMessage* msg = dbc_ ? dbc_->findById(f.id, f.extended) : nullptr;
    if (msg) ev.messageName = msg->name;

    if (!decodeWithDbc_) {
        ev.kind = SignalEvent::Kind::RawFrame;
        ev.rawFrame = f;
        return true;
    }
    if (!msg) return fail("frame identifier not found in DBC (decode_with_dbc)");
    if (f.len < msg->length) return fail("frame shorter than DBC message length");
    auto values = DbcDatabase::decode(*msg, f.data.data(), f.len);
    const std::string key = "frame:" + std::to_string(ev.sequence);
    for (const auto& kv : values) {
        SourceRecord r;
        r.location = out.location;
        r.event = ev;
        r.event.kind = SignalEvent::Kind::Signal;
        r.event.signalName = kv.first;
        r.event.value = kv.second;
        r.event.eventKey = key;
        pending_.push_back(std::move(r));
    }
    return false;
}

// =========================================================== live CAN stream
namespace {
bool parseIdValue(const json::Value& v, std::uint32_t& id) { return parseFrameId(v, id); }
}  // namespace

void LiveCanAdapter::Inbox::deliver(const CanFrame& f, TimeNs wall, TimeNs steady) {
    if (!enabled) return;
    if (!ids.empty() && !ids.count(f.id)) return;
    if (!queue.tryPush(Frame{f, wall, steady})) ++overflow;
}

LiveCanAdapter::LiveCanAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc)
    : settings_(std::move(settings)), dbc_(std::move(dbc)) {
    const auto& o = settings_.options;
    binding_ = optString(o, "binding", "socketcan");
    channel_ = optString(o, "channel", "");
    decodeWithDbc_ = optBool(o, "decode_with_dbc", false);
    rejectUnknown_ = optString(o, "unknown_frames", "reject") == "reject";
    std::size_t cap = 65536;
    if (const json::Value* v = o.find("queue_capacity"); v && v->isNumber()) cap = static_cast<std::size_t>(v->asNumber());
    if (const json::Value* v = o.find("idle_timeout_s"); v && v->isNumber())
        idleTimeoutNs_ = static_cast<TimeNs>(v->asNumber() * 1e9);
    inbox_ = std::make_shared<Inbox>(cap);
    if (const json::Value* v = o.find("ids"); v && v->isArray())
        for (const auto& e : v->asArray()) {
            std::uint32_t id;
            if (parseFrameId(e, id)) inbox_->ids.insert(id);
        }
}

LiveCanAdapter::~LiveCanAdapter() { close(); }

void LiveCanAdapter::open() {
    if (channel_.empty()) throw SourceError("can_live source '" + settings_.id + "' needs options.channel");
    if (decodeWithDbc_ && !dbc_) throw SourceError("decode_with_dbc requires a loaded DBC");
    if (binding_ == "loopback") {
        bus_ = LoopbackBus::channel(channel_);
        std::shared_ptr<Inbox> inbox = inbox_;
        token_ = bus_->subscribe([inbox](const CanFrame& f) { inbox->deliver(f, wallNow(), steadyNow()); });
    } else {
#if defined(__linux__)
        reader_ = startSocketCanReader(channel_, inbox_);
#else
        throw SourceError("socketcan live sources are only available on Linux");
#endif
    }
}

void LiveCanAdapter::close() {
    if (inbox_) inbox_->enabled = false;
    if (bus_ && token_) bus_->unsubscribe(token_);
    token_ = 0;
    bus_.reset();
    reader_.reset();  // stops and joins the SocketCAN reader
}

void LiveCanAdapter::toRecords(const Frame& lf) {
    const CanFrame& f = lf.frame;
    SourceRecord rec;
    rec.location = binding_ + ":" + channel_ + " #" + std::to_string(seq_);
    SignalEvent& ev = rec.event;
    ev.sourceId = settings_.id;
    ev.sequence = seq_++;
    ev.sourceTime = lf.wallNs + settings_.timestamp.offsetNs;
    ev.receivedSteadyNs = lf.steadyNs;
    ev.frameId = f.id;
    ev.extended = f.extended;
    const DbcMessage* msg = dbc_ ? dbc_->findById(f.id, f.extended) : nullptr;
    if (msg) ev.messageName = msg->name;
    if (!decodeWithDbc_) {
        ev.kind = SignalEvent::Kind::RawFrame;
        ev.rawFrame = f;
        pending_.push_back(std::move(rec));
        return;
    }
    if (!msg) {
        if (!rejectUnknown_) return;
        rec.ok = false;
        rec.error = "frame identifier " + f.toCandump().substr(0, f.toCandump().find('#')) +
                    " not found in DBC (decode_with_dbc)";
        pending_.push_back(std::move(rec));
        return;
    }
    if (f.len < msg->length) {
        rec.ok = false;
        rec.error = "frame shorter than DBC message length";
        pending_.push_back(std::move(rec));
        return;
    }
    const std::string key = "frame:" + std::to_string(ev.sequence);
    for (const auto& kv : DbcDatabase::decode(*msg, f.data.data(), f.len)) {
        SourceRecord r;
        r.location = rec.location;
        r.event = ev;
        r.event.kind = SignalEvent::Kind::Signal;
        r.event.signalName = kv.first;
        r.event.value = kv.second;
        r.event.eventKey = key;
        pending_.push_back(std::move(r));
    }
}

bool LiveCanAdapter::next(SourceRecord& out) {
    TimeNs lastActivity = steadyNow();
    while (true) {
        if (pendingPos_ < pending_.size()) {
            out = std::move(pending_[pendingPos_++]);
            if (pendingPos_ == pending_.size()) { pending_.clear(); pendingPos_ = 0; }
            return true;
        }
        const std::uint64_t ov = inbox_->overflow.load();
        if (ov > overflowReported_) {  // the replay could not keep up: report, never hide
            out = SourceRecord{};
            out.ok = false;
            out.event.sourceId = settings_.id;
            out.event.sequence = seq_++;
            out.location = binding_ + ":" + channel_;
            out.error = "live input queue full: " + std::to_string(ov - overflowReported_) + " frame(s) dropped";
            overflowReported_ = ov;
            return true;
        }
        if (interrupted_) return false;
        if (auto f = inbox_->queue.popFor(std::chrono::milliseconds(50))) {
            toRecords(*f);
            lastActivity = steadyNow();
            continue;
        }
        if (idleTimeoutNs_ > 0 && steadyNow() - lastActivity > idleTimeoutNs_) return false;  // stream went quiet
    }
}

// =========================================================== merger
SourceMerger::SourceMerger(std::vector<std::unique_ptr<ISourceAdapter>> sources, Alignment alignment,
                           std::vector<TimeNs> offsets)
    : sources_(std::move(sources)), alignment_(alignment), offsets_(std::move(offsets)) {
    offsets_.resize(sources_.size(), 0);
    head_.resize(sources_.size());
    hasHead_.assign(sources_.size(), false);
    aligned_.assign(sources_.size(), false);
    shift_.assign(sources_.size(), 0);
}

SourceMerger::~SourceMerger() {
    requestStop();
    for (auto& t : readers_)
        if (t.joinable()) t.join();
    for (auto& s : sources_) s->close();
}

void SourceMerger::requestStop() {
    stop_ = true;
    for (auto& s : sources_) s->interrupt();
    if (liveQueue_) liveQueue_->close();
}

void SourceMerger::open() {
    std::size_t live = 0;
    for (const auto& s : sources_) live += s->live() ? 1 : 0;
    if (live && live != sources_.size())
        throw SourceError("live stream sources cannot be merged with file sources in one session");
    for (auto& s : sources_) s->open();
    if (!live) {
        for (std::size_t i = 0; i < sources_.size(); ++i) fill(i);
        return;
    }
    // Live mode: one reader per stream, merged in arrival order, no read-ahead.
    liveMode_ = true;
    liveQueue_ = std::make_unique<BlockingQueue<SourceRecord>>(65536);
    readersRunning_ = sources_.size();
    for (auto& src : sources_) {
        ISourceAdapter* a = src.get();
        readers_.emplace_back([this, a] {
            SourceRecord r;
            while (!stop_ && a->next(r))
                if (!liveQueue_->push(std::move(r))) break;
            if (--readersRunning_ == 0) liveQueue_->finish();
        });
    }
}

bool SourceMerger::fill(std::size_t i) {
    hasHead_[i] = false;
    SourceRecord r;
    while (sources_[i]->next(r)) {
        if (!r.ok) {
            r.event.mergeOrder = order_++;
            errors_.push_back(std::move(r));
            continue;
        }
        if (!aligned_[i]) {
            aligned_[i] = true;
            shift_[i] = alignment_ == Alignment::StartAligned ? offsets_[i] - r.event.sourceTime : 0;
        }
        r.event.replayTime = r.event.sourceTime + shift_[i];
        head_[i] = std::move(r);
        hasHead_[i] = true;
        return true;
    }
    return false;
}

bool SourceMerger::next(SourceRecord& out) {
    if (liveMode_) {
        while (true) {
            if (stop_) return false;
            if (auto r = liveQueue_->popFor(std::chrono::milliseconds(100))) {
                out = std::move(*r);
                out.event.mergeOrder = order_++;
                out.event.replayTime = out.event.sourceTime;  // live timeline = arrival
                return true;
            }
            if (readersRunning_ == 0 && liveQueue_->size() == 0) return false;  // every stream ended
        }
    }
    if (errorPos_ < errors_.size()) {
        out = std::move(errors_[errorPos_++]);
        if (errorPos_ == errors_.size()) { errors_.clear(); errorPos_ = 0; }
        return true;
    }
    std::size_t best = sources_.size();
    for (std::size_t i = 0; i < sources_.size(); ++i) {
        if (!hasHead_[i]) continue;
        if (best == sources_.size() || head_[i].event.replayTime < head_[best].event.replayTime) best = i;
    }
    if (best == sources_.size()) return false;
    out = std::move(head_[best]);
    out.event.mergeOrder = order_++;
    fill(best);
    return true;
}

}  // namespace vsecsim::replay
