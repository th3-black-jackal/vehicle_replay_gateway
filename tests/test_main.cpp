// Self-contained test suite for the CAN signal replay component (no external
// test framework, so it builds offline on Linux and Windows).
// Test names carry the requirement IDs they verify.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/Dbc.hpp"
#include "vsecsim/replay/DbcSignalToCanFrameEncoder.hpp"
#include "vsecsim/replay/Json.hpp"
#include "vsecsim/replay/SignalNormalizerAndGrouper.hpp"
#include "vsecsim/replay/SignalReplay.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

using namespace vsecsim::replay;
namespace fs = std::filesystem;

// ------------------------------------------------------------------ framework
namespace {
struct TestCase {
    const char* name;
    std::function<void()> fn;
};
std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}
struct Registrar {
    Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};
struct Failure {
    std::string msg;
};
int g_checks = 0;
}  // namespace

#define TEST(name)                                         \
    static void name();                                    \
    static Registrar reg_##name(#name, name);              \
    static void name()

#define CHECK(cond)                                                                                  \
    do {                                                                                             \
        ++g_checks;                                                                                  \
        if (!(cond)) throw Failure{std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #cond}; \
    } while (0)

#define CHECK_EQ(a, b)                                                                               \
    do {                                                                                             \
        ++g_checks;                                                                                  \
        auto va_ = (a);                                                                              \
        auto vb_ = (b);                                                                              \
        if (!(va_ == vb_)) {                                                                         \
            std::ostringstream os_;                                                                  \
            os_ << __FILE__ << ":" << __LINE__ << ": " #a " == " #b " (" << va_ << " vs " << vb_ << ")"; \
            throw Failure{os_.str()};                                                                \
        }                                                                                            \
    } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

// ------------------------------------------------------------------ helpers
namespace {

const std::string kExamples = VSECSIM_EXAMPLES_DIR;

fs::path tmpDir() {
    static fs::path d = [] {
        fs::path p = fs::temp_directory_path() / ("vsecsim_replay_tests_" + std::to_string(std::rand()));
        fs::create_directories(p);
        return p;
    }();
    return d;
}

std::string writeTmp(const std::string& name, const std::string& content) {
    fs::path p = tmpDir() / name;
    std::ofstream(p, std::ios::binary) << content;
    return p.string();
}

std::string hex(const CanFrame& f) {
    std::string s;
    char b[4];
    for (std::size_t i = 0; i < f.len; ++i) {
        std::snprintf(b, sizeof b, "%02X", f.data[i]);
        s += b;
    }
    return s;
}

// A valid configuration as a JSON value; tests mutate it before parsing.
json::Value baseConfig(const std::string& wasaPath) {
    return json::parse(R"({
      "config_version": "test-1",
      "session_name": "unit",
      "sources": [ { "id": "wasa", "format": "wasa_json", "path": ")" + wasaPath + R"(" } ],
      "dbc": { "path": ")" + kExamples + R"(/vehicle_sample.dbc" },
      "grouping": { "mode": "timestamp_window", "window_ms": 0, "incomplete_policy": "reject" },
      "replay": { "rate": 1.0, "min_rate": 0.1, "max_rate": 1000.0, "alignment": "start_aligned" },
      "timing": { "max_deviation_ms": 50, "action": "report" },
      "output": { "interface": "loopback", "channel": "test_bus", "bitrate": 500000, "mode": "can" },
      "transmit_failure": { "send_timeout_ms": 20, "max_retries": 0, "on_exhausted": "continue" }
    })");
}

std::shared_ptr<const ResolvedReplayConfig> mustParse(const json::Value& cfg) {
    ConfigurationParserValidator p;
    ConfigResult r = p.parse(json::serialize(cfg), "");
    if (!r.ok()) throw Failure{"config unexpectedly invalid:\n" + r.describeIssues()};
    return r.config;
}

bool hasIssue(const ConfigResult& r, const std::string& field) {
    for (const auto& i : r.issues)
        if (i.field == field) return true;
    return false;
}

std::string wasaRec(const std::string& ts, const char* msg, const char* sig, double v, const char* extra = "") {
    std::ostringstream os;
    os << R"({"timestamp": )" << ts << R"(, "message": ")" << msg << R"(", "signal": ")" << sig
       << R"(", "value": )" << v << extra << "}";
    return os.str();
}

// SPEED message at time ts (all three required signals).
std::string speedRecs(const std::string& ts, double speed) {
    return wasaRec(ts, "SPEED", "ENCODER", 1) + "\n" + wasaRec(ts, "SPEED", "SPEED", speed) + "\n" +
           wasaRec(ts, "SPEED", "CHECKSUM", 2) + "\n";
}

// Test transport: records frames, optional scripted failures and delay.
class FakeTransport : public ICanTransport {
public:
    struct Shared {
        std::mutex mu;
        std::vector<CanFrame> frames;
        std::vector<std::chrono::steady_clock::time_point> times;
        int failFirstN = 0;     // fail the first N send attempts
        bool alwaysFail = false;
        SendStatus failStatus = SendStatus::Error;
        std::chrono::milliseconds delay{0};
        int attempts = 0;
    };
    explicit FakeTransport(std::shared_ptr<Shared> s) : s_(std::move(s)) {}
    std::string name() const override { return "fake"; }
    void open(const OutputSettings&) override {}
    void close() override {}
    SendResult send(const CanFrame& f, std::chrono::nanoseconds) override {
        std::chrono::milliseconds delay;
        {
            std::lock_guard<std::mutex> lk(s_->mu);
            ++s_->attempts;
            if (s_->alwaysFail || s_->failFirstN > 0) {
                if (s_->failFirstN > 0) --s_->failFirstN;
                return {s_->failStatus, "scripted failure"};
            }
            delay = s_->delay;
        }
        if (delay.count()) std::this_thread::sleep_for(delay);
        std::lock_guard<std::mutex> lk(s_->mu);
        s_->frames.push_back(f);
        s_->times.push_back(std::chrono::steady_clock::now());
        return {};
    }

private:
    std::shared_ptr<Shared> s_;
};

void runToEnd(SignalReplay& r, std::chrono::seconds limit = std::chrono::seconds(30)) {
    r.start();
    if (!r.wait(std::chrono::duration_cast<std::chrono::milliseconds>(limit))) {
        r.stop();
        r.wait();
        throw Failure{"replay did not finish in time"};
    }
}

}  // namespace

// ================================================================== JSON
TEST(json_parse_serialize_roundtrip) {
    auto v = json::parse(R"({"a":[1,2.5,-3e2,true,null,"xé\n"],"b":{"c":"d"},"t":1780480412.007036})");
    CHECK(v.isObject());
    CHECK_EQ(v.find("a")->asArray().size(), std::size_t(6));
    CHECK_EQ(v.find("t")->numberText(), std::string("1780480412.007036"));  // lexical form kept
    CHECK_EQ(v.find("a")->asArray()[5].asString(), std::string("x\xC3\xA9\n"));
    auto again = json::parse(json::serialize(v, 2));
    CHECK_EQ(json::serialize(again), json::serialize(v));
}

TEST(json_reports_error_position) {
    try {
        json::parse("{\n  \"a\": [1, 2,,]\n}");
        CHECK(false);
    } catch (const json::ParseError& e) {
        CHECK_EQ(e.line(), std::size_t(2));
    }
}

TEST(timestamp_parsing_is_exact) {
    CHECK_EQ(*parseDecimalTime("1780480412.007036", kNsPerSec), TimeNs(1780480412007036000LL));
    CHECK_EQ(*parseDecimalTime("12.5", kNsPerMs), TimeNs(12500000));
    CHECK_EQ(*parseDecimalTime("-0.000001", kNsPerSec), TimeNs(-1000));
    CHECK(!parseDecimalTime("12a", kNsPerSec));
    CHECK_EQ(formatSeconds(1780480412007036000LL), std::string("1780480412.007036"));
}

// ================================================================== DBC (CAN-RA-SYS-04/05, SR-SW-04)
TEST(dbc_loads_sample_database) {
    auto db = DbcDatabase::loadFile(kExamples + "/vehicle_sample.dbc");
    CHECK_EQ(db->messages().size(), std::size_t(7));
    const DbcMessage* ext = db->findByName("EXT_STATUS");
    CHECK(ext && ext->extended && ext->id == 0x200);
    CHECK(db->findById(0x200, true) == ext);
    CHECK(db->findById(0x200, false) == nullptr);
    const DbcMessage* fd = db->findByName("FD_SENSOR_ARRAY");
    CHECK(fd && fd->length == 16);
    CHECK(fd->findSignal("ACCEL_X")->valueType == DbcSignal::ValueType::Float32);
}

TEST(dbc_encode_motorola_known_bytes) {
    auto db = DbcDatabase::loadFile(kExamples + "/vehicle_sample.dbc");
    const DbcMessage* m = db->findByName("SPEED");
    std::uint8_t p[8];
    std::vector<EncodeError> errs;
    CHECK(DbcDatabase::encode(*m, {{"ENCODER", 0xAB}, {"SPEED", 50.0}, {"CHECKSUM", 0x5C}}, p, 8, errs));
    // SPEED raw = 5000 = 0x1388, Motorola starting at bit 47 -> bytes 5,6 big-endian.
    const std::uint8_t expect[8] = {0, 0, 0, 0, 0xAB, 0x13, 0x88, 0x5C};
    CHECK(std::memcmp(p, expect, 8) == 0);
    auto dec = DbcDatabase::decode(*m, p, 8);
    CHECK_NEAR(dec["SPEED"], 50.0, 1e-9);
    CHECK_NEAR(dec["CHECKSUM"], 0x5C, 1e-9);
}

TEST(dbc_encode_intel_signed_and_roundtrip) {
    auto db = DbcDatabase::loadFile(kExamples + "/vehicle_sample.dbc");
    const DbcMessage* m = db->findByName("BMC_MagneticField");
    std::uint8_t p[8];
    std::vector<EncodeError> errs;
    CHECK(DbcDatabase::encode(*m, {{"MagneticField_X", 12.3}, {"MagneticField_Y", -4.5}, {"MagneticField_Z", 40.1}},
                              p, 8, errs));
    // X raw 123 = 0x007B LE, Y raw -45 = 0xFFD3 LE, Z raw 401 = 0x0191 LE.
    const std::uint8_t expect[8] = {0x7B, 0x00, 0xD3, 0xFF, 0x91, 0x01, 0, 0};
    CHECK(std::memcmp(p, expect, 8) == 0);
    auto dec = DbcDatabase::decode(*m, p, 8);
    CHECK_NEAR(dec["MagneticField_Y"], -4.5, 1e-9);

    const DbcMessage* st = db->findByName("STEER_ANGLE_SENSOR");
    CHECK(DbcDatabase::encode(*st, {{"STEER_ANGLE", -300.0}, {"STEER_FRACTION", -0.3}, {"STEER_RATE", -17}}, p, 8, errs));
    auto d2 = DbcDatabase::decode(*st, p, 8);
    CHECK_NEAR(d2["STEER_ANGLE"], -300.0, 1e-9);
    CHECK_NEAR(d2["STEER_FRACTION"], -0.3, 1e-9);
    CHECK_NEAR(d2["STEER_RATE"], -17.0, 1e-9);
}

TEST(dbc_strict_encoding_rejects_bad_input) {
    auto db = DbcDatabase::loadFile(kExamples + "/vehicle_sample.dbc");
    const DbcMessage* m = db->findByName("SPEED");
    std::uint8_t p[8];
    std::vector<EncodeError> errs;
    CHECK(!DbcDatabase::encode(*m, {{"ENCODER", 1}, {"SPEED", 50}}, p, 8, errs));  // missing CHECKSUM
    CHECK(errs.size() == 1 && errs[0].signal == "CHECKSUM");
    CHECK(!DbcDatabase::encode(*m, {{"ENCODER", 1}, {"SPEED", 300}, {"CHECKSUM", 1}}, p, 8, errs));  // > 250
    CHECK(!DbcDatabase::encode(*m, {{"ENCODER", 1}, {"SPEED", 1}, {"CHECKSUM", 1}, {"BOGUS", 0}}, p, 8, errs));
    CHECK(!DbcDatabase::checkValue(*m->findSignal("ENCODER"), 256).empty());
    CHECK(!DbcDatabase::checkValue(*m->findSignal("ENCODER"), NAN).empty());
}

TEST(dbc_multiplexed_message) {
    auto db = DbcDatabase::loadFile(kExamples + "/vehicle_sample.dbc");
    const DbcMessage* m = db->findByName("DIAG_MUX");
    std::uint8_t p[8];
    std::vector<EncodeError> errs;
    CHECK(DbcDatabase::encode(*m, {{"PAGE", 1}, {"VOLTAGE", 12.6}}, p, 8, errs));
    CHECK_EQ(int(p[0]), 1);
    CHECK_EQ(int(p[1] | (p[2] << 8)), 12600);
    CHECK(!DbcDatabase::encode(*m, {{"PAGE", 1}, {"TEMP", 20}}, p, 8, errs));  // TEMP is page 0
    auto d = DbcDatabase::decode(*m, p, 8);
    CHECK(d.count("VOLTAGE") && !d.count("TEMP"));
}

TEST(dbc_rejects_overlapping_or_oversized_signals) {
    bool threw = false;
    try {
        DbcDatabase::loadString("BO_ 1 M: 2 X\n SG_ A : 0|8@1+ (1,0) [0|0] \"\" X\n SG_ B : 4|8@1+ (1,0) [0|0] \"\" X\n");
    } catch (const DbcError&) { threw = true; }
    CHECK(threw);
    threw = false;
    try {
        DbcDatabase::loadString("BO_ 1 M: 1 X\n SG_ A : 4|8@1+ (1,0) [0|0] \"\" X\n");
    } catch (const DbcError&) { threw = true; }
    CHECK(threw);
}

// ================================================================== configuration (CFG-SW-*)
TEST(cfg_sw_01_02_valid_example_config_loads) {
    ConfigurationModule mod;
    ConfigResult r = mod.load(kExamples + "/replay_config.json");
    if (!r.ok()) std::cerr << r.describeIssues();
    CHECK(r.ok());
    CHECK(mod.snapshot() == r.config);
    CHECK_EQ(r.config->sources.size(), std::size_t(2));
    CHECK(r.config->snapshotId.rfind("cfg-", 0) == 0);
    CHECK(r.config->replay.gapPolicy == LongGapPolicy::Clamp);
}

TEST(cfg_sw_02_missing_fields_reported_with_field_names) {
    json::Value c = json::parse(R"({"config_version":"1","sources":[],"replay":{"rate":5,"min_rate":0.5,"max_rate":2}})");
    ConfigurationParserValidator p;
    ConfigResult r = p.parse(json::serialize(c), "");
    CHECK(!r.ok());
    for (const char* f : {"dbc", "grouping", "timing", "output", "transmit_failure", "sources", "replay.rate"})
        CHECK(hasIssue(r, f));
}

TEST(cfg_sw_02_unknown_and_mistyped_fields_rejected) {
    std::string wasa = writeTmp("w0.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    c.find("replay");
    json::Value& rep = const_cast<json::Value&>(*c.find("replay"));
    rep.set("rate", "fast");
    c.set("valida_configuration", true);
    ConfigurationParserValidator p;
    ConfigResult r = p.parse(json::serialize(c), "");
    CHECK(!r.ok());
    CHECK(hasIssue(r, "replay.rate"));
    CHECK(hasIssue(r, "valida_configuration"));
}

TEST(cfg_sw_04_dbc_must_load) {
    std::string wasa = writeTmp("w1.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    const_cast<json::Value&>(*c.find("dbc")).set("path", (tmpDir() / "missing.dbc").string());
    ConfigurationParserValidator p;
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "dbc.path"));
    std::string bad = writeTmp("bad.dbc", "BO_ 1 M: 9 X\n");
    const_cast<json::Value&>(*c.find("dbc")).set("path", bad);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "dbc.path"));
}

TEST(cfg_sw_05_grouping_defaults_checked_against_dbc) {
    std::string wasa = writeTmp("w2.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    json::Value& g = const_cast<json::Value&>(*c.find("grouping"));
    g.set("incomplete_policy", "default_value");
    ConfigurationParserValidator p;
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "grouping.defaults"));  // policy without defaults
    json::Value defs = json::Value::object();
    defs.set("SPEED.NOPE", 1);
    defs.set("SPEED.SPEED", 9999);
    defs.set("SPEED.CHECKSUM", 0);
    g.set("defaults", defs);
    ConfigResult r = p.parse(json::serialize(c), "");
    CHECK(hasIssue(r, "grouping.defaults.SPEED.NOPE"));
    CHECK(hasIssue(r, "grouping.defaults.SPEED.SPEED"));
    CHECK(!hasIssue(r, "grouping.defaults.SPEED.CHECKSUM"));
}

TEST(cfg_sw_06_rate_outside_bounds_rejected) {
    std::string wasa = writeTmp("w3.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    ConfigurationParserValidator p;
    ConfigOverrides ov;
    ov.rate = 5000.0;
    CHECK(hasIssue(p.parse(json::serialize(c), "", ov), "replay.rate"));
    ov.rate = 0.05;
    CHECK(hasIssue(p.parse(json::serialize(c), "", ov), "replay.rate"));
    ov.rate = 2.0;
    auto r = p.parse(json::serialize(c), "", ov);
    CHECK(r.ok() && r.config->replay.rate == 2.0);
    json::Value& rep = const_cast<json::Value&>(*c.find("replay"));
    rep.set("min_rate", 10.0);
    rep.set("max_rate", 1.0);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "replay.min_rate"));
}

TEST(cfg_sw_07_timing_action_validated) {
    std::string wasa = writeTmp("w4.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    const_cast<json::Value&>(*c.find("timing")).set("action", "explode");
    ConfigurationParserValidator p;
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "timing.action"));
}

TEST(cfg_sw_08_interface_settings_validated) {
    std::string wasa = writeTmp("w5.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    json::Value& o = const_cast<json::Value&>(*c.find("output"));
    ConfigurationParserValidator p;
    o.set("bitrate", 123456);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.bitrate"));
    o.set("bitrate", 500000);
    o.set("interface", "carrier_pigeon");
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.interface"));
    o.set("interface", "loopback");
    o.set("mode", "can_fd");  // FD requires data_bitrate
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.data_bitrate"));
    o.set("data_bitrate", 250000);  // lower than arbitration bitrate
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.data_bitrate"));
    o.set("data_bitrate", 2000000);
    CHECK(p.parse(json::serialize(c), "").ok());
    // A transport without FD support rejects can_fd.
    TransportType classicOnly;
    classicOnly.description = "test";
    classicOnly.capabilities.canFd = false;
    classicOnly.create = [] { return std::unique_ptr<ICanTransport>(); };
    CanTransportRegistry::instance().registerTransport("test_classic_only", classicOnly);
    o.set("interface", "test_classic_only");
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.mode"));
#if defined(__linux__)
    // SRS NFR-9: physical SocketCAN interface needs explicit opt-in.
    o.set("interface", "socketcan");
    o.set("mode", "can");
    json::Value& oo = o;
    oo.asObject().erase(std::remove_if(oo.asObject().begin(), oo.asObject().end(),
                                       [](const auto& kv) { return kv.first == "data_bitrate"; }),
                        oo.asObject().end());
    o.set("channel", "can0");
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "output.channel"));
    o.set("allow_physical", true);
    CHECK(p.parse(json::serialize(c), "").ok());
#endif
}

TEST(cfg_sw_09_retry_settings_bounded) {
    std::string wasa = writeTmp("w6.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    json::Value& t = const_cast<json::Value&>(*c.find("transmit_failure"));
    ConfigurationParserValidator p;
    t.set("max_retries", -1);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "transmit_failure.max_retries"));
    t.set("max_retries", 3);  // retries need a retry delay
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "transmit_failure.retry_delay_ms"));
    t.set("retry_delay_ms", -5);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "transmit_failure.retry_delay_ms"));
    t.set("retry_delay_ms", 1);
    t.set("max_retries", 2.5);
    CHECK(hasIssue(p.parse(json::serialize(c), ""), "transmit_failure.max_retries"));
}

TEST(cfg_sw_10_snapshot_immutable_and_identified) {
    std::string wasa = writeTmp("w7.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    ConfigurationModule mod;
    CHECK(mod.loadFromString(json::serialize(c), "").ok());
    auto snap1 = mod.snapshot();
    CHECK(mod.loadFromString(json::serialize(c), "").ok());
    CHECK_EQ(mod.snapshot()->snapshotId, snap1->snapshotId);  // same content => same id
    SignalReplay session(mod);                                // session captures snap1-equivalent
    const_cast<json::Value&>(*c.find("replay")).set("rate", 3.0);
    CHECK(mod.loadFromString(json::serialize(c), "").ok());
    CHECK(mod.snapshot()->snapshotId != snap1->snapshotId);
    CHECK_EQ(session.config().replay.rate, 1.0);  // running session unaffected
    CHECK_EQ(session.config().snapshotId, snap1->snapshotId);
    // An invalid reload keeps the previous active snapshot.
    auto before = mod.snapshot();
    CHECK(!mod.loadFromString("{}", "").ok());
    CHECK(mod.snapshot() == before);
}

// ================================================================== source adapters (SYS-01/02/03, SR-SW-01)
TEST(sr_sw_01_wasa_adapter_accepts_all_layouts) {
    const std::string a = wasaRec("1780480412.007036", "SPEED", "SPEED", 28.18, R"(, "frame_id": "0xB4")");
    const std::string b = wasaRec("1780480412.007036", "SPEED", "CHECKSUM", 4, R"(, "frame_id": "0xB4")");
    for (const std::string& text : {"[" + a + "," + b + "]", a + "\n" + b + "\n", a + ",\n" + b}) {
        SourceSettings s;
        s.id = "w";
        WasaJsonAdapter ad(s, std::make_unique<std::istringstream>(text));
        ad.open();
        SourceRecord r;
        CHECK(ad.next(r) && r.ok);
        CHECK_EQ(r.event.sourceTime, TimeNs(1780480412007036000LL));
        CHECK(r.event.frameId && *r.event.frameId == 0xB4);
        CHECK_EQ(r.event.messageName, std::string("SPEED"));
        CHECK_EQ(r.event.signalName, std::string("SPEED"));
        CHECK_NEAR(*r.event.value, 28.18, 1e-12);
        CHECK(ad.next(r) && r.ok && r.event.sequence == 1);
        CHECK(!ad.next(r));
    }
}

TEST(sr_sw_01_wasa_adapter_reports_malformed_records_and_continues) {
    std::string text = "{\"timestamp\": 1, \"signal\": \"A\", \"value\": 1}\n{\"timestamp\": oops}\n"
                       "{\"signal\": \"A\", \"value\": 1}\n{\"timestamp\": 2, \"signal\": \"A\", \"value\": \"x\"}\n"
                       "{\"timestamp\": 3, \"signal\": \"B\", \"value\": 2}\n";
    SourceSettings s;
    s.id = "w";
    WasaJsonAdapter ad(s, std::make_unique<std::istringstream>(text));
    ad.open();
    std::vector<bool> ok;
    SourceRecord r;
    while (ad.next(r)) ok.push_back(r.ok);
    CHECK_EQ(ok.size(), std::size_t(5));
    CHECK(ok[0] && !ok[1] && !ok[2] && !ok[3] && ok[4]);
}

TEST(sr_sw_01_candump_adapter_parses_classic_fd_extended) {
    std::string text =
        "(1436509052.249713) vcan0 044#2A366C2BBA\n"
        "# comment\n"
        "(1436509052.250000) vcan1 123#11\n"
        "(1436509052.300000) vcan0 00000200#0102\n"
        "(1436509052.400000) vcan0 123##1" + std::string(24, 'A') + "\n"
        "(1436509052.500000) vcan0 123#R\n";
    SourceSettings s;
    s.id = "c";
    s.options = json::parse(R"({"channel":"vcan0"})");
    CandumpLogAdapter ad(s, nullptr, std::make_unique<std::istringstream>(text));
    ad.open();
    SourceRecord r;
    CHECK(ad.next(r) && r.ok);
    CHECK(r.event.kind == SignalEvent::Kind::RawFrame);
    CHECK_EQ(r.event.rawFrame->id, 0x44u);
    CHECK_EQ(hex(*r.event.rawFrame), std::string("2A366C2BBA"));
    CHECK(ad.next(r) && r.ok && r.event.rawFrame->extended && r.event.rawFrame->id == 0x200);  // vcan1 filtered
    CHECK(ad.next(r) && r.ok && r.event.rawFrame->fd && r.event.rawFrame->len == 12 &&
          r.event.rawFrame->bitrateSwitch);
    CHECK(ad.next(r) && !r.ok);  // remote frame rejected
    CHECK(!ad.next(r));
}

TEST(sys_01_new_source_format_plugs_in_without_core_changes) {
    // A trivial "csv" adapter registered at run time feeds the unchanged pipeline.
    class CsvAdapter : public ISourceAdapter {
    public:
        explicit CsvAdapter(SourceSettings s) : s_(std::move(s)) {}
        const std::string& sourceId() const override { return s_.id; }
        void open() override { in_.open(s_.path); }
        bool next(SourceRecord& out) override {
            std::string line;
            if (!std::getline(in_, line)) return false;
            std::istringstream ls(line);
            std::string ts, msg, sig, val;
            std::getline(ls, ts, ',');
            std::getline(ls, msg, ',');
            std::getline(ls, sig, ',');
            std::getline(ls, val, ',');
            out = SourceRecord{};
            out.event.sourceId = s_.id;
            out.event.sequence = seq_++;
            out.event.sourceTime = *parseDecimalTime(ts, kNsPerSec);
            out.event.messageName = msg;
            out.event.signalName = sig;
            out.event.value = std::stod(val);
            return true;
        }

    private:
        SourceSettings s_;
        std::ifstream in_;
        std::uint64_t seq_ = 0;
    };
    SourceFormat f;
    f.description = "test csv";
    f.create = [](const SourceSettings& s, std::shared_ptr<const DbcDatabase>) {
        return std::unique_ptr<ISourceAdapter>(new CsvAdapter(s));
    };
    SourceAdapterRegistry::instance().registerFormat("test_csv", f);
    std::string csv = writeTmp("s.csv", "0.0,SPEED,ENCODER,1\n0.0,SPEED,SPEED,12.5\n0.0,SPEED,CHECKSUM,3\n");
    json::Value c = baseConfig(csv);
    json::Value& src = const_cast<json::Value&>(c.find("sources")->asArray()[0]);
    src.set("format", "test_csv");
    auto shared = std::make_shared<FakeTransport::Shared>();
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    runToEnd(r);
    CHECK_EQ(shared->frames.size(), std::size_t(1));
    CHECK_EQ(hex(shared->frames[0]), std::string("000000000104E203"));  // SPEED 12.5 -> 1250 = 0x04E2
}

// ================================================================== grouping (SR-SW-02/03, CFG-03/04)
namespace {
struct GroupHarness {
    std::shared_ptr<const ResolvedReplayConfig> cfg;
    SessionCounters counters;
    IssueLog issues{100};
    std::unique_ptr<SignalNormalizerAndGrouper> g;
    std::vector<SignalGroup> out;
    std::uint64_t order = 0;
    explicit GroupHarness(std::shared_ptr<const ResolvedReplayConfig> c) : cfg(std::move(c)) {
        g = std::make_unique<SignalNormalizerAndGrouper>(cfg, counters, issues);
    }
    void sig(const std::string& src, TimeNs t, const std::string& msg, const std::string& s, double v,
             std::optional<std::string> key = std::nullopt) {
        SourceRecord r;
        r.event.sourceId = src;
        r.event.sourceTime = r.event.replayTime = t;
        r.event.mergeOrder = order++;
        r.event.messageName = msg;
        r.event.signalName = s;
        r.event.value = v;
        r.event.eventKey = key;
        g->push(r, out);
    }
};
std::shared_ptr<const ResolvedReplayConfig> groupingCfg(const std::string& policy, double windowMs = 0,
                                                        const char* defaultsJson = nullptr, bool eventKey = false) {
    std::string wasa = writeTmp("wg.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    json::Value& g = const_cast<json::Value&>(*c.find("grouping"));
    g.set("incomplete_policy", policy);
    if (eventKey) {
        g.set("mode", "event_key");
        g.asObject().erase(g.asObject().begin() + 1);  // drop window_ms
    } else {
        g.set("window_ms", windowMs);
    }
    if (defaultsJson) g.set("defaults", json::parse(defaultsJson));
    return mustParse(c);
}
}  // namespace

TEST(sr_sw_03_groups_signals_sharing_timestamp) {
    GroupHarness h(groupingCfg("reject"));
    h.sig("a", 100, "SPEED", "ENCODER", 1);
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_ANGLE", 3);
    h.sig("a", 100, "SPEED", "SPEED", 10);
    CHECK(h.out.empty());
    h.sig("a", 100, "SPEED", "CHECKSUM", 2);  // completes SPEED; it started before STEER -> released
    CHECK_EQ(h.out.size(), std::size_t(1));
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_FRACTION", 0);
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_RATE", 1);
    CHECK_EQ(h.out.size(), std::size_t(2));
    CHECK_EQ(h.out[0].message->name, std::string("SPEED"));  // order of first event preserved
    CHECK_EQ(h.out[1].message->name, std::string("STEER_ANGLE_SENSOR"));
    CHECK_EQ(h.out[0].values.size(), std::size_t(3));
    CHECK_EQ(h.counters.groupsFormed.load(), 2u);
}

TEST(sr_sw_05_groups_released_in_start_order) {
    // A later-starting group that completes first is held until the earlier one closes.
    GroupHarness h(groupingCfg("reject"));
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_ANGLE", 3);
    h.sig("a", 100, "SPEED", "ENCODER", 1);
    h.sig("a", 100, "SPEED", "SPEED", 10);
    h.sig("a", 100, "SPEED", "CHECKSUM", 2);
    CHECK(h.out.empty());  // SPEED complete but STEER (earlier) still open
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_FRACTION", 0);
    h.sig("a", 100, "STEER_ANGLE_SENSOR", "STEER_RATE", 1);
    CHECK_EQ(h.out.size(), std::size_t(2));
    CHECK_EQ(h.out[0].message->name, std::string("STEER_ANGLE_SENSOR"));
}

TEST(sr_sw_03_timestamp_window_groups_nearby_events) {
    GroupHarness h(groupingCfg("reject", 2.0));
    h.sig("a", 0, "SPEED", "ENCODER", 1);
    h.sig("a", 1 * kNsPerMs, "SPEED", "SPEED", 10);
    h.sig("a", 2 * kNsPerMs, "SPEED", "CHECKSUM", 2);
    CHECK_EQ(h.out.size(), std::size_t(1));
    h.sig("a", 10 * kNsPerMs, "SPEED", "ENCODER", 1);
    h.sig("a", 13 * kNsPerMs, "SPEED", "SPEED", 10);  // outside 2 ms window -> first group incomplete
    h.g->flush(h.out);
    CHECK_EQ(h.counters.groupsRejected.load(), 2u);
}

TEST(cfg_04_incomplete_group_rejected_not_invented) {
    GroupHarness h(groupingCfg("reject"));
    h.sig("a", 0, "SPEED", "ENCODER", 1);
    h.sig("a", 0, "SPEED", "SPEED", 10);
    h.sig("a", 5, "SPEED", "ENCODER", 1);  // next timestamp closes the incomplete group
    h.g->flush(h.out);
    CHECK(h.out.empty());
    CHECK_EQ(h.counters.groupsRejected.load(), 2u);
    CHECK(h.issues.entries()[0].reason.find("missing CHECKSUM") != std::string::npos);
}

TEST(cfg_04_default_value_policy_uses_explicit_defaults_only) {
    GroupHarness h(groupingCfg("default_value", 0, R"({"SPEED.CHECKSUM": 0})"));
    h.sig("a", 0, "SPEED", "ENCODER", 1);
    h.sig("a", 0, "SPEED", "SPEED", 10);
    h.sig("a", 5, "SPEED", "ENCODER", 1);  // missing SPEED + CHECKSUM: no default for SPEED
    h.g->flush(h.out);
    CHECK_EQ(h.out.size(), std::size_t(1));
    CHECK_EQ(h.out[0].filledByPolicy.size(), std::size_t(1));
    CHECK_EQ(h.out[0].values.at("CHECKSUM"), 0.0);
    CHECK_EQ(h.counters.groupsRejected.load(), 1u);
}

TEST(cfg_04_last_known_policy) {
    GroupHarness h(groupingCfg("last_known"));
    h.sig("a", 0, "SPEED", "ENCODER", 1);
    h.sig("a", 0, "SPEED", "SPEED", 10);
    h.sig("a", 0, "SPEED", "CHECKSUM", 7);
    h.sig("a", 5, "SPEED", "SPEED", 11);  // only SPEED: ENCODER/CHECKSUM from last known
    h.sig("b", 9, "SPEED", "SPEED", 12);  // other source has no history -> rejected
    h.g->flush(h.out);
    CHECK_EQ(h.out.size(), std::size_t(2));
    CHECK_EQ(h.out[1].values.at("CHECKSUM"), 7.0);
    CHECK_EQ(h.out[1].values.at("SPEED"), 11.0);
    CHECK_EQ(h.counters.groupsRejected.load(), 1u);
}

TEST(cfg_03_event_key_grouping) {
    GroupHarness h(groupingCfg("reject", 0, nullptr, true));
    h.sig("a", 0, "SPEED", "ENCODER", 1, std::string("e1"));
    h.sig("a", 3, "SPEED", "SPEED", 10, std::string("e1"));  // different time, same key
    h.sig("a", 7, "SPEED", "CHECKSUM", 2, std::string("e1"));
    CHECK_EQ(h.out.size(), std::size_t(1));
    h.sig("a", 9, "SPEED", "ENCODER", 1);  // no key -> rejected record
    CHECK_EQ(h.counters.recordsRejected.load(), 1u);
}

TEST(sr_sw_02_validation_rejects_and_counts) {
    GroupHarness h(groupingCfg("reject"));
    h.sig("a", 0, "NOPE", "X", 1);
    h.sig("a", 0, "SPEED", "NOPE", 1);
    h.sig("a", 0, "SPEED", "SPEED", 1e6);
    SourceRecord r;
    r.event.sourceId = "a";
    r.event.messageName = "SPEED";
    r.event.signalName = "SPEED";  // value missing
    h.g->push(r, h.out);
    SourceRecord idMismatch;
    idMismatch.event.sourceId = "a";
    idMismatch.event.messageName = "SPEED";
    idMismatch.event.frameId = 0x25;
    idMismatch.event.signalName = "SPEED";
    idMismatch.event.value = 1;
    h.g->push(idMismatch, h.out);
    CHECK_EQ(h.counters.recordsReceived.load(), 5u);
    CHECK_EQ(h.counters.recordsRejected.load(), 5u);
    CHECK_EQ(h.counters.recordsAccepted.load(), 0u);
}

// ================================================================== encoder (SR-SW-04)
TEST(sr_sw_04_fd_and_extended_frames) {
    std::string wasa = writeTmp("wf.json", speedRecs("1.0", 10));
    json::Value c = baseConfig(wasa);
    SessionCounters counters;
    IssueLog issues;
    auto classic = mustParse(c);
    auto db = classic->dbc;
    SignalGroup g;
    g.message = db->findByName("FD_SENSOR_ARRAY");
    g.values = {{"RANGE_0", 1}, {"RANGE_1", 2}, {"ACCEL_X", -9.81}, {"ACCEL_Y", 0.5}};
    DbcSignalToCanFrameEncoder encClassic(classic, counters, issues);
    CHECK(!encClassic.encode(g));  // 16-byte message needs CAN FD
    CHECK_EQ(counters.encodeFailures.load(), 1u);

    json::Value& o = const_cast<json::Value&>(*c.find("output"));
    o.set("mode", "can_fd");
    o.set("data_bitrate", 2000000);
    o.set("bitrate_switch", true);
    auto fdCfg = mustParse(c);
    DbcSignalToCanFrameEncoder encFd(fdCfg, counters, issues);
    auto f = encFd.encode(g);
    CHECK(f && f->frame.fd && f->frame.bitrateSwitch && f->frame.len == 16);
    float ax;
    std::memcpy(&ax, f->frame.data.data() + 8, 4);
    CHECK_NEAR(ax, -9.81f, 1e-6);

    SignalGroup e;
    e.message = db->findByName("EXT_STATUS");
    e.values = {{"STATUS_CODE", 3}, {"UPTIME", 70000}};
    auto fe = encFd.encode(e);
    CHECK(fe && fe->frame.extended && fe->frame.id == 0x200 && !fe->frame.fd);  // auto: classic when <= 8 bytes
}

// ================================================================== end-to-end replay
TEST(sys_11_end_to_end_loopback_to_gateway_subscriber) {
    std::string wasa = writeTmp("e2e.json", speedRecs("10.000", 50) + speedRecs("10.010", 60) + speedRecs("10.020", 70));
    json::Value c = baseConfig(wasa);
    std::vector<CanFrame> got;
    std::mutex mu;
    auto bus = LoopbackBus::channel("test_bus");  // the simulated Gateway ECU side
    auto token = bus->subscribe([&](const CanFrame& f) {
        std::lock_guard<std::mutex> lk(mu);
        got.push_back(f);
    });
    SignalReplay r(mustParse(c));
    runToEnd(r);
    bus->unsubscribe(token);
    CHECK(r.state() == ReplayState::Completed);
    CHECK_EQ(got.size(), std::size_t(3));
    CHECK_EQ(hex(got[0]), std::string("0000000001138802"));
    CHECK_EQ(hex(got[2]), std::string("00000000011B5802"));
    const auto& k = r.counters();
    CHECK_EQ(k.recordsReceived.load(), 9u);
    CHECK_EQ(k.recordsAccepted.load(), 9u);
    CHECK_EQ(k.framesEncoded.load(), 3u);
    CHECK_EQ(k.framesTransmitted.load(), 3u);
    json::Value rep = r.report();
    CHECK_EQ(rep.find("configuration")->find("snapshot_id")->asString(), r.config().snapshotId);
    CHECK(rep.find("output")->find("virtual")->asBool());
}

TEST(sys_07_replay_timing_and_rate) {
    // 5 frames, 100 ms apart -> 400 ms at 1x, 100 ms at 4x.
    std::string data;
    for (int i = 0; i < 5; ++i) data += speedRecs("2." + std::to_string(i) + "00", 10 + i);
    std::string wasa = writeTmp("rate.json", data);
    for (double rate : {1.0, 4.0}) {
        json::Value c = baseConfig(wasa);
        const_cast<json::Value&>(*c.find("replay")).set("rate", rate);
        auto shared = std::make_shared<FakeTransport::Shared>();
        SignalReplay r(mustParse(c));
        r.setTransport(std::make_unique<FakeTransport>(shared));
        runToEnd(r);
        CHECK_EQ(shared->times.size(), std::size_t(5));
        double span = std::chrono::duration<double, std::milli>(shared->times.back() - shared->times.front()).count();
        double expect = 400.0 / rate;
        CHECK(span >= expect - 1.0 && span <= expect + 25.0);
        for (std::size_t i = 1; i < shared->frames.size(); ++i)  // order preserved
            CHECK(shared->frames[i].data[6] > shared->frames[i - 1].data[6] ||
                  shared->frames[i].data[5] > shared->frames[i - 1].data[5]);
    }
}

TEST(sr_sw_05_long_gap_clamped) {
    std::string wasa = writeTmp("gap.json", speedRecs("1.0", 10) + speedRecs("61.0", 11));  // 60 s gap
    json::Value c = baseConfig(wasa);
    json::Value lg = json::Value::object();
    lg.set("policy", "clamp");
    lg.set("max_gap_ms", 50);
    const_cast<json::Value&>(*c.find("replay")).set("long_gap", lg);
    auto shared = std::make_shared<FakeTransport::Shared>();
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    auto t0 = std::chrono::steady_clock::now();
    runToEnd(r);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CHECK_EQ(shared->frames.size(), std::size_t(2));
    CHECK(ms < 2000.0);
}

TEST(sys_08_multiple_sources_aligned_on_common_time_basis) {
    // Source A uses 2026 epoch, source B 2015 epoch; start_aligned + offset interleaves them.
    std::string a = writeTmp("ma.json", speedRecs("1780480412.000", 1) + speedRecs("1780480412.100", 2));
    std::string b = writeTmp("mb.log", "(1436509052.000000) vcan0 00000200#0100000000000000\n"
                                       "(1436509052.100000) vcan0 00000200#0200000000000000\n");
    json::Value c = baseConfig(a);
    json::Value src = json::parse(R"({"id":"trace","format":"candump_log","path":")" + b +
                                  R"(","timestamp":{"offset_s":0.05}})");
    const_cast<json::Value&>(*c.find("sources")).push(src);
    auto shared = std::make_shared<FakeTransport::Shared>();
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    runToEnd(r);
    CHECK_EQ(shared->frames.size(), std::size_t(4));
    // Expected order: SPEED(0), EXT(0.05), SPEED(0.10), EXT(0.15)
    CHECK(shared->frames[0].id == 0xB4 && shared->frames[1].id == 0x200 && shared->frames[2].id == 0xB4 &&
          shared->frames[3].id == 0x200);
    double gap = std::chrono::duration<double, std::milli>(shared->times[1] - shared->times[0]).count();
    CHECK(gap >= 49.0 && gap <= 70.0);
}

TEST(sr_sw_07_pause_resume_stop) {
    std::string data;
    for (int i = 0; i < 40; ++i) {
        char ts[32];
        std::snprintf(ts, sizeof ts, "%d.%03d", 5 + i / 20, (i % 20) * 50);
        data += speedRecs(ts, i);
    }
    std::string wasa = writeTmp("ctl.json", data);  // 40 frames over ~2 s
    json::Value c = baseConfig(wasa);
    auto shared = std::make_shared<FakeTransport::Shared>();
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    r.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(220));
    CHECK(r.pause());
    CHECK(r.state() == ReplayState::Paused);
    std::size_t atPause;
    {
        std::lock_guard<std::mutex> lk(shared->mu);
        atPause = shared->frames.size();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    {
        std::lock_guard<std::mutex> lk(shared->mu);
        CHECK(shared->frames.size() <= atPause + 1);  // nothing (but an in-flight frame) while paused
    }
    CHECK(r.resume());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    r.stop();
    CHECK(r.wait(std::chrono::milliseconds(2000)));
    CHECK(r.state() == ReplayState::Stopped);
    std::size_t atStop;
    {
        std::lock_guard<std::mutex> lk(shared->mu);
        atStop = shared->frames.size();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK_EQ(shared->frames.size(), atStop);  // no frames after stop
    CHECK(atStop > atPause && atStop < 40);
    const auto& k = r.counters();
    CHECK_EQ(k.framesTransmitted.load(), static_cast<std::uint64_t>(atStop));
    CHECK(k.framesEncoded.load() >= k.framesTransmitted.load() + k.framesNotSent.load());
}

TEST(sr_sw_09_retry_then_success) {
    std::string wasa = writeTmp("retry.json", speedRecs("1.0", 10) + speedRecs("1.01", 11));
    json::Value c = baseConfig(wasa);
    json::Value& t = const_cast<json::Value&>(*c.find("transmit_failure"));
    t.set("max_retries", 3);
    t.set("retry_delay_ms", 1);
    auto shared = std::make_shared<FakeTransport::Shared>();
    shared->failFirstN = 2;
    shared->failStatus = SendStatus::Timeout;
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    runToEnd(r);
    CHECK_EQ(r.counters().transmitRetries.load(), 2u);
    CHECK_EQ(r.counters().framesTransmitted.load(), 2u);
    CHECK_EQ(r.counters().framesFailed.load(), 0u);
}

TEST(sys_12_retries_exhausted_continue_vs_stop) {
    std::string wasa = writeTmp("fail.json", speedRecs("1.0", 10) + speedRecs("1.01", 11) + speedRecs("1.02", 12));
    for (const char* policy : {"continue", "stop"}) {
        json::Value c = baseConfig(wasa);
        json::Value& t = const_cast<json::Value&>(*c.find("transmit_failure"));
        t.set("max_retries", 1);
        t.set("retry_delay_ms", 1);
        t.set("on_exhausted", policy);
        auto shared = std::make_shared<FakeTransport::Shared>();
        shared->alwaysFail = true;
        SignalReplay r(mustParse(c));
        r.setTransport(std::make_unique<FakeTransport>(shared));
        runToEnd(r);
        const auto& k = r.counters();
        if (std::string(policy) == "continue") {
            CHECK(r.state() == ReplayState::Completed);
            CHECK_EQ(k.framesFailed.load(), 3u);
            CHECK_EQ(k.transmitRetries.load(), 3u);
            CHECK_EQ(shared->attempts, 6);
        } else {
            CHECK(r.state() == ReplayState::Failed);
            CHECK_EQ(k.framesFailed.load(), 1u);
            CHECK_EQ(shared->attempts, 2);
            CHECK_EQ(k.framesNotSent.load(), 2u);
        }
        bool logged = false;
        const json::Value report = r.report();
        for (const auto& i : report.find("issues")->asArray())
            logged |= i.find("stage")->asString() == "transmit";
        CHECK(logged);
    }
}

TEST(sr_sw_10_timing_deviation_measured_and_stop_action) {
    std::string wasa = writeTmp("dev.json", speedRecs("1.000", 1) + speedRecs("1.001", 2) + speedRecs("1.002", 3) +
                                               speedRecs("1.003", 4));
    json::Value c = baseConfig(wasa);
    json::Value& tm = const_cast<json::Value&>(*c.find("timing"));
    tm.set("max_deviation_ms", 2);
    tm.set("action", "stop");
    auto shared = std::make_shared<FakeTransport::Shared>();
    shared->delay = std::chrono::milliseconds(10);  // slow bus: frames fall behind schedule
    std::vector<FrameRecord> recs;
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    r.setFrameObserver([&](const FrameRecord& fr) { recs.push_back(fr); });
    runToEnd(r);
    CHECK(r.state() == ReplayState::Stopped);
    CHECK(r.counters().timingViolations.load() >= 1u);
    CHECK(recs.size() >= 2 && recs.size() < 4);
    CHECK(recs[1].deviationNs > 2 * kNsPerMs);
    CHECK_EQ(recs[1].scheduledNs, TimeNs(1 * kNsPerMs));
    json::Value timing = *r.report().find("timing");
    CHECK(timing.find("max_abs_deviation_us")->asNumber() > 2000.0);
}

TEST(sr_sw_10_pause_action_on_deviation) {
    std::string wasa = writeTmp("devp.json", speedRecs("1.000", 1) + speedRecs("1.001", 2) + speedRecs("1.002", 3));
    json::Value c = baseConfig(wasa);
    json::Value& tm = const_cast<json::Value&>(*c.find("timing"));
    tm.set("max_deviation_ms", 2);
    tm.set("action", "pause");
    auto shared = std::make_shared<FakeTransport::Shared>();
    shared->delay = std::chrono::milliseconds(10);
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    r.start();
    for (int i = 0; i < 100 && r.state() != ReplayState::Paused; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(r.state() == ReplayState::Paused);
    while (r.state() == ReplayState::Paused || !r.finished()) {
        r.resume();
        if (r.wait(std::chrono::milliseconds(50))) break;
    }
    CHECK(r.state() == ReplayState::Completed);
    CHECK_EQ(r.counters().framesTransmitted.load(), 3u);
}

TEST(sys_14_report_written_with_all_counts) {
    std::string wasa = writeTmp("rep.json", speedRecs("1.0", 10) + wasaRec("1.0", "SPEED", "BOGUS", 1) + "\n");
    json::Value c = baseConfig(wasa);
    json::Value rep = json::Value::object();
    std::string reportPath = (tmpDir() / "report.json").string();
    std::string framesPath = (tmpDir() / "frames.csv").string();
    rep.set("path", reportPath);
    rep.set("frame_log_path", framesPath);
    c.set("report", rep);
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(std::make_shared<FakeTransport::Shared>()));
    runToEnd(r);
    std::ifstream f(reportPath);
    std::stringstream ss;
    ss << f.rdbuf();
    json::Value j = json::parse(ss.str());
    const json::Value* k = j.find("counters");
    for (const char* key : {"records_received", "records_accepted", "records_rejected", "groups_formed", "frames_encoded",
                            "frames_transmitted", "transmit_retries", "frames_failed"})
        CHECK(k->find(key) != nullptr);
    CHECK_EQ(k->find("records_received")->asNumber(), 4.0);
    CHECK_EQ(k->find("records_rejected")->asNumber(), 1.0);
    CHECK_EQ(j.find("configuration")->find("snapshot_id")->asString(), r.config().snapshotId);
    CHECK(j.find("resolved_configuration")->isObject());
    std::ifstream fl(framesPath);
    std::string header, row;
    std::getline(fl, header);
    std::getline(fl, row);
    CHECK(header.find("deviation_us") != std::string::npos);
    CHECK(row.find(",sent,1,") != std::string::npos);
}

TEST(candump_file_transport_writes_canplayer_compatible_log) {
    std::string wasa = writeTmp("cf.json", speedRecs("1.0", 50));
    json::Value c = baseConfig(wasa);
    json::Value& o = const_cast<json::Value&>(*c.find("output"));
    std::string out = (tmpDir() / "out.log").string();
    o.set("interface", "candump_file");
    o.set("channel", out);
    SignalReplay r(mustParse(c));
    runToEnd(r);
    std::ifstream f(out);
    std::string line;
    std::getline(f, line);
    CHECK(line.find(" vcan0 0B4#0000000001138802") != std::string::npos);
    // Round trip: the written log replays through the candump adapter.
    SourceSettings s;
    s.id = "rt";
    s.path = out;
    CandumpLogAdapter ad(s, nullptr);
    ad.open();
    SourceRecord rec;
    CHECK(ad.next(rec) && rec.ok && hex(*rec.event.rawFrame) == "0000000001138802");
}

TEST(sys_10_start_fails_cleanly_when_interface_missing) {
#if defined(__linux__)
    std::string wasa = writeTmp("sc.json", speedRecs("1.0", 50));
    json::Value c = baseConfig(wasa);
    json::Value& o = const_cast<json::Value&>(*c.find("output"));
    o.set("interface", "socketcan");
    o.set("channel", "vcan_nonexist");
    SignalReplay r(mustParse(c));
    bool threw = false;
    try {
        r.start();
    } catch (const TransportError&) { threw = true; }
    CHECK(threw);
    CHECK(r.state() == ReplayState::Failed);
#endif
}

TEST(sys_13_sr_sw_12_input_throughput_exceeds_700_records_per_second) {
    // 60,000 WASA records (3 messages x 3 signals per tick) through adapter ->
    // validation -> grouping -> encoding, measured without bus pacing.
    std::string path = (tmpDir() / "big.json").string();
    {
        std::ofstream f(path);
        char buf[160];
        for (int i = 0; i < 20000; ++i) {
            std::snprintf(buf, sizeof buf, "1780480412.%06d", i * 50);
            f << speedRecs(buf, (i % 2500) * 0.1);
        }
    }
    json::Value c = baseConfig(path);
    auto cfg = mustParse(c);
    SessionCounters counters;
    IssueLog issues;
    std::vector<std::unique_ptr<ISourceAdapter>> srcs;
    srcs.push_back(std::make_unique<WasaJsonAdapter>(cfg->sources[0]));
    SourceMerger merger(std::move(srcs), Alignment::StartAligned);
    SignalNormalizerAndGrouper grouper(cfg, counters, issues);
    DbcSignalToCanFrameEncoder enc(cfg, counters, issues);
    auto t0 = std::chrono::steady_clock::now();
    merger.open();
    SourceRecord rec;
    std::vector<SignalGroup> groups;
    std::size_t frames = 0;
    while (merger.next(rec)) {
        grouper.push(rec, groups);
        for (auto& g : groups) frames += enc.encode(g).has_value();
        groups.clear();
    }
    grouper.flush(groups);
    for (auto& g : groups) frames += enc.encode(g).has_value();
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double rate = 60000.0 / secs;
    std::printf("    input throughput: %.0f records/s (%.3f s for 60000 records)\n", rate, secs);
    CHECK_EQ(counters.recordsReceived.load(), 60000u);
    CHECK_EQ(counters.recordsAccepted.load(), 60000u);  // no record loss
    CHECK_EQ(frames, std::size_t(20000));
    CHECK(rate > 700.0);
}

TEST(sys_13_sustained_real_time_replay_at_wasa_rate_without_loss) {
    // 1 s of data at 900 records/s (300 SPEED groups) replayed in real time.
    std::string data;
    char ts[32];
    for (int i = 0; i < 300; ++i) {
        std::snprintf(ts, sizeof ts, "3.%06d", i * 3333);
        data += speedRecs(ts, i % 250);
    }
    std::string wasa = writeTmp("rt.json", data);
    json::Value c = baseConfig(wasa);
    auto shared = std::make_shared<FakeTransport::Shared>();
    SignalReplay r(mustParse(c));
    r.setTransport(std::make_unique<FakeTransport>(shared));
    runToEnd(r);
    CHECK_EQ(r.counters().recordsAccepted.load(), 900u);
    CHECK_EQ(shared->frames.size(), std::size_t(300));
    json::Value timing = *r.report().find("timing");
    std::printf("    real-time replay: p99 |deviation| = %.1f us, max = %.1f us\n",
                timing.find("p99_abs_deviation_us")->asNumber(), timing.find("max_abs_deviation_us")->asNumber());
}

// ------------------------------------------------------------------ main
int main(int argc, char** argv) {
    std::string filter = argc > 1 ? argv[1] : "";
    int failed = 0, run = 0;
    for (const auto& t : registry()) {
        if (!filter.empty() && std::string(t.name).find(filter) == std::string::npos) continue;
        ++run;
        auto t0 = std::chrono::steady_clock::now();
        try {
            t.fn();
            double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            std::printf("[ PASS ] %s (%.0f ms)\n", t.name, ms);
        } catch (const Failure& f) {
            ++failed;
            std::printf("[ FAIL ] %s\n    %s\n", t.name, f.msg.c_str());
        } catch (const std::exception& e) {
            ++failed;
            std::printf("[ FAIL ] %s\n    unexpected exception: %s\n", t.name, e.what());
        }
    }
    std::printf("\n%d/%d tests passed, %d checks\n", run - failed, run, g_checks);
    std::error_code ec;
    fs::remove_all(tmpDir(), ec);
    return failed == 0 ? 0 : 1;
}
