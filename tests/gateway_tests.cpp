// Gateway ECU tests + SignalReplay -> Gateway integration.
// Test names carry the requirement IDs they verify (SGW-SW-xx, GW-xx).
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

#include "icsim/IcsimDecoder.hpp"
#include "vsecsim/gateway/Gateway.hpp"
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/SignalReplay.hpp"

using namespace vsecsim;
using namespace vsecsim::gateway;
namespace fs = std::filesystem;
using replay::LoopbackBus;

// ------------------------------------------------------------------ framework
namespace {
struct TestCase { const char* name; std::function<void()> fn; };
std::vector<TestCase>& registry() { static std::vector<TestCase> r; return r; }
struct Registrar { Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); } };
struct Failure { std::string msg; };
int g_checks = 0;
}  // namespace

#define TEST(name) static void name(); static Registrar reg_##name(#name, name); static void name()
#define CHECK(cond) do { ++g_checks; if (!(cond)) throw Failure{std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #cond}; } while (0)
#define CHECK_EQ(a, b) do { ++g_checks; auto va_ = (a); auto vb_ = (b); if (!(va_ == vb_)) { std::ostringstream os_; \
    os_ << __FILE__ << ":" << __LINE__ << ": " #a " == " #b " (" << va_ << " vs " << vb_ << ")"; throw Failure{os_.str()}; } } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

// ------------------------------------------------------------------ helpers
namespace {
const std::string kExamples = VSECSIM_EXAMPLES_DIR;
int g_unique = 0;

fs::path tmpDir() {
    static fs::path d = [] {
        fs::path p = fs::temp_directory_path() / ("vsecsim_gw_tests_" + std::to_string(std::rand()));
        fs::create_directories(p);
        return p;
    }();
    return d;
}

// Replaces every "%P%" with a per-test prefix so buses never collide between tests.
std::string withPrefix(std::string text, const std::string& p) {
    for (std::size_t pos; (pos = text.find("%P%")) != std::string::npos;) text.replace(pos, 3, p);
    for (std::size_t pos; (pos = text.find("%EX%")) != std::string::npos;) text.replace(pos, 4, kExamples);
    return text;
}

// Standard interface set; routes / extra sections are appended by each test.
std::string config(const std::string& p, const std::string& body, const std::string& extraInterfaces = "") {
    return withPrefix(R"({
      "config_version": "t1",
      "variant": "test",
      "dbc": { "path": "%EX%/vehicle_sample.dbc" },
      "interfaces": [
        { "id": "src", "network": "can",      "binding": "loopback", "channel": "%P%_src" },
        { "id": "dst", "network": "can",      "binding": "loopback", "channel": "%P%_dst" },
        { "id": "fd",  "network": "can_fd",   "binding": "loopback", "channel": "%P%_fd" },
        { "id": "lin", "network": "lin",      "binding": "virtual",  "channel": "%P%_lin" },
        { "id": "fr",  "network": "flexray",  "binding": "virtual",  "channel": "%P%_fr" },
        { "id": "eth", "network": "ethernet", "binding": "virtual",  "channel": "%P%_eth" })" +
                          extraInterfaces + R"(
      ],
      )" + body + "}",
                      p);
}

std::shared_ptr<const GatewayConfig> mustParse(const std::string& text) {
    auto r = GatewayConfigParser().parse(text, "");
    if (!r.ok()) throw Failure{"gateway config unexpectedly invalid:\n" + r.describeIssues()};
    return r.config;
}

bool hasIssue(const GatewayConfigResult& r, const std::string& fieldPrefix) {
    for (const auto& i : r.issues)
        if (i.field.rfind(fieldPrefix, 0) == 0) return true;
    return false;
}

std::string prefix() { return "gt" + std::to_string(++g_unique); }

replay::CanFrame frame(std::uint32_t id, std::vector<std::uint8_t> data, bool ext = false, bool fd = false) {
    replay::CanFrame f;
    f.id = id;
    f.extended = ext;
    f.fd = fd;
    f.len = static_cast<std::uint8_t>(data.size());
    for (std::size_t i = 0; i < data.size(); ++i) f.data[i] = data[i];
    return f;
}

// Collects everything seen on a loopback CAN bus (a node on that network).
struct CanProbe {
    std::shared_ptr<LoopbackBus> bus;
    std::uint64_t token;
    mutable std::mutex mu;
    std::vector<replay::CanFrame> frames;
    std::function<void(const replay::CanFrame&)> onFrame;
    explicit CanProbe(const std::string& ch) : bus(LoopbackBus::channel(ch)) {
        token = bus->subscribe([this](const replay::CanFrame& f) {
            std::function<void(const replay::CanFrame&)> cb;
            {
                std::lock_guard<std::mutex> lk(mu);
                frames.push_back(f);
                cb = onFrame;
            }
            if (cb) cb(f);
        });
    }
    ~CanProbe() { bus->unsubscribe(token); }
    void send(const replay::CanFrame& f) { bus->publish(f, token); }  // as a node on the bus
    std::vector<replay::CanFrame> get() const { std::lock_guard<std::mutex> lk(mu); return frames; }
};

struct VirtualProbe {
    std::shared_ptr<VirtualNetworkBus> bus;
    std::uint64_t token;
    mutable std::mutex mu;
    std::vector<GatewayMessage> msgs;
    explicit VirtualProbe(const std::string& ch) : bus(VirtualNetworkBus::channel(ch)) {
        token = bus->subscribe([this](const GatewayMessage& m) { std::lock_guard<std::mutex> lk(mu); msgs.push_back(m); });
    }
    ~VirtualProbe() { bus->unsubscribe(token); }
    void send(const GatewayMessage& m) { bus->publish(m, token); }
    std::vector<GatewayMessage> get() const { std::lock_guard<std::mutex> lk(mu); return msgs; }
};

std::string hex(const replay::CanFrame& f) {
    return hexBytes(std::vector<std::uint8_t>(f.data.begin(), f.data.begin() + f.len));
}

std::size_t countOutcome(const Gateway& gw, Outcome o) {
    std::size_t n = 0;
    for (const auto& r : gw.records()) n += r.outcome == o;
    return n;
}
}  // namespace

// ================================================================== configuration (SGW-SW-05/16)
TEST(sgw_sw_05_example_gateway_config_is_valid) {
    auto r = GatewayConfigParser().parseFile(kExamples + "/gateway_config.json");
    if (!r.ok()) std::cerr << r.describeIssues();
    CHECK(r.ok());
    CHECK_EQ(r.config->interfaces.size(), std::size_t(6));
    CHECK_EQ(r.config->routes.size(), std::size_t(6));
    CHECK(r.config->diagnostics.enabled);
    CHECK(r.config->snapshotId.rfind("gwcfg-", 0) == 0);
}

TEST(sgw_sw_05_invalid_configuration_reports_each_field) {
    const std::string p = prefix();
    std::string text = config(p, R"(
      "routes": [
        { "name": "r1", "type": "pdu", "source": { "interface": "nope", "id": "0x10" },
          "destinations": [ { "interface": "dst" } ] },
        { "name": "r2", "type": "pdu", "source": { "interface": "src", "id": "0x900" },
          "destinations": [ { "interface": "lin", "id": "0x40" } ] },
        { "name": "r3", "type": "pdu", "source": { "interface": "src", "id": "0x10" },
          "destinations": [ { "interface": "src" } ], "traffic_class": "warp" },
        { "name": "r4", "type": "signal", "source": { "interface": "src", "message": "SPEED", "signal": "SPEED" },
          "destinations": [ { "interface": "lin", "id": "0x10", "length": 1,
                              "signal": { "start_bit": 0, "length": 16 } } ] }
      ],
      "security": { "rules": [ { "interface": "src", "checks": [
          { "type": "checksum", "algorithm": "sum8", "byte": 3, "from": 0, "to": 7 },
          { "type": "mac", "key": "0011", "mac_byte": 4, "mac_length": 4, "freshness_byte": 5 } ] } ] },
      "bogus_section": 1
    )", R"(,
        { "id": "dup", "network": "lin", "binding": "loopback", "channel": "x" },
        { "id": "diagnostic_port", "network": "can", "binding": "loopback", "channel": "y" },
        { "id": "src", "network": "can", "binding": "carrier_pigeon", "channel": "z" })");
    auto r = GatewayConfigParser().parse(text, "");
    CHECK(!r.ok());
    for (const char* f : {"routes[0].source.interface", "routes[1].source.id", "routes[1].destinations[0].id",
                          "routes[2].destinations[0].interface", "routes[2].traffic_class",
                          "routes[3].destinations[0].signal", "security.rules[0].checks[0].byte",
                          "security.rules[0].checks[1].key", "security.rules[0].checks[1].freshness_byte",
                          "bogus_section", "interfaces[6].network", "interfaces[7].id", "interfaces[8].id",
                          "interfaces[8].binding"})
        if (!hasIssue(r, f)) throw Failure{std::string("missing issue for ") + f + "\n" + r.describeIssues()};
}

TEST(sgw_sw_16_gw_conf_01_variants_change_routing_without_code_change) {
    for (const char* variantDest : {"dst", "fd"}) {
        const std::string p = prefix();
        auto cfg = mustParse(config(p, std::string(R"(
          "routes": [ { "name": "v", "type": "pdu", "source": { "interface": "src", "id": "0x100" },
                        "destinations": [ { "interface": ")") + variantDest + R"(" } ] } ])"));
        CanProbe src(p + "_src"), dst(p + "_dst"), fd(p + "_fd");
        Gateway gw(cfg);
        gw.start();
        src.send(frame(0x100, {1, 2, 3}));
        CHECK(gw.waitIdle(std::chrono::seconds(2)));
        gw.stop();
        const bool toDst = std::string(variantDest) == "dst";
        CHECK_EQ(dst.get().size(), std::size_t(toDst ? 1 : 0));
        CHECK_EQ(fd.get().size(), std::size_t(toDst ? 0 : 1));
    }
}

// ================================================================== frame parser (SGW-SW-03/04)
TEST(sgw_sw_04_structural_validation_per_network) {
    InterfaceSettings can{"c", NetworkType::Can, "x", "x"}, fd{"f", NetworkType::CanFd, "x", "x"},
        lin{"l", NetworkType::Lin, "x", "x"}, fr{"r", NetworkType::FlexRay, "x", "x"},
        eth{"e", NetworkType::Ethernet, "x", "x"};
    auto msg = [](NetworkType n, std::uint32_t id, std::size_t len, bool ext = false, bool isFd = false) {
        GatewayMessage m;
        m.network = n;
        m.id = id;
        m.extended = ext;
        m.fd = isFd;
        m.payload.assign(len, 0);
        return m;
    };
    CHECK(FrameParser::validate(msg(NetworkType::Can, 0x7FF, 8), can).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Can, 0x800, 8), can).empty());
    CHECK(FrameParser::validate(msg(NetworkType::Can, 0x1FFFFFFF, 8, true), can).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Can, 0x10, 9), can).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Can, 0x10, 8, false, true), can).empty());  // FD on CAN
    CHECK(FrameParser::validate(msg(NetworkType::CanFd, 0x10, 64, false, true), fd).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::CanFd, 0x10, 13, false, true), fd).empty());
    CHECK(FrameParser::validate(msg(NetworkType::CanFd, 0x10, 8), fd).empty());  // classic on FD bus
    CHECK(FrameParser::validate(msg(NetworkType::Lin, 0x3F, 8), lin).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Lin, 0x40, 8), lin).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Lin, 0x10, 0), lin).empty());
    CHECK(FrameParser::validate(msg(NetworkType::FlexRay, 1, 254), fr).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::FlexRay, 0, 2), fr).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::FlexRay, 5, 3), fr).empty());
    CHECK(FrameParser::validate(msg(NetworkType::Ethernet, 0x12348001, 1500), eth).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Ethernet, 1, 1501), eth).empty());
    CHECK(!FrameParser::validate(msg(NetworkType::Lin, 1, 2), can).empty());  // wrong network for interface
}

TEST(sgw_sw_04_11_invalid_frames_dropped_with_reason) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x10" },
                    "destinations": [ { "interface": "dst" } ] } ])"));
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    src.send(frame(0x10, std::vector<std::uint8_t>(12, 1), false, true));  // FD frame on classic interface
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    CHECK(dst.get().empty());
    CHECK_EQ(gw.counters().invalid.load(), 1u);
    CHECK(gw.records().back().reason.find("CAN FD frame on a classic CAN interface") != std::string::npos);
}

// ================================================================== routing (SGW-SW-02/06/08/10)
TEST(sgw_sw_02_06_pdu_forwarding_without_echo) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x0B4" },
                    "destinations": [ { "interface": "dst" } ] } ])"));
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    src.send(frame(0xB4, {0, 0, 0, 0, 1, 0x13, 0x88, 2}));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto out = dst.get();
    CHECK_EQ(out.size(), std::size_t(1));
    CHECK_EQ(out[0].id, 0xB4u);
    CHECK_EQ(hex(out[0]), std::string("0000000001138802"));
    CHECK(src.get().empty());  // the gateway never echoes onto the source network
    const RouteRecord rec = gw.records().back();  // copy: records() returns a temporary
    CHECK_EQ(rec.decision, std::string("route:r"));
    CHECK_EQ(rec.destInterface, std::string("dst"));
    CHECK(rec.outcome == Outcome::Transmitted && rec.txTime >= rec.rxTime);
}

TEST(sgw_sw_08_gw_route_05_one_to_many_with_id_remap) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "fan", "type": "pdu", "source": { "interface": "src", "id": "0x123" },
                    "destinations": [ { "interface": "dst" }, { "interface": "dst2", "id": "0x18FF0001", "extended": true },
                                      { "interface": "fd", "id": "0x223" } ] } ])",
                                R"(, { "id": "dst2", "network": "can", "binding": "loopback", "channel": "%P%_dst2" })"));
    CanProbe src(p + "_src"), dst(p + "_dst"), dst2(p + "_dst2"), fd(p + "_fd");
    Gateway gw(cfg);
    gw.start();
    src.send(frame(0x123, {0xAA, 0xBB}));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    CHECK(dst.get().size() == 1 && dst.get()[0].id == 0x123);
    CHECK(dst2.get().size() == 1 && dst2.get()[0].id == 0x18FF0001 && dst2.get()[0].extended);
    CHECK(fd.get().size() == 1 && fd.get()[0].id == 0x223 && !fd.get()[0].fd);  // auto: classic when <= 8 bytes
    CHECK_EQ(gw.counters().routed.load(), 1u);
    CHECK_EQ(gw.counters().forwardCopies.load(), 3u);
    CHECK_EQ(gw.counters().transmitted.load(), 3u);
}

TEST(sgw_sw_10_gw_filt_01_no_route_dropped_default_route_forwards) {
    {
        const std::string p = prefix();
        auto cfg = mustParse(config(p, R"(
          "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x10" },
                        "destinations": [ { "interface": "dst" } ] } ])"));
        CanProbe src(p + "_src"), dst(p + "_dst");
        Gateway gw(cfg);
        gw.start();
        src.send(frame(0x11, {1}));
        CHECK(gw.waitIdle(std::chrono::seconds(2)));
        gw.stop();
        CHECK(dst.get().empty());
        CHECK_EQ(gw.counters().noRoute.load(), 1u);
        CHECK_EQ(gw.records().back().reason, std::string("no matching route"));
    }
    {
        const std::string p = prefix();
        auto cfg = mustParse(config(p, R"(
          "default_route": { "source_interfaces": ["src"], "destinations": [ { "interface": "dst" } ] })"));
        CanProbe src(p + "_src"), dst(p + "_dst");
        Gateway gw(cfg);
        gw.start();
        src.send(frame(0x11, {1}));
        CHECK(gw.waitIdle(std::chrono::seconds(2)));
        gw.stop();
        CHECK_EQ(dst.get().size(), std::size_t(1));
        CHECK_EQ(gw.records().back().decision, std::string("default"));
    }
}

// ================================================================== conversion (SGW-SW-09, GW-ROUTE-04, GW-IO-02)
TEST(sgw_sw_09_conversion_can_to_canfd_ethernet_lin_flexray) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [
        { "name": "to_fd",  "type": "pdu", "source": { "interface": "src", "id": "0x10" },
          "destinations": [ { "interface": "fd", "length": 12, "frame_format": "fd", "bitrate_switch": true, "pad_byte": 204 } ] },
        { "name": "to_eth", "type": "pdu", "source": { "interface": "src", "id": "0x11" },
          "destinations": [ { "interface": "eth", "id": "0x12348001", "encapsulation": "someip",
                              "someip": { "client_id": 7, "interface_version": 2, "message_type": 2 } } ] },
        { "name": "to_lin", "type": "pdu", "source": { "interface": "src", "id": "0x12" },
          "destinations": [ { "interface": "lin", "id": "0x21", "length": 2 } ] },
        { "name": "to_fr",  "type": "pdu", "source": { "interface": "src", "id": "0x13" },
          "destinations": [ { "interface": "fr", "id": 9 } ] }
      ])"));
    CanProbe src(p + "_src"), fd(p + "_fd");
    VirtualProbe eth(p + "_eth"), lin(p + "_lin"), fr(p + "_fr");
    Gateway gw(cfg);
    gw.start();
    src.send(frame(0x10, {1, 2, 3, 4, 5, 6, 7, 8}));
    src.send(frame(0x11, {0xDE, 0xAD}));
    src.send(frame(0x12, {0x11, 0x22, 0, 0}));       // truncation drops only zero bytes: allowed
    src.send(frame(0x12, {0x11, 0x22, 0x33, 0}));    // would drop 0x33: rejected
    src.send(frame(0x13, {1, 2, 3}));                // padded to an even FlexRay length
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto f = fd.get();
    CHECK(f.size() == 1 && f[0].fd && f[0].bitrateSwitch && f[0].len == 12);
    CHECK_EQ(hex(f[0]), std::string("0102030405060708CCCCCCCC"));
    auto e = eth.get();
    CHECK_EQ(e.size(), std::size_t(1));
    // SOME/IP: msg id 12348001, length 8+2, client 0007, session 0001, proto 01, iface 02, type 02, rc 00, payload
    CHECK_EQ(hexBytes(e[0].payload), std::string("12348001" "0000000A" "0007" "0001" "01020200" "DEAD"));
    auto l = lin.get();
    CHECK(l.size() == 1 && l[0].id == 0x21 && hexBytes(l[0].payload) == "1122");
    auto r = fr.get();
    CHECK(r.size() == 1 && r[0].id == 9 && hexBytes(r[0].payload) == "01020300");
    CHECK_EQ(gw.counters().transformFailed.load(), 1u);
    bool found = false;
    for (const auto& rec : gw.records())
        found |= rec.outcome == Outcome::DroppedTransform && rec.reason.find("non-zero data") != std::string::npos;
    CHECK(found);
}

TEST(sgw_sw_09_someip_decapsulation_ethernet_to_can) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "eth_to_can", "type": "pdu",
                    "source": { "interface": "eth", "id": "0x12340001", "decapsulate": "someip" },
                    "destinations": [ { "interface": "dst", "id": "0x321" } ] } ])"));
    VirtualProbe eth(p + "_eth");
    CanProbe dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    GatewayMessage m;
    m.network = NetworkType::Ethernet;
    m.id = 0x12340001;
    m.payload = {0x12, 0x34, 0x00, 0x01, 0, 0, 0, 11, 0, 0, 0, 1, 1, 1, 2, 0, 0xA1, 0xA2, 0xA3};
    eth.send(m);
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto out = dst.get();
    CHECK(out.size() == 1 && out[0].id == 0x321 && hex(out[0]) == "A1A2A3");
}

// ================================================================== signal routing (SGW-SW-07, GW-ROUTE-03)
TEST(sgw_sw_07_signal_routes_compose_destination_message) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [
        { "name": "speed", "type": "signal", "source": { "interface": "src", "message": "SPEED", "signal": "SPEED" },
          "destinations": [ { "interface": "lin", "id": "0x12", "length": 4,
              "signal": { "name": "LIN_SPEED", "start_bit": 0, "length": 16, "factor": 0.01, "max": 655.35 } } ] },
        { "name": "steer", "type": "signal",
          "source": { "interface": "src", "message": "STEER_ANGLE_SENSOR", "signal": "STEER_ANGLE" },
          "destinations": [ { "interface": "lin", "id": "0x12", "length": 4, "scale": -1,
              "signal": { "name": "LIN_STEER", "start_bit": 16, "length": 16, "signed": true, "factor": 0.1,
                          "min": -3276.8, "max": 3276.7 } } ] }
      ])"));
    auto dbc = cfg->dbc;
    CanProbe src(p + "_src");
    VirtualProbe lin(p + "_lin");
    Gateway gw(cfg);
    gw.start();
    std::uint8_t buf[8];
    std::vector<replay::EncodeError> errs;
    replay::DbcDatabase::encode(*dbc->findByName("SPEED"), {{"ENCODER", 1}, {"SPEED", 87.65}, {"CHECKSUM", 0}}, buf, 8, errs);
    src.send(frame(0xB4, std::vector<std::uint8_t>(buf, buf + 8)));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    replay::DbcDatabase::encode(*dbc->findByName("STEER_ANGLE_SENSOR"),
                                {{"STEER_ANGLE", -45.0}, {"STEER_FRACTION", 0}, {"STEER_RATE", 0}}, buf, 8, errs);
    src.send(frame(0x25, std::vector<std::uint8_t>(buf, buf + 8)));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto out = lin.get();
    CHECK_EQ(out.size(), std::size_t(2));
    replay::DbcSignal ls;
    ls.name = "s";
    ls.startBit = 0;
    ls.length = 16;
    ls.factor = 0.01;
    CHECK_NEAR(replay::DbcDatabase::decodeSignal(ls, out[1].payload.data(), 4), 87.65, 1e-9);  // kept from first route
    replay::DbcSignal st = ls;
    st.startBit = 16;
    st.isSigned = true;
    st.factor = 0.1;
    CHECK_NEAR(replay::DbcDatabase::decodeSignal(st, out[1].payload.data(), 4), 45.0, 1e-9);  // scale -1 applied
    CHECK(out[1].payload.size() == 4 && out[1].id == 0x12);
}

// ================================================================== security (SGW-SW-11/12, GW-SEC-01)
TEST(sgw_sw_12_checksum_counter_and_length_checks) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x50" },
                    "destinations": [ { "interface": "dst" } ] } ],
      "security": { "rules": [ { "name": "guard", "interface": "src", "ids": ["0x50"], "checks": [
          { "type": "length", "min": 4, "max": 4 },
          { "type": "checksum", "algorithm": "crc8_sae_j1850", "byte": 3, "from": 0, "to": 3 },
          { "type": "counter", "byte": 2, "bits": 4, "max_step": 1 } ] } ] })"));
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    auto make = [](std::uint8_t a, std::uint8_t ctr) {
        std::vector<std::uint8_t> d = {a, 0x55, ctr, 0};
        d[3] = computeChecksum(SecurityCheckSpec::Algorithm::Crc8SaeJ1850, d, 0, 3);
        return d;
    };
    src.send(frame(0x50, make(1, 0x0E)));  // ok (first counter value)
    src.send(frame(0x50, make(2, 0x0F)));  // ok
    src.send(frame(0x50, make(3, 0x00)));  // ok (4-bit wrap)
    src.send(frame(0x50, make(4, 0x00)));  // counter frozen -> drop
    auto bad = make(5, 0x01);
    bad[3] ^= 0xFF;
    src.send(frame(0x50, bad));             // checksum wrong -> drop
    src.send(frame(0x50, {1, 2, 3}));       // wrong length -> drop
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    CHECK_EQ(dst.get().size(), std::size_t(3));
    CHECK_EQ(gw.counters().securityDropped.load(), 3u);
    std::vector<std::string> reasons;
    for (const auto& r : gw.records())
        if (r.outcome == Outcome::DroppedSecurity) reasons.push_back(r.reason);
    CHECK(reasons.size() == 3);
    CHECK(reasons[0].find("did not advance") != std::string::npos);
    CHECK(reasons[1].find("checksum mismatch") != std::string::npos);
    CHECK(reasons[2].find("length 3") != std::string::npos);
}

TEST(sgw_sw_12_rate_limit_blocks_flooding) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x60" },
                    "destinations": [ { "interface": "dst" } ] } ],
      "security": { "rules": [ { "interface": "src", "checks": [
          { "type": "rate_limit", "max_per_second": 10, "burst": 5 } ] } ] },
      "queues": { "capacity": 1000 })"));
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    for (int i = 0; i < 200; ++i) src.send(frame(0x60, {static_cast<std::uint8_t>(i)}));  // flood within ~1 ms
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    const auto n = dst.get().size();
    CHECK(n >= 5 && n <= 7);  // burst of 5 (+ refill during the flood)
    CHECK_EQ(gw.counters().securityDropped.load(), 200u - n);
}

TEST(sgw_sw_12_mac_and_freshness_secoc_style) {
    const std::string p = prefix();
    const std::string keyHex = "000102030405060708090A0B0C0D0E0F";
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x70" },
                    "destinations": [ { "interface": "dst" } ] } ],
      "security": { "rules": [ { "interface": "src", "ids": ["0x70"], "checks": [
          { "type": "mac", "key": ")" + keyHex + R"(", "mac_byte": 4, "mac_length": 4, "freshness_byte": 3 } ] } ] })"));
    std::vector<std::uint8_t> key;
    for (std::size_t i = 0; i < keyHex.size(); i += 2) key.push_back(static_cast<std::uint8_t>(std::stoi(keyHex.substr(i, 2), nullptr, 16)));
    auto secured = [&](std::uint8_t value, std::uint8_t fresh) {
        GatewayMessage m;
        m.id = 0x70;
        m.payload = {value, 0, 0, fresh, 0, 0, 0, 0};
        auto mac = hmacSha256(key, macInput(m, 4, 4));
        std::copy(mac.begin(), mac.begin() + 4, m.payload.begin() + 4);
        return m.payload;
    };
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    auto good1 = secured(0x11, 1);
    src.send(frame(0x70, good1));           // valid
    src.send(frame(0x70, secured(0x22, 2)));  // valid, fresher
    src.send(frame(0x70, good1));           // replayed (stale freshness) -> drop
    auto forged = secured(0x33, 3);
    forged[0] = 0x34;                       // tampered after MAC -> drop
    src.send(frame(0x70, forged));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    CHECK_EQ(dst.get().size(), std::size_t(2));
    std::vector<std::string> reasons;
    for (const auto& r : gw.records())
        if (r.outcome == Outcome::DroppedSecurity) reasons.push_back(r.reason);
    CHECK(reasons.size() == 2);
    CHECK(reasons[0].find("stale freshness") != std::string::npos);
    CHECK(reasons[1].find("MAC verification failed") != std::string::npos);
}

TEST(sha256_and_hmac_known_answers) {
    auto d = sha256(reinterpret_cast<const std::uint8_t*>("abc"), 3);
    CHECK_EQ(hexBytes({d.begin(), d.end()}),
             std::string("BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD"));
    // RFC 4231 test case 2
    std::string k = "Jefe", msg = "what do ya want for nothing?";
    auto h = hmacSha256({k.begin(), k.end()}, {msg.begin(), msg.end()});
    CHECK_EQ(hexBytes({h.begin(), h.end()}),
             std::string("5BDCC146BF60754E6A042426089575C75A003F089D2739839DEC58B964EC3843"));
    // CRC-8 SAE J1850 check value for "123456789" is 0x4B
    std::vector<std::uint8_t> v = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK_EQ(int(computeChecksum(SecurityCheckSpec::Algorithm::Crc8SaeJ1850, v, 0, 9)), 0x4B);
}

// ================================================================== queues (SGW-SW-13)
TEST(sgw_sw_13_queues_while_busy_and_transmits_in_priority_order) {
    for (const char* order : {"priority", "fifo"}) {
        const std::string p = prefix();
        // 10 kbit/s destination: each 8-byte frame occupies the bus ~13 ms.
        auto cfg = mustParse(config(p, std::string(R"(
          "default_route": { "source_interfaces": ["src"], "destinations": [ { "interface": "slow" } ] },
          "queues": { "order": ")") + order + R"(", "capacity": 64 })",
                                    R"(, { "id": "slow", "network": "can", "binding": "loopback", "channel": "%P%_slow", "bitrate": 10000 })"));
        CanProbe src(p + "_src"), slow(p + "_slow");
        Gateway gw(cfg);
        gw.start();
        // A blocker frame occupies the bus first, so the next five all have to queue.
        src.send(frame(0x7FF, {1, 2, 3, 4, 5, 6, 7, 8}));
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
        for (std::uint32_t id : {0x500u, 0x300u, 0x100u, 0x400u, 0x200u})
            src.send(frame(id, {1, 2, 3, 4, 5, 6, 7, 8}));
        CHECK(gw.waitIdle(std::chrono::seconds(3)));
        gw.stop();
        auto out = slow.get();
        CHECK_EQ(out.size(), std::size_t(6));
        std::vector<std::uint32_t> ids;
        for (auto& f : out) ids.push_back(f.id);
        if (std::string(order) == "priority")
            CHECK((ids == std::vector<std::uint32_t>{0x7FF, 0x100, 0x200, 0x300, 0x400, 0x500}));  // arbitration order
        else
            CHECK((ids == std::vector<std::uint32_t>{0x7FF, 0x500, 0x300, 0x100, 0x400, 0x200}));  // arrival order
        // Queueing delay is visible in the records (later frames wait several frame times).
        TimeNs maxLat = 0;
        for (const auto& r : gw.records()) maxLat = std::max(maxLat, r.txTime - r.rxTime);
        CHECK(maxLat > 50 * kNsPerMs);
    }
}

TEST(sgw_sw_13_queue_overflow_policy_logged) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "default_route": { "source_interfaces": ["src"], "destinations": [ { "interface": "slow" } ] },
      "queues": { "order": "fifo", "capacity": 3, "overflow": "drop_oldest" })",
                                R"(, { "id": "slow", "network": "can", "binding": "loopback", "channel": "%P%_slow", "bitrate": 10000 })"));
    CanProbe src(p + "_src"), slow(p + "_slow");
    Gateway gw(cfg);
    gw.start();
    for (std::uint32_t i = 1; i <= 10; ++i) src.send(frame(i, {static_cast<std::uint8_t>(i), 0, 0, 0, 0, 0, 0, 0}));
    CHECK(gw.waitIdle(std::chrono::seconds(3)));
    gw.stop();
    const auto sent = slow.get().size();
    CHECK_EQ(sent + gw.counters().queueOverflow.load(), 10u);
    CHECK(gw.counters().queueOverflow.load() >= 5u);
    CHECK_EQ(slow.get().back().id, 10u);  // drop_oldest keeps the newest
}

// ================================================================== diagnostics (SGW-SW-15, GW-DIAG-01)
TEST(sgw_sw_15_diagnostic_request_response_through_tester_interface) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "diagnostics": { "tester_interface": "diag", "response_timeout_ms": 500,
        "targets": [ { "name": "engine", "request_id": "0x7E0", "response_ids": ["0x7E8"], "interfaces": ["dst"] },
                     { "name": "functional", "request_id": "0x7DF", "response_ids": ["0x7E8", "0x7E9"],
                       "interfaces": ["dst", "fd"] } ] })",
                                R"(, { "id": "diag", "network": "can", "binding": "loopback", "channel": "%P%_diag" })"));
    CanProbe tester(p + "_diag"), engineBus(p + "_dst"), chassisBus(p + "_fd");
    // Simulated ECUs answer UDS DiagnosticSessionControl.
    engineBus.onFrame = [&](const replay::CanFrame& f) {
        if (f.id == 0x7E0 || f.id == 0x7DF) engineBus.send(frame(0x7E8, {0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0xAA}));
    };
    chassisBus.onFrame = [&](const replay::CanFrame& f) {
        if (f.id == 0x7DF) chassisBus.send(frame(0x7E9, {0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0xBB}));
    };
    Gateway gw(cfg);
    gw.start();
    tester.send(frame(0x7E0, {0x02, 0x10, 0x03, 0, 0, 0, 0, 0}));  // physical request
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    tester.send(frame(0x7DF, {0x02, 0x10, 0x03, 0, 0, 0, 0, 0}));  // functional request (one-to-many)
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto rx = tester.get();
    CHECK_EQ(rx.size(), std::size_t(3));
    CHECK(rx[0].id == 0x7E8 && rx[0].data[1] == 0x50);
    std::vector<std::uint32_t> ids = {rx[1].id, rx[2].id};
    std::sort(ids.begin(), ids.end());
    CHECK((ids == std::vector<std::uint32_t>{0x7E8, 0x7E9}));
    CHECK_EQ(gw.counters().diagRequests.load(), 2u);
    CHECK_EQ(gw.counters().diagResponses.load(), 3u);
}

TEST(sgw_sw_15_unsolicited_and_late_responses_dropped) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "diagnostics": { "response_timeout_ms": 50,
        "targets": [ { "name": "engine", "request_id": "0x7E0", "response_ids": ["0x7E8"], "interfaces": ["dst"] } ] })"));
    CanProbe engineBus(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    std::vector<GatewayMessage> responses;
    std::mutex mu;
    gw.setDiagnosticResponseHandler([&](const GatewayMessage& m) { std::lock_guard<std::mutex> lk(mu); responses.push_back(m); });
    engineBus.send(frame(0x7E8, {0x03, 0x7F, 0x10, 0x11}));  // no request open -> unsolicited
    CHECK(gw.waitIdle(std::chrono::seconds(1)));
    CHECK(gw.sendDiagnosticRequest(0x7E0, {0x02, 0x3E, 0x00}));  // via the in-process DiagnosticPort
    CHECK(gw.waitIdle(std::chrono::seconds(1)));
    engineBus.send(frame(0x7E8, {0x02, 0x7E, 0x00}));  // in time
    CHECK(gw.waitIdle(std::chrono::seconds(1)));
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    engineBus.send(frame(0x7E8, {0x02, 0x7E, 0x00}));  // after the response timeout
    CHECK(gw.waitIdle(std::chrono::seconds(1)));
    gw.stop();
    CHECK_EQ(engineBus.get().size(), std::size_t(1));  // the request reached the ECU bus (own sends excluded)
    CHECK(responses.size() == 1 && responses[0].id == 0x7E8 && responses[0].payload[1] == 0x7E);
    CHECK_EQ(gw.counters().diagUnsolicited.load(), 2u);
}

// ================================================================== logging & latency (SGW-SW-14/17)
TEST(sgw_sw_14_route_records_and_csv) {
    const std::string p = prefix();
    const std::string csv = (tmpDir() / (p + ".csv")).string();
    const std::string rep = (tmpDir() / (p + ".json")).string();
    auto cfg = mustParse(config(p, R"(
      "routes": [ { "name": "r", "type": "pdu", "source": { "interface": "src", "id": "0x10" },
                    "destinations": [ { "interface": "fd", "length": 12 } ] } ],
      "security": { "rules": [ { "name": "g", "interface": "src", "checks": [ { "type": "length", "min": 1, "max": 8 } ] } ] },
      "log": { "record_path": ")" + csv + R"(", "report_path": ")" + rep + R"(" })"));
    CanProbe src(p + "_src"), fd(p + "_fd");
    Gateway gw(cfg);
    gw.start();
    src.send(frame(0x10, {1, 2}));
    src.send(frame(0x99, {1}));
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto recs = gw.records();
    CHECK_EQ(recs.size(), std::size_t(2));
    const RouteRecord* tx = nullptr;
    for (const auto& r : recs)
        if (r.outcome == Outcome::Transmitted) tx = &r;
    CHECK(tx != nullptr);
    CHECK(tx->rxTime > 0 && tx->txTime > tx->rxTime);
    CHECK_EQ(tx->decision, std::string("route:r"));
    CHECK_EQ(tx->checks, std::string("g/length=pass"));
    CHECK(tx->conversion.find("can->can_fd") != std::string::npos && tx->conversion.find("pad->12") != std::string::npos);
    CHECK_EQ(tx->destInterface, std::string("fd"));
    std::ifstream f(csv);
    std::string header, line;
    std::getline(f, header);
    int rows = 0;
    while (std::getline(f, line)) ++rows;
    CHECK(header.find("decision") != std::string::npos && header.find("latency_us") != std::string::npos);
    CHECK_EQ(rows, 2);
    std::ifstream rf(rep);
    std::stringstream ss;
    ss << rf.rdbuf();
    auto j = json::parse(ss.str());
    CHECK(j.find("counters")->find("transmitted")->asNumber() == 1.0);
    CHECK(j.find("latency_by_traffic_class")->isObject());
}

TEST(sgw_sw_17_latency_per_traffic_class_against_limits) {
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "traffic_classes": { "strict": { "max_latency_ms": 0.001 }, "relaxed": { "max_latency_ms": 1000 } },
      "routes": [
        { "name": "a", "type": "pdu", "source": { "interface": "src", "id": "0x1" },
          "destinations": [ { "interface": "dst" } ], "traffic_class": "strict" },
        { "name": "b", "type": "pdu", "source": { "interface": "src", "id": "0x2" },
          "destinations": [ { "interface": "dst" } ], "traffic_class": "relaxed" } ])"));
    CanProbe src(p + "_src"), dst(p + "_dst");
    Gateway gw(cfg);
    gw.start();
    for (int i = 0; i < 5; ++i) {
        src.send(frame(0x1, {1}));
        src.send(frame(0x2, {2}));
    }
    CHECK(gw.waitIdle(std::chrono::seconds(2)));
    gw.stop();
    auto lat = gw.report();
    const auto* L = lat.find("latency_by_traffic_class");
    CHECK_EQ(L->find("strict")->find("messages")->asNumber(), 5.0);
    CHECK(!L->find("strict")->find("limit_met")->asBool());  // 1 us is not achievable
    CHECK(L->find("relaxed")->find("limit_met")->asBool());
    CHECK_EQ(gw.counters().latencyViolations.load(), 5u);
    CHECK(!lat.find("latency_limits_met")->asBool());
}

// ================================================================== interfaces (GW-IF-01, GW-ARCH-01)
TEST(gw_if_01_socketcan_interface_missing_fails_start) {
#if defined(__linux__)
    const std::string p = prefix();
    auto cfg = mustParse(config(p, R"(
      "default_route": { "destinations": [ { "interface": "dst" } ] })",
                                R"(, { "id": "vc", "network": "can", "binding": "socketcan", "channel": "vcan_nonexist" })"));
    Gateway gw(cfg);
    bool threw = false;
    try {
        gw.start();
    } catch (const InterfaceError&) { threw = true; }
    CHECK(threw);
    CHECK(!gw.running());
#endif
}

// ================================================================== integration: SignalReplay -> Gateway
TEST(integration_signal_replay_feeds_gateway_end_to_end) {
    const std::string p = prefix();
    // Replay: the shipped example, with its output on a private bus.
    replay::ConfigOverrides ov;
    ov.rate = 5.0;
    ov.outputChannel = p + "_vbus";
    ov.reportPath = (tmpDir() / (p + "_replay.json")).string();
    replay::ConfigurationModule rc;
    auto rr = rc.load(kExamples + "/replay_config.json", ov);
    if (!rr.ok()) throw Failure{rr.describeIssues()};

    // Gateway: the shipped example, with every channel renamed to private buses.
    std::ifstream gf(kExamples + "/gateway_config.json");
    std::stringstream gs;
    gs << gf.rdbuf();
    json::Value g = json::parse(gs.str());
    for (auto& i : g.asObject()) {
        if (i.first == "interfaces")
            for (auto& itf : i.second.asArray()) {
                std::string ch = itf.find("channel")->asString();
                itf.set("channel", ch == "vbus0" ? p + "_vbus" : p + "_" + ch);
                itf.asObject().erase(std::remove_if(itf.asObject().begin(), itf.asObject().end(),
                                                    [](const auto& kv) { return kv.first == "capture_path"; }),
                                     itf.asObject().end());
            }
        if (i.first == "log") i.second = json::Value::object();
    }
    auto gr = GatewayConfigParser().parse(json::serialize(g), kExamples);
    if (!gr.ok()) throw Failure{gr.describeIssues()};

    CanProbe powertrain(p + "_pt_bus");
    VirtualProbe backbone(p + "_eth_backbone");
    std::vector<replay::CanFrame> replayed;
    std::mutex mu;

    Gateway gw(gr.config);
    gw.start();
    replay::SignalReplay sr(rc);
    sr.setFrameObserver([&](const replay::FrameRecord& fr) {
        std::lock_guard<std::mutex> lk(mu);
        if (fr.outcome.sent) replayed.push_back(fr.frame.frame);
    });
    sr.start();
    CHECK(sr.wait(std::chrono::milliseconds(20000)));
    CHECK(gw.waitIdle(std::chrono::seconds(10)));
    gw.stop();

    const auto& c = gw.counters();
    CHECK(sr.state() == replay::ReplayState::Completed);
    CHECK_EQ(sr.counters().framesTransmitted.load(), 260u);
    CHECK_EQ(c.received.load(), 260u);  // every replayed frame reached the gateway RxPort
    CHECK_EQ(c.noRoute.load(), 20u);    // EXT_STATUS has no route in this variant (GW-FILT-01)
    CHECK_EQ(c.securityDropped.load(), 0u);
    CHECK_EQ(c.invalid.load(), 0u);
    CHECK_EQ(c.routed.load(), 240u);
    CHECK_EQ(c.forwardCopies.load(), 640u);  // 100 SPEED x 3 + 100 STEER + 20 BMC + 20 DIAG_MUX + 200 LIN signal copies
    CHECK_EQ(c.transmitted.load() + c.queueOverflow.load(), 640u);
    // SPEED frames on the powertrain bus are bit-identical to what the replay sent.
    std::vector<std::string> sentSpeed, ptSpeed;
    {
        std::lock_guard<std::mutex> lk(mu);
        for (const auto& f : replayed)
            if (f.id == 0xB4) sentSpeed.push_back(hex(f));
    }
    for (const auto& f : powertrain.get())
        if (f.id == 0xB4) ptSpeed.push_back(hex(f));
    CHECK_EQ(sentSpeed.size(), std::size_t(100));
    CHECK(sentSpeed == ptSpeed);
    // Backbone carries SOME/IP-encapsulated SPEED and magnetometer messages.
    std::size_t someipSpeed = 0;
    for (const auto& m : backbone.get())
        someipSpeed += m.payload.size() == 24 && m.payload[0] == 0x12 && m.payload[3] == 0x01;
    CHECK_EQ(someipSpeed, std::size_t(100));
}


// ================================================================== ICSim profile (examples/icsim)
TEST(integration_icsim_profile_drives_cluster_like_icsim) {
    // Runs the shipped ICSim configuration with the vcan buses replaced by private
    // in-process buses, and decodes the cluster bus exactly as ICSim does.
    const std::string p = prefix();
    const std::string dir = kExamples + "/icsim";
    replay::ConfigOverrides ov;
    ov.rate = 20.0;
    ov.outputInterface = "loopback";
    ov.outputChannel = p + "_vcan0";
    ov.reportPath = (tmpDir() / (p + "_replay.json")).string();
    replay::ConfigurationModule rc;
    auto rr = rc.load(dir + "/replay_icsim.json", ov);
    if (!rr.ok()) throw Failure{rr.describeIssues()};

    std::ifstream gf(dir + "/gateway_icsim.json");
    std::stringstream gs;
    gs << gf.rdbuf();
    json::Value g = json::parse(gs.str());
    for (auto& kv : g.asObject()) {
        if (kv.first == "interfaces")
            for (auto& itf : kv.second.asArray()) {
                itf.set("binding", "loopback");
                itf.set("channel", p + "_" + itf.find("channel")->asString());
            }
        if (kv.first == "log") kv.second = json::Value::object();
    }
    auto gr = GatewayConfigParser().parse(json::serialize(g), dir);
    if (!gr.ok()) throw Failure{gr.describeIssues()};

    std::mutex mu;
    icsim::ClusterState st;
    long maxMph = 0;
    bool sawLeft = false, sawRight = false, sawAllLocked = false, sawUnlockedAfterLock = false;
    std::size_t leftEdges = 0;
    bool prevLeft = false;
    auto cluster = LoopbackBus::channel(p + "_vcan1");
    auto token = cluster->subscribe([&](const replay::CanFrame& f) {
        std::lock_guard<std::mutex> lk(mu);
        st.apply(f);
        maxMph = std::max(maxMph, st.speedMph);
        sawLeft |= st.left;
        sawRight |= st.right;
        if (st.left && !prevLeft) ++leftEdges;
        prevLeft = st.left;
        bool all = st.doorLocked[0] && st.doorLocked[1] && st.doorLocked[2] && st.doorLocked[3];
        if (all && st.speedKph > 10) sawAllLocked = true;
        if (sawAllLocked && !st.doorLocked[0] && !st.doorLocked[3]) sawUnlockedAfterLock = true;
    });

    Gateway gw(gr.config);
    gw.start();
    replay::SignalReplay sr(rc);
    sr.start();
    CHECK(sr.wait(std::chrono::milliseconds(30000)));
    CHECK(gw.waitIdle(std::chrono::seconds(5)));
    gw.stop();
    cluster->unsubscribe(token);

    CHECK(sr.state() == replay::ReplayState::Completed);
    CHECK_EQ(sr.counters().framesTransmitted.load(), 3150u);  // 2250 SPEED + 900 BODY_STATUS
    const auto& c = gw.counters();
    CHECK_EQ(c.received.load(), 3150u);
    CHECK_EQ(c.securityDropped.load() + c.noRoute.load() + c.invalid.load() + c.queueOverflow.load(), 0u);
    std::lock_guard<std::mutex> lk(mu);
    CHECK_EQ(st.otherFrames, 0u);                 // ICSim's bus carries only the three cluster messages
    CHECK_EQ(st.speedFrames, 2250u);
    CHECK_EQ(st.signalFrames, 1800u);             // two signal routes compose 0x188
    CHECK_EQ(st.doorFrames, 3600u);               // four signal routes compose 0x19B
    CHECK_EQ(maxMph, 75L);                        // 122 km/h peak -> ICSim shows 75 mph
    CHECK(sawLeft && sawRight);
    CHECK(leftEdges >= 10);                       // blinking, not steady on
    CHECK(sawAllLocked && sawUnlockedAfterLock);  // auto-lock while driving, unlock when parked
    CHECK_EQ(st.speedMph, 0L);                    // ends parked
    CHECK(!st.left && !st.right);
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
            std::printf("[ PASS ] %s (%.0f ms)\n", t.name,
                        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        } catch (const Failure& f) {
            ++failed;
            std::printf("[ FAIL ] %s\n    %s\n", t.name, f.msg.c_str());
        } catch (const std::exception& e) {
            ++failed;
            std::printf("[ FAIL ] %s\n    unexpected exception: %s\n", t.name, e.what());
        }
        std::fflush(stdout);
    }
    std::printf("\n%d/%d tests passed, %d checks\n", run - failed, run, g_checks);
    std::error_code ec;
    fs::remove_all(tmpDir(), ec);
    return failed == 0 ? 0 : 1;
}
