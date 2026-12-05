// Live CAN stream: SignalReplay reads a stream of CAN frames from a bus
// ("can_live" source) and streams them on to the Gateway over a CAN bus.
// CI has no vcan, so the in-process loopback binding stands in for SocketCAN;
// the replay and gateway code paths are the same apart from the bus backend.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "icsim/IcsimDecoder.hpp"
#include "vsecsim/gateway/Gateway.hpp"
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/SignalReplay.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

using namespace vsecsim;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
using replay::json::Value;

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

namespace {
const std::string kExamples = VSECSIM_EXAMPLES_DIR;
int g_unique = 0;
std::string unique(const std::string& s) { return s + std::to_string(++g_unique); }

std::string readFile(const std::string& p) {
    std::ifstream f(p);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

replay::CanFrame frame(std::uint32_t id, std::vector<std::uint8_t> d) {
    replay::CanFrame f;
    f.id = id;
    f.len = static_cast<std::uint8_t>(d.size());
    for (std::size_t i = 0; i < d.size(); ++i) f.data[i] = d[i];
    return f;
}

// A minimal live replay config on in-process buses.
Value liveConfig(const std::string& inBus, const std::string& outBus, Value extraOptions = Value::object()) {
    Value c = replay::json::parse(R"({
      "config_version": "live-test",
      "sources": [ { "id": "live", "format": "can_live", "options": { "binding": "loopback" } } ],
      "dbc": { "path": ")" + kExamples + R"(/vehicle_sample.dbc" },
      "grouping": { "mode": "timestamp_window", "window_ms": 0, "incomplete_policy": "reject" },
      "replay": { "rate": 1.0, "min_rate": 1.0, "max_rate": 1.0 },
      "timing": { "max_deviation_ms": 5, "action": "report" },
      "output": { "interface": "loopback", "bitrate": 500000, "mode": "can" },
      "transmit_failure": { "send_timeout_ms": 20, "max_retries": 0, "on_exhausted": "continue" }
    })");
    for (auto& kv : c.asObject()) {
        if (kv.first == "sources") {
            Value& opts = const_cast<Value&>(*kv.second.asArray()[0].find("options"));
            opts.set("channel", inBus);
            for (const auto& e : extraOptions.asObject()) opts.set(e.first, e.second);
        }
        if (kv.first == "output") kv.second.set("channel", outBus);
    }
    return c;
}

replay::ConfigResult parseReplay(const Value& c) {
    return replay::ConfigurationParserValidator().parse(replay::json::serialize(c), kExamples);
}

std::shared_ptr<const replay::ResolvedReplayConfig> mustParse(const Value& c) {
    auto r = parseReplay(c);
    if (!r.ok()) throw Failure{"replay config unexpectedly invalid:\n" + r.describeIssues()};
    return r.config;
}

bool hasIssue(const replay::ConfigResult& r, const std::string& prefix) {
    for (const auto& i : r.issues)
        if (i.field.rfind(prefix, 0) == 0) return true;
    return false;
}

struct BusProbe {
    std::shared_ptr<replay::LoopbackBus> bus;
    std::uint64_t token;
    mutable std::mutex mu;
    std::vector<std::pair<replay::CanFrame, Clock::time_point>> rx;
    explicit BusProbe(const std::string& ch) : bus(replay::LoopbackBus::channel(ch)) {
        token = bus->subscribe([this](const replay::CanFrame& f) {
            std::lock_guard<std::mutex> lk(mu);
            rx.emplace_back(f, Clock::now());
        });
    }
    ~BusProbe() { bus->unsubscribe(token); }
    std::vector<std::pair<replay::CanFrame, Clock::time_point>> get() const {
        std::lock_guard<std::mutex> lk(mu);
        return rx;
    }
};
}  // namespace

// ================================================================== configuration rules
TEST(cfg_live_source_rules) {
    CHECK(parseReplay(liveConfig("a", "b")).ok());  // no 'path' needed for a live stream

    Value withPath = liveConfig("a", "b");
    const_cast<Value&>(withPath.find("sources")->asArray()[0]).set("path", "x.log");
    CHECK(hasIssue(parseReplay(withPath), "sources[0].path"));

    Value mixed = liveConfig("a", "b");
    const_cast<Value&>(*mixed.find("sources")).push(replay::json::parse(
        R"({"id":"file","format":"candump_log","path":")" + kExamples + R"(/ecu_trace.log"})"));
    CHECK(hasIssue(parseReplay(mixed), "sources"));

    Value fast = liveConfig("a", "b");
    Value& rp = const_cast<Value&>(*fast.find("replay"));
    rp.set("rate", 2.0);
    rp.set("max_rate", 4.0);
    CHECK(hasIssue(parseReplay(fast), "replay.rate"));

    CHECK(hasIssue(parseReplay(liveConfig("same", "same")), "sources[0].options.channel"));  // feedback loop

    Value noChannel = liveConfig("a", "b");
    Value& o = const_cast<Value&>(*noChannel.find("sources")->asArray()[0].find("options"));
    o.asObject().erase(std::remove_if(o.asObject().begin(), o.asObject().end(),
                                      [](const auto& kv) { return kv.first == "channel"; }),
                       o.asObject().end());
    CHECK(hasIssue(parseReplay(noChannel), "sources[0].options.channel"));

    Value bad = liveConfig("a", "b", replay::json::parse(R"({"binding":"carrier_pigeon","bogus":1})"));
    auto r = parseReplay(bad);
    CHECK(hasIssue(r, "sources[0].options.binding"));
    CHECK(hasIssue(r, "sources[0].options.bogus"));
}

TEST(shipped_icsim_controls_configs_are_live_and_valid) {
    auto rr = replay::ConfigurationParserValidator().parseFile(kExamples + "/icsim_controls/replay_icsim_controls.json");
    if (!rr.ok()) throw Failure{rr.describeIssues()};
    CHECK_EQ(rr.config->sources[0].format, std::string("can_live"));
    CHECK(rr.config->sources[0].options.find("channel")->asString() == "vcan0");
    CHECK(rr.config->output.channel == "vcan1");
    auto gr = gateway::GatewayConfigParser().parseFile(kExamples + "/icsim_controls/gateway_icsim_controls_live.json");
    if (!gr.ok()) throw Failure{gr.describeIssues()};
    CHECK(gr.config->findInterface("replay_can")->channel == "vcan1");
}

// ================================================================== live adapter
TEST(live_adapter_reports_input_overflow) {
    const std::string bus = unique("ovf");
    replay::SourceSettings s;
    s.id = "live";
    s.format = "can_live";
    s.options = replay::json::parse(R"({"binding":"loopback","channel":")" + bus + R"(","queue_capacity":16})");
    replay::LiveCanAdapter a(s, nullptr);
    a.open();
    auto b = replay::LoopbackBus::channel(bus);
    for (int i = 0; i < 40; ++i) b->publish(frame(0x100, {static_cast<std::uint8_t>(i)}));
    replay::SourceRecord r;
    CHECK(a.next(r) && !r.ok);
    CHECK(r.error.find("24 frame(s) dropped") != std::string::npos);
    int frames = 0;
    for (int i = 0; i < 16 && a.next(r); ++i) frames += r.ok;  // the 16 frames that fit in the queue
    CHECK_EQ(frames, 16);
    a.interrupt();  // stop: next() returns at once instead of waiting for more traffic
    CHECK(!a.next(r));
}

// ================================================================== end to end
namespace {
struct LiveRun {
    std::shared_ptr<const replay::ResolvedReplayConfig> rcfg;
    std::shared_ptr<const gateway::GatewayConfig> gcfg;
};

// ICSim controls emulator (controls.c encodings/cadence), publishing live on `bus`.
struct ControlsEmulator {
    std::shared_ptr<replay::LoopbackBus> bus;
    bool background;
    std::mutex mu;
    std::map<std::string, Clock::time_point> sentAt;
    std::uint64_t controller = 0, backgroundFrames = 0;
    ControlsEmulator(const std::string& ch, bool bg) : bus(replay::LoopbackBus::channel(ch)), background(bg) {}

    void run(std::chrono::milliseconds duration) {
        std::mt19937 rng(7);
        const std::uint32_t bgIds[] = {0x039, 0x095, 0x133, 0x13C, 0x143, 0x158, 0x161, 0x164, 0x166, 0x17C,
                                       0x18E, 0x1A4, 0x1AA, 0x1B0, 0x1CF, 0x1D0, 0x1DC, 0x21E, 0x294, 0x305};
        double mph = 0;
        std::uint8_t signal = 0, doors = 0x0F;
        auto t0 = Clock::now(), next = t0;
        auto send = [&](const replay::CanFrame& f, bool ctl) {
            {
                std::lock_guard<std::mutex> lk(mu);
                if (ctl) {
                    ++controller;
                    sentAt.emplace(f.toCandump(), Clock::now());
                } else {
                    ++backgroundFrames;
                }
            }
            bus->publish(f);
        };
        for (int ms = 0; Clock::now() - t0 < duration; ++ms) {
            if (ms >= 300 && ms < 1800) mph = std::min(60.0, mph + 1.2);
            if (ms >= 1800) mph = std::max(0.0, mph - 2.5);
            const bool turning = ms >= 500 && ms < 1500;
            if (ms == 1000) { doors &= static_cast<std::uint8_t>(~0x05); send(frame(icsim::kDoorId, {0, 0, doors}), true); }
            if (ms == 1600) { doors = 0x0F; send(frame(icsim::kDoorId, {0, 0, doors}), true); }
            if (ms % 10 == 0) {
                replay::CanFrame f = frame(icsim::kSpeedId, {0, 0, 0, 0, 0});
                if (mph <= 0) { f.data[3] = 1; f.data[4] = static_cast<std::uint8_t>(100 + rng() % 255); }
                else {
                    int kph = static_cast<int>((mph / 0.6213751) * 100);
                    f.data[3] = static_cast<std::uint8_t>(kph >> 8);
                    f.data[4] = static_cast<std::uint8_t>(kph);
                }
                send(f, true);
            }
            if (ms % 500 == 0) {
                signal = turning ? static_cast<std::uint8_t>(signal ^ 1) : 0;
                send(frame(icsim::kSignalId, {signal, 0, 0}), true);
            }
            if (background) {
                replay::CanFrame f = frame(bgIds[rng() % 20], {0, 0, 0, 0, 0, 0, 0, 0});
                for (int i = 0; i < 8; ++i) f.data[i] = static_cast<std::uint8_t>(rng());
                send(f, false);
            }
            next += std::chrono::milliseconds(1);
            std::this_thread::sleep_until(next);
        }
    }
};

void runIcsimControls(bool background) {
    const std::string ctl = unique("ctl"), rbus = unique("rbus"), cbus = unique("cluster");
    // Shipped configs, with SocketCAN buses swapped for in-process ones.
    Value rj = replay::json::parse(readFile(kExamples + "/icsim_controls/replay_icsim_controls.json"));
    for (auto& kv : rj.asObject()) {
        if (kv.first == "sources") {
            Value& o = const_cast<Value&>(*kv.second.asArray()[0].find("options"));
            o.set("binding", "loopback");
            o.set("channel", ctl);
        }
        if (kv.first == "output") { kv.second.set("interface", "loopback"); kv.second.set("channel", rbus); }
        if (kv.first == "report") kv.second = Value::object();
    }
    Value gj = replay::json::parse(readFile(kExamples + "/icsim_controls/gateway_icsim_controls_live.json"));
    for (auto& kv : gj.asObject()) {
        if (kv.first == "interfaces")
            for (auto& itf : kv.second.asArray()) {
                itf.set("binding", "loopback");
                itf.set("channel", itf.find("channel")->asString() == "vcan1" ? rbus : cbus);
            }
        if (kv.first == "log") kv.second = Value::object();
    }
    replay::ConfigurationModule rc;
    auto rr = rc.loadFromString(replay::json::serialize(rj), kExamples + "/icsim_controls");
    if (!rr.ok()) throw Failure{rr.describeIssues()};
    auto gr = gateway::GatewayConfigParser().parse(replay::json::serialize(gj), kExamples + "/icsim_controls");
    if (!gr.ok()) throw Failure{gr.describeIssues()};

    icsim::ClusterState cluster;
    std::mutex cmu;
    std::vector<std::pair<std::string, Clock::time_point>> clusterRx;
    bool sawLeft = false, sawUnlock = false;
    long peak = 0;
    auto cb = replay::LoopbackBus::channel(cbus);
    auto token = cb->subscribe([&](const replay::CanFrame& f) {
        std::lock_guard<std::mutex> lk(cmu);
        clusterRx.emplace_back(f.toCandump(), Clock::now());
        cluster.apply(f);
        sawLeft |= cluster.left;
        sawUnlock |= !cluster.doorLocked[0] && cluster.doorLocked[1] && !cluster.doorLocked[2];
        peak = std::max(peak, cluster.speedMph);
    });

    gateway::Gateway gw(gr.config);
    gw.start();
    replay::SignalReplay sr(rc);
    sr.start();
    ControlsEmulator controls(ctl, background);
    controls.run(std::chrono::milliseconds(2600));  // ICSim controls window in use
    CHECK(gw.waitIdle(std::chrono::seconds(3)));
    CHECK(!sr.finished());  // a live stream does not end by itself
    sr.stop();               // Ctrl+C
    CHECK(sr.wait(std::chrono::milliseconds(2000)));
    gw.stop();
    cb->unsubscribe(token);

    const auto& rcn = sr.counters();
    const auto& g = gw.counters();
    std::printf("    [%s] controls sent %llu (+%llu background) | replay received %llu, streamed %llu | gateway rx %llu, "
                "to cluster %llu, dropped no_route %llu\n",
                background ? "background" : "-X", (unsigned long long)controls.controller,
                (unsigned long long)controls.backgroundFrames, (unsigned long long)rcn.recordsReceived.load(),
                (unsigned long long)rcn.framesTransmitted.load(), (unsigned long long)g.received.load(),
                (unsigned long long)g.transmitted.load(), (unsigned long long)g.noRoute.load());
    CHECK(sr.state() == replay::ReplayState::Stopped);
    CHECK_EQ(rcn.recordsReceived.load(), controls.controller + controls.backgroundFrames);  // nothing lost
    CHECK_EQ(rcn.recordsRejected.load(), 0u);
    CHECK_EQ(rcn.framesTransmitted.load(), rcn.recordsReceived.load());
    CHECK_EQ(g.received.load(), rcn.framesTransmitted.load());
    CHECK_EQ(g.transmitted.load(), controls.controller);
    CHECK_EQ(g.noRoute.load(), controls.backgroundFrames);
    CHECK(cluster.otherFrames == 0u);
    CHECK(sawLeft && sawUnlock);
    CHECK(peak >= 58 && peak <= 60);
    CHECK(cluster.doorLocked[0] && cluster.doorLocked[3] && !cluster.left);

    // controls -> cluster latency (replay stream + gateway), controller frames
    std::vector<double> lat;
    {
        std::lock_guard<std::mutex> lk(controls.mu), lk2(cmu);
        std::map<std::string, Clock::time_point> firstRx;
        for (const auto& r : clusterRx) firstRx.emplace(r.first, r.second);
        for (const auto& kv : controls.sentAt) {
            auto it = firstRx.find(kv.first);
            if (it != firstRx.end()) lat.push_back(std::chrono::duration<double, std::milli>(it->second - kv.second).count());
        }
    }
    std::sort(lat.begin(), lat.end());
    CHECK(lat.size() > 100);
    const double p50 = lat[lat.size() / 2], p99 = lat[lat.size() * 99 / 100];
    const Value rep = sr.report();
    std::printf("    [%s] controls -> cluster latency p50 %.3f ms, p99 %.3f ms, max %.3f ms; replay forwarding p99 %.1f us\n",
                background ? "background" : "-X", p50, p99, lat.back(),
                rep.find("timing")->find("p99_abs_deviation_us")->asNumber());
    CHECK(p99 < 3.0);  // no read-ahead: each frame is streamed as soon as it arrives
    CHECK_EQ(rep.find("input_mode")->asString(), std::string("live_stream"));
}
}  // namespace

TEST(icsim_controls_stream_through_replay_to_gateway_with_background) { runIcsimControls(true); }
TEST(icsim_controls_stream_through_replay_to_gateway_without_background) { runIcsimControls(false); }

TEST(live_decoded_signals_are_validated_and_reencoded) {
    const std::string in = unique("dec_in"), out = unique("dec_out");
    auto cfg = mustParse(liveConfig(in, out, replay::json::parse(R"({"decode_with_dbc":true})")));
    BusProbe probe(out);
    replay::SignalReplay sr(cfg);
    sr.start();
    auto bus = replay::LoopbackBus::channel(in);
    std::uint8_t p[8];
    std::vector<replay::EncodeError> errs;
    std::vector<std::string> sent;
    for (int i = 0; i < 20; ++i) {
        replay::DbcDatabase::encode(*cfg->dbc->findByName("SPEED"),
                                    {{"ENCODER", i}, {"SPEED", 10.0 + i}, {"CHECKSUM", 3}}, p, 8, errs);
        replay::CanFrame f = frame(0xB4, std::vector<std::uint8_t>(p, p + 8));
        sent.push_back(f.toCandump());
        bus->publish(f);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    bus->publish(frame(0xB4, {0, 0, 0, 0, 1, 0x75, 0x30, 0}));  // SPEED raw 30000 = 300 km/h > 250: rejected
    bus->publish(frame(0x7AA, {1, 2, 3}));                        // not in the DBC: rejected (unknown_frames=reject)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    sr.stop();
    CHECK(sr.wait(std::chrono::milliseconds(2000)));
    auto rx = probe.get();
    CHECK_EQ(rx.size(), std::size_t(20));
    for (std::size_t i = 0; i < rx.size(); ++i) CHECK_EQ(rx[i].first.toCandump(), sent[i]);  // decode -> encode is exact
    CHECK_EQ(sr.counters().recordsRejected.load(), 2u);  // SPEED out of range (1 signal) + unknown frame
    CHECK_EQ(sr.counters().groupsFormed.load(), 20u);
    bool rangeReason = false, unknownReason = false;
    const Value rep = sr.report();
    for (const auto& i : rep.find("issues")->asArray()) {
        rangeReason |= i.find("reason")->asString().find("outside configured range") != std::string::npos;
        unknownReason |= i.find("reason")->asString().find("not found in DBC") != std::string::npos;
    }
    CHECK(rangeReason && unknownReason);
}

TEST(live_ids_filter_and_unknown_frames_ignore) {
    const std::string in = unique("flt_in"), out = unique("flt_out");
    auto cfg = mustParse(liveConfig(in, out, replay::json::parse(R"({"ids":["0x244","0x188"]})")));
    BusProbe probe(out);
    replay::SignalReplay sr(cfg);
    sr.start();
    auto bus = replay::LoopbackBus::channel(in);
    for (std::uint32_t id : {0x244u, 0x111u, 0x188u, 0x222u, 0x244u}) bus->publish(frame(id, {1, 2, 3, 4, 5}));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    sr.stop();
    CHECK(sr.wait(std::chrono::milliseconds(2000)));
    auto rx = probe.get();
    CHECK_EQ(rx.size(), std::size_t(3));
    CHECK_EQ(sr.counters().recordsReceived.load(), 3u);  // filtered frames never enter the session
}

TEST(live_idle_timeout_completes_session) {
    const std::string in = unique("idle_in"), out = unique("idle_out");
    auto cfg = mustParse(liveConfig(in, out, replay::json::parse(R"({"idle_timeout_s":0.3})")));
    BusProbe probe(out);
    replay::SignalReplay sr(cfg);
    auto t0 = Clock::now();
    sr.start();
    auto bus = replay::LoopbackBus::channel(in);
    for (int i = 0; i < 5; ++i) bus->publish(frame(0x300, {static_cast<std::uint8_t>(i)}));
    CHECK(sr.wait(std::chrono::milliseconds(3000)));  // ends on its own once the stream goes quiet
    const double s = std::chrono::duration<double>(Clock::now() - t0).count();
    CHECK(sr.state() == replay::ReplayState::Completed);
    CHECK(s >= 0.25 && s < 1.5);
    CHECK_EQ(probe.get().size(), std::size_t(5));
}

TEST(live_stop_returns_promptly_on_a_quiet_stream) {
    auto cfg = mustParse(liveConfig(unique("quiet_in"), unique("quiet_out")));
    replay::SignalReplay sr(cfg);
    sr.start();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    auto t0 = Clock::now();
    sr.stop();
    CHECK(sr.wait(std::chrono::milliseconds(1000)));
    const double stopMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    CHECK(stopMs < 500.0);
    CHECK(sr.state() == replay::ReplayState::Stopped);
}

TEST(live_socketcan_source_missing_interface_fails_start) {
#if defined(__linux__)
    Value c = liveConfig("vcan_nonexist", "out_x");
    Value& o = const_cast<Value&>(*c.find("sources")->asArray()[0].find("options"));
    o.set("binding", "socketcan");
    auto cfg = mustParse(c);
    replay::SignalReplay sr(cfg);
    bool threw = false;
    try {
        sr.start();
    } catch (const std::exception& e) {
        threw = std::string(e.what()).find("vcan_nonexist") != std::string::npos ||
                std::string(e.what()).find("PF_CAN") != std::string::npos;
    }
    CHECK(threw);
    CHECK(sr.state() == replay::ReplayState::Failed);
#endif
}

int main(int argc, char** argv) {
    std::string filter = argc > 1 ? argv[1] : "";
    int failed = 0, run = 0;
    for (const auto& t : registry()) {
        if (!filter.empty() && std::string(t.name).find(filter) == std::string::npos) continue;
        ++run;
        auto t0 = Clock::now();
        try {
            t.fn();
            std::printf("[ PASS ] %s (%.0f ms)\n", t.name, std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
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
    return failed == 0 ? 0 : 1;
}
