// vehicle_sim — runs the CAN Signal Replay Adapter and the Gateway ECU together.
//
//   SignalReplay --output_can_frame--> [bus: replay output channel] --network_input--> Gateway RxPort
//   Gateway TxPort --network_output--> destination networks (CAN, CAN FD, LIN, Ethernet, ...)
//
// The connection is the shared bus: the replay's output.channel (loopback or
// socketcan) must be the channel of a gateway interface with the same binding.
//
//   vehicle_sim --replay-config replay.json --gateway-config gateway.json [--rate 2]
//               [--diag-demo] [--validate-only] [--quiet]
//   vehicle_sim --gateway-config gateway.json        # gateway only, until Ctrl+C
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include "vsecsim/gateway/Gateway.hpp"
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/SignalReplay.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

using namespace vsecsim;

namespace {
std::atomic<bool> g_interrupt{false};
extern "C" void onSignal(int) { g_interrupt = true; }

void usage() {
    std::cout << "Usage: vehicle_sim --gateway-config <gateway.json> [--replay-config <replay.json>] [options]\n"
                 "  --rate <x>        replay-rate override\n"
                 "  --diag-demo       send a UDS DiagnosticSessionControl request through the DiagnosticPort;\n"
                 "                    a simulated engine ECU answers on the target network\n"
                 "  --validate-only   validate both configurations and their connection, then exit\n"
                 "  --quiet           less output\n";
}

// Finds the gateway interface that listens on the replay output (SR-SW-08 -> SGW-SW-02).
const gateway::InterfaceSettings* connectedInterface(const replay::ResolvedReplayConfig& r,
                                                     const gateway::GatewayConfig& g, std::string& why) {
    for (const auto& i : g.interfaces) {
        if (i.channel != r.output.channel) continue;
        const bool sameBus = (r.output.interface == "loopback" && i.binding == "loopback") ||
                             (r.output.interface == "socketcan" && i.binding == "socketcan");
        if (!sameBus) continue;
        if (r.output.mode == replay::CanMode::Fd && i.network != gateway::NetworkType::CanFd) {
            why = "replay sends CAN FD but gateway interface '" + i.id + "' is classic CAN";
            return nullptr;
        }
        return &i;
    }
    why = "no gateway interface listens on replay output " + r.output.interface + ":" + r.output.channel +
          " (add an interface with that binding and channel)";
    return nullptr;
}

// Simulated engine ECU on the diagnostic target bus: answers UDS 0x10 (DiagnosticSessionControl).
struct SimulatedEngineEcu {
    std::shared_ptr<replay::LoopbackBus> bus;
    std::uint64_t token = 0;
    explicit SimulatedEngineEcu(const std::string& channel) : bus(replay::LoopbackBus::channel(channel)) {
        token = bus->subscribe([this](const replay::CanFrame& f) {
            if ((f.id == 0x7E0 || f.id == 0x7DF) && f.len >= 3 && f.data[1] == 0x10) {
                replay::CanFrame r;
                r.id = 0x7E8;
                r.len = 8;
                const std::uint8_t resp[8] = {0x06, 0x50, f.data[2], 0x00, 0x32, 0x01, 0xF4, 0xAA};
                for (int i = 0; i < 8; ++i) r.data[i] = resp[i];
                bus->publish(r, token);
            }
        });
    }
    ~SimulatedEngineEcu() { bus->unsubscribe(token); }
};
}  // namespace

int main(int argc, char** argv) {
    std::string replayPath, gatewayPath;
    replay::ConfigOverrides ov;
    bool validateOnly = false, diagDemo = false, quiet = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&]() -> std::string {
            if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); }
            return argv[++i];
        };
        if (a == "--replay-config") replayPath = need();
        else if (a == "--gateway-config") gatewayPath = need();
        else if (a == "--rate") ov.rate = std::strtod(need().c_str(), nullptr);
        else if (a == "--diag-demo") diagDemo = true;
        else if (a == "--validate-only") validateOnly = true;
        else if (a == "--quiet") quiet = true;
        else if (a == "--help" || a == "-h") { usage(); return 0; }
        else { std::cerr << "unknown argument '" << a << "'\n"; usage(); return 2; }
    }
    if (gatewayPath.empty()) { usage(); return 2; }

    gateway::GatewayConfigResult gr = gateway::GatewayConfigParser().parseFile(gatewayPath);
    if (!gr.ok()) {
        std::cerr << "Gateway configuration invalid (" << gr.issues.size() << " issue(s)):\n" << gr.describeIssues();
        return 3;
    }
    std::cerr << "Gateway configuration OK: " << gr.config->snapshotId << ", variant '" << gr.config->variant << "', "
              << gr.config->interfaces.size() << " interface(s), " << gr.config->routes.size() << " route(s)\n";

    replay::ConfigurationModule replayCfg;
    if (!replayPath.empty()) {
        replay::ConfigResult rr = replayCfg.load(replayPath, ov);
        if (!rr.ok()) {
            std::cerr << "Replay configuration invalid (" << rr.issues.size() << " issue(s)):\n" << rr.describeIssues();
            return 3;
        }
        std::string why;
        const gateway::InterfaceSettings* link = connectedInterface(*rr.config, *gr.config, why);
        if (!link) {
            std::cerr << "Replay and gateway are not connected: " << why << "\n";
            return 3;
        }
        std::cerr << "Replay configuration OK: " << rr.config->snapshotId << "; output " << rr.config->output.interface
                  << ":" << rr.config->output.channel << " -> gateway interface '" << link->id << "'\n";
        for (const auto& src : rr.config->sources) {
            const replay::SourceFormat* f = replay::SourceAdapterRegistry::instance().find(src.format);
            if (f && f->live) {
                const auto* ch = src.options.find("channel");
                std::cerr << "Replay input: live stream '" << src.id << "' on "
                          << (ch && ch->isString() ? ch->asString() : std::string("?"))
                          << " (frames are streamed to the gateway as they arrive; Ctrl+C to stop)\n";
            }
        }
    }
    if (validateOnly) return 0;

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    gateway::Gateway gw(gr.config);
    std::mutex txMu;
    std::map<std::string, std::uint64_t> txPerInterface;
    gw.setTransmitObserver([&](const std::string& iface, const gateway::GatewayMessage&) {
        std::lock_guard<std::mutex> lk(txMu);
        ++txPerInterface[iface];
    });
    try {
        gw.start();
    } catch (const std::exception& e) {
        std::cerr << "Gateway failed to start: " << e.what() << "\n";
        return 4;
    }

    // Optional diagnostic demonstration through the DiagnosticPort.
    std::unique_ptr<SimulatedEngineEcu> ecu;
    std::atomic<int> diagResponses{0};
    if (diagDemo) {
        if (!gr.config->diagnostics.enabled || gr.config->diagnostics.targets.empty()) {
            std::cerr << "--diag-demo needs a 'diagnostics' section\n";
        } else {
            const auto& t = gr.config->diagnostics.targets.front();
            const gateway::InterfaceSettings* ti = gr.config->findInterface(t.interfaces.front());
            if (ti && ti->binding == "loopback") ecu = std::make_unique<SimulatedEngineEcu>(ti->channel);
            gw.setDiagnosticResponseHandler([&](const gateway::GatewayMessage& m) {
                ++diagResponses;
                std::cerr << "DiagnosticPort <- response " << m.idString() << " " << gateway::hexBytes(m.payload) << "\n";
            });
            std::cerr << "DiagnosticPort -> request 0x" << std::hex << t.requestId << std::dec
                      << " 02 10 03 (DiagnosticSessionControl, extended session) to '" << t.name << "'\n";
            gw.sendDiagnosticRequest(t.requestId, {0x02, 0x10, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00});
        }
    }

    int rc = 0;
    if (!replayPath.empty()) {
        replay::SignalReplay sr(replayCfg);
        try {
            sr.start();
        } catch (const std::exception& e) {
            std::cerr << "Replay failed to start: " << e.what() << "\n";
            gw.stop();
            return 4;
        }
        auto last = std::chrono::steady_clock::now();
        while (!sr.wait(std::chrono::milliseconds(100))) {
            if (g_interrupt) { std::cerr << "\ninterrupt: stopping\n"; sr.stop(); g_interrupt = false; }
            if (!quiet && std::chrono::steady_clock::now() - last > std::chrono::seconds(1)) {
                const auto& g = gw.counters();
                std::fprintf(stderr, "[replay %s] tx=%llu | [gateway] rx=%llu fwd=%llu tx=%llu dropped=%llu\n",
                             replay::toString(sr.state()), (unsigned long long)sr.counters().framesTransmitted.load(),
                             (unsigned long long)g.received.load(), (unsigned long long)g.forwardCopies.load(),
                             (unsigned long long)g.transmitted.load(),
                             (unsigned long long)(g.invalid + g.securityDropped + g.noRoute + g.transformFailed +
                                                  g.queueOverflow + g.transmitFailed + g.diagUnsolicited));
                last = std::chrono::steady_clock::now();
            }
        }
        gw.waitIdle(std::chrono::milliseconds(3000));
        const auto rep = sr.report();
        std::cerr << "\nReplay session " << rep.find("session_id")->asString() << ": " << rep.find("state")->asString()
                  << ", frames transmitted to the gateway: " << sr.counters().framesTransmitted.load() << "\n";
        if (sr.state() == replay::ReplayState::Failed) rc = 1;
    } else {
        std::cerr << "Gateway running (no replay configured). Ctrl+C to stop.\n";
        while (!g_interrupt) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (diagDemo) gw.waitIdle(std::chrono::milliseconds(500));
    gw.stop();

    const auto& c = gw.counters();
    std::cerr << "Gateway: received " << c.received << ", routed " << c.routed << ", copies " << c.forwardCopies
              << ", transmitted " << c.transmitted << "\n"
              << "  dropped: invalid " << c.invalid << ", security " << c.securityDropped << ", no_route " << c.noRoute
              << ", conversion " << c.transformFailed << ", queue_overflow " << c.queueOverflow << ", tx_failed "
              << c.transmitFailed << ", unsolicited_diag " << c.diagUnsolicited << "\n"
              << "  diagnostics: requests " << c.diagRequests << ", responses " << c.diagResponses << "\n";
    {
        std::lock_guard<std::mutex> lk(txMu);
        for (const auto& kv : txPerInterface) std::cerr << "  TxPort " << kv.first << ": " << kv.second << " frame(s)\n";
    }
    const vsecsim::replay::json::Value gwReport = gw.report();
    const auto* lat = gwReport.find("latency_by_traffic_class");
    for (const auto& kv : lat->asObject()) {
        const auto* n = kv.second.find("messages");
        if (!n || n->asNumber() == 0) continue;
        std::fprintf(stderr, "  latency %-10s n=%-5.0f p99=%8.1f us  max=%8.1f us  limit=%8.1f us  %s\n",
                     kv.first.c_str(), n->asNumber(), kv.second.find("p99_latency_us")->asNumber(),
                     kv.second.find("max_latency_us")->asNumber(), kv.second.find("max_latency_limit_us")->asNumber(),
                     kv.second.find("limit_met")->asBool() ? "met" : "EXCEEDED");
    }
    if (!gr.config->log.reportPath.empty()) std::cerr << "Gateway report: " << gr.config->log.reportPath << "\n";
    if (diagDemo && diagResponses == 0) {
        std::cerr << "Diagnostic demo: no response received\n";
        rc = 1;
    }
    return rc;
}
