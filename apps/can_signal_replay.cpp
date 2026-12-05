// can_signal_replay — command-line front end for the SignalReplay component.
//
//   can_signal_replay --config replay_config.json [--rate 2.0] [--report out.json]
//                     [--interface loopback|socketcan|candump_file] [--channel vcan0]
//                     [--validate-only] [--interactive] [--quiet] [--list]
//
// Interactive commands (stdin, with --interactive): p = pause, r = resume,
// s = stop, ? = status. Ctrl+C stops the session cleanly.
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/ConfigurationModule.hpp"
#include "vsecsim/replay/SignalReplay.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

using namespace vsecsim::replay;

namespace {
std::atomic<bool> g_interrupt{false};
extern "C" void onSignal(int) { g_interrupt = true; }

void usage() {
    std::cout << "Usage: can_signal_replay --config <file.json> [options]\n"
                 "  --rate <x>           replay-rate multiplier (validated against min/max_rate)\n"
                 "  --report <path>      write the session report JSON here\n"
                 "  --interface <name>   override output.interface\n"
                 "  --channel <name>     override output.channel\n"
                 "  --validate-only      validate the configuration and exit\n"
                 "  --interactive        read p/r/s/? commands from stdin\n"
                 "  --quiet              no progress output\n"
                 "  --list               list source formats and CAN interfaces\n";
}

void printStatus(const SignalReplay& r) {
    const auto& c = r.counters();
    std::fprintf(stderr,
                 "[%s] read=%llu accepted=%llu rejected=%llu grouped=%llu encoded=%llu tx=%llu retried=%llu "
                 "failed=%llu timing_violations=%llu\n",
                 toString(r.state()), (unsigned long long)c.recordsReceived.load(),
                 (unsigned long long)c.recordsAccepted.load(), (unsigned long long)c.recordsRejected.load(),
                 (unsigned long long)c.groupsFormed.load(), (unsigned long long)c.framesEncoded.load(),
                 (unsigned long long)c.framesTransmitted.load(), (unsigned long long)c.transmitRetries.load(),
                 (unsigned long long)c.framesFailed.load(), (unsigned long long)c.timingViolations.load());
}
}  // namespace

int main(int argc, char** argv) {
    std::string configPath;
    ConfigOverrides ov;
    bool validateOnly = false, interactive = false, quiet = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--config") configPath = need("--config");
        else if (a == "--rate") {
            std::string v = need("--rate");
            char* end = nullptr;
            double d = std::strtod(v.c_str(), &end);
            if (*end != '\0') { std::cerr << "invalid --rate '" << v << "'\n"; return 2; }
            ov.rate = d;
        } else if (a == "--report") ov.reportPath = need("--report");
        else if (a == "--interface") ov.outputInterface = need("--interface");
        else if (a == "--channel") ov.outputChannel = need("--channel");
        else if (a == "--validate-only") validateOnly = true;
        else if (a == "--interactive") interactive = true;
        else if (a == "--quiet") quiet = true;
        else if (a == "--list") {
            std::cout << "Source formats:\n";
            for (const auto& f : SourceAdapterRegistry::instance().formats())
                std::cout << "  " << f << " - " << SourceAdapterRegistry::instance().find(f)->description << "\n";
            std::cout << "CAN interfaces:\n";
            for (const auto& n : CanTransportRegistry::instance().names())
                std::cout << "  " << n << " - " << CanTransportRegistry::instance().find(n)->description << "\n";
            return 0;
        } else if (a == "--help" || a == "-h") { usage(); return 0; }
        else { std::cerr << "unknown argument '" << a << "'\n"; usage(); return 2; }
    }
    if (configPath.empty()) { usage(); return 2; }

    // ConfigurationModule: CFG-SW-02 — replay never starts on invalid configuration.
    ConfigurationModule cfgModule;
    ConfigResult cr = cfgModule.load(configPath, ov);
    if (!cr.ok()) {
        std::cerr << "Configuration invalid (" << cr.issues.size() << " issue(s)); replay not started:\n"
                  << cr.describeIssues();
        return 3;
    }
    const auto& cfg = *cr.config;
    if (!quiet || validateOnly)
        std::cerr << "Configuration OK: snapshot " << cfg.snapshotId << " (version " << cfg.configVersion << "), "
                  << cfg.sources.size() << " source(s), DBC " << cfg.dbc->messages().size() << " message(s), output "
                  << cfg.output.interface << ":" << cfg.output.channel << ", rate " << cfg.replay.rate << "x\n";
    if (validateOnly) return 0;

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    SignalReplay replay(cfgModule);
    try {
        replay.start();
    } catch (const std::exception& e) {
        std::cerr << "Replay failed to start: " << e.what() << "\n";
        return 4;
    }

    if (interactive) {
        std::thread([&replay] {
            std::string line;
            while (std::getline(std::cin, line)) {
                if (line == "p") std::cerr << (replay.pause() ? "paused\n" : "cannot pause now\n");
                else if (line == "r") std::cerr << (replay.resume() ? "resumed\n" : "not paused\n");
                else if (line == "s") { replay.stop(); break; }
                else if (line == "?") printStatus(replay);
            }
        }).detach();
    }

    auto lastPrint = std::chrono::steady_clock::now();
    while (!replay.wait(std::chrono::milliseconds(100))) {
        if (g_interrupt) {
            std::cerr << "\ninterrupt: stopping replay\n";
            replay.stop();
            g_interrupt = false;
        }
        if (!quiet && std::chrono::steady_clock::now() - lastPrint > std::chrono::seconds(1)) {
            printStatus(replay);
            lastPrint = std::chrono::steady_clock::now();
        }
    }

    vsecsim::replay::json::Value rep = replay.report();
    if (!quiet) {
        printStatus(replay);
        std::cerr << "Session " << rep.find("session_id")->asString() << " ended: "
                  << rep.find("state")->asString() << " (" << rep.find("end_reason")->asString() << ")\n";
        if (!cfg.report.path.empty()) std::cerr << "Report written to " << cfg.report.path << "\n";
    }
    switch (replay.state()) {
        case ReplayState::Completed: return 0;
        case ReplayState::Stopped: return 0;
        default: return 1;
    }
}
