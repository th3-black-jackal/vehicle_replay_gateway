// icsim_monitor — headless view of what ICSim would display.
//
//   icsim_monitor vcan1                      # SocketCAN (Linux)
//   icsim_monitor vcan1 --duration 30        # stop after 30 s
//   icsim_monitor vbus1 --binding loopback   # in-process bus (tests / Windows)
//
// Prints a line whenever the displayed speed, turn signals or door locks
// change, and a frame summary at the end (Ctrl+C to stop).
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "icsim/IcsimDecoder.hpp"
#include "vsecsim/gateway/NetworkInterface.hpp"

using namespace vsecsim;

namespace {
std::atomic<bool> g_stop{false};
extern "C" void onSignal(int) { g_stop = true; }
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h") {
        std::cout << "Usage: icsim_monitor <channel> [--binding socketcan|loopback] [--duration seconds]\n";
        return argc < 2 ? 2 : 0;
    }
    gateway::InterfaceSettings s;
    s.id = "icsim_monitor";
    s.network = gateway::NetworkType::Can;
    s.channel = argv[1];
#if defined(__linux__)
    s.binding = "socketcan";
#else
    s.binding = "loopback";
#endif
    double duration = 0;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--binding" && i + 1 < argc) s.binding = argv[++i];
        else if (a == "--duration" && i + 1 < argc) duration = std::strtod(argv[++i], nullptr);
        else { std::cerr << "unknown argument '" << a << "'\n"; return 2; }
    }
    s.allowPhysical = true;  // receive-only: watching a physical bus is harmless
    const gateway::InterfaceBinding* b = gateway::InterfaceBindingRegistry::instance().find(s.binding);
    if (!b) { std::cerr << "binding '" << s.binding << "' not available on this platform\n"; return 2; }

    std::mutex mu;
    icsim::ClusterState st;
    const auto t0 = std::chrono::steady_clock::now();
    auto iface = b->create(s);
    try {
        iface->open([&](gateway::GatewayMessage&& m) {
            if (m.network != gateway::NetworkType::Can && m.network != gateway::NetworkType::CanFd) return;
            std::lock_guard<std::mutex> lk(mu);
            if (st.apply(m.toCanFrame())) {
                double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                std::printf("[%7.2f s] %s\n", t, st.line().c_str());
                std::fflush(stdout);
            }
        });
    } catch (const std::exception& e) {
        std::cerr << "cannot open " << s.binding << ":" << s.channel << ": " << e.what() << "\n";
        return 4;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::printf("Watching %s:%s as ICSim would (default IDs 0x244 / 0x188 / 0x19B). Ctrl+C to stop.\n",
                s.binding.c_str(), s.channel.c_str());
    while (!g_stop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (duration > 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() >= duration)
            break;
    }
    iface->close();
    std::lock_guard<std::mutex> lk(mu);
    std::printf("Frames: speed 0x244=%llu, turn 0x188=%llu, doors 0x19B=%llu, ignored by ICSim=%llu\n",
                (unsigned long long)st.speedFrames, (unsigned long long)st.signalFrames,
                (unsigned long long)st.doorFrames, (unsigned long long)st.otherFrames);
    std::printf("Final: %s\n", st.line().c_str());
    return 0;
}
