// SignalReplay component (UML «component» SignalReplay).
//
// Wires the sub-components into one replay session:
//
//   CANSource --sourceData--> SourceAdapters --signal_event-->
//   SignalNormalizerAndGrouper --grouped_signal_values-->
//   DBCSignalToCANFrameEncoder --> ReplayScheduler --scheduled_frames-->
//   CANOutputAdapter --output_can_frame--> Gateway
//
// Configuration is consumed through IReplayConfiguration as an immutable
// snapshot; later configuration changes only affect new sessions (CFG-SW-10).
//
// Threads: a producer thread runs adapters -> grouper -> encoder and feeds a
// bounded queue (back-pressure, no record loss); the scheduler thread paces
// frames and transmits them. Control calls are thread-safe.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "vsecsim/replay/BlockingQueue.hpp"
#include "vsecsim/replay/CanOutputAdapter.hpp"
#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/ReplayScheduler.hpp"
#include "vsecsim/replay/SessionReport.hpp"
#include "vsecsim/replay/SourceAdapters.hpp"

namespace vsecsim::replay {

class SignalReplay {
public:
    explicit SignalReplay(std::shared_ptr<const ResolvedReplayConfig> config);
    explicit SignalReplay(const IReplayConfiguration& configuration);  // takes the current snapshot
    ~SignalReplay();

    SignalReplay(const SignalReplay&) = delete;
    SignalReplay& operator=(const SignalReplay&) = delete;

    // ---- optional injection before start() --------------------------------
    // Replace the transport created from output.interface (e.g. a custom bridge).
    void setTransport(std::unique_ptr<ICanTransport> transport);
    // Use these adapters instead of the ones described in the configuration.
    void setSources(std::vector<std::unique_ptr<ISourceAdapter>> sources);
    // Called on the scheduler thread for every frame submitted to the transport.
    void setFrameObserver(ReplayScheduler::FrameObserver observer);

    // ---- SR-SW-07 lifecycle --------------------------------------------------
    // Opens sources and the CAN interface, then begins replay. Throws
    // std::runtime_error (SourceError / TransportError) if either cannot open.
    void start();
    bool pause();
    bool resume();
    void stop();
    // Waits for the session to end. Returns false on timeout.
    bool wait(std::chrono::milliseconds timeout = std::chrono::milliseconds::max());

    ReplayState state() const;
    bool finished() const;
    const SessionCounters& counters() const { return counters_; }
    const ResolvedReplayConfig& config() const { return *cfg_; }

    // SR-SW-11 / CAN-RA-SYS-14 session report (valid at any time; final once finished()).
    json::Value report() const;
    bool writeReport(const std::string& path, std::string* error = nullptr) const;

private:
    void producerLoop();
    void schedulerMain();
    void finalize(const ReplayScheduler::Result& r);

    std::shared_ptr<const ResolvedReplayConfig> cfg_;
    SessionCounters counters_;
    IssueLog issues_;
    TimingStats timing_;
    BlockingQueue<EncodedFrame> queue_;
    std::unique_ptr<ICanTransport> customTransport_;
    std::vector<std::unique_ptr<ISourceAdapter>> customSources_;
    std::unique_ptr<SourceMerger> merger_;
    std::unique_ptr<CanOutputAdapter> output_;
    std::unique_ptr<ReplayScheduler> scheduler_;
    ReplayScheduler::FrameObserver userObserver_;
    std::FILE* frameLog_ = nullptr;

    std::thread producer_, schedulerThread_;
    mutable std::mutex mu_;
    std::condition_variable doneCv_;
    bool started_ = false, done_ = false;
    ReplayScheduler::Result result_;
    std::string sessionId_, startedUtc_, endedUtc_;
    std::chrono::steady_clock::time_point t0_, t1_;
    std::string producerError_;
    std::atomic<bool> stopRequested_{false};
};

}  // namespace vsecsim::replay
