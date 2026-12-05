// ReplayScheduler sub-component (UML: configured by rate_limit_timing,
// provides scheduled_frames to the CANOutputAdapter).
//  * SR-SW-05: schedules frames from source timing scaled by the replay-rate
//    multiplier, preserves order, applies the long-gap policy.
//  * SR-SW-07: start / pause / resume / stop; stop cancels everything pending.
//  * SR-SW-10: records scheduled vs. actual transmit time, deviation, and
//    applies the configured action when the tolerance is exceeded.
//  * Live streams (frames carrying a receive time): forwarded on arrival; the
//    recorded deviation is the forwarding latency (send - bus receive).
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "vsecsim/replay/BlockingQueue.hpp"
#include "vsecsim/replay/CanOutputAdapter.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/SessionReport.hpp"
#include "vsecsim/replay/SignalEvent.hpp"

namespace vsecsim::replay {

enum class ReplayState { Idle, Running, Paused, Completed, Stopped, Failed };
const char* toString(ReplayState s);

struct FrameRecord {
    EncodedFrame frame;
    TimeNs scheduledNs = 0;  // since session time base
    TimeNs actualNs = 0;     // first submission, since session time base
    TimeNs deviationNs = 0;  // actual - scheduled
    TransmitOutcome outcome;
};

class ReplayScheduler {
public:
    using Clock = std::chrono::steady_clock;
    using FrameObserver = std::function<void(const FrameRecord&)>;

    struct Result {
        ReplayState state = ReplayState::Completed;
        std::string reason;
    };

    ReplayScheduler(std::shared_ptr<const ResolvedReplayConfig> cfg, BlockingQueue<EncodedFrame>& queue,
                    CanOutputAdapter& output, SessionCounters& counters, IssueLog& issues, TimingStats& timing);

    // Runs the replay loop on the calling thread until input is exhausted or stop().
    Result run();

    bool pause(const std::string& reason = "user request");
    bool resume();
    void stop(const std::string& reason = "user request");

    ReplayState state() const;
    std::string pauseReason() const;
    void setFrameObserver(FrameObserver obs) { observer_ = std::move(obs); }

private:
    bool waitForSlot(TimeNs virtualOffset);  // false => stopped
    bool waitForLive();                      // live frames: only pause/stop gate them
    void afterTransmit(FrameRecord& rec, const TimingSettings& tol, bool& transmitFailureStop);
    bool sleepOrStop(TimeNs ns);
    TimeNs sinceBase(Clock::time_point t) const;

    std::shared_ptr<const ResolvedReplayConfig> cfg_;
    BlockingQueue<EncodedFrame>& queue_;
    CanOutputAdapter& output_;
    SessionCounters& counters_;
    IssueLog& issues_;
    TimingStats& timing_;
    FrameObserver observer_;

    mutable std::mutex mu_;
    std::condition_variable cv_;
    ReplayState state_ = ReplayState::Idle;
    std::atomic<bool> stop_{false};
    std::atomic<bool> paused_{false};
    std::string stopReason_, pauseReason_;
    bool baseSet_ = false;
    Clock::time_point base_{};
    Clock::duration pausedTotal_{0};
    Clock::time_point pauseStart_{};
};

}  // namespace vsecsim::replay
