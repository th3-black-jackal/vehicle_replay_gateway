#include "vsecsim/replay/ReplayScheduler.hpp"

#include <cmath>
#include <thread>

namespace vsecsim::replay {

const char* toString(ReplayState s) {
    switch (s) {
        case ReplayState::Idle: return "idle";
        case ReplayState::Running: return "running";
        case ReplayState::Paused: return "paused";
        case ReplayState::Completed: return "completed";
        case ReplayState::Stopped: return "stopped";
        case ReplayState::Failed: return "failed";
    }
    return "?";
}

ReplayScheduler::ReplayScheduler(std::shared_ptr<const ResolvedReplayConfig> cfg, BlockingQueue<EncodedFrame>& queue,
                                 CanOutputAdapter& output, SessionCounters& counters, IssueLog& issues,
                                 TimingStats& timing)
    : cfg_(std::move(cfg)), queue_(queue), output_(output), counters_(counters), issues_(issues), timing_(timing) {}

ReplayState ReplayScheduler::state() const {
    std::lock_guard<std::mutex> lk(mu_);
    return state_;
}

std::string ReplayScheduler::pauseReason() const {
    std::lock_guard<std::mutex> lk(mu_);
    return pauseReason_;
}

bool ReplayScheduler::pause(const std::string& reason) {
    std::lock_guard<std::mutex> lk(mu_);
    if (state_ != ReplayState::Running) return false;
    paused_ = true;
    pauseStart_ = Clock::now();
    pauseReason_ = reason;
    state_ = ReplayState::Paused;
    cv_.notify_all();
    return true;
}

bool ReplayScheduler::resume() {
    std::lock_guard<std::mutex> lk(mu_);
    if (state_ != ReplayState::Paused) return false;
    pausedTotal_ += Clock::now() - pauseStart_;
    paused_ = false;
    pauseReason_.clear();
    state_ = ReplayState::Running;
    cv_.notify_all();
    return true;
}

void ReplayScheduler::stop(const std::string& reason) {
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (state_ == ReplayState::Completed || state_ == ReplayState::Stopped || state_ == ReplayState::Failed)
            return;
        if (!stop_) stopReason_ = reason;
        stop_ = true;
        paused_ = false;
        cv_.notify_all();
    }
    // SR-SW-07: cancel everything still scheduled; nothing more is submitted.
    counters_.framesNotSent += queue_.close();
}

TimeNs ReplayScheduler::sinceBase(Clock::time_point t) const {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t - base_ - pausedTotal_).count();
}

bool ReplayScheduler::waitForSlot(TimeNs virt) {
    std::unique_lock<std::mutex> lk(mu_);
    const auto spin = std::chrono::nanoseconds(cfg_->replay.spinNs);
    while (true) {
        if (stop_) return false;
        if (paused_) {
            cv_.wait(lk, [&] { return stop_.load() || !paused_.load(); });
            continue;
        }
        if (!baseSet_) {  // the first frame defines the session time base
            base_ = Clock::now();
            pausedTotal_ = Clock::duration::zero();
            baseSet_ = true;
        }
        const auto target = base_ + pausedTotal_ + std::chrono::nanoseconds(virt);
        const auto now = Clock::now();
        if (now >= target) return true;
        if (target - now > spin) {
            cv_.wait_until(lk, target - spin);
            continue;
        }
        // Final approach: busy-wait for sub-millisecond accuracy.
        lk.unlock();
        while (Clock::now() < target && !stop_ && !paused_) std::this_thread::yield();
        lk.lock();
    }
}

bool ReplayScheduler::sleepOrStop(TimeNs ns) {
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait_for(lk, std::chrono::nanoseconds(ns), [&] { return stop_.load(); });
    return !stop_;
}

bool ReplayScheduler::waitForLive() {
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait(lk, [&] { return stop_.load() || !paused_.load(); });
    if (stop_) return false;
    if (!baseSet_) {
        base_ = Clock::now();
        pausedTotal_ = Clock::duration::zero();
        baseSet_ = true;
    }
    return true;
}

void ReplayScheduler::afterTransmit(FrameRecord& rec, const TimingSettings& tol, bool& transmitFailureStop) {
    timing_.add(rec.deviationNs);
    const TimeNs absDev = rec.deviationNs < 0 ? -rec.deviationNs : rec.deviationNs;
    if (absDev > tol.maxDeviationNs) {
        ++counters_.timingViolations;
        issues_.add({SessionIssue::Stage::Timing, rec.frame.sourceId,
                     rec.frame.messageName + " t=" + formatSeconds(rec.frame.replayTime),
                     (rec.frame.receivedSteadyNs ? "forwarding latency " : "timing deviation ") +
                         std::to_string(rec.deviationNs / 1000) + " us exceeds limit " +
                         std::to_string(tol.maxDeviationNs / 1000) + " us (action " + toString(tol.action) + ")"});
        if (tol.action == DeviationAction::Pause) pause("timing tolerance exceeded");
        else if (tol.action == DeviationAction::Stop) stop("timing tolerance exceeded");
    }
    if (observer_) observer_(rec);
    if (rec.outcome.stopSession) {
        transmitFailureStop = true;
        stop("transmit failure policy: retries exhausted");
    }
}

ReplayScheduler::Result ReplayScheduler::run() {
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (!stop_) state_ = ReplayState::Running;
    }
    const auto& rs = cfg_->replay;
    const auto& tol = cfg_->timing;
    bool first = true;
    bool transmitFailureStop = false;
    TimeNs prevT = 0;
    double virt = 0.0;  // ns on the scaled replay time line

    while (true) {
        std::optional<EncodedFrame> item = queue_.pop();
        if (!item) break;
        if (stop_) {
            ++counters_.framesNotSent;
            break;
        }
        if (item->receivedSteadyNs != 0) {
            // Live stream: forward on arrival. Deviation = forwarding latency (send - bus receive).
            if (!waitForLive()) {
                ++counters_.framesNotSent;
                break;
            }
            FrameRecord rec;
            const TimeNs baseNs = std::chrono::duration_cast<std::chrono::nanoseconds>(base_.time_since_epoch()).count();
            rec.scheduledNs = item->receivedSteadyNs - baseNs;
            const TimeNs nowNs =
                std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
            rec.actualNs = nowNs - baseNs;
            rec.deviationNs = nowNs - item->receivedSteadyNs;
            rec.outcome = output_.transmit(*item, [this](TimeNs ns) { return sleepOrStop(ns); });
            rec.frame = std::move(*item);
            afterTransmit(rec, tol, transmitFailureStop);
            continue;
        }
        const TimeNs t = item->replayTime;
        if (first) {
            prevT = t;
            first = false;
        } else {
            TimeNs delta = t - prevT;
            if (delta < 0) delta = 0;  // out-of-order source time: keep source order, send at once
            if (rs.gapPolicy == LongGapPolicy::Clamp && delta > rs.maxGapNs) delta = rs.maxGapNs;
            virt += static_cast<double>(delta) / rs.rate;
            if (t > prevT) prevT = t;
        }
        const TimeNs scheduled = static_cast<TimeNs>(std::llround(virt));
        if (!waitForSlot(scheduled)) {
            ++counters_.framesNotSent;
            break;
        }

        FrameRecord rec;
        rec.scheduledNs = scheduled;
        {
            std::lock_guard<std::mutex> lk(mu_);
            rec.actualNs = sinceBase(Clock::now());
        }
        rec.deviationNs = rec.actualNs - rec.scheduledNs;
        rec.outcome = output_.transmit(*item, [this](TimeNs ns) { return sleepOrStop(ns); });
        rec.frame = std::move(*item);
        afterTransmit(rec, tol, transmitFailureStop);
    }

    counters_.framesNotSent += queue_.close();
    Result res;
    std::lock_guard<std::mutex> lk(mu_);
    if (stop_) {
        res.state = transmitFailureStop ? ReplayState::Failed : ReplayState::Stopped;
        res.reason = stopReason_;
    } else {
        res.state = ReplayState::Completed;
        res.reason = "all source records processed";
    }
    state_ = res.state;
    return res;
}

}  // namespace vsecsim::replay
