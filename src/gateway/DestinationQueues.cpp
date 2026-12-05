#include "vsecsim/gateway/DestinationQueues.hpp"

#include <algorithm>

namespace vsecsim::gateway {

DestinationQueues::DestinationQueues(const QueueSettings& s, VirtualNetworkTransmitAdapter& tx,
                                     EventAndRouteLogger& log)
    : s_(s), tx_(tx), log_(log) {}

DestinationQueues::~DestinationQueues() { stop(); }

void DestinationQueues::start(const std::vector<std::string>& interfaces) {
    stop_ = false;
    for (const auto& id : interfaces) {
        auto q = std::make_unique<Q>();
        Q* raw = q.get();
        queues_[id] = std::move(q);
        raw->worker = std::thread([this, id, raw] { run(id, *raw); });
    }
}

void DestinationQueues::stop() {
    stop_ = true;
    for (auto& kv : queues_) {
        {
            std::lock_guard<std::mutex> lk(kv.second->mu);
        }
        kv.second->cv.notify_all();
    }
    for (auto& kv : queues_) {
        if (kv.second->worker.joinable()) kv.second->worker.join();
        for (auto& it : kv.second->items) finish(it.second, Outcome::DroppedStopped, "gateway stopped", 0);
        kv.second->items.clear();
    }
    queues_.clear();
}

std::size_t DestinationQueues::pending() const {
    std::size_t n = 0;
    for (const auto& kv : queues_) {
        std::lock_guard<std::mutex> lk(kv.second->mu);
        n += kv.second->items.size() + kv.second->inFlight;
    }
    return n;
}

void DestinationQueues::finish(OutboundMessage& m, Outcome o, const std::string& reason, TimeNs txTime) {
    RouteRecord r;
    r.seq = m.seq;
    r.rxTime = m.rxTime;
    r.sourceInterface = m.sourceInterface;
    r.messageId = m.sourceId;
    r.length = m.sourceLength;
    r.decision = m.routeLabel;
    r.checks = m.checks;
    r.conversion = m.conversion;
    r.destInterface = m.destInterface;
    r.destId = m.msg.idString();
    r.txTime = txTime;
    r.attempts = m.attempts;
    r.outcome = o;
    r.reason = reason;
    r.trafficClass = m.trafficClass;
    log_.record(std::move(r));
}

void DestinationQueues::enqueue(OutboundMessage&& m) {
    auto it = queues_.find(m.destInterface);
    if (it == queues_.end()) {
        finish(m, Outcome::TransmitFailed, "no queue for destination interface", 0);
        return;
    }
    Q& q = *it->second;
    std::unique_lock<std::mutex> lk(q.mu);
    if (stop_) {
        lk.unlock();
        finish(m, Outcome::DroppedStopped, "gateway stopped", 0);
        return;
    }
    if (q.items.size() + q.inFlight >= s_.capacity) {
        if (s_.overflow == OverflowPolicy::DropNewest || q.items.empty()) {
            lk.unlock();
            finish(m, Outcome::DroppedQueueOverflow, "destination queue full (drop_newest)", 0);
            return;
        }
        // drop_oldest: evict the earliest enqueued message.
        auto oldest = std::min_element(q.items.begin(), q.items.end(), [](const auto& a, const auto& b) {
            return a.first.second < b.first.second;
        });
        OutboundMessage victim = std::move(oldest->second);
        q.items.erase(oldest);
        lk.unlock();
        finish(victim, Outcome::DroppedQueueOverflow, "destination queue full (drop_oldest)", 0);
        lk.lock();
    }
    const std::uint64_t prio =
        s_.order == QueueOrder::Priority ? (static_cast<std::uint64_t>(m.msg.id) << 1) | (m.msg.extended ? 1u : 0u) : 0;
    q.items.emplace(std::make_pair(prio, ++order_), std::move(m));
    q.cv.notify_one();
}

void DestinationQueues::run(const std::string& iface, Q& q) {
    std::unique_lock<std::mutex> lk(q.mu);
    while (true) {
        q.cv.wait(lk, [&] { return stop_.load() || !q.items.empty(); });
        if (stop_) return;
        auto head = q.items.begin();
        auto key = head->first;
        OutboundMessage m = std::move(head->second);
        q.items.erase(head);
        q.inFlight = 1;
        lk.unlock();

        TxResult r = tx_.transmit(iface, m.msg);
        const TimeNs now = steadyNowNs();
        lk.lock();
        if (r.status == TxStatus::Busy) {
            // Interface cannot accept the frame yet: put it back (keeps its place)
            // and re-arbitrate once the interface is free.
            q.items.emplace(key, std::move(m));
            q.inFlight = 0;
            TimeNs until = std::max(r.retryAt, now + 20 * kNsPerUs);
            q.cv.wait_for(lk, std::chrono::nanoseconds(until - now), [&] { return stop_.load(); });
            continue;
        }
        ++m.attempts;
        if (r.status == TxStatus::Error && m.attempts <= s_.maxRetries) {
            ++log_.counters().transmitRetries;
            q.items.emplace(key, std::move(m));
            q.inFlight = 0;
            q.cv.wait_for(lk, std::chrono::nanoseconds(s_.retryDelayNs), [&] { return stop_.load(); });
            continue;
        }
        lk.unlock();
        if (r.status == TxStatus::Sent) finish(m, Outcome::Transmitted, "", now);
        else finish(m, Outcome::TransmitFailed, r.error, 0);
        lk.lock();
        q.inFlight = 0;  // only after the result is logged, so pending() == 0 means "fully done"
    }
}

}  // namespace vsecsim::gateway
