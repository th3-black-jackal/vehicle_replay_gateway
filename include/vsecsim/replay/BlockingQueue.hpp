// Bounded blocking queue: the producer blocks when full (back-pressure), so no
// record is ever dropped between pipeline stages (SR-SW-12).
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

namespace vsecsim::replay {

template <typename T>
class BlockingQueue {
public:
    explicit BlockingQueue(std::size_t capacity) : capacity_(capacity ? capacity : 1) {}

    // Blocks while full. Returns false if the queue was closed.
    bool push(T item) {
        std::unique_lock<std::mutex> lk(mu_);
        notFull_.wait(lk, [&] { return closed_ || q_.size() < capacity_; });
        if (closed_) return false;
        q_.push_back(std::move(item));
        notEmpty_.notify_one();
        return true;
    }

    // Never blocks. Returns false if full or closed (caller records the drop).
    bool tryPush(T item) {
        std::lock_guard<std::mutex> lk(mu_);
        if (closed_ || q_.size() >= capacity_) return false;
        q_.push_back(std::move(item));
        notEmpty_.notify_one();
        return true;
    }

    // Waits up to `timeout` for an item. nullopt on timeout, finish or close.
    template <typename Rep, typename Period>
    std::optional<T> popFor(std::chrono::duration<Rep, Period> timeout) {
        std::unique_lock<std::mutex> lk(mu_);
        notEmpty_.wait_for(lk, timeout, [&] { return closed_ || finished_ || !q_.empty(); });
        if (closed_ || q_.empty()) return std::nullopt;
        T item = std::move(q_.front());
        q_.pop_front();
        notFull_.notify_one();
        return item;
    }

    // Blocks until an item is available, input finished, or the queue closed.
    // Returns nullopt when no more items will arrive.
    std::optional<T> pop() {
        std::unique_lock<std::mutex> lk(mu_);
        notEmpty_.wait(lk, [&] { return closed_ || finished_ || !q_.empty(); });
        if (closed_ || q_.empty()) return std::nullopt;
        T item = std::move(q_.front());
        q_.pop_front();
        notFull_.notify_one();
        return item;
    }

    // Producer is done; consumers drain remaining items.
    void finish() {
        std::lock_guard<std::mutex> lk(mu_);
        finished_ = true;
        notEmpty_.notify_all();
    }

    // Abort: wakes everyone; remaining items are discarded. Returns how many.
    std::size_t close() {
        std::lock_guard<std::mutex> lk(mu_);
        closed_ = true;
        std::size_t n = q_.size();
        q_.clear();
        notEmpty_.notify_all();
        notFull_.notify_all();
        return n;
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lk(mu_);
        return q_.size();
    }

private:
    mutable std::mutex mu_;
    std::condition_variable notFull_, notEmpty_;
    std::deque<T> q_;
    std::size_t capacity_;
    bool finished_ = false;
    bool closed_ = false;
};

}  // namespace vsecsim::replay
