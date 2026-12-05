// SourceAdapters sub-component (UML: requires sourceData, provides signal_event).
//
// Each input format is a separate ISourceAdapter registered by name, so a new
// format can be added without touching grouping, encoding or the CAN output
// path (CAN-RA-SYS-01). Built-in formats:
//   * "wasa_json"   – WASA decoded-signal JSON (array, JSON Lines or bare
//                     comma-separated objects; fields timestamp, frame_id,
//                     message, signal, value)                 (CAN-RA-SYS-02)
//   * "candump_log" – can-utils log "(ts) iface ID#DATA" / "ID##FDATA"
//                     (timestamped CAN log format)            (CAN-RA-SYS-02)
//   * "can_live"    – live CAN stream: subscribes to a CAN bus (SocketCAN
//                     vcan0/can0, or the in-process loopback bus) and yields
//                     frames as they arrive, either raw (pass-through) or
//                     decoded into signals with the DBC. Never ends on its own
//                     unless options.idle_timeout_s is set.
#pragma once

#include <atomic>
#include <functional>
#include <istream>
#include <set>
#include <thread>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "vsecsim/replay/BlockingQueue.hpp"
#include "vsecsim/replay/CanTransport.hpp"
#include "vsecsim/replay/ReplayConfig.hpp"
#include "vsecsim/replay/SignalEvent.hpp"

namespace vsecsim::replay {

class SourceError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class ISourceAdapter {
public:
    virtual ~ISourceAdapter() = default;
    virtual const std::string& sourceId() const = 0;
    virtual void open() = 0;  // throws SourceError
    // Produces the next record in source order; false at end of input.
    // Live sources block until a record arrives, the stream ends, or interrupt().
    virtual bool next(SourceRecord& out) = 0;
    virtual void close() {}
    // Live stream (records arrive in real time, timeline = arrival) vs. finite file.
    virtual bool live() const { return false; }
    // Makes a blocked next() return false promptly (session stop). Thread-safe.
    virtual void interrupt() {}
};

struct SourceFormat {
    std::string description;
    bool live = false;  // live stream formats take no 'path'
    // Validates adapter-specific options (CFG-SW-03); appends issues.
    std::function<void(const SourceSettings&, const std::string& fieldPrefix, std::vector<ConfigIssue>&)> validate;
    std::function<std::unique_ptr<ISourceAdapter>(const SourceSettings&, std::shared_ptr<const DbcDatabase>)> create;
};

class SourceAdapterRegistry {
public:
    static SourceAdapterRegistry& instance();
    void registerFormat(const std::string& name, SourceFormat format);
    const SourceFormat* find(const std::string& name) const;
    std::vector<std::string> formats() const;

private:
    SourceAdapterRegistry();
    mutable std::mutex mu_;
    std::map<std::string, SourceFormat> formats_;
};

// ---- built-in adapters ---------------------------------------------------
class WasaJsonAdapter : public ISourceAdapter {
public:
    explicit WasaJsonAdapter(SourceSettings settings);
    // Stream constructor (used by tests / in-memory sources).
    WasaJsonAdapter(SourceSettings settings, std::unique_ptr<std::istream> stream);
    const std::string& sourceId() const override { return settings_.id; }
    void open() override;
    bool next(SourceRecord& out) override;

private:
    SourceSettings settings_;
    std::unique_ptr<std::istream> in_;
    std::unique_ptr<json::ObjectStreamReader> reader_;
    std::uint64_t seq_ = 0;
    // Field names (configurable through source options for WASA-like exports).
    std::string fTimestamp_ = "timestamp", fFrameId_ = "frame_id", fMessage_ = "message",
                fSignal_ = "signal", fValue_ = "value", fEventKey_;
};

class CandumpLogAdapter : public ISourceAdapter {
public:
    CandumpLogAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc);
    CandumpLogAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc,
                      std::unique_ptr<std::istream> stream);
    const std::string& sourceId() const override { return settings_.id; }
    void open() override;
    bool next(SourceRecord& out) override;

private:
    bool parseLine(const std::string& line, SourceRecord& out);
    SourceSettings settings_;
    std::shared_ptr<const DbcDatabase> dbc_;
    std::unique_ptr<std::istream> in_;
    std::string channelFilter_;
    bool decodeWithDbc_ = false;
    std::uint64_t seq_ = 0, lineNo_ = 0;
    std::vector<SourceRecord> pending_;  // decoded signals of one frame
    std::size_t pendingPos_ = 0;
};

// ---- live CAN stream ------------------------------------------------------
class LiveCanAdapter : public ISourceAdapter {
public:
    struct Frame {
        CanFrame frame;
        TimeNs wallNs = 0;    // source timestamp
        TimeNs steadyNs = 0;  // receive time on the steady clock (latency measurement)
    };
    // Shared with bus callbacks / reader threads so they never outlive the queue.
    struct Inbox {
        explicit Inbox(std::size_t cap) : queue(cap) {}
        BlockingQueue<Frame> queue;
        std::atomic<std::uint64_t> overflow{0};
        std::atomic<bool> enabled{true};
        std::set<std::uint32_t> ids;  // empty = all
        void deliver(const CanFrame& f, TimeNs wall, TimeNs steady);
    };

    LiveCanAdapter(SourceSettings settings, std::shared_ptr<const DbcDatabase> dbc);
    ~LiveCanAdapter() override;
    const std::string& sourceId() const override { return settings_.id; }
    void open() override;
    bool next(SourceRecord& out) override;
    void close() override;
    bool live() const override { return true; }
    void interrupt() override { interrupted_ = true; }

private:
    void toRecords(const Frame& f);
    SourceSettings settings_;
    std::shared_ptr<const DbcDatabase> dbc_;
    std::string binding_, channel_;
    bool decodeWithDbc_ = false;
    bool rejectUnknown_ = true;
    TimeNs idleTimeoutNs_ = 0;
    std::shared_ptr<Inbox> inbox_;
    std::shared_ptr<LoopbackBus> bus_;
    std::uint64_t token_ = 0;
    std::shared_ptr<void> reader_;  // SocketCAN reader thread handle
    std::atomic<bool> interrupted_{false};
    std::uint64_t seq_ = 0, overflowReported_ = 0;
    std::vector<SourceRecord> pending_;
    std::size_t pendingPos_ = 0;
};

// Merges several sources onto a common replay time basis (SR-SW-06). Each
// source is assumed to be in time order; source order is always preserved.
//   absolute      : replay time = source time (incl. its configured offset)
//   start_aligned : each source's first record maps to t = 0, then the
//                   source's configured offset is applied, so sources from
//                   different recording epochs can be overlaid and staggered.
class SourceMerger {
public:
    // `offsets[i]` is source i's timestamp.offset (already contained in its
    // source times); used to re-apply the offset after start alignment.
    SourceMerger(std::vector<std::unique_ptr<ISourceAdapter>> sources, Alignment alignment,
                 std::vector<TimeNs> offsets = {});
    ~SourceMerger();
    void open();
    bool next(SourceRecord& out);
    // Shift applied to each source's timestamps (diagnostics / report).
    const std::vector<TimeNs>& shifts() const { return shift_; }
    // Live mode: every source is a live stream; records are merged in arrival
    // order with no read-ahead (each record is released as soon as it arrives).
    bool liveMode() const { return liveMode_; }
    // Makes next() return false promptly and stops live readers. Thread-safe.
    void requestStop();

private:
    bool fill(std::size_t i);
    bool liveMode_ = false;
    std::atomic<bool> stop_{false};
    std::unique_ptr<BlockingQueue<SourceRecord>> liveQueue_;
    std::vector<std::thread> readers_;
    std::atomic<std::size_t> readersRunning_{0};
    std::vector<std::unique_ptr<ISourceAdapter>> sources_;
    Alignment alignment_;
    std::vector<SourceRecord> head_;
    std::vector<bool> hasHead_, aligned_;
    std::vector<TimeNs> shift_, offsets_;
    std::vector<SourceRecord> errors_;
    std::size_t errorPos_ = 0;
    std::uint64_t order_ = 0;
};

}  // namespace vsecsim::replay
