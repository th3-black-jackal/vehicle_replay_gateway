#include "vsecsim/replay/SignalReplay.hpp"

#include <ctime>
#include <fstream>
#include <stdexcept>

#include "vsecsim/replay/DbcSignalToCanFrameEncoder.hpp"
#include "vsecsim/replay/SignalNormalizerAndGrouper.hpp"

namespace vsecsim::replay {

namespace {

std::string utcNow(bool compact = false) {
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &tt);
#else
    gmtime_r(&tt, &tm);
#endif
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
    char buf[40];
    if (compact) std::strftime(buf, sizeof buf, "%Y%m%dT%H%M%SZ", &tm);
    else {
        char base[32];
        std::strftime(base, sizeof base, "%Y-%m-%dT%H:%M:%S", &tm);
        std::snprintf(buf, sizeof buf, "%s.%03dZ", base, static_cast<int>(ms));
    }
    return buf;
}

std::shared_ptr<const ResolvedReplayConfig> requireConfig(std::shared_ptr<const ResolvedReplayConfig> c) {
    if (!c) throw std::invalid_argument("SignalReplay requires a validated configuration snapshot");
    if (!c->dbc) throw std::invalid_argument("configuration snapshot has no loaded DBC");
    return c;
}

}  // namespace

SignalReplay::SignalReplay(std::shared_ptr<const ResolvedReplayConfig> config)
    : cfg_(requireConfig(std::move(config))),
      issues_(cfg_->report.maxIssues),
      queue_(cfg_->replay.queueCapacity) {}

SignalReplay::SignalReplay(const IReplayConfiguration& configuration) : SignalReplay(configuration.snapshot()) {}

SignalReplay::~SignalReplay() {
    stop();
    if (schedulerThread_.joinable()) schedulerThread_.join();
    if (producer_.joinable()) producer_.join();  // only if the scheduler never ran
    if (frameLog_) std::fclose(frameLog_);
}

void SignalReplay::setTransport(std::unique_ptr<ICanTransport> t) {
    std::lock_guard<std::mutex> lk(mu_);
    if (started_) throw std::logic_error("setTransport() after start()");
    customTransport_ = std::move(t);
}

void SignalReplay::setSources(std::vector<std::unique_ptr<ISourceAdapter>> s) {
    std::lock_guard<std::mutex> lk(mu_);
    if (started_) throw std::logic_error("setSources() after start()");
    customSources_ = std::move(s);
}

void SignalReplay::setFrameObserver(ReplayScheduler::FrameObserver obs) {
    std::lock_guard<std::mutex> lk(mu_);
    if (started_) throw std::logic_error("setFrameObserver() after start()");
    userObserver_ = std::move(obs);
}

void SignalReplay::start() {
    std::unique_lock<std::mutex> lk(mu_);
    if (started_) throw std::logic_error("replay session already started (create a new SignalReplay per session)");
    started_ = true;
    sessionId_ = "sess-" + utcNow(true) + "-" + cfg_->snapshotId.substr(4, 8);
    startedUtc_ = utcNow();
    t0_ = std::chrono::steady_clock::now();

    auto fail = [&](const std::string& why) {
        result_ = {ReplayState::Failed, why};
        issues_.add({SessionIssue::Stage::Session, "", "start", why});
        endedUtc_ = utcNow();
        t1_ = std::chrono::steady_clock::now();
        done_ = true;
        doneCv_.notify_all();
    };

    try {
        // SourceAdapters (one per configured source unless injected).
        std::vector<std::unique_ptr<ISourceAdapter>> adapters = std::move(customSources_);
        std::vector<TimeNs> offsets;
        if (adapters.empty()) {
            for (const auto& s : cfg_->sources) {
                const SourceFormat* f = SourceAdapterRegistry::instance().find(s.format);
                if (!f) throw SourceError("source format '" + s.format + "' is not registered");
                adapters.push_back(f->create(s, cfg_->dbc));
                offsets.push_back(s.timestamp.offsetNs);
            }
        }
        if (adapters.empty()) throw SourceError("no sources configured");
        merger_ = std::make_unique<SourceMerger>(std::move(adapters), cfg_->replay.alignment, std::move(offsets));
        merger_->open();

        output_ = std::make_unique<CanOutputAdapter>(cfg_, std::move(customTransport_), counters_, issues_);
        output_->open();
    } catch (const std::exception& e) {
        fail(e.what());
        throw;
    }

    if (!cfg_->report.frameLogPath.empty()) {
        frameLog_ = std::fopen(cfg_->report.frameLogPath.c_str(), "w");
        if (frameLog_)
            std::fprintf(frameLog_,
                         "order,source,message,id,extended,fd,len,data,scheduled_us,actual_us,deviation_us,status,"
                         "attempts,error\n");
        else
            issues_.add({SessionIssue::Stage::Session, "", cfg_->report.frameLogPath, "cannot open frame log"});
    }

    scheduler_ = std::make_unique<ReplayScheduler>(cfg_, queue_, *output_, counters_, issues_, timing_);
    scheduler_->setFrameObserver([this](const FrameRecord& r) {
        if (frameLog_) {
            char id[16];
            std::snprintf(id, sizeof id, "0x%X", static_cast<unsigned>(r.frame.frame.id));
            std::string data;
            for (std::size_t i = 0; i < r.frame.frame.len; ++i) {
                char b[4];
                std::snprintf(b, sizeof b, "%02X", r.frame.frame.data[i]);
                data += b;
            }
            std::string err = r.outcome.error;
            for (auto& ch : err)
                if (ch == ',' || ch == '\n') ch = ';';
            std::fprintf(frameLog_, "%llu,%s,%s,%s,%d,%d,%u,%s,%.3f,%.3f,%.3f,%s,%u,%s\n",
                         static_cast<unsigned long long>(r.frame.order), r.frame.sourceId.c_str(),
                         r.frame.messageName.c_str(), id, r.frame.frame.extended ? 1 : 0, r.frame.frame.fd ? 1 : 0,
                         static_cast<unsigned>(r.frame.frame.len), data.c_str(), r.scheduledNs / 1e3,
                         r.actualNs / 1e3, r.deviationNs / 1e3, r.outcome.sent ? "sent" : "failed",
                         r.outcome.attempts, err.c_str());
        }
        if (userObserver_) userObserver_(r);
    });

    producer_ = std::thread([this] { producerLoop(); });
    schedulerThread_ = std::thread([this] { schedulerMain(); });
}

void SignalReplay::producerLoop() {
    try {
        SignalNormalizerAndGrouper grouper(cfg_, counters_, issues_);
        DbcSignalToCanFrameEncoder encoder(cfg_, counters_, issues_);
        std::vector<SignalGroup> groups;
        SourceRecord rec;
        auto emit = [&]() -> bool {
            for (const auto& g : groups) {
                if (auto f = encoder.encode(g)) {
                    if (!queue_.push(std::move(*f))) return false;  // session stopped
                }
            }
            groups.clear();
            return true;
        };
        while (!stopRequested_ && merger_->next(rec)) {
            grouper.push(rec, groups);
            if (!groups.empty() && !emit()) return;
        }
        if (stopRequested_) return;
        grouper.flush(groups);
        if (!emit()) return;
        queue_.finish();
    } catch (const std::exception& e) {
        {
            std::lock_guard<std::mutex> lk(mu_);
            producerError_ = e.what();
        }
        issues_.add({SessionIssue::Stage::Source, "", "producer", e.what()});
        scheduler_->stop(std::string("source processing error: ") + e.what());
    }
}

void SignalReplay::schedulerMain() {
    ReplayScheduler::Result r = scheduler_->run();
    finalize(r);
}

void SignalReplay::finalize(const ReplayScheduler::Result& r) {
    stopRequested_ = true;
    if (merger_) merger_->requestStop();
    queue_.close();
    if (producer_.joinable()) producer_.join();
    if (output_) output_->close();
    if (frameLog_) {
        std::fclose(frameLog_);
        frameLog_ = nullptr;
    }
    {
        std::lock_guard<std::mutex> lk(mu_);
        result_ = r;
        if (!producerError_.empty()) result_.state = ReplayState::Failed;
        endedUtc_ = utcNow();
        t1_ = std::chrono::steady_clock::now();
        done_ = true;
    }
    if (!cfg_->report.path.empty()) {
        std::string err;
        if (!writeReport(cfg_->report.path, &err))
            issues_.add({SessionIssue::Stage::Session, "", cfg_->report.path, err});
    }
    doneCv_.notify_all();
}

bool SignalReplay::pause() { return scheduler_ ? scheduler_->pause("user request") : false; }
bool SignalReplay::resume() { return scheduler_ ? scheduler_->resume() : false; }

void SignalReplay::stop() {
    stopRequested_ = true;
    if (merger_) merger_->requestStop();  // wakes a producer blocked on a live stream
    if (scheduler_) scheduler_->stop("user request");
}

bool SignalReplay::wait(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lk(mu_);
    if (!started_) return true;
    if (timeout == std::chrono::milliseconds::max()) {
        doneCv_.wait(lk, [&] { return done_; });
        return true;
    }
    return doneCv_.wait_for(lk, timeout, [&] { return done_; });
}

bool SignalReplay::finished() const {
    std::lock_guard<std::mutex> lk(mu_);
    return done_;
}

ReplayState SignalReplay::state() const {
    {
        std::lock_guard<std::mutex> lk(mu_);
        if (done_) return result_.state;
        if (!started_) return ReplayState::Idle;
    }
    return scheduler_ ? scheduler_->state() : ReplayState::Idle;
}

json::Value SignalReplay::report() const {
    json::Value r = json::Value::object();
    bool done;
    {
        std::lock_guard<std::mutex> lk(mu_);
        done = done_;
        r.set("session_id", sessionId_);
        r.set("session_name", cfg_->sessionName);
        r.set("state", toString(done ? result_.state : (scheduler_ ? scheduler_->state() : ReplayState::Idle)));
        r.set("end_reason", done ? json::Value(result_.reason) : json::Value());
        r.set("started_at_utc", startedUtc_);
        r.set("ended_at_utc", done ? json::Value(endedUtc_) : json::Value());
        auto end = done ? t1_ : std::chrono::steady_clock::now();
        r.set("duration_s", started_ ? std::chrono::duration<double>(end - t0_).count() : 0.0);
    }
    json::Value c = json::Value::object();
    c.set("snapshot_id", cfg_->snapshotId);
    c.set("config_version", cfg_->configVersion);
    c.set("config_file", cfg_->sourceFile);
    r.set("configuration", c);
    r.set("replay_rate", cfg_->replay.rate);
    const bool liveInput = merger_ && merger_->liveMode();
    r.set("input_mode", liveInput ? "live_stream" : "file");
    if (liveInput)
        r.set("timing_note",
              "live stream: frames are forwarded on arrival; timing figures are forwarding latency "
              "(send time - bus receive time)");
    r.set("counters", counters_.toJson());

    json::Value t = timing_.toJson();
    t.set("max_deviation_limit_us", static_cast<double>(cfg_->timing.maxDeviationNs) / 1e3);
    t.set("violation_action", toString(cfg_->timing.action));
    r.set("timing", t);

    if (done && merger_) {
        json::Value al = json::Value::array();
        const auto& shifts = merger_->shifts();
        for (std::size_t i = 0; i < shifts.size(); ++i) {
            json::Value a = json::Value::object();
            a.set("source_index", static_cast<std::uint64_t>(i));
            if (i < cfg_->sources.size()) a.set("source_id", cfg_->sources[i].id);
            a.set("timestamp_shift_s", static_cast<double>(shifts[i]) / 1e9);
            al.push(a);
        }
        r.set("source_alignment", al);
    }

    json::Value out = json::Value::object();
    out.set("interface", cfg_->output.interface);
    out.set("channel", cfg_->output.channel);
    const bool isVirtual = cfg_->output.interface != "socketcan" || cfg_->output.channel.rfind("vcan", 0) == 0;
    out.set("virtual", isVirtual);
    if (isVirtual)
        out.set("evidence_note",
                "Virtual-interface run: functional integration evidence only, not evidence of physical CAN "
                "arbitration or bus-load timing (CAN-RA-SYS-15).");
    r.set("output", out);

    auto entries = issues_.entries();
    r.set("issues_total", issues_.total());
    json::Value arr = json::Value::array();
    for (const auto& e : entries) {
        json::Value o = json::Value::object();
        o.set("stage", toString(e.stage));
        o.set("source", e.source);
        o.set("location", e.location);
        o.set("reason", e.reason);
        arr.push(o);
    }
    r.set("issues", arr);
    r.set("resolved_configuration", cfg_->toJson());
    return r;
}

bool SignalReplay::writeReport(const std::string& path, std::string* error) const {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) {
        if (error) *error = "cannot write report to '" + path + "'";
        return false;
    }
    f << json::serialize(report(), 2) << "\n";
    return static_cast<bool>(f);
}

}  // namespace vsecsim::replay
