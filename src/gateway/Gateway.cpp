#include "vsecsim/gateway/Gateway.hpp"

#include <ctime>
#include <fstream>

namespace vsecsim::gateway {

namespace {
std::string utcNow() {
    std::time_t t = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char b[32];
    std::strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%SZ", &tm);
    return b;
}

std::shared_ptr<const GatewayConfig> require(std::shared_ptr<const GatewayConfig> c) {
    if (!c) throw std::invalid_argument("Gateway requires a validated configuration");
    return c;
}
}  // namespace

Gateway::Gateway(std::shared_ptr<const GatewayConfig> cfg)
    : cfg_(require(std::move(cfg))),
      logger_(cfg_->log, cfg_->trafficClasses),
      rx_(cfg_->queues.ingressCapacity, logger_),
      tx_(interfaces_),
      security_(cfg_),
      engine_(cfg_),
      diag_(cfg_),
      transform_(cfg_),
      queues_(cfg_->queues, tx_, logger_) {}

Gateway::~Gateway() { stop(std::chrono::milliseconds(0)); }

void Gateway::start() {
    std::lock_guard<std::mutex> lk(lifecycleMu_);
    if (running_) return;
    if (!interfaces_.empty()) throw std::logic_error("a Gateway instance can be started once");
    std::vector<std::string> ids;
    try {
        for (const auto& s : cfg_->interfaces) {
            const InterfaceBinding* b = InterfaceBindingRegistry::instance().find(s.binding);
            if (!b) throw InterfaceError("binding '" + s.binding + "' is not available");
            interfaces_[s.id] = b->create(s);
            ids.push_back(s.id);
        }
        if (cfg_->diagnostics.enabled) {
            auto port = std::make_unique<DiagnosticPortInterface>();
            diagPort_ = port.get();
            interfaces_[DiagnosticRouter::kPortInterface] = std::move(port);
            ids.push_back(DiagnosticRouter::kPortInterface);
        }
        logger_.open();
        queues_.start(ids);
        rx_.open(interfaces_);  // opens the interfaces (receive side) last
    } catch (...) {
        rx_.close();
        queues_.stop();
        for (auto& kv : interfaces_) kv.second->close();
        logger_.close();
        throw;
    }
    startedUtc_ = utcNow();
    stopping_ = false;
    running_ = true;
    worker_ = std::thread([this] { processLoop(); });
}

void Gateway::stop(std::chrono::milliseconds drainTimeout) {
    std::lock_guard<std::mutex> lk(lifecycleMu_);
    if (!running_) return;
    rx_.close();  // stop accepting new input
    if (drainTimeout.count() > 0) waitIdle(drainTimeout);
    stopping_ = true;
    const std::size_t unprocessed = rx_.ingress().close();  // received but never processed
    logger_.counters().droppedStopped += unprocessed;
    rx_.markDiscarded(unprocessed);
    if (worker_.joinable()) worker_.join();
    queues_.stop();
    for (auto& kv : interfaces_) kv.second->close();
    logger_.close();
    running_ = false;
    stoppedUtc_ = utcNow();
    if (!cfg_->log.reportPath.empty()) writeReport(cfg_->log.reportPath);
}

bool Gateway::waitIdle(std::chrono::milliseconds timeout) {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    // Exact accounting: a message counts as outstanding from ingress acceptance
    // until it has been enqueued at its destinations (or dropped), and a queued
    // copy until its transmission result has been logged.
    while (true) {
        if (rx_.outstanding() == 0 && queues_.pending() == 0) return true;
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
}

bool Gateway::inject(GatewayMessage m) {
    if (!running_) return false;
    const InterfaceSettings* s = cfg_->findInterface(m.sourceInterface);
    if (!s && !(m.sourceInterface == DiagnosticRouter::kPortInterface && diagPort_)) return false;
    if (s) m.network = s->network;
    return rx_.accept(std::move(m));
}

bool Gateway::sendDiagnosticRequest(std::uint32_t id, std::vector<std::uint8_t> payload, bool extended) {
    if (!diagPort_) return false;
    GatewayMessage m;
    m.sourceInterface = DiagnosticRouter::kPortInterface;
    m.network = NetworkType::CanFd;
    m.id = id;
    m.extended = extended;
    m.fd = payload.size() > 8;
    m.payload = std::move(payload);
    return rx_.accept(std::move(m));
}

void Gateway::setDiagnosticResponseHandler(std::function<void(const GatewayMessage&)> h) {
    if (diagPort_) diagPort_->setHandler(std::move(h));
    else if (cfg_->diagnostics.enabled) throw std::logic_error("call after start()");
}

void Gateway::setTransmitObserver(std::function<void(const std::string&, const GatewayMessage&)> obs) {
    if (running_) throw std::logic_error("setTransmitObserver() before start()");
    tx_.setObserver(std::move(obs));
}

void Gateway::processLoop() {
    while (!stopping_) {
        std::optional<GatewayMessage> m = rx_.ingress().popFor(std::chrono::milliseconds(20));
        if (!m) continue;
        process(*m);
        rx_.markProcessed();  // after enqueueing to the destination queues
    }
}

void Gateway::drop(const GatewayMessage& m, Outcome o, const std::string& decision, const std::string& checks,
                   const std::string& reason) {
    RouteRecord r;
    r.seq = m.seq;
    r.rxTime = m.rxTime;
    r.sourceInterface = m.sourceInterface;
    r.messageId = m.idString();
    r.length = m.payload.size();
    r.decision = decision;
    r.checks = checks;
    r.outcome = o;
    r.reason = reason;
    logger_.record(std::move(r));
}

void Gateway::process(GatewayMessage& m) {
    // FrameParser (SGW-SW-04)
    auto it = interfaces_.find(m.sourceInterface);
    if (it == interfaces_.end()) return drop(m, Outcome::DroppedInvalid, "none", "", "unknown source interface");
    std::string why = FrameParser::validate(m, it->second->settings());
    if (!why.empty()) return drop(m, Outcome::DroppedInvalid, "none", "", why);

    // SecurityChecks (SGW-SW-11/12)
    CheckResult chk = security_.evaluate(m);
    if (!chk.pass) return drop(m, Outcome::DroppedSecurity, "none", chk.summary, chk.reason);

    // DiagnosticRouter -> RoutingEngine (SGW-SW-15, SGW-SW-05/10)
    std::vector<RouteDecision> decisions;
    RouteDecision dd;
    switch (diag_.classify(m, m.rxTime, dd)) {
        case DiagnosticRouter::Class::Unsolicited:
            return drop(m, Outcome::DroppedUnsolicited, "diag_response", chk.summary,
                        "diagnostic response without an open request");
        case DiagnosticRouter::Class::Request:
            ++logger_.counters().diagRequests;
            decisions.push_back(std::move(dd));
            break;
        case DiagnosticRouter::Class::Response:
            ++logger_.counters().diagResponses;
            decisions.push_back(std::move(dd));
            break;
        case DiagnosticRouter::Class::NotDiagnostic:
            decisions = engine_.decide(m);
            break;
    }
    if (decisions.empty()) return drop(m, Outcome::DroppedNoRoute, "none", chk.summary, "no matching route");
    ++logger_.counters().routed;

    // MessageTransformation -> DestinationQueues (SGW-SW-06..09, SGW-SW-13)
    std::vector<OutboundMessage> out;
    std::vector<TransformFailure> fails;
    for (const auto& d : decisions) transform_.transform(m, d, chk.summary, out, fails);
    for (const auto& f : fails) {
        RouteRecord r;
        r.seq = m.seq;
        r.rxTime = m.rxTime;
        r.sourceInterface = m.sourceInterface;
        r.messageId = m.idString();
        r.length = m.payload.size();
        r.decision = f.routeLabel;
        r.checks = chk.summary;
        r.destInterface = f.destInterface;
        r.outcome = Outcome::DroppedTransform;
        r.reason = f.reason;
        r.trafficClass = f.trafficClass;
        logger_.record(std::move(r));
    }
    for (auto& o : out) {
        ++logger_.counters().forwardCopies;
        queues_.enqueue(std::move(o));
    }
}

json::Value Gateway::report() const {
    json::Value r = json::Value::object();
    r.set("component", "gateway");
    r.set("variant", cfg_->variant);
    r.set("configuration", cfg_->toJson());
    r.set("started_at_utc", startedUtc_);
    r.set("stopped_at_utc", stoppedUtc_);
    r.set("counters", logger_.counters().toJson());
    r.set("latency_by_traffic_class", logger_.latencyJson());
    r.set("latency_limits_met", logger_.latencyLimitsMet());
    // Per-outcome and per-reason breakdown of the retained records.
    json::Value reasons = json::Value::object();
    std::map<std::string, std::uint64_t> byReason;
    for (const auto& rec : logger_.recent())
        if (rec.outcome != Outcome::Transmitted) ++byReason[std::string(toString(rec.outcome)) + ": " + rec.reason];
    for (const auto& kv : byReason) reasons.set(kv.first, kv.second);
    r.set("drop_reasons_in_retained_records", reasons);
    return r;
}

bool Gateway::writeReport(const std::string& path, std::string* error) const {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f) {
        if (error) *error = "cannot write '" + path + "'";
        return false;
    }
    f << json::serialize(report(), 2) << "\n";
    return static_cast<bool>(f);
}

}  // namespace vsecsim::gateway
