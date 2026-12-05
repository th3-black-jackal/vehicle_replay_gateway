// ConfigurationModule component (UML): reads the ConfigurationFile artifact
// through the ConfigurationParserValidator and provides IReplayConfiguration
// (validated_replay_settings) to SignalReplay.
#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "vsecsim/replay/ReplayConfig.hpp"

namespace vsecsim::replay {

// Values a caller may override at session start (e.g. CLI --rate). They are
// applied before validation, so they are checked like file values.
struct ConfigOverrides {
    std::optional<double> rate;
    std::optional<std::string> reportPath;
    std::optional<std::string> outputInterface;
    std::optional<std::string> outputChannel;
};

struct ConfigResult {
    std::shared_ptr<const ResolvedReplayConfig> config;  // null when invalid
    std::vector<ConfigIssue> issues;
    bool ok() const { return config != nullptr; }
    std::string describeIssues() const;
};

// UML: ConfigurationParserValidator (CFG-SW-01..09).
class ConfigurationParserValidator {
public:
    // Parse and validate JSON text. Relative paths resolve against `baseDir`.
    ConfigResult parse(const std::string& jsonText, const std::string& baseDir,
                       const ConfigOverrides& overrides = {}, const std::string& sourceFile = "") const;
    ConfigResult parseFile(const std::string& path, const ConfigOverrides& overrides = {}) const;
};

// UML: ConfigurationModule, providing IReplayConfiguration.
class ConfigurationModule : public IReplayConfiguration {
public:
    // Loads and validates; on success the new snapshot becomes active for the
    // *next* session. Running sessions keep their own snapshot (CFG-SW-10).
    ConfigResult load(const std::string& path, const ConfigOverrides& overrides = {});
    ConfigResult loadFromString(const std::string& jsonText, const std::string& baseDir,
                                const ConfigOverrides& overrides = {});
    std::shared_ptr<const ResolvedReplayConfig> snapshot() const override;

private:
    ConfigurationParserValidator parser_;
    mutable std::mutex mu_;
    std::shared_ptr<const ResolvedReplayConfig> active_;
};

}  // namespace vsecsim::replay
