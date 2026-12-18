#pragma once

#include "kinetra/mechanics.hpp"
#include <array>
#include <filesystem>
#include <string>
#include <string_view>

namespace kinetra {

struct EnginePresetInfo {
    std::string_view id;
    std::string_view label;
};

inline constexpr std::array<EnginePresetInfo, 5> enginePresets{{
    {"v8", "V8"},
    {"inline6", "INLINE-6"},
    {"boxer6", "BOXER-6"},
    {"inline4", "INLINE-4"},
    {"v8-single-intake", "V8 SINGLE"},
}};

EngineConfig loadConfig(const std::filesystem::path& file);
void saveConfig(const EngineConfig& cfg, const std::filesystem::path& file);
EngineConfig parseConfig(std::string document);
std::string configJson(const EngineConfig& cfg);
// Physics/ECU-only canonical JSON used by dyno cache fingerprinting. Excludes
// optional sport-shift calibration metadata so adding/updating shift metadata
// does not invalidate cached full-load dyno curves.
std::string configPhysicsJson(const EngineConfig& cfg);
std::filesystem::path defaultConfigPath(const std::filesystem::path& executable);
std::filesystem::path engineConfigPath(const std::filesystem::path& executable, std::string_view engine);

} // namespace kinetra
