#pragma once

#include "kinetra/mechanics.hpp"
#include <filesystem>
#include <string>

namespace kinetra {

EngineConfig loadConfig(const std::filesystem::path& file);
void saveConfig(const EngineConfig& cfg, const std::filesystem::path& file);
EngineConfig parseConfig(std::string document);
std::string configJson(const EngineConfig& cfg);
std::filesystem::path defaultConfigPath(const std::filesystem::path& executable);

} // namespace kinetra
