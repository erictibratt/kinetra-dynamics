#pragma once

#include "kinetra/mechanics.hpp"
#include <filesystem>

namespace kinetra {

EngineConfig loadConfig(const std::filesystem::path& file);
void saveConfig(const EngineConfig& cfg, const std::filesystem::path& file);

} // namespace kinetra
