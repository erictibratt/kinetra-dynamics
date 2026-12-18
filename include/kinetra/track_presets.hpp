#pragma once

#include "kinetra/presets.hpp"

#include <array>
#include <filesystem>
#include <string_view>

namespace kinetra {

enum class TrackId { oval = 0, gp = 1, drag = 2 };

struct TrackPresetInfo {
    TrackId id;
    std::string_view idName;
    std::string_view label;
    std::string_view configFile;
};

inline constexpr std::array<TrackPresetInfo, 3> trackPresets{{
    {TrackId::oval, "oval", "OVAL", "r8-oval.json"},
    {TrackId::gp, "gp", "GP CIRCUIT", "r8-gp.json"},
    {TrackId::drag, "drag", "DRAG STRIP", "r8-drag.json"},
}};

[[nodiscard]] std::string_view trackIdName(TrackId id);
[[nodiscard]] std::string_view trackDisplayLabel(TrackId id);
// Accepts ids oval|gp|drag and the aliases oval-circuit, gp-circuit/circuit,
// and drag-strip.
[[nodiscard]] bool parseTrackId(std::string_view name, TrackId& result);
// Infers a catalog track from a preset filename (r8-oval/r8-gp/r8-drag);
// custom presets default to the oval label.
[[nodiscard]] TrackId inferTrackId(const std::filesystem::path& presetFile);

// Resolves configs/r8-<id>.json beside the executable first, then in the
// working directory's configs folder.
[[nodiscard]] std::filesystem::path trackPresetPath(const std::filesystem::path& executable, TrackId id);
[[nodiscard]] DrivePreset loadTrackPreset(const std::filesystem::path& executable, TrackId id);
// Replaces only base.track with the selected catalog track, preserving the
// vehicle, tire, suspension and driveline sections (including custom presets).
void applyTrackPreset(DrivePreset& base, const std::filesystem::path& executable, TrackId id);

} // namespace kinetra
