#include "kinetra/track_presets.hpp"

#include <stdexcept>
#include <string>

namespace kinetra {

std::string_view trackIdName(TrackId id) {
    for (const auto& preset : trackPresets)
        if (preset.id == id) return preset.idName;
    return "oval";
}

std::string_view trackDisplayLabel(TrackId id) {
    for (const auto& preset : trackPresets)
        if (preset.id == id) return preset.label;
    return "OVAL";
}

bool parseTrackId(std::string_view name, TrackId& result) {
    for (const auto& preset : trackPresets) {
        if (preset.idName == name) {
            result = preset.id;
            return true;
        }
    }
    if (name == "oval-circuit") { result = TrackId::oval; return true; }
    if (name == "gp-circuit" || name == "circuit") { result = TrackId::gp; return true; }
    if (name == "drag-strip") { result = TrackId::drag; return true; }
    return false;
}

TrackId inferTrackId(const std::filesystem::path& presetFile) {
    if (!presetFile.empty()) {
        const auto filename = presetFile.filename().string();
        for (const auto& preset : trackPresets)
            if (filename == preset.configFile) return preset.id;
        const auto stem = presetFile.stem().string();
        if (stem == "gp" || stem == "r8-gp") return TrackId::gp;
        if (stem == "drag" || stem == "r8-drag") return TrackId::drag;
        if (stem == "oval" || stem == "r8-oval") return TrackId::oval;
    }
    return TrackId::oval;
}

std::filesystem::path trackPresetPath(const std::filesystem::path& executable, TrackId id) {
    std::string_view file = "r8-oval.json";
    for (const auto& preset : trackPresets) {
        if (preset.id == id) {
            file = preset.configFile;
            break;
        }
    }
    const auto adjacent = executable.parent_path() / "configs" / file;
    if (std::filesystem::is_regular_file(adjacent)) return adjacent;
    const auto working = std::filesystem::path("configs") / file;
    if (std::filesystem::is_regular_file(working)) return working;
    throw std::runtime_error("track preset " + std::string(trackIdName(id))
                             + " is missing; restore configs/" + std::string(file));
}

DrivePreset loadTrackPreset(const std::filesystem::path& executable, TrackId id) {
    return loadDrivePreset(trackPresetPath(executable, id));
}

void applyTrackPreset(DrivePreset& base, const std::filesystem::path& executable, TrackId id) {
    auto catalog = loadTrackPreset(executable, id);
    base.track = std::move(catalog.track);
    base.validate();
}

} // namespace kinetra
