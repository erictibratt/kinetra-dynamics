#pragma once

#include "kinetra/driveline.hpp"
#include "kinetra/steering.hpp"
#include "kinetra/track.hpp"
#include "kinetra/vehicle.hpp"

#include <filesystem>
#include <string>
#include <string_view>

namespace kinetra {

// Declarative vehicle, tire, suspension, driveline and track preset. Defaults
// are the provisional R8-class values; JSON fields are optional and override
// only the keys present. An omitted track.centerline keeps the procedural oval.
struct DrivePreset {
    VehicleConfig vehicle;
    DrivelineConfig driveline;
    TrackConfig track;
    SteeringOptions steering;

    void validate() const;
};

[[nodiscard]] DrivePreset defaultDrivePreset();
[[nodiscard]] DrivePreset parseDrivePreset(std::string_view document);
[[nodiscard]] DrivePreset loadDrivePreset(const std::filesystem::path& file);
[[nodiscard]] std::string drivePresetJson(const DrivePreset& preset);
void saveDrivePreset(const DrivePreset& preset, const std::filesystem::path& file);
// Replaces only preset.driveline.layout, preserving every vehicle, tire,
// suspension, other driveline setting and track field.
void applyDriveLayout(DrivePreset& preset, DriveLayout layout);

} // namespace kinetra
